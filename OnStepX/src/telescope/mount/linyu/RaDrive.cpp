#include "../Mount.h"
#include "../goto/Goto.h"
#include "../guide/Guide.h"
#include "../home/Home.h"
#include "../limits/Limits.h"
#include "../park/Park.h"
#include "../site/Site.h"
#include "../../Telescope.h"
#include "../../../lib/tasks/OnTask.h"
#include "RaDrive.h"
#include "DecHome.h"
#include "RaDriveReply.h"
#include "RaDriveWaveform.h"
#include "Y57Position.h"
#include <Preferences.h>
#include <driver/rmt.h>
#include <driver/uart.h>

namespace {
using Reply = RaDriveReply;
constexpr rmt_channel_t channel = RMT_CHANNEL_0;
constexpr unsigned long freshMs = 500;
constexpr unsigned long stableMs = 250;
constexpr uint8_t address = 1;
constexpr uint8_t polls[] = {
  Reply::statusCode, Reply::positionCode, Reply::healthCode, Reply::positionCode,
  Reply::optionsCode, Reply::encoderCode, Reply::statusCode, Reply::positionCode,
  Reply::healthCode, Reply::versionCode, Reply::positionCode, Reply::batteryCode
};
constexpr unsigned long calibrationTimeoutMs = 8000;
constexpr float calibrationRate = 0.10F;

RingbufHandle_t capture = nullptr;
Preferences storage;
Y57::Calibration calibration{0, 0, 0, 0, 0, {}};
bool storageOpen, ready, armed, hasStatus, hasPosition, hasHealth, hasOptions, hasVersion, hasBattery, hasEncoder;
bool calibrating;
const char* fault = nullptr;
uint8_t pending, status, health, options, lastTimeout, pollIndex;
uint16_t encoder, battery, hardware, firmware;
uint32_t good, rejected, timeouts;
unsigned long requestAt, positionAt, statusAt, healthAt, encoderAt, stableAt, calibrationAt, stallAt, armAt;
int64_t rawPosition, stablePosition, calibrationStartPosition;
long querySteps, sampleSteps;

bool raDirectionReversed() {
  return (axis1.settings.reverse == ON) != (site.locationEx.latitude.sign < 0);
}

bool hasCalibration() {
  return storageOpen && Y57::calibrationMatches(calibration, hardware, options, raDirectionReversed());
}

bool driveHealthy() {
  // Both encoder and calibration table must be ready. Reject homing and protection alarms.
  return (health & 0x3F) == 0x03 && !(status & Reply::protectedFlag);
}

bool batteryGood() { return hasBattery && battery >= 2400 && battery <= 4700; }

long shaftSteps(Axis& axis) {
  return axis.getInstrumentCoordinateSteps() - axis.getIndexPositionSteps();
}

void stopCalibrationMotor() {
  digitalWrite(LINYU_MOTOR_ENABLE_PIN, HIGH);
  axis1.enable(false);
  axis1.autoSlewAbort();
  motor1.setFrequencySteps(0);
  axis1.resetTargetToMotorPosition();
  axis1.setBacklash(mount.settings.backlash.axis1);
}

void stop(const char* reason) {
  fault = reason;
  ready = false;
  if (calibrating) {
    calibrating = false;
    stopCalibrationMotor();
  }
  if (linyuDecHomeReady()) {
    mount.enable(false);
    goTo.abort();
    guide.abort();
    motor1.setFrequencySteps(0);
    motor2.setFrequencySteps(0);
  }
}

void receive(unsigned long now) {
  size_t size = 0;
  auto* items = static_cast<rmt_item32_t*>(xRingbufferReceive(capture, &size, 0));
  if (!items) return;
  static RaDriveRun runs[256];
  size_t count = 0;
  if (size % sizeof(*items) == 0 && size / sizeof(*items) <= 128) {
    for (size_t i = 0; i < size / sizeof(*items); ++i) {
      if (items[i].duration0) runs[count++] = {uint16_t(items[i].duration0), bool(items[i].level0)};
      if (items[i].duration1) runs[count++] = {uint16_t(items[i].duration1), bool(items[i].level1)};
    }
  }
  vRingbufferReturnItem(capture, items);
  uint8_t frame[8];
  size_t length = 0;
  Reply reply;
  if (!decodeRaDriveWaveform(runs, count, frame, length) || !reply.accept(address, pending, frame, length)) {
    ++rejected;
    return;
  }

  ++good;
  rmt_rx_stop(channel);
  switch (pending) {
    case Reply::versionCode:
      firmware = reply.word();
      hardware = reply.word(2);
      hasVersion = true;
      break;
    case Reply::optionsCode:
      options = reply.flags();
      hasOptions = true;
      break;
    case Reply::batteryCode:
      battery = reply.word();
      hasBattery = true;
      break;
    case Reply::restartCode:
      armed = reply.flags() == 0x02;
      hasStatus = hasPosition = hasHealth = false;
      stableAt = 0;
      break;
    case Reply::statusCode:
      status = reply.flags();
      statusAt = now;
      hasStatus = true;
      if (armed && !(status & Reply::restartFlag)) {
        if (ready || calibrating) stop("RESTART");
        armed = hasOptions = hasVersion = hasBattery = hasEncoder = false;
      }
      break;
    case Reply::healthCode:
      health = reply.flags();
      healthAt = now;
      hasHealth = true;
      break;
    case Reply::positionCode:
      rawPosition = reply.position();
      if (!hasPosition || fabs(Y57::axisDegrees(rawPosition - stablePosition, options)) > 0.002 ||
          now - positionAt >= freshMs) {
        stableAt = now;
        stablePosition = rawPosition;
      }
      sampleSteps = querySteps;
      // Pair the drive response with the pulse count at request time.
      positionAt = requestAt;
      hasPosition = true;
      break;
    case Reply::encoderCode:
      encoder = reply.word();
      encoderAt = now;
      hasEncoder = true;
      break;
  }
  pending = 0;
}

void request(uint8_t code, unsigned long now) {
  requestAt = now;
  rmt_rx_stop(channel);
  size_t size = 0;
  while (void* item = xRingbufferReceive(capture, &size, 0)) vRingbufferReturnItem(capture, item);
  uart_flush_input(UART_NUM_1);
  if (rmt_rx_start(channel, true) != ESP_OK) return;
  pending = code;
  if (code == Reply::positionCode) querySteps = axis1.getMotorPositionSteps();
  const uint8_t query[] = {address, code, Reply::terminator};
  const uint8_t arm[] = {address, code, 0x01, Reply::terminator};
  if (code == Reply::restartCode) Serial1.write(arm, sizeof(arm)); else Serial1.write(query, sizeof(query));
}

bool establishCoordinate() {
  const double homePosition = home.getPosition(CR_MOUNT).a1;
  long steps;
  if (!Y57::restoreSteps(rawPosition, options, calibration.direction, radToDeg(homePosition),
                         radToDeg(axis1.settings.limits.min), radToDeg(axis1.settings.limits.max), steps)) {
    fault = "RANGE";
    return false;
  }
  if (axis1.resetPositionSteps(steps) != CE_NONE) return false;
  axis1.setBacklash(mount.settings.backlash.axis1);
  axis1.setInstrumentCoordinate(homePosition + steps / axis1.getStepsPerMeasure());
  sampleSteps = axis1.getMotorPositionSteps();
  if (pending == Reply::positionCode) querySteps = sampleSteps;
  ready = true;
  if (park.state == PS_UNPARKED && linyuDecHomeReady()) limits.enabled(true);
  return true;
}

void finishCalibration(unsigned long now) {
  if (now - calibrationAt >= calibrationTimeoutMs ||
      axis1.getMotorPositionSteps() > Y57::calibrationSteps + 64 || axis1.getMotorPositionSteps() < 0 ||
      fabs(Y57::axisDegrees(rawPosition - calibrationStartPosition, options)) > 0.20) {
    stop("CAL_TRAVEL");
    return;
  }
  if (axis1.isSlewing() || axis1.getFrequencySteps() != 0 ||
      now - stableAt < stableMs || sampleSteps != axis1.getMotorPositionSteps()) return;

  const int8_t direction = Y57::calibrationDirection(rawPosition - calibrationStartPosition, options, sampleSteps);
  if (!direction || labs(sampleSteps - Y57::calibrationSteps) > 32) {
    stop("CAL_SCALE");
    return;
  }
  stopCalibrationMotor();
  calibrating = false;
  const Y57::Calibration value{Y57::calibrationVersion, hardware, uint8_t(options & Y57::coordinateOptions),
                               direction, uint8_t(raDirectionReversed()), {}};
  if (storage.putBytes("calibration", &value, sizeof(value)) != sizeof(value)) {
    fault = "STORE";
    return;
  }
  calibration = value;
  establishCoordinate();
}

void poll() {
  const unsigned long now = millis();
  if (pending) {
    receive(now);
    if (pending && now - requestAt >= 90) {
      lastTimeout = pending;
      pending = 0;
      ++timeouts;
      rmt_rx_stop(channel);
    }
  }
  if (!pending && now - requestAt >= 35) {
    if (!armed && hasVersion && Y57::supportedHardware(hardware) && now - armAt >= 600) {
      armAt = now;
      request(Reply::restartCode, now);
    } else {
      request(polls[pollIndex], now);
      pollIndex = (pollIndex + 1) % sizeof(polls);
    }
  }
  if (fault || !telescope.ready) return;

  if (!linyuRaLink() || !batteryGood() || !driveHealthy()) {
    if (ready || calibrating) stop(!linyuRaLink() ? "LINK" : !batteryGood() ? "BAT" : "PROTECT");
    return;
  }
  if (calibrating || ready) {
    if (!Y57::supportedOptions(options) || !Y57::supportedHardware(hardware) ||
        (ready && !hasCalibration())) {
      stop("CONFIG");
      return;
    }
    if ((status & Reply::stallFlag) && axis1.getFrequencySteps() != 0) {
      if (!stallAt) stallAt = now;
      if (now - stallAt >= 150) { stop("STALL"); return; }
    } else stallAt = 0;
  }
  if (calibrating) {
    finishCalibration(now);
    return;
  }
  if (!ready && hasCalibration() && now - stableAt >= stableMs) establishCoordinate();
  if (ready) {
    const double driveDegrees = calibration.direction * Y57::axisDegrees(rawPosition, options);
    const double pulseDegrees = radToDeg(sampleSteps / axis1.getStepsPerMeasure());
    const double tolerance = axis1.getFrequencySteps() == 0 ? 0.25 : 0.50;
    if (fabs(driveDegrees - pulseDegrees) > tolerance) { stop("POSITION"); return; }
    const double physicalCoordinate = home.getPosition(CR_MOUNT).a1 + degToRad(driveDegrees);
    constexpr double limitMargin = degToRad(0.05);
    if (physicalCoordinate < axis1.settings.limits.min - limitMargin ||
        physicalCoordinate > axis1.settings.limits.max + limitMargin) stop("RANGE");
  }
}

const char* state() {
  if (fault) return fault;
  if (hasVersion && !Y57::supportedHardware(hardware)) return "MODEL";
  if (!linyuRaLink()) return "LINK";
  if (!driveHealthy()) return "PROTECT";
  if (!batteryGood()) return "BAT";
  if (!Y57::supportedOptions(options)) return "CONFIG";
  if (!storageOpen) return "STORE";
  if (calibrating) return "CAL";
  if (!hasCalibration()) return "HOME";
  return ready ? "OK" : "WAIT";
}

bool mountIdle() {
  return !mount.isTracking() && !mount.isSlewing() && goTo.state == GS_NONE &&
         guide.state == GU_NONE && home.state == HS_NONE && axis1.getFrequencySteps() == 0 &&
         axis2.getFrequencySteps() == 0;
}
}

void linyuInitRa() {
  if (fabs(axis1.getStepsPerMeasure() / RAD_DEG_RATIO - double(AXIS1_STEPS_PER_DEGREE)) > 0.01) {
    fault = "SCALE";
    return;
  }
  storageOpen = storage.begin("linyu-y57", false);
  if (storageOpen && storage.getBytesLength("calibration") == sizeof(calibration))
    storage.getBytes("calibration", &calibration, sizeof(calibration));
  rmt_config_t config = RMT_DEFAULT_CONFIG_RX(gpio_num_t(LINYU_RA_UART_RX_PIN), channel);
  config.mem_block_num = 2;
  config.rx_config.filter_en = false;
  config.rx_config.idle_threshold = 16000;
  if (rmt_config(&config) != ESP_OK || rmt_driver_install(channel, 2048, 0) != ESP_OK ||
      rmt_get_ringbuf_handle(channel, &capture) != ESP_OK || !capture) {
    fault = "RMT";
    return;
  }
  Serial1.begin(9600, SERIAL_8N1, LINYU_RA_UART_RX_PIN, LINYU_RA_UART_TX_PIN);
  if (!tasks.add(5, 0, true, 6, poll, "LinyuRA")) fault = "TASK";
}

bool linyuRaLink() {
  const auto now = millis();
  return armed && hasStatus && hasPosition && hasHealth && hasOptions && hasVersion &&
         now - statusAt < freshMs && now - positionAt < freshMs && now - healthAt < freshMs;
}

bool linyuRaReady() {
  return ready && !fault && linyuRaLink() && driveHealthy() && batteryGood() && hasCalibration();
}

bool linyuRaTrackingAllowed() {
  return linyuRaReady() && linyuDecHomeReady() && park.state == PS_UNPARKED;
}

CommandError linyuCalibrateRa() {
  if (!linyuDecHomeReady() || park.state != PS_UNPARKED) return CE_SLEW_ERR_IN_STANDBY;
  if (calibrating || !mountIdle()) return CE_SLEW_IN_MOTION;
  if (fault || !linyuRaLink() || !driveHealthy() || !batteryGood() || !storageOpen ||
      !Y57::supportedHardware(hardware) || !Y57::supportedOptions(options) ||
      initError.driver || initError.nv || initError.value) return CE_SLEW_ERR_HARDWARE_FAULT;
  if (millis() - stableAt < stableMs) return CE_SLEW_IN_MOTION;
  if (fabs(Y57::axisDegrees(rawPosition, options)) > Y57::homeTolerance) return CE_SLEW_ERR_OUTSIDE_LIMITS;

  // The operator may have just established a new drive zero, so discard any prior direction record.
  ready = false;
  mount.enable(false);
  if (storage.isKey("calibration") && !storage.remove("calibration")) {
    fault = "STORE";
    return CE_SLEW_ERR_HARDWARE_FAULT;
  }
  calibration.version = 0;
  if (axis1.resetPositionSteps(0) != CE_NONE) return CE_SLEW_IN_MOTION;
  axis1.setInstrumentCoordinate(home.getPosition(CR_MOUNT).a1);
  axis1.setBacklash(0);
  axis1.setTargetCoordinateSteps(axis1.getIndexPositionSteps() + Y57::calibrationSteps);
  calibrationStartPosition = rawPosition;
  calibrationAt = millis();
  calibrating = true;
  axis1.enable(true);
  digitalWrite(LINYU_MOTOR_ENABLE_PIN, LOW);
  const auto result = axis1.autoGoto(degToRadF(calibrationRate));
  if (result != CE_NONE) stop("CAL_MOTION");
  return result;
}

void linyuCancelRaCalibration() {
  if (calibrating) stop("CAL_ABORT");
}

CommandError linyuSetHome() {
  if (!linyuRaReady() || !linyuDecHomeReady() || park.state != PS_UNPARKED)
    return CE_SLEW_ERR_IN_STANDBY;
  if (!mountIdle()) return CE_SLEW_IN_MOTION;
  if (fabs(Y57::axisDegrees(rawPosition, options)) > Y57::homeTolerance ||
      fabs(radToDeg(shaftSteps(axis2) / axis2.getStepsPerMeasure())) > Y57::homeTolerance)
    return CE_SLEW_ERR_OUTSIDE_LIMITS;
  // Reset alignment/index offsets while keeping both physical step origins.
  goTo.alignReset();
  goTo.firstGoto = true;
  axis1.setInstrumentCoordinate(home.getPosition(CR_MOUNT).a1 + shaftSteps(axis1) / axis1.getStepsPerMeasure());
  axis2.setInstrumentCoordinate(home.getPosition(CR_MOUNT).a2 + shaftSteps(axis2) / axis2.getStepsPerMeasure());
  return CE_NONE;
}

bool linyuRaDiagnostic(char selector, char* reply, size_t size) {
  switch (selector) {
    case 'Z': snprintf(reply, size, "Linyu-OnStepX-v0.3-Y57-DecHome"); break;
    case 'X': snprintf(reply, size, "%s,%02X,%.4f", state(), unsigned(status),
      hasPosition && hasOptions ? Y57::axisDegrees(rawPosition, options) * (hasCalibration() ? calibration.direction : 1) : 0.0); break;
    case 'Y': snprintf(reply, size, "%s,%u,%s,%04X,%u,%d,%02X", state(), unsigned(battery),
      !hasOptions ? "NA" : (options & 0x02) ? "Emm" : "X", unsigned(hardware), unsigned(firmware),
      hasCalibration() ? int(calibration.direction) : 0, unsigned(health)); break;
    case 'T': if (hasPosition && millis() - positionAt < freshMs)
      snprintf(reply, size, "%lld", (long long)rawPosition);
      else snprintf(reply, size, "NA");
      break;
    case 'W': if (hasEncoder && millis() - encoderAt < 1200)
      snprintf(reply, size, "%u,%.4f", unsigned(encoder), encoder * (360.0 / 65536.0));
      else snprintf(reply, size, "NA");
      break;
    case 'R': snprintf(reply, size, "%s,%.4f,%.4f", state(),
      radToDeg(shaftSteps(axis1) / axis1.getStepsPerMeasure()),
      radToDeg(shaftSteps(axis2) / axis2.getStepsPerMeasure())); break;
    case 'V': snprintf(reply, size, "%lu,%lu,%lu,%02X", (unsigned long)good, (unsigned long)rejected,
                       (unsigned long)timeouts, unsigned(lastTimeout)); break;
    default: return false;
  }
  return true;
}
