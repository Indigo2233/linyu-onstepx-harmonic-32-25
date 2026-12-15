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
#include "RaLinkWatch.h"
#include "RaStartupLimits.h"
#include "Y57Position.h"
#include <stdlib.h>
#include <string.h>
#include <Preferences.h>
#include <driver/rmt.h>
#include <driver/uart.h>

#ifndef LINYU_GIT_REV
#define LINYU_GIT_REV unknown
#endif
#define LINYU_STRINGIFY_INNER(value) #value
#define LINYU_STRINGIFY(value) LINYU_STRINGIFY_INNER(value)

namespace {
using Reply = RaDriveReply;
constexpr rmt_channel_t channel = RMT_CHANNEL_0;
constexpr unsigned long stableMs = 250;
constexpr uint8_t address = 1;
constexpr uint8_t polls[] = {
  Reply::statusCode, Reply::positionCode, Reply::healthCode, Reply::positionCode,
  Reply::optionsCode, Reply::encoderCode, Reply::statusCode, Reply::positionCode,
  Reply::healthCode, Reply::versionCode, Reply::positionCode, Reply::batteryCode
};
constexpr unsigned long calibrationTimeoutMs = 8000;
constexpr float calibrationRate = 0.10F;
constexpr float retreatRate = 0.50F;
constexpr unsigned long retreatTimeoutMs = 40000;

RingbufHandle_t capture = nullptr;
Preferences storage;
Y57::Calibration calibration{0, 0, 0, 0, 0, 0, 0};
RaLinkWatch linkWatch;
bool storageOpen, ready, armed, hasOptions, hasVersion, hasBattery, hasEncoder;
bool calibrating;
bool startupPending = true, retreating;
bool startupRetreatCancelled;
bool stepping;
const char* fault = nullptr;
const char* retreatFault = nullptr;
uint8_t pending, status, health, options, lastTimeout, pollIndex;
uint16_t encoder, battery, hardware, firmware;
uint8_t optionsFrame[8];
size_t optionsFrameLength;
unsigned long optionsAt;
uint32_t good, rejected, timeouts, linkStops, maxPollGap, lastLinkStopPollGap;
uint8_t lastStaleMask;
unsigned long requestAt, encoderAt, stableAt, calibrationAt, stallAt, armAt, lastPollAt;
int64_t rawPosition, stablePosition, calibrationStartPosition;
long querySteps, sampleSteps;
unsigned long retreatAt;
double retreatTarget;

bool raDirectionReversed() {
  return (axis1.settings.reverse == ON) != (site.locationEx.latitude.sign < 0);
}

bool hasCalibration() {
  return storageOpen && Y57::calibrationMatches(calibration, hardware, options, raDirectionReversed());
}

uint32_t stabilityUnits() {
  // Use the smaller count threshold until the calibration has measured the scale.
  return hasCalibration() ? calibration.units : Y57::xUnitsPerTurn;
}

bool driveHealthy() {
  // Both encoder and calibration table must be ready. Reject homing and protection alarms.
  return (health & 0x3F) == 0x03 && !(status & Reply::protectedFlag);
}

bool batteryGood() { return hasBattery && battery >= 2400 && battery <= 4700; }

long shaftSteps(Axis& axis) {
  return axis.getInstrumentCoordinateSteps() - axis.getIndexPositionSteps();
}

void stopRaMove() {
  digitalWrite(LINYU_MOTOR_ENABLE_PIN, HIGH);
  axis1.enable(false);
  axis1.autoSlewAbort();
  motor1.setFrequencySteps(0);
  axis1.resetTargetToMotorPosition();
  axis1.setBacklash(mount.settings.backlash.axis1);
}

bool mountIdle();

void stopMotion() {
  ready = false;
  if (calibrating || retreating) {
    calibrating = retreating = false;
    stopRaMove();
  }
  if (linyuDecHomeReady()) {
    mount.enable(false);
    goTo.abort();
    guide.abort();
    motor1.setFrequencySteps(0);
    motor2.setFrequencySteps(0);
  }
}

void stop(const char* reason) {
  fault = reason;
  linkWatch.recovering = false;
  stopMotion();
}

void stopStartupRetreat(const char* reason) {
  retreatFault = reason;
  stopMotion();
  // Require a new set of drive readings before the operator can retry.
  pending = 0;
  rmt_rx_stop(channel);
  linkWatch.clearFrames();
  stallAt = 0;
}

void stopForLink(uint8_t staleMask, uint32_t pollGap) {
  ++linkStops;
  lastStaleMask = staleMask;
  lastLinkStopPollGap = pollGap;
  if (calibrating) { stop("CAL_LINK"); return; }
  if (retreating) { stopStartupRetreat("RETREAT_LINK"); return; }

  stopMotion();
  // Every recovery reply must belong to a request issued after the stop.
  pending = 0;
  rmt_rx_stop(channel);
  stallAt = 0;
  linkWatch.beginRecovery();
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
      memcpy(optionsFrame, frame, length);
      optionsFrameLength = length;
      optionsAt = now;
      hasOptions = true;
      break;
    case Reply::batteryCode:
      battery = reply.word();
      hasBattery = true;
      break;
    case Reply::restartCode:
      armed = reply.flags() == 0x02;
      linkWatch.clearFrames();
      stableAt = 0;
      break;
    case Reply::statusCode:
      status = reply.flags();
      linkWatch.observe(RaLinkFrame::Status, requestAt);
      if (armed && !(status & Reply::restartFlag)) {
        if (ready || calibrating || retreating || retreatFault || linkWatch.recovering) stop("RESTART");
        linkWatch.clearFrames();
        armed = hasOptions = hasVersion = hasBattery = hasEncoder = false;
      }
      break;
    case Reply::healthCode:
      health = reply.flags();
      linkWatch.observe(RaLinkFrame::Health, requestAt);
      break;
    case Reply::positionCode:
      rawPosition = reply.position();
      if (linkWatch.age(RaLinkFrame::Position, now) >= RaLinkWatch::freshMs ||
          llabs(rawPosition - stablePosition) > Y57::stableCounts(stabilityUnits())) {
        stableAt = now;
        stablePosition = rawPosition;
      }
      sampleSteps = querySteps;
      // Pair the drive response with the pulse count at request time.
      linkWatch.observe(RaLinkFrame::Position, requestAt);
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

double physicalRaDegrees() {
  return radToDeg(home.getPosition(CR_MOUNT).a1) +
         calibration.direction * Y57::axisDegrees(rawPosition, calibration.units);
}

RaStartupLimits shaftLimits() {
  return {radToDeg(axis1.settings.limits.min), radToDeg(axis1.settings.limits.max)};
}

bool retreatMotorFault() {
  return mount.motorFault() || axis1.motionErrorSensed(DIR_BOTH) || axis2.motionErrorSensed(DIR_BOTH);
}

bool restoreCoordinate(double min, double max) {
  const double homePosition = home.getPosition(CR_MOUNT).a1;
  long steps;
  if (!Y57::restoreSteps(rawPosition, calibration.units, calibration.direction, radToDeg(homePosition),
                         min, max, steps)) {
    fault = "RANGE";
    return false;
  }
  const long index = axis1.getIndexPositionSteps();
  if (axis1.resetPositionSteps(steps) != CE_NONE) return false;
  axis1.setBacklash(mount.settings.backlash.axis1);
  if (linkWatch.recovering) axis1.setInstrumentCoordinateSteps(index + steps);
  else axis1.setInstrumentCoordinate(homePosition + steps / axis1.getStepsPerMeasure());
  sampleSteps = axis1.getMotorPositionSteps();
  if (pending == Reply::positionCode) querySteps = sampleSteps;
  return true;
}

bool establishCoordinate() {
  if (!restoreCoordinate(radToDeg(axis1.settings.limits.min), radToDeg(axis1.settings.limits.max))) return false;
  linkWatch.recovering = false;
  ready = true;
  if (park.state == PS_UNPARKED && linyuDecHomeReady()) limits.enabled(true);
  return true;
}

void startStartupRestore(unsigned long now) {
  const auto range = shaftLimits();
  const double coordinate = physicalRaDegrees();
  // A step is armed by :hJ# and consumed here, so a later automatic attempt never inherits it.
  const bool step = stepping;
  stepping = false;
  const auto action = step ? range.planStep(coordinate, retreatTarget) : range.plan(coordinate, retreatTarget);
  if (action == RaStartupAction::Restore) {
    if (establishCoordinate()) startupPending = false;
    return;
  }
  if (action == RaStartupAction::OutsideRange) { retreatFault = "RANGE"; return; }
  if (startupRetreatCancelled) { retreatFault = "RETREAT_ABORT"; return; }
  // Restoring the RA reference is independent of DEC. Moving RA requires both a
  // homed DEC axis and a mount that has been released from park.
  if (!linyuDecHomeReady() || park.state != PS_UNPARKED || !mountIdle()) return;
  if (retreatMotorFault() || initError.driver || initError.nv || initError.value) {
    stopStartupRetreat("RETREAT_DRIVER");
    return;
  }
  // The temporary coordinate must contain the current shaft angle; a step can start
  // further outside than one automatic retreat travels.
  double widen = RaStartupLimits::maxTravel;
  const double outside = coordinate < range.min ? range.min - coordinate : coordinate > range.max ? coordinate - range.max : 0.0;
  if (outside + RaStartupLimits::clearance > widen) widen = outside + RaStartupLimits::clearance;
  if (!restoreCoordinate(range.min - widen, range.max + widen)) return;

  mount.tracking(false);
  axis1.setBacklash(0);
  axis1.setTargetCoordinate(degToRad(retreatTarget));
  retreating = true;
  retreatAt = now;
  axis1.enable(true);
  digitalWrite(LINYU_MOTOR_ENABLE_PIN, LOW);
  if (axis1.autoGoto(degToRadF(retreatRate)) != CE_NONE) stopStartupRetreat("RETREAT_MOTION");
}

void finishStartupRetreat(unsigned long now) {
  if (now - retreatAt >= retreatTimeoutMs) { stopStartupRetreat("RETREAT_TIME"); return; }
  if (!axis1.isEnabled() || retreatMotorFault()) { stopStartupRetreat("RETREAT_DRIVER"); return; }

  const double driveDegrees = calibration.direction * Y57::axisDegrees(rawPosition, calibration.units);
  const double pulseDegrees = radToDeg(sampleSteps / axis1.getStepsPerMeasure());
  if (fabs(driveDegrees - pulseDegrees) > 0.25) { stopStartupRetreat("RETREAT_POS"); return; }
  if (fabs(physicalRaDegrees() - retreatTarget) > RaStartupLimits::maxTravel + 0.25) {
    stopStartupRetreat("RETREAT_RANGE");
    return;
  }
  if (axis1.isSlewing() || axis1.getFrequencySteps() != 0 ||
      now - stableAt < stableMs || sampleSteps != axis1.getMotorPositionSteps()) return;
  if (fabs(physicalRaDegrees() - retreatTarget) > 0.25) {
    stopStartupRetreat("RETREAT_POS");
    return;
  }
  stopRaMove();
  retreating = false;
  // A step may stop short of the shaft limits; :hJ# walks it the rest of the way.
  if (shaftLimits().contains(physicalRaDegrees())) {
    if (establishCoordinate()) startupPending = false;
  } else stopStartupRetreat("RANGE");
}

void finishCalibration(unsigned long now) {
  if (now - calibrationAt >= calibrationTimeoutMs ||
      axis1.getMotorPositionSteps() > Y57::calibrationSteps + 64 || axis1.getMotorPositionSteps() < 0 ||
      !Y57::nearHome(rawPosition - calibrationStartPosition, 0.20)) {
    stop("CAL_TRAVEL");
    return;
  }
  if (axis1.isSlewing() || axis1.getFrequencySteps() != 0 ||
      now - stableAt < stableMs || sampleSteps != axis1.getMotorPositionSteps()) return;

  const int64_t delta = rawPosition - calibrationStartPosition;
  const int8_t direction = Y57::measuredDirection(delta);
  const uint32_t units = Y57::measuredUnits(delta, sampleSteps);
  if (!direction || !units || labs(sampleSteps - Y57::calibrationSteps) > 32) {
    stop("CAL_SCALE");
    return;
  }
  stopRaMove();
  calibrating = false;
  const Y57::Calibration value{Y57::calibrationVersion, hardware, uint8_t(options & Y57::coordinateOptions),
                               direction, uint8_t(raDirectionReversed()), 0, units};
  if (storage.putBytes("calibration", &value, sizeof(value)) != sizeof(value)) {
    fault = "STORE";
    return;
  }
  calibration = value;
  startupPending = false;
  establishCoordinate();
}

void poll() {
  const unsigned long now = millis();
  const uint32_t pollGap = lastPollAt ? now - lastPollAt : 0;
  if (pollGap > maxPollGap) maxPollGap = pollGap;
  lastPollAt = now;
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
  if (fault || retreatFault || !telescope.ready) return;

  const bool fresh = linyuRaLink();
  if (!batteryGood() || !driveHealthy()) {
    if (ready || calibrating || retreating || (linkWatch.recovering && fresh)) stop(!batteryGood() ? "BAT" : "PROTECT");
    return;
  }
  const bool slewing = calibrating || retreating || mount.isSlewing() || goTo.state != GS_NONE;
  const uint8_t staleMask = linkWatch.stale(now, slewing ? RaLinkWatch::freshMs : RaLinkWatch::stopMs);
  if ((ready || calibrating || retreating) && staleMask) { stopForLink(staleMask, pollGap); return; }
  if (calibrating || ready || retreating) {
    if (!Y57::supportedHardware(hardware)) { stop("MODEL"); return; }
    if ((ready || retreating) && !hasCalibration()) { stop("HOME"); return; }
    if ((status & Reply::stallFlag) && axis1.getFrequencySteps() != 0) {
      if (!stallAt) stallAt = now;
      if (now - stallAt >= 150) { stop("STALL"); return; }
    } else stallAt = 0;
  }
  if (calibrating) {
    if (fresh) finishCalibration(now);
    else if (now - calibrationAt >= calibrationTimeoutMs) stop("CAL_LINK");
    return;
  }
  if (retreating) {
    if (fresh) finishStartupRetreat(now); else stopStartupRetreat("RETREAT_LINK");
    return;
  }
  if (!ready && fresh && hasCalibration() && !(status & Reply::stallFlag)) {
    const bool idle = startupPending ? !axis1.isSlewing() && axis1.getFrequencySteps() == 0 : mountIdle();
    if (linkWatch.canRestore(now, stableAt, idle)) {
      if (startupPending) startStartupRestore(now);
      else establishCoordinate();
    }
  }
  if (ready && linkWatch.age(RaLinkFrame::Position, now) < RaLinkWatch::freshMs) {
    const double driveDegrees = calibration.direction * Y57::axisDegrees(rawPosition, calibration.units);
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
  if (retreatFault) return retreatFault;
  if (hasVersion && !Y57::supportedHardware(hardware)) return "MODEL";
  if (!linyuRaLink()) return "LINK";
  if (!driveHealthy()) return "PROTECT";
  if (!batteryGood()) return "BAT";
  if (!storageOpen) return "STORE";
  if (calibrating) return "CAL";
  if (retreating) return "RETREAT";
  if (!hasCalibration()) return "HOME";
  if (linkWatch.recovering) return "RECOVER";
  if (startupPending && !shaftLimits().contains(physicalRaDegrees())) return "RETREAT_WAIT";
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
  config.rx_config.filter_en = LINYU_RA_RMT_FILTER_TICKS > 0;
  config.rx_config.filter_ticks_thresh = LINYU_RA_RMT_FILTER_TICKS;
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
  return armed && hasOptions && hasVersion && !linkWatch.stale(now, RaLinkWatch::freshMs);
}

bool linyuRaReady() {
  return ready && !fault && !retreatFault && linyuRaLink() && driveHealthy() && batteryGood() && hasCalibration();
}

bool linyuRaTrackingAllowed() {
  return linyuRaReady() && linyuDecHomeReady() && park.state == PS_UNPARKED;
}

CommandError linyuCalibrateRa() {
  if (!linyuDecHomeReady() || park.state != PS_UNPARKED) return CE_SLEW_ERR_IN_STANDBY;
  if (calibrating || !mountIdle()) return CE_SLEW_IN_MOTION;
  if (fault || retreatFault || !linyuRaLink() || !driveHealthy() || !batteryGood() || !storageOpen ||
      !Y57::supportedHardware(hardware) ||
      initError.driver || initError.nv || initError.value) return CE_SLEW_ERR_HARDWARE_FAULT;
  if (millis() - stableAt < stableMs) return CE_SLEW_IN_MOTION;
  if (!Y57::nearHome(rawPosition, Y57::homeTolerance)) return CE_SLEW_ERR_OUTSIDE_LIMITS;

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

void linyuCancelRaMove() {
  if (calibrating) stop("CAL_ABORT");
  if (retreating) stopStartupRetreat("RETREAT_ABORT");
  if (startupPending) startupRetreatCancelled = true;
}

CommandError linyuRetryRaRetreat() {
  if (fault) return CE_SLEW_ERR_HARDWARE_FAULT;
  if (!startupPending || (!retreatFault && !startupRetreatCancelled)) return CE_SLEW_ERR_IN_STANDBY;
  if (park.state != PS_UNPARKED) return CE_SLEW_ERR_IN_PARK;
  if (!linyuDecHomeReady()) return CE_SLEW_ERR_IN_STANDBY;
  if (!mountIdle()) return CE_SLEW_IN_MOTION;
  if (!linyuRaLink() || !driveHealthy() || !batteryGood() || !hasCalibration() ||
      !Y57::supportedHardware(hardware) || !(status & Reply::restartFlag) || (status & Reply::stallFlag) ||
      retreatMotorFault() || initError.driver || initError.nv || initError.value)
    return CE_SLEW_ERR_HARDWARE_FAULT;
  if (!linkWatch.canRestore(millis(), stableAt, true)) return CE_SLEW_IN_MOTION;
  double target;
  if (shaftLimits().plan(physicalRaDegrees(), target) == RaStartupAction::OutsideRange) {
    // An excursion longer than one automatic retreat is not fatal: :hJ# walks the shaft
    // back one maxTravel step at a time until it is inside the limits.
    if (shaftLimits().planStep(physicalRaDegrees(), target) != RaStartupAction::Retreat)
      return CE_SLEW_ERR_OUTSIDE_LIMITS;
    stepping = true;
  }
  retreatFault = nullptr;
  startupRetreatCancelled = false;
  return CE_NONE;
}

CommandError linyuSetHome() {
  if (!linyuRaReady() || !linyuDecHomeReady() || park.state != PS_UNPARKED)
    return CE_SLEW_ERR_IN_STANDBY;
  if (!mountIdle()) return CE_SLEW_IN_MOTION;
  if (fabs(Y57::axisDegrees(rawPosition, calibration.units)) > Y57::homeTolerance ||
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
    case 'Z': snprintf(reply, size, "Linyu-OnStepX-" LINYU_STRINGIFY(LINYU_GIT_REV)); break;
    case 'X': snprintf(reply, size, "%s,%02X,%.4f", state(), unsigned(status),
      linkWatch.age(RaLinkFrame::Position, millis()) < RaLinkWatch::freshMs && hasCalibration() ?
        Y57::axisDegrees(rawPosition, calibration.units) * calibration.direction : 0.0); break;
    case 'Y': snprintf(reply, size, "%s,%u,%s,%04X,%u,%d,%02X,%u", state(), unsigned(battery),
      !hasOptions ? "NA" : (options & 0x02) ? "Emm" : "X", unsigned(hardware), unsigned(firmware),
      hasCalibration() ? int(calibration.direction) : 0, unsigned(health),
      hasCalibration() ? unsigned(calibration.units) : 0U); break;
    case 'O': if (hasOptions && millis() - optionsAt < 1200) {
      size_t used = 0;
      for (size_t i = 0; i < optionsFrameLength && used + 3 < size; ++i)
        used += snprintf(reply + used, size - used, i ? " %02X" : "%02X", unsigned(optionsFrame[i]));
      } else snprintf(reply, size, "NA");
      break;
    case 'T': if (linkWatch.age(RaLinkFrame::Position, millis()) < RaLinkWatch::freshMs)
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
    case 'L': {
      const auto now = millis();
      snprintf(reply, size, "%lu,%lu,%lu,%lu,%lu,%u,%lu", (unsigned long)linkWatch.age(RaLinkFrame::Position, now),
        (unsigned long)linkWatch.age(RaLinkFrame::Status, now), (unsigned long)linkWatch.age(RaLinkFrame::Health, now),
        (unsigned long)maxPollGap, (unsigned long)linkStops, unsigned(lastStaleMask),
        (unsigned long)lastLinkStopPollGap);
      break;
    }
    case 'V': snprintf(reply, size, "%lu,%lu,%lu,%02X", (unsigned long)good, (unsigned long)rejected,
                       (unsigned long)timeouts, unsigned(lastTimeout)); break;
    default: return false;
  }
  return true;
}
