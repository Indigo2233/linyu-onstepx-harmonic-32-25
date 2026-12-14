#include "../Mount.h"
#include "../goto/Goto.h"
#include "../limits/Limits.h"
#include "../park/Park.h"
#include "../../Telescope.h"
#include "../../../lib/tasks/OnTask.h"
#include "DecHome.h"
#include "DecHomeSearch.h"

namespace {
constexpr unsigned long inputDebounceMs = 15;
constexpr unsigned long startupSettleMs = 500;
constexpr float searchSpeed = 0.10F;

DecHomeSearch search;
bool rawBlocked;
unsigned long inputChangedAt;
unsigned long startAfter;
const char* error = "";

void stopDec() {
  digitalWrite(LINYU_MOTOR_ENABLE_PIN, HIGH);
  axis2.enable(false);
  axis2.autoSlewAbort();
  // Logical disable keeps the RA STEP timer idle despite the shared enable.
  motor2.setFrequencySteps(0);
  axis2.resetTargetToMotorPosition();
  axis2.setBacklash(mount.settings.backlash.axis2);
  goTo.updateAccelerationRates();
}

void fail(const char* reason) {
  search.stage = DecHomeStage::Failed;
  error = reason;
  if (axis2.isEnabled()) stopDec();
}

void perform(DecHomeAction action) {
  if (action == DecHomeAction::None) return;
  if (action == DecHomeAction::Fail) { fail("RANGE_OR_SWITCH"); return; }
  if (action == DecHomeAction::SetZero) {
    const long steps = search.stepsFromEdge(axis2.getMotorPositionSteps());
    stopDec();
    if (axis2.resetPositionSteps(steps) != CE_NONE) { fail("RESET"); return; }
    axis2.setInstrumentCoordinate(home.getPosition(CR_MOUNT).a2 + steps / axis2.getStepsPerMeasure());
    if (park.state == PS_UNPARKED) limits.enabled(true);
    return;
  }
  if (action == DecHomeAction::Stop) {
    axis2.autoSlewStop();
    return;
  }
  const Direction direction = action == DecHomeAction::Reverse ? DIR_REVERSE : DIR_FORWARD;
  if (axis2.autoSlew(direction, degToRadF(searchSpeed)) != CE_NONE)
    fail("MOTION");
}

void poll() {
  if (!telescope.ready || search.stage == DecHomeStage::Done || search.stage == DecHomeStage::Failed) return;

  const unsigned long now = millis();
  const bool input = digitalRead(AXIS2_SENSE_HOME_PIN) == LOW;
  if (input != rawBlocked) {
    rawBlocked = input;
    inputChangedAt = now;
  }
  const bool inputStable = now - inputChangedAt >= inputDebounceMs;

  if (search.stage == DecHomeStage::Waiting) {
    if (long(now - startAfter) < 0 || !inputStable) return;
    const double stepsPerDegree = axis2.getStepsPerMeasure() / RAD_DEG_RATIO;
    if (fabs(stepsPerDegree - AXIS2_STEPS_PER_DEGREE) > 0.01) { fail("SCALE"); return; }
    if (initError.driver || initError.nv || initError.value || axis2.motorFault() ||
        axis2.motionErrorSensed(DIR_BOTH)) {
      fail("DRIVER");
      return;
    }
    if (park.state != PS_UNPARKED) {
      fail("PARKED");
      return;
    }
    limits.enabled(false);
    axis1.enable(false);
    motor1.setFrequencySteps(0);
    axis2.setBacklash(0);
    axis2.setSlewAccelerationRate(degToRadF(0.40F));
    axis2.setSlewAccelerationRateAbort(degToRadF(0.40F));
    axis2.enable(true);
    digitalWrite(LINYU_MOTOR_ENABLE_PIN, LOW);
    perform(search.start(rawBlocked, LINYU_DEC_HOME_FORWARD_ENTERS_FLAG,
                         axis2.getMotorPositionSteps(), now, stepsPerDegree));
    return;
  }

  if (!axis2.isEnabled() || axis2.motorFault() || axis2.motionErrorSensed(DIR_BOTH)) {
    fail("DRIVER");
    return;
  }
  const bool stopped = !axis2.isSlewing() && axis2.getFrequencySteps() == 0;
  const long position = axis2.getMotorPositionSteps();
  perform(search.poll(rawBlocked, stopped, position, now));
}
}

void linyuInitDecHome() {
  pinMode(AXIS2_SENSE_HOME_PIN, INPUT_PULLUP);
  rawBlocked = digitalRead(AXIS2_SENSE_HOME_PIN) == LOW;
  inputChangedAt = millis();
  startAfter = inputChangedAt + startupSettleMs;
  if (!tasks.add(5, 0, true, 2, poll, "DecHome")) {
    search.stage = DecHomeStage::Failed;
    error = "TASK";
  }
}

bool linyuDecHomeReady() { return search.stage == DecHomeStage::Done; }

void linyuCancelDecHome() {
  if (search.stage == DecHomeStage::Waiting || search.active()) fail("ABORT");
}

CommandError linyuRetryDecHome() {
  if (search.active() || mount.isTracking() || mount.isSlewing()) return CE_SLEW_IN_MOTION;
  if (park.state != PS_UNPARKED) return CE_SLEW_ERR_IN_PARK;
  if (search.stage != DecHomeStage::Failed || !strcmp(error, "TASK")) return CE_SLEW_ERR_IN_STANDBY;
  search.stage = DecHomeStage::Waiting;
  error = "";
  rawBlocked = digitalRead(AXIS2_SENSE_HOME_PIN) == LOW;
  inputChangedAt = millis();
  startAfter = inputChangedAt + startupSettleMs;
  return CE_NONE;
}

void linyuDecHomeStatus(char* reply, size_t size) {
  const char* state = search.stage == DecHomeStage::Waiting ? "WAIT" :
                      search.stage == DecHomeStage::Done ? "OK" :
                      search.stage == DecHomeStage::Failed ? "FAIL" : "SEEK";
  snprintf(reply, size, "%s,%u,%s", state, unsigned(digitalRead(AXIS2_SENSE_HOME_PIN) == LOW),
           *error ? error : "-");
}
