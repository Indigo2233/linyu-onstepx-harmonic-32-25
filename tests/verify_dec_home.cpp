#include <cassert>
#include <cstdint>
#include <cstdio>

#include "../OnStepX/src/telescope/mount/linyu/DecHomeSearch.h"

using Action = DecHomeAction;
using Stage = DecHomeStage;

int main() {
  DecHomeSearch home;
  constexpr double stepsPerDegree = 1000.0;
  const long seekLimit = long((LINYU_DEC_HOME_MAX_TRAVEL - LINYU_DEC_HOME_STOP_MARGIN) * stepsPerDegree);
  const long stopLimit = long(LINYU_DEC_HOME_MAX_TRAVEL * stepsPerDegree);
  const uint32_t timeoutMs = uint32_t(LINYU_DEC_HOME_TIMEOUT_MS);
  assert(home.stage == Stage::Waiting && !home.active());

  // Start clear and enter the flag. Braking overshoots, then the return move walks back to the edge.
  assert(home.start(false, true, 100, 500, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, false, 299, 2495) == Action::None);
  assert(home.poll(true, false, 300, 2500) == Action::None);
  assert(home.poll(true, false, 301, 2514) == Action::None);
  assert(home.poll(true, false, 302, 2515) == Action::Stop);
  assert(home.stage == Stage::Settling && home.active());
  assert(home.poll(true, false, 312, 2525) == Action::None);
  assert(home.poll(true, true, 316, 2540) == Action::Return);
  assert(home.stage == Stage::Returning && home.active());
  assert(home.edgePosition() == 300);
  assert(home.poll(true, false, 310, 2600) == Action::None);
  assert(home.poll(true, true, 300, 2800) == Action::SetZero);
  assert(home.stage == Stage::Done && !home.active());
  assert(home.stepsFromEdge(300) == 0);

  // Start blocked and exit the same edge. A brief input transition is ignored.
  assert(home.start(true, true, 500, 0, stepsPerDegree) == Action::Reverse);
  assert(home.poll(false, false, 320, 1800) == Action::None);
  assert(home.poll(true, false, 319, 1805) == Action::None);
  assert(home.poll(false, false, 300, 2000) == Action::None);
  assert(home.poll(false, false, 298, 2015) == Action::Stop);
  assert(home.poll(false, true, 284, 2030) == Action::Return);
  // 回到边沿后传感器读数落在任意一侧都不算失败。
  assert(home.poll(true, false, 290, 2100) == Action::None);
  assert(home.poll(true, true, 300, 2300) == Action::SetZero);
  assert(home.stepsFromEdge(300) == 0);

  // No braking overshoot at all still sets zero directly on the edge.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(true, false, 100, 1000) == Action::None);
  assert(home.poll(true, false, 100, 1015) == Action::Stop);
  assert(home.poll(true, true, 100, 1030) == Action::SetZero);
  assert(home.stage == Stage::Done);

  // Reversed mounting polarity swaps the two directions.
  assert(home.start(false, false, 0, 0, stepsPerDegree) == Action::Reverse);
  assert(home.start(true, false, 0, 0, stepsPerDegree) == Action::Forward);

  // A missing transition fails at the seek limit in either direction.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, false, seekLimit - 1, 1000) == Action::None);
  assert(home.poll(false, false, seekLimit, 2000) == Action::Fail);
  assert(home.start(true, true, 0, 0, stepsPerDegree) == Action::Reverse);
  assert(home.poll(true, false, -seekLimit, 2000) == Action::Fail);
  assert(home.stage == Stage::Failed && !home.active());

  // The timeout wraps correctly across the millis() rollover.
  const uint32_t wrapStart = UINT32_MAX - 500;
  assert(home.start(false, true, 0, wrapStart, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, false, 0, wrapStart + (timeoutMs - 1)) == Action::None);
  assert(home.poll(false, false, 0, wrapStart + timeoutMs) == Action::Fail);
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, true, 0, 250) == Action::Fail);

  // Reject a transition that disappears at the end of braking.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(true, false, 100, 1000) == Action::None);
  assert(home.poll(true, false, 102, 1015) == Action::Stop);
  assert(home.poll(false, true, 116, 1030) == Action::Fail);

  // Enforce the stop envelope during braking.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(true, false, seekLimit - 6, 1000) == Action::None);
  assert(home.poll(true, false, seekLimit - 4, 1015) == Action::Stop);
  assert(home.poll(true, true, stopLimit, 2000) == Action::Fail);

  // A return move that never stops is caught by the timeout.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(true, false, 100, 1000) == Action::None);
  assert(home.poll(true, false, 102, 1015) == Action::Stop);
  assert(home.poll(true, true, 140, 1030) == Action::Return);
  assert(home.poll(true, false, 130, timeoutMs - 1) == Action::None);
  assert(home.poll(true, false, 130, timeoutMs) == Action::Fail);

  std::puts("DEC startup direction, edge debounce, soft stop, return to edge, stop envelope and timeout passed.");
}
