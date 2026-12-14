#include <cassert>
#include <cstdio>
#include <cstdint>

#include "../OnStepX/src/telescope/mount/linyu/DecHomeSearch.h"

using Action = DecHomeAction;
using Stage = DecHomeStage;

int main() {
  DecHomeSearch home;
  constexpr double stepsPerDegree = 1000.0;
  assert(home.stage == Stage::Waiting && !home.active());

  // Start clear and enter the flag. The braking travel is measured from the edge.
  assert(home.start(false, true, 100, 500, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, false, 299, 2495) == Action::None);
  assert(home.poll(true, false, 300, 2500) == Action::None);
  assert(home.poll(true, false, 301, 2514) == Action::None);
  assert(home.poll(true, false, 302, 2515) == Action::Stop);
  assert(home.poll(true, false, 312, 2525) == Action::None);
  assert(home.poll(true, true, 316, 2540) == Action::SetZero);
  assert(home.stage == Stage::Done && !home.active());
  assert(home.stepsFromEdge(316) == 16);

  // Start blocked and exit the same edge. A brief input transition is ignored.
  assert(home.start(true, true, 500, 0, stepsPerDegree) == Action::Reverse);
  assert(home.poll(false, false, 320, 1800) == Action::None);
  assert(home.poll(true, false, 319, 1805) == Action::None);
  assert(home.poll(false, false, 300, 2000) == Action::None);
  assert(home.poll(false, false, 298, 2015) == Action::Stop);
  assert(home.poll(false, true, 284, 2030) == Action::SetZero);
  assert(home.stepsFromEdge(284) == -16);

  // Reversed mounting polarity swaps the two directions.
  assert(home.start(false, false, 0, 0, stepsPerDegree) == Action::Reverse);
  assert(home.start(true, false, 0, 0, stepsPerDegree) == Action::Forward);

  // A missing transition fails at 5 degrees in either direction.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, false, 4999, 49990) == Action::None);
  assert(home.poll(false, false, 5000, 50000) == Action::Fail);
  assert(home.start(true, true, 0, 0, stepsPerDegree) == Action::Reverse);
  assert(home.poll(true, false, -5000, 50000) == Action::Fail);
  assert(home.stage == Stage::Failed && !home.active());

  assert(home.start(false, true, 0, UINT32_MAX - 500, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, false, 0, 59498) == Action::None);
  assert(home.poll(false, false, 0, 59499) == Action::Fail);
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(false, true, 0, 250) == Action::Fail);

  // Reject a transition that disappears at the end of braking.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(true, false, 100, 1000) == Action::None);
  assert(home.poll(true, false, 102, 1015) == Action::Stop);
  assert(home.poll(false, true, 116, 1030) == Action::Fail);

  // Enforce the stop envelope during braking.
  assert(home.start(false, true, 0, 0, stepsPerDegree) == Action::Forward);
  assert(home.poll(true, false, 4994, 49940) == Action::None);
  assert(home.poll(true, false, 4996, 49955) == Action::Stop);
  assert(home.poll(true, true, 5500, 55000) == Action::Fail);

  std::puts("DEC startup direction, edge debounce and origin, stop envelope and timeout passed.");
}
