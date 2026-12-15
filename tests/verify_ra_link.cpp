#include <cassert>
#include <cstdio>
#include "../OnStepX/src/telescope/mount/linyu/RaLinkWatch.h"

static void observeAll(RaLinkWatch& watch, uint32_t time) {
  watch.observe(RaLinkFrame::Position, time);
  watch.observe(RaLinkFrame::Status, time);
  watch.observe(RaLinkFrame::Health, time);
}

int main() {
  RaLinkWatch watch;
  constexpr uint32_t lastGood = 107000;
  assert(watch.stale(lastGood, watch.stopMs) == 7);
  observeAll(watch, lastGood - 250);
  watch.observe(RaLinkFrame::Position, lastGood);
  assert(watch.canRestore(lastGood, lastGood - 250, true));

  // A short outage only makes the telemetry stale. Keep the mount running.
  observeAll(watch, lastGood);
  assert(watch.stale(lastGood + 600, watch.freshMs) == 7);
  assert(watch.stale(lastGood + 600, watch.stopMs) == 0);
  assert(watch.stale(lastGood + 1999, watch.stopMs) == 0);
  // Status and health alone must not hide loss of position feedback.
  watch.observe(RaLinkFrame::Status, lastGood + 1900);
  watch.observe(RaLinkFrame::Health, lastGood + 1920);
  assert(watch.stale(lastGood + 2000, watch.stopMs) == 1);

  watch.beginRecovery();
  assert(watch.recovering && watch.stale(lastGood + 2000, watch.stopMs) == 7);
  const uint32_t resume = lastGood + 2200;
  watch.observe(RaLinkFrame::Position, resume);
  watch.observe(RaLinkFrame::Health, resume);
  assert(!watch.canRestore(resume + 300, resume, true));
  observeAll(watch, resume + 300);
  assert(!watch.canRestore(resume + 499, resume, true));
  assert(!watch.canRestore(resume + 500, resume, false));
  assert(!watch.canRestore(resume + 500, resume + 100, true));
  assert(watch.canRestore(resume + 500, resume, true));
  assert(!watch.canRestore(resume + 800, resume, true));

  // An old reply delivered after a task pause retains its request timestamp.
  watch.observe(RaLinkFrame::Position, resume + 300);
  watch.observe(RaLinkFrame::Status, resume + 2200);
  watch.observe(RaLinkFrame::Health, resume + 2200);
  assert(watch.stale(resume + 2300, watch.stopMs) == 1);

  observeAll(watch, UINT32_MAX - 200);
  assert(watch.stale(100, watch.freshMs) == 0);
  assert(watch.stale(299, watch.freshMs) == 7);
  std::puts("RA link timeout, recovery barrier, and clock rollover passed.");
}
