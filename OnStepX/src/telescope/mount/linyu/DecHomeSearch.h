#pragma once

#include <stdint.h>

enum class DecHomeStage { Waiting, Seeking, Settling, Done, Failed };
enum class DecHomeAction { None, Forward, Reverse, Stop, SetZero, Fail };

class DecHomeSearch {
 public:
  DecHomeStage stage = DecHomeStage::Waiting;

  DecHomeAction start(bool blocked, bool forwardEntersFlag, long position, uint32_t now,
                      double stepsPerDegree) {
    initialBlocked = blocked;
    origin = position;
    seekLimit = long(5.0 * stepsPerDegree);
    stopLimit = long(5.5 * stepsPerDegree);
    startedAt = now;
    edgePending = false;
    stage = DecHomeStage::Seeking;
    return blocked == forwardEntersFlag ? DecHomeAction::Reverse : DecHomeAction::Forward;
  }

  DecHomeAction poll(bool blocked, bool stopped, long position, uint32_t now) {
    if (!active()) return DecHomeAction::None;
    const long travel = position - origin;
    if (now - startedAt >= 60000 || travel <= -stopLimit || travel >= stopLimit) return fail();

    if (stage == DecHomeStage::Seeking) {
      if (travel <= -seekLimit || travel >= seekLimit || stopped) return fail();
      if (blocked == initialBlocked) {
        edgePending = false;
      } else {
        if (!edgePending) {
          edgePending = true;
          edgeAt = now;
          edge = position;
        }
        if (now - edgeAt >= 15) {
          stage = DecHomeStage::Settling;
          return DecHomeAction::Stop;
        }
      }
    } else if (stopped) {
      if (blocked == initialBlocked) return fail();
      stage = DecHomeStage::Done;
      return DecHomeAction::SetZero;
    }
    return DecHomeAction::None;
  }

  long stepsFromEdge(long position) const { return position - edge; }
  bool active() const { return stage == DecHomeStage::Seeking || stage == DecHomeStage::Settling; }

 private:
  DecHomeAction fail() {
    stage = DecHomeStage::Failed;
    return DecHomeAction::Fail;
  }

  bool initialBlocked = false, edgePending = false;
  long origin = 0, edge = 0, seekLimit = 0, stopLimit = 0;
  uint32_t startedAt = 0, edgeAt = 0;
};
