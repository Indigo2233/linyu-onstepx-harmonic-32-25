#pragma once

#include <stdint.h>

#ifndef LINYU_DEC_HOME_MAX_TRAVEL
#define LINYU_DEC_HOME_MAX_TRAVEL 120.0
#endif
#ifndef LINYU_DEC_HOME_STOP_MARGIN
#define LINYU_DEC_HOME_STOP_MARGIN 2.0
#endif
#ifndef LINYU_DEC_HOME_TIMEOUT_MS
#define LINYU_DEC_HOME_TIMEOUT_MS 180000UL
#endif

// Waiting   上电稳定期，尚未开始运动
// Seeking   以搜索速度单向寻找挡片边沿
// Settling  边沿已确认，正在按独立减速度平滑减速停车
// Returning 停车完成，低速反向回到检测到的边沿
// Done      回到边沿并已设定零位
// Failed    行程、超时、挡片丢失或驱动故障
enum class DecHomeStage { Waiting, Seeking, Settling, Returning, Done, Failed };
enum class DecHomeAction { None, Forward, Reverse, Stop, Return, SetZero, Fail };

class DecHomeSearch {
 public:
  DecHomeStage stage = DecHomeStage::Waiting;

  DecHomeAction start(bool blocked, bool forwardEntersFlag, long position, uint32_t now,
                      double stepsPerDegree) {
    initialBlocked = blocked;
    origin = position;
    edge = position;
    seekLimit = long((LINYU_DEC_HOME_MAX_TRAVEL - LINYU_DEC_HOME_STOP_MARGIN) * stepsPerDegree);
    stopLimit = long(LINYU_DEC_HOME_MAX_TRAVEL * stepsPerDegree);
    startedAt = now;
    edgePending = false;
    stage = DecHomeStage::Seeking;
    return blocked == forwardEntersFlag ? DecHomeAction::Reverse : DecHomeAction::Forward;
  }

  DecHomeAction poll(bool blocked, bool stopped, long position, uint32_t now) {
    if (!active()) return DecHomeAction::None;
    const long travel = position - origin;
    if (now - startedAt >= LINYU_DEC_HOME_TIMEOUT_MS || travel <= -stopLimit || travel >= stopLimit) return fail();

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
    } else if (stage == DecHomeStage::Settling) {
      if (!stopped) return DecHomeAction::None;
      // 减速阶段不允许把挡片信号整个越过，否则无法确认边沿。
      if (blocked == initialBlocked) return fail();
      // 减速期间多走的距离由 Return 动作低速反向补回，边沿位置才是零位。
      if (position != edge) {
        stage = DecHomeStage::Returning;
        return DecHomeAction::Return;
      }
      stage = DecHomeStage::Done;
      return DecHomeAction::SetZero;
    } else if (stage == DecHomeStage::Returning) {
      // 回退到位后不再检查传感器：正好停在边沿上时读数可能落在任意一侧。
      if (stopped) {
        stage = DecHomeStage::Done;
        return DecHomeAction::SetZero;
      }
    }
    return DecHomeAction::None;
  }

  long stepsFromEdge(long position) const { return position - edge; }
  long edgePosition() const { return edge; }
  bool active() const {
    return stage == DecHomeStage::Seeking || stage == DecHomeStage::Settling || stage == DecHomeStage::Returning;
  }

 private:
  DecHomeAction fail() {
    stage = DecHomeStage::Failed;
    return DecHomeAction::Fail;
  }

  bool initialBlocked = false, edgePending = false;
  long origin = 0, edge = 0, seekLimit = 0, stopLimit = 0;
  uint32_t startedAt = 0, edgeAt = 0;
};
