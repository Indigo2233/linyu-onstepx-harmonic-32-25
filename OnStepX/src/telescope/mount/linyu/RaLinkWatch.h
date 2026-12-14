#pragma once

#include <stdint.h>

enum class RaLinkFrame : uint8_t { Position, Status, Health };

class RaLinkWatch {
 public:
  static constexpr uint32_t stopMs = 2000;
  static constexpr uint32_t freshMs = 500;

  void observe(RaLinkFrame frame, uint32_t requestedAt) {
    const auto i = static_cast<uint8_t>(frame);
    received |= 1U << i;
    timestamp[i] = requestedAt;
  }

  uint32_t age(RaLinkFrame frame, uint32_t now) const {
    const auto i = static_cast<uint8_t>(frame);
    return (received & (1U << i)) ? now - timestamp[i] : UINT32_MAX;
  }

  uint8_t stale(uint32_t now, uint32_t maxAge) const {
    return (age(RaLinkFrame::Position, now) >= maxAge ? 1 : 0) |
           (age(RaLinkFrame::Status, now) >= maxAge ? 2 : 0) |
           (age(RaLinkFrame::Health, now) >= maxAge ? 4 : 0);
  }

  void clearFrames() { received = 0; }

  void beginRecovery() {
    clearFrames();
    recovering = true;
  }

  bool canRestore(uint32_t now, uint32_t stableSince, bool idle) const {
    const uint32_t settleMs = recovering ? 500 : 250;
    return idle && !stale(now, freshMs) && now - stableSince >= settleMs;
  }

  bool recovering = false;

 private:
  uint8_t received = 0;
  uint32_t timestamp[3] = {};
};
