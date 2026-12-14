#pragma once

#include <stddef.h>
#include <stdint.h>

// ZDT free protocol with the fixed 0x6B terminator.
class RaDriveReply {
 public:
  static constexpr uint8_t terminator = 0x6B;
  static constexpr uint8_t versionCode = 0x1F;
  static constexpr uint8_t optionsCode = 0x1A;
  static constexpr uint8_t encoderCode = 0x31;
  static constexpr uint8_t positionCode = 0x36;
  static constexpr uint8_t batteryCode = 0x38;
  static constexpr uint8_t statusCode = 0x3A;
  static constexpr uint8_t healthCode = 0x3B;
  static constexpr uint8_t restartCode = 0x50;
  static constexpr uint8_t restartFlag = 0x80;
  static constexpr uint8_t stallFlag = 0x04;
  static constexpr uint8_t protectedFlag = 0x08;

  bool accept(uint8_t address, uint8_t code, const uint8_t* frame, size_t length) {
    size_t expected;
    switch (code) {
      case versionCode: expected = 7; break;
      case positionCode: expected = 8; break;
      case batteryCode:
      case encoderCode: expected = 5; break;
      case optionsCode:
      case healthCode:
      case statusCode:
      case restartCode: expected = 4; break;
      default: return false;
    }
    if (length != expected && !(code == optionsCode && length == 5)) return false;
    if (frame[0] != address || frame[1] != code || frame[length - 1] != terminator) return false;
    if (code == positionCode && frame[2] > 1) return false;
    if (code == statusCode && (frame[2] & 0x40)) return false;
    if (code == healthCode && (frame[2] & 0xC0)) return false;
    for (size_t i = 2; i < length - 1; ++i) data_[i - 2] = frame[i];
    return true;
  }

  uint8_t flags() const { return data_[0]; }
  uint16_t word(size_t offset = 0) const { return (uint16_t(data_[offset]) << 8) | data_[offset + 1]; }
  int64_t position() const {
    const uint32_t magnitude = (uint32_t(data_[1]) << 24) |
                               (uint32_t(data_[2]) << 16) |
                               (uint32_t(data_[3]) << 8) | data_[4];
    return data_[0] ? -int64_t(magnitude) : int64_t(magnitude);
  }

 private:
  uint8_t data_[5] = {};
};
