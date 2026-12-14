#pragma once

#include <math.h>
#include <stdint.h>

namespace Y57 {
constexpr long stepsPerTurn = 25600;  // 200 full steps at 128 microsteps
constexpr double axisDegreesPerTurn = 3.0;  // 120:1 reduction
constexpr uint8_t coordinateOptions = 0x17;  // step angle, firmware, closed loop, motor direction
constexpr uint32_t calibrationVersion = 1;
constexpr long calibrationSteps = 1280;  // 0.15 degree at the RA output
constexpr double homeTolerance = 0.02;

struct Calibration {
  uint32_t version;
  uint16_t hardware;
  uint8_t options;
  int8_t direction;
  uint8_t reversed;
  uint8_t reserved[3];
};

inline bool supportedHardware(uint16_t hardware) {
  return (hardware & 0xF0FF) == 0x101E;  // Y series V3.0
}

inline bool supportedOptions(uint8_t options) {
  return (options & 0x05) == 0x04;  // 1.8 degrees, closed loop
}

inline bool calibrationMatches(const Calibration& calibration, uint16_t hardware, uint8_t options, bool reversed) {
  return calibration.version == calibrationVersion && calibration.hardware == hardware &&
         calibration.options == (options & coordinateOptions) && calibration.reversed == reversed &&
         (calibration.direction == -1 || calibration.direction == 1);
}

inline unsigned unitsPerTurn(uint8_t options) {
  return (options & 0x02) ? 65536U : 3600U;
}

inline double axisDegrees(int64_t position, uint8_t options) {
  return position * (axisDegreesPerTurn / unitsPerTurn(options));
}

inline bool restoreSteps(int64_t position, uint8_t options, int8_t direction, double home,
                         double min, double max, long& steps) {
  if (direction != -1 && direction != 1) return false;
  const double coordinate = home + direction * axisDegrees(position, options);
  if (!(coordinate >= min && coordinate <= max)) return false;
  steps = lround(direction * double(position) * stepsPerTurn / unitsPerTurn(options));
  return true;
}

inline int8_t calibrationDirection(int64_t delta, uint8_t options, long commandedSteps) {
  const double expected = fabs(double(commandedSteps)) / stepsPerTurn * unitsPerTurn(options);
  if (commandedSteps <= 0 || fabs(fabs(double(delta)) - expected) > expected * 0.15) return 0;
  return delta > 0 ? 1 : -1;
}
}
