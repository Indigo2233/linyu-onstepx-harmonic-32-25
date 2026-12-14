#pragma once

#include <math.h>
#include <stdint.h>

namespace Y57 {
constexpr long stepsPerTurn = 25600;  // 200 full steps at 128 microsteps
constexpr double axisDegreesPerTurn = 3.0;  // 120:1 reduction
constexpr uint8_t coordinateOptions = 0x17;  // option bits kept in the calibration record
constexpr uint32_t calibrationVersion = 2;  // units are measured during calibration
constexpr long calibrationSteps = 1280;  // 0.15 degree at the RA output
constexpr double homeTolerance = 0.02;
constexpr double stableTolerance = 0.002;  // RA degrees the drive may still move while at rest
constexpr unsigned xUnitsPerTurn = 3600U;
constexpr unsigned emmUnitsPerTurn = 65536U;
constexpr double unitTolerance = 0.15;  // accepted deviation of the measured calibration move

struct Calibration {
  uint32_t version;
  uint16_t hardware;
  uint8_t options;
  int8_t direction;
  uint8_t reversed;
  uint8_t reserved;
  uint32_t units;  // measured 0x36 counts per motor turn
};

inline bool supportedHardware(uint16_t hardware) {
  return (hardware & 0xF0FF) == 0x101E;  // Y series V3.0
}

inline bool knownUnits(uint32_t units) {
  return units == xUnitsPerTurn || units == emmUnitsPerTurn;
}

inline bool calibrationMatches(const Calibration& calibration, uint16_t hardware, uint8_t options, bool reversed) {
  return calibration.version == calibrationVersion && calibration.hardware == hardware &&
         calibration.options == (options & coordinateOptions) && calibration.reversed == reversed &&
         (calibration.direction == -1 || calibration.direction == 1) && knownUnits(calibration.units);
}

// 0x1A bit1 is only a hint for display. This drive family does not follow the Y42 manual layout,
// so the scale is measured by the calibration move instead of taken from the option byte.
inline uint32_t unitsPerTurn(uint8_t options) {
  return (options & 0x02) ? emmUnitsPerTurn : xUnitsPerTurn;
}

inline double axisDegrees(int64_t position, uint32_t units) {
  return position * (axisDegreesPerTurn / units);
}

inline int64_t stableCounts(uint32_t units) {
  return lround(stableTolerance / axisDegreesPerTurn * units);
}

inline bool restoreSteps(int64_t position, uint32_t units, int8_t direction, double home,
                         double min, double max, long& steps) {
  if (!knownUnits(units) || (direction != -1 && direction != 1)) return false;
  const double coordinate = home + direction * axisDegrees(position, units);
  if (!(coordinate >= min && coordinate <= max)) return false;
  steps = lround(direction * double(position) * stepsPerTurn / units);
  return true;
}

// Counts per motor turn measured from the calibration move; 0 when neither documented scale fits.
inline uint32_t measuredUnits(int64_t delta, long commandedSteps) {
  if (commandedSteps <= 0) return 0;
  const double turns = double(commandedSteps) / stepsPerTurn;
  const double measured = fabs(double(delta));
  if (fabs(measured - turns * xUnitsPerTurn) <= turns * xUnitsPerTurn * unitTolerance) return xUnitsPerTurn;
  if (fabs(measured - turns * emmUnitsPerTurn) <= turns * emmUnitsPerTurn * unitTolerance) return emmUnitsPerTurn;
  return 0;
}

inline int8_t measuredDirection(int64_t delta) {
  return delta > 0 ? 1 : (delta < 0 ? -1 : 0);
}

// Before calibration the scale is unknown, so the home check accepts either documented unit.
inline bool nearHome(int64_t position, double tolerance) {
  return fabs(axisDegrees(position, xUnitsPerTurn)) <= tolerance ||
         fabs(axisDegrees(position, emmUnitsPerTurn)) <= tolerance;
}
}
