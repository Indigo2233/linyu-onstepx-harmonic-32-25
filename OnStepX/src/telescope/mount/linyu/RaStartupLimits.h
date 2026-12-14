#pragma once

enum class RaStartupAction { Restore, Retreat, OutsideRange };

struct RaStartupLimits {
  double min;
  double max;

  static constexpr double clearance = 0.5;
  static constexpr double maxTravel = 15.0;

  bool contains(double coordinate) const { return coordinate >= min && coordinate <= max; }

  RaStartupAction plan(double coordinate, double& target) const {
    if (!(min < max)) return RaStartupAction::OutsideRange;
    if (contains(coordinate)) return RaStartupAction::Restore;
    if (max - min < 2.0 * clearance) return RaStartupAction::OutsideRange;
    target = coordinate < min ? min + clearance : max - clearance;
    if (!(coordinate >= target - maxTravel && coordinate <= target + maxTravel))
      return RaStartupAction::OutsideRange;
    return RaStartupAction::Retreat;
  }

  static RaStartupLimits forPierSide(double min, double max, bool west, double eastLimit, double westLimit) {
    // On the west pier side, the mount's hour angle is the RA shaft angle minus 180 degrees.
    if (west) {
      min += 180.0;
      const double meridianMax = westLimit + 180.0;
      if (meridianMax < max) max = meridianMax;
      return {min, max};
    }
    if (-eastLimit > min) min = -eastLimit;
    return {min, max};
  }
};
