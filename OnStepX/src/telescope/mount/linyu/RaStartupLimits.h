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

  // Operator-requested step: the same bounds as plan(), but the move is clamped to
  // maxTravel so a long excursion can be walked back with repeated retries.
  RaStartupAction planStep(double coordinate, double& target) const {
    if (!(min < max)) return RaStartupAction::OutsideRange;
    if (contains(coordinate)) return RaStartupAction::Restore;
    if (max - min < 2.0 * clearance) return RaStartupAction::OutsideRange;
    if (coordinate < min) {
      target = min + clearance;
      if (target - coordinate > maxTravel) target = coordinate + maxTravel;
    } else {
      target = max - clearance;
      if (coordinate - target > maxTravel) target = coordinate - maxTravel;
    }
    return RaStartupAction::Retreat;
  }
};
