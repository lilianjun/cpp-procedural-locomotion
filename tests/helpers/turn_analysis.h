// Port of tests/helpers/turnAnalysis.ts: turn analysis from body points
// (same for mocap and for the library): per turn, angle, duration (from
// 10 to 90 % of the turn), steps landing during the turn, turn of each
// step (foot orientation between landings), how much the planted foot
// pivots, minimum speed, how far the pelvis strays from the approach
// line, chest lead and turn rate.
#pragma once

#include <vector>

#include "helpers/gait_analysis.h"

namespace loco::test {

struct Turn {
  double angle = 0;      // degrees
  double duration = 0;   // s, 10 % -> 90 % of the turn
  int steps = 0;
  double stepTurn = 0;   // mean turn of each step (degrees)
  double pivot = 0;      // most a foot turns while planted (degrees)
  double minSpeed = 0;   // m/s
  double lateral = 0;    // max pelvis separation from the approach line (m)
  double chestLead = 0;  // chest lead over the pelvis at mid-turn (s)
  double peakRate = 0;   // max pelvis turn rate (deg/s)
};

// Turns of more than `minAngle` degrees in a take: stretches where the
// pelvis turns at more than 25 deg/s.
std::vector<Turn> analyzeTurns(const LandmarkSeries& series, double minAngle = 60);

}  // namespace loco::test
