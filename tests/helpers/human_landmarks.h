// Port of tests/helpers/humanLandmarks.ts: the gait-analysis points in
// the character's current pose, and the "simulate walking in a straight
// line and analyze it" helper.
#pragma once

#include "helpers/gait_analysis.h"
#include "helpers/sim.h"

namespace loco::test {

// The gait-analysis points in the character's current pose.
Landmarks humanLandmarks(ProceduralHuman& human);

struct HumanGaitResult {
  LandmarkSeries series;
  GaitAnalysis analysis;
  double legLength = 0;
};

// Simulates the test character walking (or running) in a straight line at
// `speed` (m/s) and analyzes its gait.
HumanGaitResult analyzeHumanGait(double speed, const WorldOptions& options = {}, double seconds = 8);

}  // namespace loco::test
