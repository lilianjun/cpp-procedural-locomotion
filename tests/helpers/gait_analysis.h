// Port of tests/helpers/gaitAnalysis.ts: gait analysis from body points
// (joints), independent of the skeleton: it works the same for a mocap
// take and for the library's character. All in metres, Y up.
//
// - Events (Zeni et al. 2008): heel strike = ankle most ahead of the
//   pelvis; toe-off = toe most behind.
// - Each cycle goes from one heel strike to the next of the same foot and
//   is normalized to 0-100 %.
// - The curves of both sides are averaged, with the lateral signs
//   mirrored: "ipsi" is the side of the foot that starts the cycle.
// - Angles in degrees; lengths divided by the leg length (hip -> knee ->
//   ankle).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco::test {

// Body points at one frame.
struct Landmarks {
  Vec3 pelvis;  // centre of the pelvis
  Vec3 chest;   // top of the trunk (base of the neck)
  Vec3 head;    // base of the head
  std::array<Vec3, 2> hip;
  std::array<Vec3, 2> knee;
  std::array<Vec3, 2> ankle;
  std::array<Vec3, 2> toe;  // base of the toes
  std::array<Vec3, 2> shoulder;
  std::array<Vec3, 2> elbow;
  std::array<Vec3, 2> wrist;
  std::array<Vec3, 2> hand;  // end of the hand (base of the fingers)
};

struct LandmarkSeries {
  double dt = 0;
  double legLength = 0;
  // Rest pose (for the angles that depend on how each skeleton is built).
  Landmarks rest;
  std::vector<Landmarks> frames;
};

// Cycle curves (means, SAMPLES points from 0 to 100 %), in the order of
// TS CURVES.
inline constexpr std::array<const char*, 23> kCurveNames = {
    "thigh", "knee", "ankle", "footPitch", "toeHeight", "ankleHeight", "ankleAhead", "hipHeight",
    "pelvisY", "pelvisX", "pelvisYaw", "pelvisRoll", "trunkYaw", "trunkPitch", "arm", "elbow",
    "neckPitch", "pelvisPitch", "shoulderRoll", "armCross", "forearmCross", "wristFrontal", "wristSagittal"};
inline constexpr int kCurveCount = 23;
inline constexpr int kSamples = 51;

struct GaitScalars {
  double speed = 0;
  double froude = 0;  // v^2 / (g * leg)
  double cadence = 0;  // steps per minute
  double strideLength = 0;  // stride (two steps) / leg
  double stance = 0;  // fraction of the cycle with the foot planted
  double doubleSupport = 0;  // fraction of the cycle with both feet planted
  double stepWidth = 0;  // lateral separation between the ankles at the strikes / leg
  double armPeak = 0;  // moment of the cycle (0-1) when the ipsi arm is most forward
  double toeClearance = 0;  // minimum toe height in mid-swing / leg
};

struct GaitAnalysis {
  GaitScalars scalars;
  // Mean curves of the cycle, indexed by kCurveNames.
  std::array<std::vector<double>, kCurveCount> curves;
  // Standard deviation between cycles at each point of the curves.
  std::array<std::vector<double>, kCurveCount> spread;
  int cycles = 0;
};

// Analyzes a stretch of walking in (almost) a straight line. `from`/`to`:
// stretch to use (s), to leave out the start-up and the braking.
GaitAnalysis analyzeGait(const LandmarkSeries& series, double from = 0,
                         double to = std::numeric_limits<double>::infinity());

// Almost-straight stretches of a take (s): the pelvis moves at more than
// 0.4 m/s and its heading turns less than `maxTurn` deg/s for at least
// `minLength` s (a cycle and a half). `trim` s are cut at each end.
std::vector<std::pair<double, double>> straightStretches(const LandmarkSeries& series, double maxTurn = 12,
                                                         double minLength = 2, double trim = 0.5);

}  // namespace loco::test
