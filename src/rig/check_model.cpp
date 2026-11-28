// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/checkModel.ts.
#include "loco/rig/check_model.h"

#include <array>
#include <cmath>
#include <cstdio>

namespace loco {

namespace {

// Limits of what counts as a usable model (fractions of the leg length
// unless stated otherwise). The real models tested (Mixamo and Rigify) are
// well inside; the proportion limits come from what the tests check with
// generated skeletons (`tests/proportions.test.ts`).
struct Limits {
  double legLength[2] = {0.1, 5};  // Leg length (m): outside this, the model is almost certainly not in meters.
  double asymmetry = 0.05;         // Difference in length between the two legs.
  double restKneeBend = 20;        // Knee bend in the rest pose (degrees).
  double legTilt = 25;             // Angle of the leg (hip → ankle) with the vertical at rest (degrees).
  double ankleHeight[2] = {0, 0.3};  // Height of the ankle above the model's origin.
  double toeHeight = 0.08;           // Height of the toes above the model's origin (± this value).
  double thighToShin[2] = {0.7, 1.5};  // Muslo / tibia.
  double hipWidth[2] = {0.12, 0.4};    // Distance between the hips (thigh joints).
  double footLength[2] = {0.1, 0.25};  // Length of the foot seen from above (ankle → toes).
  double forwardMismatch = 45;         // Angle between `forward` and the direction of the feet (degrees).
};

const Limits kLimits;

// TS `x.toFixed(2)`.
std::string fmt2(double x) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.2f", x);
  return buf;
}

const double kDeg = 180.0 / kPi;

}  // namespace

std::vector<std::string> checkModel(const HumanRig& rig, std::optional<Vec3> forward) {
  std::vector<std::string> warnings;
  rig.root->updateWorldMatrix(true, true);
  const auto p = [](Node* o) {
    Vec3 v;
    o->getWorldPosition(v);
    return v;
  };
  const Vec3 root = p(rig.root);
  const double L = measureLegLength(rig);

  if (L < kLimits.legLength[0] || L > kLimits.legLength[1]) {
    warnings.push_back("Leg length of " + fmt2(L) +
                       " m: the model must be in meters (if it was exported in centimeters, scale it × 0.01 or apply "
                       "the scale when exporting).");
  }

  struct LegInfo {
    Side side;
    Vec3 hip, knee, ankle;
    double thigh, shin;
  };
  const std::array<Side, 2> sides = {Side::kLeft, Side::kRight};
  std::array<LegInfo, 2> legs;
  for (size_t i = 0; i < sides.size(); i++) {
    const LegBones& leg = rig.leg(sides[i]);
    LegInfo info;
    info.side = sides[i];
    info.hip = p(leg.thigh);
    info.knee = p(leg.shin);
    info.ankle = p(leg.foot);
    info.thigh = info.hip.distanceTo(info.knee);
    info.shin = info.knee.distanceTo(info.ankle);
    legs[i] = info;
  }
  const LegInfo& left = legs[0];
  const LegInfo& right = legs[1];
  const double asymmetry = std::abs(left.thigh + left.shin - right.thigh - right.shin) / L;
  if (asymmetry > kLimits.asymmetry) {
    warnings.push_back("The legs have different lengths (" + fmt2(asymmetry * 100) +
                       " %): is a bone mapped wrong, or is one leg in a different pose?");
  }

  for (const LegInfo& leg : legs) {
    const std::string name = sideName(leg.side);
    const std::string title = leg.side == Side::kLeft ? "Left" : "Right";  // at the start of the sentence
    Vec3 a = leg.hip;
    a.sub(leg.knee);
    Vec3 b = leg.ankle;
    b.sub(leg.knee);
    const double bend = 180 - a.angleTo(b) * kDeg;
    if (bend > kLimits.restKneeBend) {
      warnings.push_back(title + " knee bent " + fmt2(bend) +
                         "° in the rest pose: the leg length and the standing height are measured in that pose; export "
                         "the model standing, with straight legs (T-pose or A-pose).");
    }
    Vec3 down = leg.ankle;
    down.sub(leg.hip);
    const double tilt = down.angleTo(Vec3(0, -1, 0)) * kDeg;
    if (tilt > kLimits.legTilt) {
      warnings.push_back("The " + name + " leg is at " + fmt2(tilt) +
                         "° from the vertical: the model must have the Y axis up and be standing in its rest pose.");
    }
    const double ankleHeight = (leg.ankle.y - root.y) / L;
    if (ankleHeight < kLimits.ankleHeight[0] || ankleHeight > kLimits.ankleHeight[1]) {
      warnings.push_back(title + " ankle " + fmt2(leg.ankle.y - root.y) +
                         " m from the model's origin: the origin (the root) must be on the ground, at the level of "
                         "the soles of the feet.");
    }
    Bone* toe = rig.leg(leg.side).toe;
    if (toe != nullptr && std::abs(p(toe).y - root.y) / L > kLimits.toeHeight && ankleHeight >= kLimits.ankleHeight[0] &&
        ankleHeight <= kLimits.ankleHeight[1]) {
      warnings.push_back("The toes of the " + name + " foot are not at ground level (" + fmt2(p(toe).y - root.y) +
                         " m): in the rest pose the feet must be flat.");
    }
  }

  const double thighToShin = (left.thigh + right.thigh) / (left.shin + right.shin);
  if (thighToShin < kLimits.thighToShin[0] || thighToShin > kLimits.thighToShin[1]) {
    warnings.push_back("Thigh / shin = " + fmt2(thighToShin) + ": outside the tested range (" + fmt2(kLimits.thighToShin[0]) +
                       "–" + fmt2(kLimits.thighToShin[1]) + "); the gait may look odd.");
  }
  const double hipWidth = left.hip.distanceTo(right.hip) / L;
  if (hipWidth < kLimits.hipWidth[0] || hipWidth > kLimits.hipWidth[1]) {
    warnings.push_back("Hips of " + fmt2(hipWidth) + " × the leg length: outside the tested range (" +
                       fmt2(kLimits.hipWidth[0]) + "–" + fmt2(kLimits.hipWidth[1]) +
                       "); adjust `stepWidth` if the feet end up too close together or too far apart.");
  }
  if (rig.left.toe != nullptr && rig.right.toe != nullptr) {
    double sum = 0;
    for (Side side : sides) {
      const Vec3 ankle = p(rig.leg(side).foot);
      const Vec3 toe = p(rig.leg(side).toe);
      sum += std::hypot(toe.x - ankle.x, toe.z - ankle.z);
    }
    const double footLength = sum / 2 / L;
    if (footLength < kLimits.footLength[0] || footLength > kLimits.footLength[1]) {
      warnings.push_back("Feet of " + fmt2(footLength) +
                         " × the leg length (ankle → toes): outside the tested range (" + fmt2(kLimits.footLength[0]) +
                         "–" + fmt2(kLimits.footLength[1]) + ").");
    }
  }

  if (rig.left.toe == nullptr || rig.right.toe == nullptr) {
    if (!forward.has_value()) {
      warnings.push_back("Without the toe bone (`toe`) there is no way to tell which way the model faces: pass "
                         "`forward` (the direction it faces at rest) when creating the character.");
    }
  } else if (forward.has_value()) {
    Vec3 toes;
    estimateForward(rig, "toes", toes);
    Vec3 flat(forward->x, 0, forward->z);
    flat.normalize();
    const double angle = toes.angleTo(flat) * kDeg;
    if (angle > kLimits.forwardMismatch) {
      warnings.push_back("`forward` is at " + fmt2(angle) + "° from the direction of the feet: is it the direction the model faces at rest?");
    }
  }
  return warnings;
}

}  // namespace loco
