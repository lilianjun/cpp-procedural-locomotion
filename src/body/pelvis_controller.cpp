// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/PelvisController.ts.
#include "loco/body/pelvis_controller.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "loco/core/pose.h"

namespace loco {
namespace {

constexpr double kDeg = kPi / 180.0;
// Width of the rounding between the height limits of the legs, in leg
// lengths (at walkSpeed or above). In double support it lowers the hips below
// what both legs need: with 0.05 the trailing knee was bent ~23° when the
// other heel struck (CMU: ~18°; a person, 5-10°).
constexpr double kLegLimitSmoothing = 0.025;
// Frequency (Hz) of the spring with which the hips follow the requested
// height when rising.
constexpr double kRiseFrequency = 5;
// Rounding between the limits of the legs and the height the knees ask for,
// as a fraction of the previous one.
constexpr double kKneeLimitRounding = 0.5;

// Smooth minimum (polynomial): equal to min(a, b) when they differ by more
// than `k`; otherwise a little less, with a continuous derivative. Never
// greater than min(a, b).
double smoothMin(double a, double b, double k) {
  if (k <= 0) return std::min(a, b);
  const double h = std::max(k - std::abs(a - b), 0.0) / k;
  return std::min(a, b) - (h * h * k) / 4;
}

Vec3 bonePosition(Bone* bone) {
  Vec3 out;
  bone->getWorldPosition(out);
  return out;
}

}  // namespace

PelvisController::PelvisController(HumanRig& rig, const LocomotionConfig& config) : rig_(rig), config_(config) {
  restLocal_ = rig.hips->position.clone();
  restRotation_ = rig.hips->quaternion.clone();
  rig.root->updateWorldMatrix(true, true);
  const auto length = [&](Side side) {
    const LegBones& leg = rig.leg(side);
    const Vec3 a = bonePosition(leg.thigh);
    const Vec3 b = bonePosition(leg.shin);
    const Vec3 c = bonePosition(leg.foot);
    return a.distanceTo(b) + b.distanceTo(c);
  };
  legLength_ = {{length(Side::kLeft), length(Side::kRight)}};
  const auto segments = [&](Side side) {
    const LegBones& leg = rig.leg(side);
    const Vec3 a = bonePosition(leg.thigh);
    const Vec3 b = bonePosition(leg.shin);
    const Vec3 c = bonePosition(leg.foot);
    return Segments{a.distanceTo(b), b.distanceTo(c)};
  };
  segments_ = {{segments(Side::kLeft), segments(Side::kRight)}};
}

double PelvisController::reachWithKnee(Side side, double bend) const {
  const Segments& s = segments_[sideIndex(side)];
  return std::sqrt(s.upper * s.upper + s.lower * s.lower + 2 * s.upper * s.lower * std::cos(bend));
}

void PelvisController::forgetMotion() {
  springsReady_ = false;
  riseReady_ = false;
}

void PelvisController::reset(bool updateMatrices) {
  rig_.hips->position.copy(restLocal_);
  rig_.hips->quaternion.copy(restRotation_);
  if (updateMatrices) rig_.hips->updateWorldMatrix(true, true);
  offset = 0;
  angles.yaw = 0;
  angles.roll = 0;
  angles.pitch = 0;
  angles.tilt = 0;
}

double PelvisController::smoothRise(double height, const std::optional<double>& dt) {
  if (!dt.has_value() || !(dt.value() > 0) || !riseReady_) {
    riseReady_ = dt.has_value() && dt.value() > 0;
    lastHeight_ = height;
    lastRiseSpeed_ = 0;
    return height;
  }
  const double w = 2 * kPi * kRiseFrequency;
  // Semi-implicit, in short steps (w*h <= 0.5): stable with any dt.
  const int steps = std::max(1, static_cast<int>(std::ceil((dt.value() * w) / 0.5)));
  const double h = dt.value() / steps;
  double y = lastHeight_;
  double v = lastRiseSpeed_;
  for (int i = 0; i < steps; i++) {
    v += (w * w * (height - y) - 2 * w * v) * h;
    y += v * h;
  }
  // Never above what the legs allow (if they limit, it goes down with them).
  if (y > height) {
    y = height;
    v = std::min(v, (height - lastHeight_) / dt.value());
  }
  lastHeight_ = y;
  lastRiseSpeed_ = v;
  return y;
}

void PelvisController::update(const std::array<Vec3, 2>& ankles, const Vec3* shift, const PelvisMotion* motion) {
  // From the rest pose; its matrices are already up to date (the root moved
  // after the reset).
  reset(false);
  Bone* hips = rig_.hips;
  // Only the matrix of the hips is recomputed (and each thigh's when read);
  // what hangs from it, once at the end.
  if (shift != nullptr) {
    worldPosition(hips, tmp_).add(*shift);
    setWorldPositionNode(hips, tmp_);
  }
  if (motion != nullptr) orient(ankles, *motion);

  // From here, heights relative to the rest pose.
  const double stand = std::max(motion != nullptr && motion->standHeight.has_value() ? motion->standHeight.value() : 0.0, 0.0);
  const double target =
      std::min(motion != nullptr && motion->targetHeight.has_value() ? motion->targetHeight.value() : 0.0, 0.0) + stand;
  // Width of the rounding between the limits of the two legs: proportional to
  // the size and to the speed (standing still it isn't needed: the height
  // doesn't change abruptly and the pose doesn't vary).
  const double speedFactor =
      std::min(std::max((motion != nullptr ? motion->speed : 0.0) / config_.walkSpeed, 0.0), 1.0);
  const double smoothing =
      kLegLimitSmoothing * ((legLength_[0] + legLength_[1]) / 2) * speedFactor;
  const double maxReach = motion != nullptr && motion->maxReach.has_value() ? motion->maxReach.value() : reachFactor;
  double legs = std::numeric_limits<double>::infinity();
  // What the legs that don't bear weight require (e.g. the one about to
  // land), to round it off with the knees.
  double reaching = std::numeric_limits<double>::infinity();
  double kneeHeight = 0;
  double kneeWeight = 0;
  for (Side side : {Side::kLeft, Side::kRight}) {
    const int i = sideIndex(side);
    updateDown(hips, rig_.leg(side).thigh);
    worldPosition(rig_.leg(side).thigh, hip_);
    // For the height, the highest ankle that foot can reach (if not given,
    // its own).
    const Vec3& ankle = motion != nullptr && motion->reachAnkles.has_value() ? (*motion->reachAnkles)[i] : ankles[i];
    const double dh = std::hypot(hip_.x - ankle.x, hip_.z - ankle.z);
    // Vertical offset of the hips at which the ankle ends up at `reach` from
    // the hip.
    const auto heightFor = [&](double reach) {
      return ankle.y + std::sqrt(std::max(reach * reach - dh * dh, 0.0)) - hip_.y;
    };

    const double kw = motion != nullptr && motion->kneeBend.has_value()
                          ? (motion->kneeWeights.has_value() ? (*motion->kneeWeights)[i] : 0.0)
                          : 0.0;
    if (kw > 0) {
      kneeHeight += kw * heightFor(std::min(reachWithKnee(side, (*motion->kneeBend)[i]), legLength_[i] * maxReach));
      kneeWeight += kw;
    }

    const double weight = motion != nullptr && motion->reachWeights.has_value() ? (*motion->reachWeights)[i] : 1.0;
    if (weight <= 0) continue;
    const double limit = heightFor(legLength_[i] * maxReach);
    // Weight 1: the leg limits fully; weight 0: no influence; in between, a
    // continuous blend.
    const double term = target + (limit - target) * weight;
    legs = legs == std::numeric_limits<double>::infinity() ? term : smoothMin(legs, term, smoothing);
    const double free = target + (limit - target) * weight * (1 - std::min(kw, 1.0));
    reaching = reaching == std::numeric_limits<double>::infinity() ? free : std::min(reaching, free);
    const double lw = motion != nullptr && motion->landings.has_value()
                          ? (motion->landingWeights.has_value() ? (*motion->landingWeights)[i] : 0.0)
                          : 0.0;
    if (lw > 0) {
      const Vec3& landing = (*motion->landings)[i];
      const double dhLanding = std::hypot(hip_.x - landing.x, hip_.z - landing.z);
      const double reachLanding = legLength_[i] * maxReach;
      const double limitLanding =
          landing.y + std::sqrt(std::max(reachLanding * reachLanding - dhLanding * dhLanding, 0.0)) - hip_.y;
      reaching = std::min(reaching, target + (limitLanding - target) * lw);
    }
  }
  // Knees: the height the supporting legs ask for; with total weight < 1
  // (e.g. running) it blends with the desired one, so it only rules fully
  // when walking.
  const double fromKnees =
      kneeWeight > 0 ? target + (kneeHeight / kneeWeight - target) * std::min(kneeWeight, 1.0) : target;
  // The leg about to land lowers the hips to reach the ground: instead of a
  // corner (passing abruptly from the knees to that limit) it is rounded,
  // only with the weightless legs (with the supporting one it would lower the
  // hips for no reason). The hard limits still rule.
  // The rounding only acts to the extent that those legs demand lowering
  // below the desired height (if they demand nothing, their neutral value is
  // `target` and it must not lower the hips).
  const double demand = std::isfinite(reaching) && smoothing > 0
                            ? std::min(std::max((target - reaching) / smoothing, 0.0), 1.0)
                            : 0.0;
  const double kneesAndReach = std::isfinite(reaching)
                                   ? smoothMin(fromKnees, reaching, smoothing * std::min(kneeWeight, 1.0) * demand)
                                   : fromKnees;
  // Between the desired height and the limit of the legs, the same rounding
  // as between the two legs (to the extent of `limitRounding`): with an exact
  // minimum, when a leg starts or stops limiting (running: taking off
  // stretched, landing) the vertical velocity of the hips would change
  // abruptly.
  const double rounding = smoothing * std::min(std::max(motion != nullptr && motion->limitRounding.has_value()
                                                             ? motion->limitRounding.value()
                                                             : 0.0,
                                                         0.0),
                                               1.0);
  // And between the limits of the legs and the height the knees ask for,
  // also rounded: at toe-off, the trailing leg (stretched) stops limiting
  // and the hips would pass abruptly from following it to following the
  // knees.
  const double dy = smoothRise(smoothMin(smoothMin(target, legs, rounding), kneesAndReach, smoothing * kKneeLimitRounding),
                               motion != nullptr ? motion->dt : std::optional<double>());
  offset = dy - stand;
  worldPosition(hips, tmp_);
  tmp_.y += dy;
  setWorldPositionNode(hips, tmp_);
  updateSubtree(hips);
}

void PelvisController::orient(const std::array<Vec3, 2>& ankles, const PelvisMotion& motion) {
  const LocomotionConfig& c = config_;
  const Vec3& F = motion.forward;
  right_.crossVectors(F, Vec3(0, 1, 0)).normalize();

  const double ahead = tmp_.subVectors(ankles[1], ankles[0]).dot(F);  // > 0: right foot ahead
  // What the steps ask for (it changes in jumps: the drop follows the weight
  // distribution, which only changes in double support; the turn saturates
  // with the feet apart)...
  yawSpring_.target = c.pelvisRotation * kDeg * (motion.rotation.has_value()
                                                     ? motion.rotation.value()
                                                     : clamp(ahead / c.stepLength, -1.0, 1.0));
  rollSpring_.target = c.pelvisObliquity * kDeg *
                       (motion.obliquity.has_value() ? motion.obliquity.value()
                                                     : motion.supportWeights[0] - motion.supportWeights[1]);
  const double pace = clamp(motion.speed / c.walkSpeed, 0.0, 1.0);
  tiltSpring_.target = -c.pelvisTiltSwing * kDeg * pace * (motion.tilt.has_value() ? motion.tilt.value() : 0.0);
  // ...and the pelvis follows it with damping: a continuous sway instead of
  // a switch.
  if (springsReady_ && motion.dt.has_value() && motion.dt.value() > 0) {
    const double w = 2 * kPi * c.pelvisFrequency;
    // The rotation must not lag (it leads the leg that lands): a faster
    // spring.
    stepSpring(yawSpring_, 2 * w, c.pelvisDamping, motion.dt.value());
    stepSpring(rollSpring_, w, c.pelvisDamping, motion.dt.value());
    // Two waves per stride: an even faster spring (and without overshoot) so
    // it doesn't lag.
    stepSpring(tiltSpring_, 4 * w, 1, motion.dt.value());
  } else {
    snapSpring(yawSpring_);
    snapSpring(rollSpring_);
    snapSpring(tiltSpring_);
  }
  springsReady_ = motion.dt.has_value();
  const double yaw = yawSpring_.value;
  const double roll = rollSpring_.value;
  const double tilt = tiltSpring_.value;
  const double pitch = -c.pelvisTilt * kDeg * pace + tilt - (motion.extraPitch.has_value() ? motion.extraPitch.value() : 0.0);

  q_.setFromAxisAngle(Vec3(0, 1, 0), yaw);
  q_.multiply(qAxis_.setFromAxisAngle(F, roll));
  q_.multiply(qAxis_.setFromAxisAngle(right_, pitch));

  worldQuaternion(rig_.hips, qWorld_);
  setWorldQuaternionNode(rig_.hips, qWorld_.premultiply(q_));

  angles.yaw = yaw;
  angles.roll = roll;
  angles.pitch = pitch;
  angles.tilt = tilt;
}

}  // namespace loco
