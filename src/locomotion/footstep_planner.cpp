// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/FootstepPlanner.ts.
#include "loco/locomotion/footstep_planner.h"

#include <algorithm>
#include <cmath>

#include "loco/rig/node.h"

namespace loco {
namespace {

const Vec3 kUp(0, 1, 0);

/**
 * Natural distance between the feet, in hip widths (between the thighs): when walking the feet go
 * somewhat closer together than the hips (CMU motion capture: ≈ 0.8).
 */
constexpr double kNaturalStepWidth = 0.8;

}  // namespace

FootstepPlanner::FootstepPlanner(HumanRig& rig, std::array<FootPlacement*, 2> placements,
                                 const LocomotionConfig& config, const std::optional<Vec3>& forward)
    : config(config), rig_(rig), placements_(placements) {
  rig_.root->updateWorldMatrix(true, true);
  auto local = [&](Side side) {
    Vec3 p;
    rig_.leg(side).foot->getWorldPosition(p);
    rig_.root->worldToLocal(p);
    return p;
  };
  homeLocal_[sideIndex(Side::kLeft)] = local(Side::kLeft);
  homeLocal_[sideIndex(Side::kRight)] = local(Side::kRight);
  restHomeLocal_ = homeLocal_;
  auto thigh = [&](Side side) {
    Vec3 p;
    rig_.leg(side).thigh->getWorldPosition(p);
    rig_.root->worldToLocal(p);
    return p;
  };
  thighLocal_[sideIndex(Side::kLeft)] = thigh(Side::kLeft);
  thighLocal_[sideIndex(Side::kRight)] = thigh(Side::kRight);
  // Extension of the leg at rest, with the foot where it is in the rest pose.
  restReachLocal_[sideIndex(Side::kLeft)] =
      thighLocal_[sideIndex(Side::kLeft)].distanceTo(restHomeLocal_[sideIndex(Side::kLeft)]);
  restReachLocal_[sideIndex(Side::kRight)] =
      thighLocal_[sideIndex(Side::kRight)].distanceTo(restHomeLocal_[sideIndex(Side::kRight)]);
  if (forward.has_value()) {
    Quat inverse;
    rig_.root->getWorldQuaternion(inverse);
    inverse.invert();
    forwardLocal_ = forward->clone().applyQuaternion(inverse);
    forwardLocal_->addScaledVector(kUp, -forwardLocal_->dot(kUp)).normalize();
    // Both ankles at the height (in the direction of travel) of the center of the hips: the same for both
    // feet, so that the steps are symmetric even if the rig is not quite.
    Vec3 hips;
    hips.addVectors(thighLocal_[sideIndex(Side::kLeft)], thighLocal_[sideIndex(Side::kRight)])
        .multiplyScalar(0.5);
    for (Side side : {Side::kLeft, Side::kRight}) {
      Vec3& home = restHomeLocal_[sideIndex(side)];
      tmp.subVectors(home, hips);
      home.addScaledVector(*forwardLocal_, -tmp.dot(*forwardLocal_));
    }
  }
  // Hip width (lateral separation of the thighs), in the root's local space.
  Vec3& lateral = tmp;
  lateral.subVectors(restHomeLocal_[sideIndex(Side::kRight)], restHomeLocal_[sideIndex(Side::kLeft)]);
  lateral.addScaledVector(kUp, -lateral.dot(kUp)).normalize();
  Vec3 thighDiff;
  thighDiff.subVectors(thighLocal_[sideIndex(Side::kRight)], thighLocal_[sideIndex(Side::kLeft)]);
  hipWidthLocal_ = std::abs(thighDiff.dot(lateral));
  syncStepWidth();
}

double FootstepPlanner::standHeight() {
  if (standLiftLocal_ == 0) return 0;
  // Root scale read from its world matrix, without recomputing it (whoever moves it brings it up to date).
  Vec3 scale;
  scale.setFromMatrixScale(rig_.root->matrixWorld);
  return standLiftLocal_ * scale.y;
}

void FootstepPlanner::syncStepWidth() {
  const std::optional<double> width = widthOverride.has_value() ? widthOverride : config.stepWidth;
  const double back = config.ankleBack;
  if (stepWidthApplied_ && width == appliedStepWidth_ && appliedAnkleBack_.has_value() &&
      *appliedAnkleBack_ == back)
    return;
  appliedStepWidth_ = width;
  appliedAnkleBack_ = back;
  stepWidthApplied_ = true;
  homeLocal_ = restHomeLocal_;
  // homeLocal is in the root's local space (with its scale): lengths in meters are divided by it.
  Vec3 scale;
  rig_.root->getWorldScale(scale);
  applyStepWidth(width.has_value() ? *width / scale.x : hipWidthLocal_ * kNaturalStepWidth);
  if (forwardLocal_.has_value()) {
    homeLocal_[sideIndex(Side::kLeft)].addScaledVector(*forwardLocal_, -back / scale.x);
    homeLocal_[sideIndex(Side::kRight)].addScaledVector(*forwardLocal_, -back / scale.x);
  }
  standLiftLocal_ = std::max(0.0, std::min(standLift(Side::kLeft), standLift(Side::kRight)));
}

double FootstepPlanner::standLift(Side side) {
  const Vec3& thigh = thighLocal_[sideIndex(side)];
  const Vec3& home = homeLocal_[sideIndex(side)];
  const double dh = std::hypot(thigh.x - home.x, thigh.z - home.z);
  const double reach = restReachLocal_[sideIndex(side)];
  return std::sqrt(std::max(reach * reach - dh * dh, 0.0)) - (thigh.y - home.y);
}

Vec3 FootstepPlanner::homePosition(Side side, Vec3& out) {
  return rig_.root->localToWorld(out.copy(homeLocal_[sideIndex(side)]));
}

double FootstepPlanner::homeError(const FootTarget& foot) {
  homePosition(foot.side, tmp);
  return std::hypot(foot.position.x - tmp.x, foot.position.z - tmp.z);
}

SettleErrorResult FootstepPlanner::settleError(const FootTarget& foot, Vec3& outOffset,
                                               const std::function<void(Vec3&, Quat&)>& adjust) {
  planLanding(foot.side, zero, zero, 0, settleTarget, settleRotation);
  if (adjust) adjust(settleTarget, settleRotation);
  outOffset.set(foot.planted.x - settleTarget.x, 0, foot.planted.z - settleTarget.z);
  return {outOffset.length(), foot.plantedRotation.angleTo(settleRotation)};
}

void FootstepPlanner::planLanding(Side side, const Vec3& bodyDisplacement, const Vec3& direction, double lead,
                                  Vec3& outPosition, Quat& outRotation, double yaw,
                                  std::optional<double> footYaw) {
  homePosition(side, outPosition);
  if (yaw != 0) {
    Vec3 root;
    rig_.root->getWorldPosition(root);
    outPosition.sub(root).applyAxisAngle(kUp, yaw).add(root);
  }
  outPosition.add(bodyDisplacement).add(landingShift);
  tmp2.set(direction.x, 0, direction.z);
  if (tmp2.lengthSq() > 1e-8) outPosition.addScaledVector(tmp2.normalize(), lead);

  placeLanding(side, outPosition, footYaw.value_or(yaw), outPosition, outRotation);
}

void FootstepPlanner::placeLanding(Side side, const Vec3& desired, double footYaw, Vec3& outPosition,
                                   Quat& outRotation) {
  FootPlacement* pl = placements_[sideIndex(side)];
  const FootGroundState* ground = &pl->update(desired, footYaw);
  if (!ground->grounded && deepLanding) ground = &pl->update(desired, footYaw, config.groundProbeDepth);
  landingGrounded[sideIndex(side)] = ground->grounded;
  outPosition.copy(ground->ankleTarget);
  outRotation.copy(ground->footRotation);
}

FootPlacement& FootstepPlanner::placement(Side side) { return *placements_[sideIndex(side)]; }

const FootPlacement& FootstepPlanner::placement(Side side) const { return *placements_[sideIndex(side)]; }

double FootstepPlanner::naturalStepWidth() {
  if (config.stepWidth.has_value()) return *config.stepWidth;
  // Root scale read from its world matrix, without recomputing it (as standHeight).
  Vec3 scale;
  scale.setFromMatrixScale(rig_.root->matrixWorld);
  return hipWidthLocal_ * kNaturalStepWidth * scale.x;
}

void FootstepPlanner::applyStepWidth(double width) {
  Vec3& left = homeLocal_[sideIndex(Side::kLeft)];
  Vec3& right = homeLocal_[sideIndex(Side::kRight)];
  Vec3& center = tmp;
  center.addVectors(left, right).multiplyScalar(0.5);
  Vec3& lateral = tmp2;
  lateral.subVectors(right, left);
  lateral.addScaledVector(kUp, -lateral.dot(kUp)).normalize();
  const double yL = left.y;
  const double yR = right.y;
  left.copy(center).addScaledVector(lateral, -width / 2).setY(yL);
  right.copy(center).addScaledVector(lateral, width / 2).setY(yR);
}

}  // namespace loco
