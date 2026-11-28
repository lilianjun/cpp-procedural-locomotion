// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/TwistController.ts.
#include "loco/body/twist_controller.h"

#include <cmath>

namespace loco {

double twistAngle(const Quat& q, const Vec3& axis) {
  const double p = q.x * axis.x + q.y * axis.y + q.z * axis.z;
  const double sign = q.w < 0 ? -1 : 1;
  return 2 * std::atan2(p * sign, q.w * sign);
}

TwistController::TwistController(const HumanRig& rig) {
  for (const LegBones* leg : {&rig.left, &rig.right}) {
    add(leg->thighTwist, leg->thigh, leg->shin, -TWIST_SHARE);
    add(leg->shinTwist, leg->shin, leg->foot, TWIST_SHARE);
  }
  for (const std::optional<ArmBones>* arm : {&rig.leftArm, &rig.rightArm}) {
    if (!arm->has_value()) continue;
    const ArmBones& bones = arm->value();
    add(bones.upperArmTwist, bones.upperArm, bones.forearm, -TWIST_SHARE);
    add(bones.forearmTwist, bones.forearm, bones.hand, TWIST_SHARE);
  }
}

void TwistController::add(Bone* bone, Bone* segment, Bone* child, double share) {
  if (bone == nullptr || child == nullptr || segment == nullptr) return;
  if (child->position.lengthSq() < 1e-12) return;
  const Vec3 segmentAxis = child->position.clone().normalize();
  const Quat rest = bone->quaternion.clone();
  Bone* source = share > 0 ? child : segment;
  const Quat sourceRest = source->quaternion.clone();
  // Distal: the axis of the segment as seen from the rest pose of the
  // hand/foot. Proximal: the axis itself.
  Vec3 sourceAxis;
  if (share > 0) {
    Quat inverse = sourceRest;
    inverse.invert();
    sourceAxis.copy(segmentAxis).applyQuaternion(inverse);
  } else {
    sourceAxis.copy(segmentAxis);
  }
  Quat restInverse = rest;
  restInverse.invert();
  Vec3 axis = segmentAxis;
  axis.applyQuaternion(restInverse);
  links_.push_back({bone, rest, axis, source, sourceRest, sourceAxis, share});
}

void TwistController::update() {
  for (const TwistLink& link : links_) {
    // Rotation of `source` relative to its rest pose, in its own local space;
    // keep its component about the axis of the segment (swing-twist
    // decomposition).
    delta_.copy(link.sourceRest).invert().multiply(link.source->quaternion);
    const double angle = twistAngle(delta_, link.sourceAxis);
    q_.setFromAxisAngle(link.axis, angle * link.share);
    link.bone->quaternion.copy(link.rest).multiply(q_);
  }
}

void TwistController::reset() {
  for (const TwistLink& link : links_) link.bone->quaternion.copy(link.rest);
}

}  // namespace loco
