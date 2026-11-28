// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/ik/LegIK.ts.
#include "loco/ik/leg_ik.h"

#include "loco/core/pose.h"

namespace loco {

LegIK::LegIK(const LegBones& legBones, const Vec3& forward) : leg(legBones) {
  restThigh = leg.thigh->quaternion;
  restShin = leg.shin->quaternion;
  restFoot = leg.foot->quaternion;

  // Hinge axis = perpendicular to the plane (leg axis, forward), in thigh space.
  leg.thigh->updateWorldMatrix(true, true);
  Vec3 hip;
  leg.thigh->getWorldPosition(hip);
  Vec3 chain;
  leg.foot->getWorldPosition(chain);
  chain.sub(hip).normalize();
  Vec3 front = forward;
  front.addScaledVector(chain, -forward.dot(chain)).normalize();
  Quat thighWorld;
  leg.thigh->getWorldQuaternion(thighWorld);
  thighWorld.invert();
  hingeAxis.crossVectors(chain, front).normalize().applyQuaternion(thighWorld);
}

void LegIK::resetToRest() {
  leg.thigh->quaternion.copy(restThigh);
  leg.shin->quaternion.copy(restShin);
  leg.foot->quaternion.copy(restFoot);
}

TwoBoneIKResult LegIK::solve(const Vec3& target, const Vec3& pole, const std::optional<Quat>& footRotation) {
  resetToRest();
  TwoBoneIKInput input;
  input.rootBone = leg.thigh;
  input.middleBone = leg.shin;
  input.endBone = leg.foot;
  input.target = target;
  input.poleTarget = pole;
  input.hingeAxis = hingeAxis;
  TwoBoneIKResult result = solver.solve(input);
  if (footRotation.has_value()) {
    setWorldQuaternionNode(leg.foot, *footRotation);
    updateSubtree(leg.foot);
  }
  return result;
}

}  // namespace loco
