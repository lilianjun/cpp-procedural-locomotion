// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/FootRoll.ts.
#include "loco/locomotion/foot_roll.h"

namespace loco {
namespace {

const Vec3 kUp(0, 1, 0);

}  // namespace

FootRoll::FootRoll(const LegBones& leg, Node* characterRoot) {
  characterRoot->updateWorldMatrix(true, true);
  Vec3 ankle;
  leg.foot->getWorldPosition(ankle);
  Vec3 rootPos;
  characterRoot->getWorldPosition(rootPos);
  const double rootY = rootPos.y;
  Quat invFoot;
  leg.foot->getWorldQuaternion(invFoot);
  invFoot.invert();

  // Heel: on the ground, right under the ankle.
  heelLocal.set(0, rootY - ankle.y, 0).applyQuaternion(invFoot);

  // Toes: on the ground, under the toes (or 15 cm ahead if the rig has no `toe`).
  Vec3 forward;
  if (leg.toe != nullptr) {
    Vec3 toePos;
    leg.toe->getWorldPosition(toePos);
    forward.subVectors(toePos, ankle).setY(0);
    toeLocal.set(toePos.x - ankle.x, rootY - ankle.y, toePos.z - ankle.z).applyQuaternion(invFoot);
  } else {
    Quat footQ;
    leg.foot->getWorldQuaternion(footQ);
    forward.set(0, 0, -1).applyQuaternion(footQ).setY(0);
    forward.normalize().multiplyScalar(0.15);
    toeLocal.set(forward.x, rootY - ankle.y, forward.z).applyQuaternion(invFoot);
  }

  // Lateral axis, oriented so that a positive angle lowers the toes (and raises the heel).
  Vec3 axisWorld;
  axisWorld.crossVectors(kUp, forward).normalize();
  Vec3 heelAfter(0, rootY - ankle.y, 0);
  heelAfter.sub(Vec3(forward.x, rootY - ankle.y, forward.z));
  heelAfter.applyAxisAngle(axisWorld, 0.1);
  if (heelAfter.y < 0) axisWorld.negate();
  axisLocal.copy(axisWorld).applyQuaternion(invFoot);

  ballLocal.copy(toeLocal);
  if (leg.toe != nullptr) {
    Vec3 toePos;
    leg.toe->getWorldPosition(toePos);
    ballLocal.copy(toePos).sub(ankle).applyQuaternion(invFoot);
    if (leg.toe->parent == leg.foot) {
      toe = leg.toe;
      toeRest.copy(leg.toe->quaternion);
      // Lateral axis in the local space of the toe bone (child of the foot).
      Quat invToeRest = toeRest;
      invToeRest.invert();
      toeAxis.copy(axisLocal).applyQuaternion(invToeRest);
    }
  }
}

void FootRoll::bendToe(double angle) {
  if (toe == nullptr) return;
  toe->quaternion.copy(toeRest).multiply(qToe.setFromAxisAngle(toeAxis, -angle));
}

void FootRoll::roll(Vec3& position, Quat& rotation, RollAbout about, double angle) {
  if (angle == 0) return;
  pivot.copy(about == RollAbout::kHeel ? heelLocal : ballLocal).applyQuaternion(rotation).add(position);
  axis.copy(axisLocal).applyQuaternion(rotation);
  q.setFromAxisAngle(axis, angle);

  position.sub(pivot).applyQuaternion(q).add(pivot);
  rotation.premultiply(q);
}

}  // namespace loco
