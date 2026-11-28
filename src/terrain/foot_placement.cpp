// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/FootPlacement.ts.
#include "loco/terrain/foot_placement.h"

#include <algorithm>
#include <cmath>

namespace loco {
namespace {

const Vec3 kUp(0, 1, 0);
const Quat kIdentity;
/**
 * Horizontal distance (× ankleHeight) from which the ankle of a tilted foot is considered to have moved off the heel's
 * ray, and the ground under it is looked at too (about 6° of tilt).
 */
constexpr double kAnkleProbeShift = 0.1;

}  // namespace

FootPlacement::FootPlacement(GroundDetector* detector, Node* characterRoot, const LegBones& leg,
                             const FootPlacementConfig& configIn)
    : leg(leg), config(configIn), detector_(detector), characterRoot_(characterRoot) {
  characterRoot_->updateWorldMatrix(true, true);
  Vec3 ankle;
  leg.foot->getWorldPosition(ankle);
  Vec3 rootPos;
  characterRoot_->getWorldPosition(rootPos);
  ankleHeight = ankle.y - rootPos.y;
  Vec3 ankleCopy = ankle;
  characterRoot_->worldToLocal(ankleCopy);
  restAnkleLocal.copy(ankleCopy);

  hasToe = leg.toe != nullptr;
  if (leg.toe != nullptr) {
    Vec3 toePos;
    leg.toe->getWorldPosition(toePos);
    characterRoot_->worldToLocal(toePos);
    // Difference in the root's local space, back to meters: only the root's rotation is applied to it when
    // used, so the root's scale must be removed.
    Vec3 rootScale;
    characterRoot_->getWorldScale(rootScale);
    restToeOffsetLocal.subVectors(toePos, restAnkleLocal).multiply(rootScale).setY(0);
  }

  Quat rootQ;
  characterRoot_->getWorldQuaternion(rootQ);
  Quat footQ;
  leg.foot->getWorldQuaternion(footQ);
  Quat invRootQ = rootQ;
  invRootQ.invert();
  restFootRelRotation.copy(invRootQ.multiply(footQ));
}

Vec3 FootPlacement::restAnklePosition(Vec3& out) {
  characterRoot_->updateWorldMatrix(true, false);
  return characterRoot_->localToWorld(out.copy(restAnkleLocal));
}

const FootGroundState& FootPlacement::update(const Vec3& desiredAnkle, double yawOffset, double extraDepth) {
  const double maxDistance = config.castHeight + config.castDepth + extraDepth;
  characterRoot_->getWorldQuaternion(qRoot);
  if (yawOffset != 0) qRoot.premultiply(qYaw.setFromAxisAngle(kUp, yawOffset));

  // --- Raycast under the heel ---
  state.rayOrigin.copy(desiredAnkle);
  state.rayOrigin.y += config.castHeight;
  state.rayEnd.copy(state.rayOrigin);
  state.rayEnd.y -= maxDistance;
  state.grounded = detector_->castDown(state.rayOrigin, maxDistance, state.hit);

  // --- Raycast under the toes ---
  state.toeGrounded = false;
  state.usedToe = false;
  if (hasToe) {
    v.copy(restToeOffsetLocal).applyQuaternion(qRoot);
    state.toeRayOrigin.copy(state.rayOrigin).add(v);
    state.toeRayEnd.copy(state.toeRayOrigin);
    state.toeRayEnd.y -= maxDistance;
    state.toeGrounded = detector_->castDown(state.toeRayOrigin, maxDistance, state.toeHit);
  }

  if (!state.grounded) {
    tilt.identity();
    state.ankleTarget.copy(desiredAnkle);
  } else {
    const Vec3& heel = state.hit.point;
    const Vec3& nHeel = state.hit.normal;

    if (state.toeGrounded && toeAboveHeelPlane()) {
      // Tilt the foot about the heel→toes line.
      state.usedToe = true;
      soleDir.subVectors(state.toeHit.point, heel).normalize();
      n.addVectors(nHeel, state.toeHit.normal).normalize();
      n.addScaledVector(soleDir, -n.dot(soleDir)).normalize();

      // Rest frame (foot direction, up) → frame on the ground.
      v.copy(restToeOffsetLocal).applyQuaternion(qRoot).normalize();
      m0.makeBasis(v, kUp, binormal0.crossVectors(v, kUp)).transpose();
      m1.makeBasis(soleDir, n, binormal1.crossVectors(soleDir, n)).multiply(m0);
      tilt.setFromRotationMatrix(m1);
    } else {
      tilt.setFromUnitVectors(kUp, nHeel);
    }

    // Limit the maximum tilt of the foot.
    const double angle = 2 * std::acos(std::min(1.0, std::abs(tilt.w)));
    if (angle > config.maxFootTilt) tilt.slerp(kIdentity, 1 - config.maxFootTilt / angle);

    // The ankle ends up above the heel, at its height, in the foot's "up" direction.
    n.copy(kUp).applyQuaternion(tilt);
    state.ankleTarget.copy(heel).addScaledVector(n, ankleHeight);

    // Tilted, the ankle moves off the heel's ray (up to ankleHeight · sin 35°, about 5 cm), over ground that
    // was not looked at. In a crack between two rocks, with the heel on the flank of one, it ended up over the
    // other and the sole sank into it several centimeters (up to 15). It is looked at with another ray, only
    // if it moved away (on flat ground, no): if that ground is above the sole (the plane through the heel with
    // that normal), the foot rises to rest on it, with the heel in the air.
    const double dx = state.ankleTarget.x - heel.x;
    const double dz = state.ankleTarget.z - heel.z;
    const double shift = kAnkleProbeShift * ankleHeight;
    if (dx * dx + dz * dz > shift * shift) {
      ankleRayOrigin.set(state.ankleTarget.x, state.rayOrigin.y, state.ankleTarget.z);
      if (detector_->castDown(ankleRayOrigin, maxDistance, ankleHit)) {
        state.ankleTarget.y += belowSole(ankleHit.point);
      }
    }
  }

  // foot rotation = ground tilt · character orientation · foot at rest
  state.footRotation.copy(tilt).multiply(qRoot).multiply(restFootRelRotation);

  return state;
}

double FootPlacement::belowSole(const Vec3& p) {
  const Vec3& heel = state.hit.point;
  const Vec3& nRef = n;
  const double soleY = heel.y - (nRef.x * (p.x - heel.x) + nRef.z * (p.z - heel.z)) / nRef.y;
  return std::max(0.0, p.y - soleY);
}

bool FootPlacement::toeAboveHeelPlane() {
  const GroundHit& hit = state.hit;
  const GroundHit& toeHit = state.toeHit;
  const Vec3& nRef = hit.normal;
  if (nRef.y < 1e-6) return true;
  const Vec3& p = toeHit.point;
  const double predictedY = hit.point.y - (nRef.x * (p.x - hit.point.x) + nRef.z * (p.z - hit.point.z)) / nRef.y;
  return p.y > predictedY + config.toeTolerance;
}

}  // namespace loco
