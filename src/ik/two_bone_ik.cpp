// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/ik/TwoBoneIK.ts.
#include "loco/ik/two_bone_ik.h"

#include <cmath>

#include "loco/core/pose.h"

namespace loco {
namespace {

constexpr double kEps = 1e-8;

/**
 * Leaves in `v` its component perpendicular to `axis` (unit), normalized.
 * If `v` is almost parallel to `axis`, uses `fallback`; if that is too, any perpendicular.
 */
Vec3& perpendicularTo(const Vec3& axis, Vec3& v, const Vec3& fallback) {
  v.addScaledVector(axis, -v.dot(axis));
  if (v.lengthSq() > kEps) return v.normalize();

  v.copy(fallback).addScaledVector(axis, -fallback.dot(axis));
  if (v.lengthSq() > kEps) return v.normalize();

  v.set(1, 0, 0);
  if (std::abs(axis.x) > 0.9) v.set(0, 1, 0);
  return v.addScaledVector(axis, -v.dot(axis)).normalize();
}

/** Leaves `v` perpendicular to `axis` (unit) and normalized. */
void orthonormalize(Vec3& v, const Vec3& axis) {
  v.addScaledVector(axis, -v.dot(axis));
  if (v.lengthSq() < kEps) perpendicularTo(axis, v.set(0, 0, 0), Vec3(0, 0, 1));
  else v.normalize();
}

}  // namespace

TwoBoneIKResult TwoBoneIK::solve(const TwoBoneIKInput& input) {
  Bone* rootBone = input.rootBone;
  Bone* middleBone = input.middleBone;
  Bone* endBone = input.endBone;
  const Vec3& target = input.target;
  const Vec3& poleTarget = input.poleTarget;
  const bool preserveEnd = input.preserveEndRotation.value_or(true);

  // Only the chain: its ancestors and root → middle → end (what hangs, at the end).
  rootBone->updateWorldMatrix(true, false);
  updateDown(rootBone, middleBone);
  updateDown(middleBone, endBone);
  worldPosition(rootBone, a);
  worldPosition(middleBone, b);
  worldPosition(endBone, c);
  if (preserveEnd) worldQuaternion(endBone, qEnd);

  const double lenAB = a.distanceTo(b);
  const double lenBC = b.distanceTo(c);
  const double maxReach = lenAB + lenBC;
  const double minReach = std::abs(lenAB - lenBC);

  // --- 1. Desired geometry -------------------------------------------
  dir.subVectors(target, a);
  const double dist = dir.length();
  const bool reachable = dist <= maxReach && dist >= minReach;

  if (dist > kEps) dir.divideScalar(dist);
  else dir.subVectors(c, a).normalize();  // target at the hip: keep the current direction

  // Avoid a 100% straight chain (the hinge would be undefined).
  const double d = clamp(dist, minReach + maxReach * 1e-4, maxReach * (1 - 1e-4));

  // Pole direction, perpendicular to the hip→target line.
  perpendicularTo(dir, poleDir.subVectors(poleTarget, a), v1.subVectors(b, a));

  const double cosA = clamp((lenAB * lenAB + d * d - lenBC * lenBC) / (2 * lenAB * d), -1, 1);
  const double sinA = std::sqrt(1 - cosA * cosA);
  bDesired.copy(a).addScaledVector(dir, lenAB * cosA).addScaledVector(poleDir, lenAB * sinA);
  cDesired.copy(a).addScaledVector(dir, d);

  // --- 2. Root bone: align current frame → desired frame -------------
  // Frame = (bone direction, hinge axis, binormal).
  // Hinge axis = perpendicular to the hip–foot–pole plane.
  curDir.subVectors(b, a).normalize();
  worldQuaternion(rootBone, qWorld);
  if (input.hingeAxis.has_value()) {
    curHinge.copy(*input.hingeAxis).applyQuaternion(qWorld);
  } else {
    v1.subVectors(c, a);
    if (v1.lengthSq() < kEps) v1.copy(curDir);
    v1.normalize();
    perpendicularTo(v1, v2.subVectors(poleTarget, a), curDir);
    curHinge.crossVectors(v1, v2);
  }
  orthonormalize(curHinge, curDir);
  curBinormal.crossVectors(curDir, curHinge);

  newDir.subVectors(bDesired, a).normalize();
  newHinge.crossVectors(dir, poleDir).normalize();
  newBinormal.crossVectors(newDir, newHinge);

  m0.makeBasis(curDir, curHinge, curBinormal).transpose();  // inverse (orthonormal)
  m1.makeBasis(newDir, newHinge, newBinormal).multiply(m0);
  q.setFromRotationMatrix(m1);

  setWorldQuaternionNode(rootBone, qWorld.premultiply(q));
  updateDown(rootBone, middleBone);
  updateDown(middleBone, endBone);

  // --- 3. Middle bone: bring the end to the target --------------------
  worldPosition(middleBone, b);
  worldPosition(endBone, c);
  v1.subVectors(c, b).normalize();
  v2.subVectors(cDesired, b).normalize();
  q.setFromUnitVectors(v1, v2);

  worldQuaternion(middleBone, qWorld);
  setWorldQuaternionNode(middleBone, qWorld.premultiply(q));
  updateDown(middleBone, endBone);

  // --- 4. End: keep its world orientation ------------------------------
  if (preserveEnd) setWorldQuaternionNode(endBone, qEnd);
  updateSubtree(endBone);

  worldPosition(endBone, c);
  return {reachable, c.distanceTo(target)};
}

}  // namespace loco
