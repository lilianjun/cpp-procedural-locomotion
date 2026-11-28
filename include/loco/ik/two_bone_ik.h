// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/ik/TwoBoneIK.ts.
#pragma once

#include <optional>

#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/node.h"

namespace loco {

struct TwoBoneIKInput {
  /** First bone of the chain (thigh). */
  Bone* rootBone = nullptr;
  /** Middle bone (shin). Must be a direct child of rootBone. */
  Bone* middleBone = nullptr;
  /** End bone (foot). Must be a direct child of middleBone. */
  Bone* endBone = nullptr;
  /** Target position of the endBone, in world space. */
  Vec3 target;
  /** Point the middle joint (knee) must aim at, in world space. */
  Vec3 poleTarget;
  /** Keep the world orientation of the endBone (default: true). */
  std::optional<bool> preserveEndRotation;
  /**
   * Hinge axis of the middle joint, in rootBone's local space (perpendicular to the plane the knee bends
   * in). If given, the root bone rotates as a whole to orient the knee towards the pole and the knee always
   * bends about that axis. Otherwise it is derived from the current pole.
   */
  std::optional<Vec3> hingeAxis;
};

struct TwoBoneIKResult {
  /** The target is within the reach of the chain. */
  bool reachable = false;
  /** Final distance between the endBone and the target (world units). */
  double error = 0;
};

/**
 * Analytic IK solver for two-bone chains (hip-knee-foot, shoulder-elbow-hand).
 *
 * Steps:
 *  1. The law of cosines gives where the middle joint (knee) and the end (foot) must end up, in the
 *     hip–target–pole plane.
 *  2. The root bone is rotated by aligning its "frame" (bone direction + hinge axis) with the desired
 *     frame, so that the knee doesn't twist.
 *  3. The middle bone is rotated so that the end lands on the target.
 *  4. Optionally, the world orientation of the end is restored.
 *
 * Everything is computed in world space and converted to local using the parent's world rotation, so it
 * works with any hierarchy (including rotated or uniformly scaled parents).
 * Limitation: it doesn't support non-uniform scales in the hierarchy.
 */
class TwoBoneIK {
 public:
  TwoBoneIKResult solve(const TwoBoneIKInput& input);

 private:
  // Reusable vectors and quaternions (no allocations per frame).
  Vec3 a, b, c;
  Vec3 dir, poleDir, bDesired, cDesired;
  Vec3 curDir, curHinge, curBinormal, newDir, newHinge, newBinormal;
  Vec3 v1, v2;
  Mat4 m0, m1;
  Quat q, qWorld, qEnd;
};

}  // namespace loco
