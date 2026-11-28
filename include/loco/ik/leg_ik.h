// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/ik/LegIK.ts.
#pragma once

#include <optional>

#include "loco/ik/two_bone_ik.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

/**
 * IK for one leg of the HumanRig (thigh → shin → foot).
 *
 * - Stores the rest pose: each solve starts from the same state (deterministic result, no error
 *   accumulation between frames).
 * - Computes once the knee's hinge axis (in the thigh's local space) from the rest pose and the
 *   character's "forward" direction. That way the knee always bends like a hinge and, if the pole moves to
 *   one side, it is the whole thigh that rotates.
 */
class LegIK {
 public:
  /**
   * @param leg      Bones of the leg, in their rest pose.
   * @param forward  "Forward" direction of the character in world space (where the knees bend towards).
   */
  LegIK(const LegBones& leg, const Vec3& forward);

  /** Returns the leg to the pose it had when the LegIK was created. */
  void resetToRest();

  /**
   * Places the ankle at `target` with the knee oriented towards `pole` (both in world space).
   * If `footRotation` (world) is given, the foot takes that orientation; otherwise it keeps its rest one.
   */
  TwoBoneIKResult solve(const Vec3& target, const Vec3& pole,
                        const std::optional<Quat>& footRotation = std::nullopt);

  LegBones leg;

 private:
  TwoBoneIK solver;
  Quat restThigh, restShin, restFoot;
  Vec3 hingeAxis;
};

}  // namespace loco
