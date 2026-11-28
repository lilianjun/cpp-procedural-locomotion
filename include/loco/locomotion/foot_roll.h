// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/FootRoll.ts.
#pragma once

#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/node.h"

namespace loco {

enum class RollAbout { kHeel, kToe };

/**
 * Rolling the foot over the heel or over the toes.
 *
 * It is calibrated in the rest pose (foot flat on the ground) and stores, in the foot's space (rotation
 * only, no scale):
 *  - heel contact point (under the ankle),
 *  - toe contact point (under the toes),
 *  - toe joint (the base of the `toe` bone): the heel rises about it, as in a real foot (the toes stay on
 *    the ground and bend, see `bendToe`),
 *  - lateral axis the foot pivots about.
 *
 * Positive angle = the toes go down / the heel goes up.
 */
class FootRoll {
 public:
  FootRoll(const LegBones& leg, Node* characterRoot);

  /**
   * Bends the toes `angle` rad upwards relative to the foot (from their rest pose): with the heel raised
   * `angle` about its joint, the toes stay on the ground instead of digging into it.
   * Must be called after posing the foot (IK), every frame (0 = rest).
   */
  void bendToe(double angle);

  /**
   * Rotates the pose of the foot (ankle + world rotation) by an angle about a contact point, which stays
   * fixed. Modifies `position` and `rotation`.
   */
  void roll(Vec3& position, Quat& rotation, RollAbout about, double angle);

  /** Heel contact point, relative to the ankle, in foot space. */
  Vec3 heelLocal;
  /** Toe contact point, relative to the ankle, in foot space. */
  Vec3 toeLocal;
  /** Pivot axis (unit), in foot space. */
  Vec3 axisLocal;
  /**
   * Point the heel rises about, relative to the ankle, in foot space: the toe joint if the rig has `toe`
   * (otherwise, the toe contact point).
   */
  Vec3 ballLocal;

 private:
  /** Toe bone (if it is a direct child of the foot), its rest rotation and the lateral axis in its space. */
  Bone* toe = nullptr;
  Quat toeRest;
  Vec3 toeAxis;
  Quat qToe;

  Vec3 pivot, axis;
  Quat q;
};

}  // namespace loco
