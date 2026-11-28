// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/FootPlacement.ts.
#pragma once

#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/node.h"
#include "loco/terrain/ground_detector.h"

namespace loco {

struct FootPlacementConfig {
  /** Height above the desired ankle position from which the ray is cast (m). */
  double castHeight = 0.5;
  /** Distance the ray goes below the desired position (m). */
  double castDepth = 0.6;
  /** Maximum tilt of the foot relative to the vertical (rad). */
  double maxFootTilt = (35.0 * kPi) / 180.0;
  /** How far the ground under the toes must be above the plane of the heel to tilt the foot (m). */
  double toeTolerance = 0.002;
};

inline const FootPlacementConfig& defaultFootPlacementConfig() {
  static const FootPlacementConfig kDefault;
  return kDefault;
}

/** State of a foot after querying the ground. All in world space. */
struct FootGroundState {
  /** There is ground under the heel (ankle). */
  bool grounded = false;
  GroundHit hit;
  Vec3 rayOrigin;
  Vec3 rayEnd;
  /** Raycast under the toes (only if the rig has `toe`). */
  bool toeGrounded = false;
  GroundHit toeHit;
  Vec3 toeRayOrigin;
  Vec3 toeRayEnd;
  /** The ground under the toes was higher than the plane of the heel and was used to tilt the foot. */
  bool usedToe = false;
  /** Where the ankle must end up (target for IK). */
  Vec3 ankleTarget;
  /** World rotation of the foot, resting on the ground. */
  Quat footRotation;
};

/**
 * Places a foot on the terrain:
 *   desired ankle position → raycast under the heel (+ under the toes)
 *   → ground point + normal → ankle target + foot rotation.
 *
 * Orientation of the foot:
 *  - By default, the normal of the ground under the heel.
 *  - If the ground under the toes is higher than that plane (bump, step), the foot tilts about the
 *    heel→toes line so as not to go through it.
 *  - If it is lower (edge of a step), the foot stays resting on the heel and the toes stay in the air.
 *
 * If the foot is tilted, the ankle moves off the heel's ray: the ground under it is looked at too (one more raycast,
 * only then), and if it is above the sole the foot rises to rest on it, with the heel in the air.
 *
 * It is calibrated in the rest pose, with the character standing on its origin:
 *  - height of the ankle above the ground,
 *  - position of the toes relative to the ankle,
 *  - rotation of the foot relative to the character's root.
 */
class FootPlacement {
 public:
  FootPlacement(GroundDetector* detector, Node* characterRoot, const LegBones& leg,
                const FootPlacementConfig& config = defaultFootPlacementConfig());

  /** Position of the ankle at rest, following the character's root (world). */
  Vec3 restAnklePosition(Vec3& out);

  /**
   * Looks for the ground under `desiredAnkle` (world) and computes the target and rotation of the foot.
   * `yawOffset` (rad, about the vertical axis) orients the foot as if the character had already turned by
   * that angle (useful to plan a step during a turn).
   */
  const FootGroundState& update(const Vec3& desiredAnkle, double yawOffset = 0, double extraDepth = 0);

  LegBones leg;
  FootPlacementConfig config;
  FootGroundState state;

  /** Height of the ankle above the sole at rest (m). */
  double ankleHeight = 0;

 private:
  GroundDetector* detector_;
  Node* characterRoot_;
  Vec3 restAnkleLocal;
  /** Ankle→toes vector at rest, horizontal, in root space. */
  Vec3 restToeOffsetLocal;
  bool hasToe = false;
  Vec3 soleDir;
  Vec3 v, n;
  Mat4 m0, m1;
  Quat restFootRelRotation, tilt, qRoot, qYaw;
  Vec3 binormal0, binormal1, ankleRayOrigin;
  GroundHit ankleHit;

  /**
   * How far `p` (a point of the ground under the foot) is above the plane of the sole: the one through the heel's hit
   * with the normal `n` of the placed foot (m, 0 if it is below).
   */
  double belowSole(const Vec3& p);
  /** Is the ground under the toes above the plane of the ground under the heel? */
  bool toeAboveHeelPlane();
};

}  // namespace loco
