// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/FootstepPlanner.ts.
#pragma once

#include <array>
#include <functional>
#include <optional>

#include "loco/locomotion/foot_target.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/foot_placement.h"

namespace loco {

struct SettleErrorResult {
  double distance = 0;
  double angle = 0;
};

/**
 * Decides WHERE each foot lands:
 *  - neutral ("home") position of each foot: under the hip (at the height of the ankle at rest);
 *  - landing point of a step, placed on the terrain with FootPlacement.
 *
 * WHEN is decided by the GaitController.
 */
class FootstepPlanner {
 public:
  /**
   * `forward`: direction (world, horizontal) the model faces at rest. With it, the neutral position of the
   * ankles ends up `ankleBack` behind the hips in the direction of travel, even if in the rest pose the feet
   * are forward or back (with the feet far back, when running the trailing leg can't reach and the hips
   * sink). Without it, the rest one.
   */
  FootstepPlanner(HumanRig& rig, std::array<FootPlacement*, 2> placements, const LocomotionConfig& config,
                  const std::optional<Vec3>& forward = std::nullopt);

  /**
   * How much higher than at rest the hips are when standing (m, world, ≥ 0). With the feet in their
   * neutral position (at hip width, not at that of the rest pose), the legs can end up more vertical than at
   * rest: many rigs in A-pose have their legs apart or the feet a little back. At the rest height they would
   * have leg to spare and the knees would bend too much; at this height they recover the extension they had
   * at rest.
   */
  double standHeight();

  /**
   * Applies `config.stepWidth` and `config.ankleBack` to the neutral positions if they changed. With
   * `stepWidth` null, the feet go at a fraction (`kNaturalStepWidth`) of the rig's hip width (not that of
   * its rest pose: many rigs are in A-pose with their legs apart). It is called every update, so they can
   * be changed at runtime.
   */
  void syncStepWidth();

  /**
   * Neutral position of the ankle (world). The height is the rest height; FootPlacement decides the ground.
   */
  Vec3 homePosition(Side side, Vec3& out);

  /** Horizontal distance between the foot and its neutral position. */
  double homeError(const FootTarget& foot);

  /**
   * Difference between the planted pose of the foot (where it rests, without the heel/toe roll of the
   * current step) and where it would rest if it took a step to its neutral position right now (including
   * the adaptation to the terrain): horizontal offset (m, world: from the neutral spot to the foot) and
   * difference in orientation (rad).
   * Used to know whether a foot is already "settled" when stopping. Does a raycast. `adjust` can change
   * that pose (e.g. onto a tread of some stairs).
   */
  SettleErrorResult settleError(const FootTarget& foot, Vec3& outOffset,
                                const std::function<void(Vec3&, Quat&)>& adjust = nullptr);

  /**
   * Where the foot will land:
   *   current neutral position, rotated `yaw` rad about the root (expected turn)
   *   + how far the body will move until landing (`bodyDisplacement`)
   *   + `lead` meters in the direction of motion (`direction`, can be zero)
   * and placed on the ground with FootPlacement, oriented with `footYaw` (by default, that same turn).
   */
  void planLanding(Side side, const Vec3& bodyDisplacement, const Vec3& direction, double lead,
                   Vec3& outPosition, Quat& outRotation, double yaw = 0,
                   std::optional<double> footYaw = std::nullopt);

  /**
   * Places the foot on the ground under `desired` (world ankle), oriented with `footYaw`. If the ray of the foot
   * (`footProbeDepth`) doesn't reach it, it looks for it further down (`groundProbeDepth`): going down a slope with a
   * long step, the ground where it lands is lower than that, and the foot stayed planted in the air, with the knee at
   * up to 170° while the body went on down.
   */
  void placeLanding(Side side, const Vec3& desired, double footYaw, Vec3& outPosition, Quat& outRotation);

  /** Foot placement of a side: its last query of the ground and the height of its ankle. */
  FootPlacement& placement(Side side);
  const FootPlacement& placement(Side side) const;

  /** Lateral distance between the neutral feet with `config.stepWidth` (m, world). */
  double naturalStepWidth();

  const LocomotionConfig& config;
  /** placeLanding looks for the ground further down if the ray of the foot doesn't reach it (not in the air: jumping). */
  bool deepLanding = true;
  /**
   * Lateral distance between the feet to use instead of `config.stepWidth` (m, world; null = the config's),
   * e.g. on a narrow path. Applied by `syncStepWidth`.
   */
  std::optional<double> widthOverride;
  /** Added to every landing (world, m), e.g. to put the steps along the middle of a narrow path. */
  Vec3 landingShift;
  /** Whether the last landing placed for each foot (see `placeLanding`) found ground under it. */
  std::array<bool, 2> landingGrounded{true, true};

 private:
  /**
   * Rise of the hips (root local space) at which that leg, with the foot in its neutral position, has its
   * rest extension.
   */
  double standLift(Side side);

  /** Adjusts the lateral distance between the neutral feet. */
  void applyStepWidth(double width);

  HumanRig& rig_;
  std::array<FootPlacement*, 2> placements_;
  /** Ankles at rest, in the space of the character's root. */
  std::array<Vec3, 2> homeLocal_;
  Vec3 tmp, tmp2;
  Vec3 zero;
  Vec3 rootWorld;
  Vec3 settleTarget;
  Quat settleRotation;
  /** Neutral positions of the rig at rest (root local space). */
  std::array<Vec3, 2> restHomeLocal_;
  std::optional<double> appliedStepWidth_;
  bool stepWidthApplied_ = false;
  /** Hip width of the rig (root local space): default distance between the feet. */
  double hipWidthLocal_ = 0;
  /** Thighs (hip joint) at rest, in root local space. */
  std::array<Vec3, 2> thighLocal_;
  /** Hip → ankle distance at rest (root local space): the extension of the leg at rest. */
  std::array<double, 2> restReachLocal_{0, 0};
  /** See `standHeight` (root local space). */
  double standLiftLocal_ = 0;
  /** Forward direction of the model at rest (root local space), if known. */
  std::optional<Vec3> forwardLocal_;
  std::optional<double> appliedAnkleBack_;
};

}  // namespace loco
