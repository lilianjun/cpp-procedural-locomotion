// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/LocomotionDebug.ts.
#pragma once

#include <array>
#include <cstdint>

#include "loco/body/body_controller.h"
#include "loco/debug/debug_draw.h"
#include "loco/locomotion/foot_target.h"
#include "loco/locomotion/footstep_planner.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

inline constexpr std::uint32_t kLocomotionDebugLeftColor = 0x4fc3f7;
inline constexpr std::uint32_t kLocomotionDebugRightColor = 0xffb74d;
inline constexpr std::uint32_t kLocomotionDebugVelocityColor = 0x66ff66;
inline constexpr std::uint32_t kLocomotionDebugComColor = 0xffffff;
inline constexpr std::uint32_t kLocomotionDebugSupportColor = 0xe040fb;
/** Samples of the swing arc (TS `ARC_SAMPLES`): 16 segments per swinging foot. */
inline constexpr int kLocomotionDebugArcSamples = 16;

/**
 * The exact fields of `LocomotionController` that `LocomotionDebug` reads in
 * TS. `LocomotionController` itself is not ported yet; this projection lets
 * the debug helper work (and be tested) now, and the controller can fill it
 * in one line once it exists (its `feet`, `body.state`, `velocity` and
 * `planner` are exactly these members).
 */
struct LocomotionDebugSource {
  std::array<FootTarget, 2>& feet;  // indexed by sideIndex(side)
  BodyState& bodyState;             // controller.body.state
  const Vec3& velocity;             // controller.velocity
  FootstepPlanner& planner;         // controller.planner
};

/**
 * Shows the locomotion:
 *  - ring: neutral (home) position of each foot
 *  - octahedron: landing point of the current step
 *  - line: swing trajectory
 *  - green arrow: velocity of the body
 *  - white sphere: projection of the center of mass on the ground
 *  - magenta diamond: center of support (feet weighted by their load)
 *
 * Draw layout of `draw` (rebuilt by every `update()`):
 *  - rings[0..1]: home positions, left then right (inner 0.04, outer 0.055,
 *    side color).
 *  - points[0..1]: landing octahedra (size 0.035, side color), left then
 *    right; visible iff the foot is swinging or the body is airborne.
 *  - points[2]: CoM sphere (size 0.025, white) at (com.x, position.y + 0.01,
 *    com.z).
 *  - points[3]: support-center octahedron (size 0.03, magenta) at
 *    supportCenter + 0.01 in y.
 *  - lines: for each swinging foot (left first), the 16 arc segments from
 *    `evaluateSwing` at t = i/16; last line is the CoM vertical
 *    (com -> its ground projection).
 *  - arrows[0]: velocity arrow (green, head 0.08/0.05), visible iff
 *    speed > 1e-3; length 0.3 + speed * 0.5, from the midpoint of the two
 *    home positions, in the direction of the velocity.
 */
class LocomotionDebug {
 public:
  explicit LocomotionDebug(const LocomotionDebugSource& source) : source_(source) { update(); }

  void update();

  // Mirrors TS `set visible(value)` (group.visible).
  bool visible = true;
  DebugDraw draw;

 private:
  const LocomotionDebugSource& source_;
};

}  // namespace loco
