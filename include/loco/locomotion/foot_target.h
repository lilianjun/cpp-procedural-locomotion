// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/FootTarget.ts.
#pragma once

#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// State of a foot in the locomotion (decided by the GaitController):
//   PLANT:   has just landed
//   PLANTED: on the ground
//   LIFT:    at the end of the stance, about to take off
//   SWING:   in the air
enum class FootPhase { kPlant, kPlanted, kLift, kSwing };

struct SwingState {
  Vec3 start;
  Vec3 end;
  Quat startRotation;
  Quat endRotation;
  // Planted pose (flat foot) where the foot will be at the end of PLANT.
  Vec3 landing;
  Quat landingRotation;
  // Velocity of the ankle at toe-off, in meters per unit of `t`.
  Vec3 startTangent;
  // Progress of the swing, 0 -> 1.
  double t = 0;
  // Height of the arc for this step (m).
  double height = 0;
  // Angle at which it lands on the heel (rad). Negative: lands on the ball
  // of the foot with the heel raised that much.
  double heelStrike = 0;
  // Horizontal deviation of the path at mid-swing (m, world).
  Vec3 detour;
  // Change of landing point mid-swing (see evaluateSwing).
  double retargetFrom = 1;
  Vec3 previousEnd;
  Quat previousEndRotation;
  // Going down a step of some stairs: fraction of the swing during which the
  // foot moves forward at the height of the tread it leaves. 0 = not going
  // down a step.
  double dropDelay = 0;
};

// Where a foot is (or where it is going). All in world space; the position is
// that of the ankle.
struct FootTarget {
  Side side = Side::kLeft;
  FootPhase phase = FootPhase::kPlanted;
  // Current pose of the ankle (the one IK uses).
  Vec3 position;
  Quat rotation;
  // Pose of the flat foot at its last stance (basis for LIFT / PLANT).
  Vec3 planted;
  Quat plantedRotation;
  SwingState swing;
  // Steps completed by this foot.
  int steps = 0;
};

FootTarget createFootTarget(Side side);

// Procedural swing trajectory. `walk` (0-1) blends the walking shape (1)
// with the running one (0).
void evaluateSwing(const SwingState& swing, double t, double height, Vec3& outPosition, Quat& outRotation,
                   double walk = 1, double pace = 0);

// End of the swing as the foot is following it at `t`.
Vec3 effectiveSwingEnd(const SwingState& swing, double t, Vec3& out);

// Shape of the swing arc (0 -> 1 -> 0).
double swingArc(double t, double walk = 1);

}  // namespace loco
