// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/JumpProfile.ts.
#pragma once

#include <optional>

#include "loco/locomotion/locomotion_config.h"

namespace loco {

// What a jump is asked to do. Both optional: without them, `jumpSpeed` up,
// keeping the speed it has.
struct JumpIntent {
  // Horizontal distance from take-off to landing (m).
  std::optional<double> distance;
  // How high the body rises at the top, above take-off (m).
  std::optional<double> height;
};

// What the profile of a jump is computed from.
struct JumpProfileInput {
  // Horizontal speed when the jump is asked for (m/s).
  double speed = 0;
  std::optional<JumpIntent> intent;
  // Height of the landing relative to take-off (m; negative = lower,
  // jumping down).
  std::optional<double> rise;
  // Taking off from standing, with both feet (by default, below
  // standingSpeed).
  std::optional<bool> standing;
  // From one foot to the other across a gap (see
  // LocomotionController.leapFrom): its legs and arms in the air are its
  // own, and the flight keeps the reference curves (tuck at once, landing
  // prepared at the end).
  bool stride = false;
};

// Profile of a jump: its physics (take-off velocity, flight) and, from them,
// every pose and timing parameter of the jump. `jumpSpeed`, `jumpCrouch`,
// `jumpTuck`, `jumpLandingPrep`, `jumpToeOff` and `landingTime` are those of
// the reference jump (straight up at `jumpSpeed`, landing at the same
// height, `effort` 1): the others scale from them.
struct JumpProfile {
  // Horizontal speed when it was asked for (m/s).
  double approach = 0;
  // Take-off velocity: horizontal and vertical (m/s).
  double vx = 0;
  double vy = 0;
  // Time in the air (s), horizontal distance (m), rise of the body at the
  // top (m) and of the landing (m).
  double flight = 0;
  double distance = 0;
  double height = 0;
  double rise = 0;
  // Falling speed on landing (m/s).
  double impact = 0;
  // False if the intent asked for more than the character can do (then it
  // does what it can).
  bool reachable = true;
  // Effort: the velocity the legs give it (vertical, and horizontal beyond
  // the speed it had, which costs less: JUMP_FORWARD_COST), x jumpSpeed.
  // 1 = the reference jump; at most JUMP_MAX_EFFORT.
  double effort = 0;
  // From standing, with both feet (see the take-off below); if not, in
  // stride (the reference curves, for now).
  bool standing = false;
  // From one foot to the other across a gap (see JumpProfileInput.stride).
  bool stride = false;
  // Preparation: how far the hips sink (m) and how long it takes (s): from
  // standing, going down (`descentTime`) and pushing up (`pushTime`,
  // accelerating evenly to `vy`). How far the arms go back (degrees).
  double crouch = 0;
  double takeoffTime = 0;
  double descentTime = 0;
  double pushTime = 0;
  double armBack = 0;
  // From standing: how far the arms go forward and up at take-off (degrees;
  // overhead jumping up, ~90° jumping far).
  double armUp = 0;
  // Lean of the trunk at the bottom of the preparation (rad) and, from
  // standing, at take-off (jumping far, it stays forward). Heel raise at
  // take-off (degrees).
  double lean = 0;
  double leanTakeoff = 0;
  double toeOff = 0;
  // In the air: how far the arms go forward (degrees; from standing, where
  // they come down to) and in how long (s).
  double armForward = 0;
  double armAirTime = 0;
  // In the air: how much the feet tuck (m); they stay extended for
  // `tuckDelay` s and are tucked at `tuckTime` s (near the top); the legs
  // extend towards the landing in the last `landingPrep` s.
  double tuck = 0;
  double tuckDelay = 0;
  double tuckTime = 0;
  double landingPrep = 0;
  // In the air: the trunk leans forward this much by the landing (rad) and
  // the head looks down this much (rad).
  double airLean = 0;
  double gaze = 0;
  // Landing: how far the arms go forward (degrees) and how long the
  // cushioning lasts (s).
  double armLanding = 0;
  double landingTime = 0;
  // Landing: how far the hips have already gone down when touching the
  // ground (m: the knees arrive bent), how much the arms open to the sides
  // (degrees) and on what part of the foot it lands (rad; + heel first, toes
  // raised, jumping far; - ball first, heel raised, jumping up; 0 in stride:
  // the gait's).
  double preflex = 0;
  double armSpread = 0;
  double landingRoll = 0;
};

// Most effort of a jump (x that of the reference jump, `jumpSpeed` straight
// up).
inline constexpr double JUMP_MAX_EFFORT = 1.25;
// Horizontal speed costs this share of the vertical one: the legs push
// forward more easily than up (a standing long jump of ~2 m, at ~4.6 m/s
// forward and ~2.1 up, is an effort of ~1.1).
inline constexpr double JUMP_FORWARD_COST = 0.6;

// Speed below which a jump starts from standing (m/s; see STANDING_SHARE).
double standingSpeed(const LocomotionConfig& config);

// How long the cushioning lasts landing at `impact` m/s (s): longer the
// harder it lands.
double landingTimeFor(const LocomotionConfig& config, double impact);

// Profile of a jump (see JumpProfile): from the speed it has, what is asked
// of it and the height of the landing. The physics is ballistic; the pose
// and timing parameters are named, monotonic curves of the effort and of the
// flight, equal to the configuration's in the reference jump. Pure: it
// doesn't change anything.
JumpProfile computeJumpProfile(const LocomotionConfig& config, const JumpProfileInput& input);

}  // namespace loco
