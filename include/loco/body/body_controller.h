// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/BodyController.ts.
#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <limits>

#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/ground_detector.h"

namespace loco {

// State of the body, in world space.
// It is the starting point for future phases (center of mass, balance,
// momentum...).
struct BodyState {
  // Position of the character's root (on the ground).
  Vec3 position;
  // Current horizontal velocity (m/s).
  Vec3 velocity;
  // Magnitude of the velocity (m/s).
  double speed = 0;
  // Acceleration in the direction of travel (m/s², smoothed).
  double acceleration = 0;
  // Horizontal direction the body faces (unit): the orientation of the root.
  // It is the direction of travel, except while it goes sideways
  // (`facingOffset`, along a ledge with its back to the wall).
  Vec3 forward;
  // Horizontal direction of travel (unit): `forward` turned back by
  // `facingOffset`.
  Vec3 travel;
  // Current heading of travel relative to the initial orientation (rad,
  // positive = turning left).
  double heading = 0;
  // Turn rate of the heading of travel (rad/s).
  double angularVelocity = 0;
  // How far the body faces from its direction of travel (rad, positive =
  // left): 0 walking; ±π/2 going sideways along a ledge. The root is turned
  // `heading + facingOffset`.
  double facingOffset = 0;
  // Turn rate of the root (rad/s): that of the heading plus that of
  // `facingOffset`.
  double turnRate = 0;
  // There is ground under the root.
  bool grounded = true;
  // Height of the ground under the root (m, world).
  double groundHeight = 0;
  // Vertical component of the normal of the ground under the root (1: flat; a
  // stair tread is).
  double groundUp = 1;
  // In the air (jump): the height follows gravity.
  bool airborne = false;
  // Vertical velocity in the air (m/s, positive = up).
  double verticalVelocity = 0;
  // Falling speed in the frame in which it lands (m/s); 0 the rest of the
  // time.
  double landingSpeed = 0;
  // In the frame in which it lands: time elapsed since contact (s); 0
  // otherwise.
  double timeSinceLanding = 0;
  // Fraction of the weight on each foot (sums to 1), indexed by sideIndex().
  std::array<double, 2> supportWeights{{0.5, 0.5}};
  // Center of support: average of the contact points of the feet, weighted
  // by their load.
  Vec3 supportCenter;
  // Horizontal offset of the body (hips) relative to the root, towards the
  // support.
  Vec3 shift;
  // Estimated center of mass (for now, the position of the hips).
  Vec3 com;
};

// Equivalent angle in (-PI, PI].
double wrapAngle(double a);

// Motion of the body (kinematic version):
//  - speed that accelerates/brakes towards the desired one,
//  - heading that turns towards the desired one with limited angular velocity
//    and acceleration,
//  - advance of the root in the character's direction,
//  - height of the root that smoothly follows the ground, without crossing a
//    riser higher than `maxStepUp` or a drop deeper than `maxStepDown` (it
//    stops there; StairPlanner makes it brake before),
//  - prediction of the future advance (to plan the steps),
//  - weight distribution between the feet and lateral shift of the body
//    towards the supporting foot (damped spring),
//  - kinematic jump: initial vertical velocity + gravity, keeping the
//    horizontal velocity; it lands when it reaches whatever ground is below.
//    (It doesn't detect walls or ceilings: that would be a physics engine's
//    job.)
class BodyController {
 public:
  // @param root    Root of the character (the one that moves). It can hang
  //                from any parent: position and orientation are computed in
  //                world space and converted to the parent's space.
  // @param forward "Forward" direction of the character in world space, in
  //                the initial pose.
  BodyController(Node* root, const Vec3& forward, GroundDetector& detector, const LocomotionConfig& config);

  // Desired speed (m/s), between 0 and config.runSpeed.
  double targetSpeed = 0;
  // Desired heading (rad, relative to the initial orientation; positive =
  // left).
  double targetHeading = 0;
  // Additional speed limit (m/s), e.g. when crouching.
  double speedLimit = std::numeric_limits<double>::infinity();
  // Multiplier of the turn speed and turn acceleration (`turnSpeed`,
  // `turnAcceleration`), e.g. to turn around pivoting towards a destination
  // behind (set by MoveToController). 1 = the configuration.
  double turnRateScale = 1;
  // Multiplier of the braking (`deceleration`, and it shortens its
  // `speedEasing` ramp by the same amount), e.g. when braking to turn around
  // (set by MoveToController). 1 = the configuration.
  double brakeScale = 1;
  // At least this multiplier of the braking, whatever `brakeScale` says (e.g.
  // landing stuck from a long jump).
  double brakeBoost = 1;
  // Same for the acceleration (`acceleration`, and it lengthens or shortens
  // its ramp), e.g. when coming out of a turn.
  double accelerationScale = 1;
  // Height the root follows when walking, from the ground under it (world;
  // NaN if there is none) and its position: by default, that ground. Over
  // stairs, a smooth line over the treads (see StairPlanner), also where
  // there is no ground under the root (over the gap between two treads
  // without a riser).
  std::function<double(const Vec3&, double)> groundLine;
  // Moving from (`fromX`, `fromZ`), on ground at `ground`, to (`toX`, `toZ`),
  // over a change of level it can't step: the height to follow if it is a
  // gap it steps across (see `maxGapStep`), NaN if not (then it stops at the
  // edge). Set by LocomotionController.
  std::function<double(double, double, double, double, double)> gapLine;
  // Turn rate (rad/s) at the end of the last prediction (`predict`).
  double predictedAngularVelocity = 0;
  // Desired `facingOffset` (rad): the body turns towards it at `turnSpeed`,
  // without changing its direction of travel (set by LocomotionController
  // along a ledge; 0 = facing where it goes).
  double facingTarget = 0;
  // Heading of travel to follow instead of `targetHeading` (rad; NaN =
  // `targetHeading`): along a ledge, the direction of the ledge (set by
  // LocomotionController).
  double headingOverride = std::numeric_limits<double>::quiet_NaN();
  // Multiplier of `lateralShift` (1 = the configuration's; more along a
  // ledge: the weight goes to each foot).
  double shiftScale = 1;
  BodyState state;
  // Horizontal shift (world, m) added to the next advance on the ground,
  // besides the velocity, and then cleared. The guard against ledges also
  // applies to it.
  Vec3 drift;
  // If the last `update` stopped at a ledge it can't cross (see
  // `snapToGround`), the horizontal direction in which it was going (unit);
  // zero otherwise.
  Vec3 ledge;

  // Stops the body, restores the initial orientation and rests it on the
  // ground.
  void reset();

  // Moves the body by `offset` (world) without changing its motion: the root
  // (and with it the whole skeleton) and whatever the state stores in world
  // space. See `ProceduralHuman.shiftOrigin`.
  void shift(const Vec3& offset);

  // Takes off with a vertical velocity (m/s).
  void jump(double verticalVelocity, double elapsed = 0);

  // Takes off forward: in the direction of `heading` (rad, like
  // `state.heading`; facing it), at `horizontal` m/s, with a vertical
  // velocity (m/s). A jump across a gap.
  void leap(double verticalVelocity, double horizontal, double heading, double elapsed = 0);

  // Time until touching the ground under the root (s); 0 if it isn't in the
  // air. With `ground`, until coming down to that height instead (over a
  // gap, the other side: under the root there is the bottom of the gap, or
  // nothing).
  double timeToLand(double ground = std::numeric_limits<double>::quiet_NaN());

  // Advances the body by `dt` seconds.
  void update(double dt);

  // Weight distribution and lateral shift of the body towards the support.
  //
  //   center of support = Σ weight(foot) · contact point(foot) / Σ weight
  //                       (in flight, with no feet on the ground: the
  //                       position of the body)
  //   target            = lateral component of (center of support − root) ·
  //                       lateralShift
  //
  // The shift follows the target with a critically damped spring, so that
  // the sway is continuous even if the support switches feet abruptly.
  void updateWeightShift(double dt, const std::array<Vec3, 2>& contacts, const std::array<double, 2>& weights);

  // Is it turning, or does it still have turning to do? (Its heading or
  // where it faces.)
  bool isTurning() const;

  // Heading of travel it turns towards: `headingOverride`, or else
  // `targetHeading`.
  double headingTarget() const {
    return std::isnan(headingOverride) ? targetHeading : headingOverride;
  }

  // Turn the root still has to make (rad, positive = left): that of the
  // heading and that of `facingOffset`.
  double turnRemaining() const;

  // Turns the direction of travel round (half a turn) without turning the
  // body: going sideways, it then goes the other way. Only stopped (it
  // doesn't change the velocity).
  void reverseTravel();

  // Predicts the motion of the body over `duration` seconds, taking into
  // account acceleration, braking and turning: displacement (it can be a
  // curve), final velocity and how much the body will have turned (rad; its
  // heading and where it faces, `facingOffset`). Returns the turn.
  double predict(double duration, Vec3& outDisplacement, Vec3& outVelocity);

  // Distance it would travel before stopping if speed 0 were requested now,
  // with the same braking curve the body uses (including the `speedEasing`
  // smoothing and the current rate). It is computed by simulating that
  // curve, so it always matches the real motion.
  double stoppingDistance(double speed);

  double stoppingDistance() { return stoppingDistance(state.speed); }

 private:
  struct TurnStep {
    double heading = 0;
    double angularVelocity = 0;
  };
  struct FacingStep {
    double offset = 0;
    double rate = 0;
  };
  struct SpeedStep {
    double speed = 0;
    double rate = 0;
  };

  // In the air: constant horizontal advance, gravity and landing.
  void updateAirborne(double dt);

  // Direction of travel after turning `yaw` rad relative to the current one.
  // Returns `out` itself (same object), matching the TS three.js convention
  // where `out.copy(...).applyAxisAngle(...)` returns `out`: callers chain
  // `.multiplyScalar(...)` on the result and it must land in `out`.
  Vec3& dirAt(double yaw, Vec3& out);

  // One integration step of `facingOffset` towards `facingTarget`: like the
  // turn (`turnSpeed`, `turnAcceleration`), without the limit of the lateral
  // acceleration (the direction of travel doesn't change).
  FacingStep nextFacing(double offset, double rate, double dt);

  // One integration step of the turn: the desired angular velocity is
  // limited by the maximum turn speed, by the maximum lateral acceleration
  // at this speed (ω ≤ a / v: the faster it moves, the wider the curve) and
  // by what still allows braking in time; the actual angular velocity
  // approaches it with limited acceleration.
  TurnStep nextTurn(double heading, double angularVelocity, double dt, double speed);

  // Orients the root (world) according to the current heading. Only updates
  // the root's matrix: whatever hangs from it is updated once, when its
  // position is written (`writeRoot`), which always follows.
  void applyHeading();

  // Reads the world position of the root (respects it if it was moved from
  // outside).
  void readRoot();

  // Writes the working world position to the root (converted to the parent's
  // space).
  void writeRoot();

  // Speed after `dt` seconds, accelerating or braking towards the desired
  // one, and its rate of change. With `speedEasing` > 0 it follows an
  // S-curve; with 0, a constant rate.
  SpeedStep nextSpeed(double speed, double rate, double dt, double target);
  SpeedStep nextSpeed(double speed, double rate, double dt) { return nextSpeed(speed, rate, dt, cappedTargetSpeed()); }

  // Desired speed within the limits (0 … runSpeed, speedLimit), reduced
  // according to the turn it still has to make from `heading` (intended
  // direction).
  double cappedTargetSpeed(double heading) const;
  double cappedTargetSpeed() const { return cappedTargetSpeed(state.heading); }

  // Fraction of the desired speed with a remaining turn `error` (rad): 1 up
  // to 20°, 1 − turnSlowdown at 180°.
  double turnSpeedFactor(double error) const;

  // Recomputes direction, velocity and position from the root and the scalar
  // speed.
  void refreshState();

  // Brings the height of the working position towards the ground below it
  // (blend 0–1), looking for it up to `depth` m below the root
  // (groundProbeDepth by default). If the root has just moved from (`fromX`,
  // `fromZ`) onto ground higher than `maxStepUp` or lower than `maxStepDown`
  // (or with none), that is a ledge it can't cross: it goes back there and
  // stops.
  void snapToGround(double blend, double depth, double fromX, double fromZ);
  void snapToGround(double blend) {
    snapToGround(blend, config_.groundProbeDepth, std::numeric_limits<double>::quiet_NaN(),
                 std::numeric_limits<double>::quiet_NaN());
  }

  // Height the root follows at the working position: the ground under it
  // (also left in `rawGround_`; NaN if there is none) or, over stairs, the
  // line over the treads (also where there is no ground under the root, over
  // the gap between two treads without a riser).
  double groundTarget(double depth);

  // Going `distance` m (horizontal) from ground at height `from` to ground
  // at `to` crosses a riser higher than `maxStepUp` or a drop deeper than
  // `maxStepDown` (or there is no ground at `to`). Without a reference
  // (`from` NaN), no.
  bool isLedge(double from, double to, double distance) const;

  Node* root_ = nullptr;
  GroundDetector& detector_;
  const LocomotionConfig& config_;
  Vec3 forwardLocal_;
  // World orientation of the root with heading 0.
  Quat baseRotation_;
  // World position of the root used during an update.
  Vec3 pos_;
  GroundHit rootHit_ = createGroundHit();
  Quat q_;
  Quat qParent_;
  Quat qHeading_;
  Vec3 tmp_;
  Vec3 lateral_;
  // Current lateral shift (m) and its velocity (m/s), along the lateral
  // axis.
  double shiftAmount_ = 0;
  double shiftVelocity_ = 0;
  // Turn rate of `facingOffset` (rad/s).
  double facingRate_ = 0;
  // Current rate of change of the speed (m/s²): with `speedEasing` the
  // acceleration grows and shrinks gradually.
  double speedRate_ = 0;
  // Height the root followed in the last update (world; NaN after a jump, a
  // teleport or at the start).
  double followed_ = std::numeric_limits<double>::quiet_NaN();
  // Position last written to the root: if it is somewhere else, it was moved
  // from outside.
  Vec3 written_{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  // Ground right under the root in the last query (world; NaN if there was
  // none).
  double rawGround_ = std::numeric_limits<double>::quiet_NaN();
};

}  // namespace loco
