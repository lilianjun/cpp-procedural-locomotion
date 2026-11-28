// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/ArmController.ts.
//
// The TS `ArmConfig` interface is folded into the flat `LocomotionConfig`
// (see loco/locomotion/locomotion_config.h); field access
// (`config.armAbduction`, ...) is identical.
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "loco/body/hand_fingers.h"
#include "loco/core/spring.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// Finger curl of the open hand of the touch gesture (see TouchController).
// Same value as TOUCH_FINGER_CURL in TouchController.ts; to be unified when
// TouchController is ported.
inline constexpr double TOUCH_FINGER_CURL = 0.2;

// Pose of the arms (degrees); allows varying it, e.g. between walking and
// running.
struct ArmPose {
  double armAbduction = 0;
  double elbowBend = 0;
  double armSwing = 0;
  double elbowSwingBend = 0;
  // Fixed lead of both arms (degrees), e.g. when crouching.
  std::optional<double> armForward;
  // Lead of both arms, reached through their pendulum (degrees; e.g.
  // jumping): they follow it with their weight and their lag
  // (armSwingFrequency, armSwingDamping), not abruptly like `armForward`.
  std::optional<double> armReach;
  // The same, per arm (degrees, also through its pendulum).
  std::optional<std::array<double, 2>> armReachSide;
  // The same, per arm (degrees; e.g. jumping, each in its own way).
  std::optional<std::array<double, 2>> armForwardSide;
  // Extra elbow bend per arm (degrees).
  std::optional<std::array<double, 2>> elbowBendSide;
  // Forearm and hand follow the arm this many times faster (1 =
  // forearmFrequency and handFrequency), and less loosely (e.g. jumping,
  // with the arm moving fast: otherwise the elbow stretched and the hand
  // bent backwards).
  std::optional<double> limbStiffness;
  // Raises the right arm and lowers the left one this much (degrees;
  // negative = the other way), e.g. balancing.
  std::optional<double> abductionTilt;
  // How much the fingers close, instead of the configuration's `fingerCurl`
  // (e.g. open hands balancing).
  std::optional<double> fingerCurl;
  // Internal rotation of the upper arm (degrees): with the elbow bent, the
  // forearm points in towards the body's midline, as when running. All of it
  // with the arm forward; with it back, a fifth.
  std::optional<double> armInward;

  // The pose the configuration describes (what `motion.pose ?? config`
  // means in the TS source).
  static ArmPose fromConfig(const LocomotionConfig& config);
};

// Motion data that swings the arms.
struct ArmMotion {
  // Horizontal direction of travel (unit, world).
  Vec3 forward;
  // How far the right foot is ahead of the left one in the direction of
  // travel (m).
  double feetAhead = 0;
  // Pose to use instead of the configuration's.
  std::optional<ArmPose> pose;
  // Distance between the feet at which the swing reaches `armSwing` (m),
  // instead of config.stepLength.
  std::optional<double> stepLength;
  // Frame time (s). Without it, the arms go straight to the requested pose
  // (no inertia).
  std::optional<double> dt;
  // Acceleration of the body in the direction of travel (m/s²).
  std::optional<double> acceleration;
  // How much of the arms' lag behind the legs is made up (0-1): 0 = they
  // follow them like pendulums, a little late (walking); 1 = in step with
  // them (running: the arms are driven, and in motion capture they go with
  // the opposite leg).
  std::optional<double> lead;
  // Scale of each arm's swing (1 = the pose's), e.g. natural variation: they
  // are not an exact mirror.
  std::optional<std::array<double, 2>> swingScale;
  // How much the touch gesture controls each hand (0-1, see
  // TouchController): the fingers open and don't swing.
  std::optional<std::array<double, 2>> touch;
  // Tilt of the line of the shoulders (rad, about the direction of travel,
  // like the pelvis roll; see `TorsoController.shoulderLineTilt`): both
  // clavicles turn it.
  std::optional<double> shoulderTilt;
};

// Procedural arms:
//  - relaxed pose: the arm hangs slightly away from the body with the elbow
//    a little bent (instead of the model's T-pose);
//  - swing opposite to the legs: the right arm goes forward when the left
//    foot is ahead, and vice versa. That is the intention; the arm follows
//    it with weight: each one is a damped pendulum (spring + damper) that
//    chases the requested angle, so it moves continuously (without stopping
//    at the ends while the feet are still), arrives with a small delay and,
//    by inertia, lags behind when accelerating and runs ahead when braking;
//  - the elbow bends a little more when the arm goes forward;
//  - chain from proximal to distal: the shoulder (clavicle) follows the
//    intention of the swing before the arm and drops a little under its
//    weight; the forearm and hand are pendulums hanging from the elbow and
//    wrist: they lag behind when the arm accelerates and carry on when it
//    brakes (the elbow opens and closes by itself, the hand arrives last).
//
// It doesn't assume local axes: it measures the real direction of each bone
// and rotates it in world space about the character's axes.
class ArmController {
 public:
  ArmController(HumanRig& rig, const LocomotionConfig& config);

  // Swing applied in the last update (rad, positive = right arm forward).
  double swing = 0;
  // Swing requested by the legs in the last update (rad, right arm), before
  // inertia.
  double swingTarget = 0;

  // Returns the arms to the model's rest pose and forgets their motion.
  void reset();

  // Must be called after the torso (the arms hang from the chest).
  void update(const ArmMotion& motion);

 private:
  struct ArmRuntime {
    ArmBones bones;
    Quat restUpper;
    Quat restForearm;
    // +1 right arm, -1 left (direction of the swing relative to the legs).
    double sign = 0;
    // Current swing of the arm (rad, positive = forward) and its velocity
    // (rad/s).
    double angle = 0;
    double velocity = 0;
    // Forward shift of the shoulder (rad), absolute angle of the forearm and
    // of the hand in the swing plane (rad).
    Spring shoulder;
    Spring forearm;
    Spring hand;
    std::optional<Quat> restShoulder;
    Quat restHand;
    // Fingers (if the rig has them) and their absolute angle in the swing
    // plane (rad).
    std::optional<HandFingers> fingers;
    Spring fingerSwing;
    // Forward reach of the arm through its pendulum (rad; see
    // ArmPose.armReach).
    Spring reach;
  };

  // Advances each arm's pendulum towards its requested angle. Inertia is
  // modeled as a shift of the equilibrium proportional to the acceleration
  // of the body (what a pendulum whose pivot accelerates feels).
  void integrate(double target, const std::optional<double>& dt, double acceleration,
                 const std::array<double, 2>* scale, double lead);

  // Only the pose (keeps the state of the swing).
  void resetPose();

  // Turn of the clavicle about the vertical (rad, positive = its end
  // forward) that leaves the shoulder joint `shoulderForward` in front of
  // the base of the neck. Right after `boneDirection(shoulder, upperArm)`:
  // reads the positions it left in `a_` (clavicle) and `b_` (shoulder
  // joint).
  double shoulderPlacement(Bone* shoulder, const Vec3& forward);

  // World direction (unit) from `from` (up to date) to `to`, which hangs from
  // it (updated here).
  Vec3 boneDirection(Bone* from, Bone* to, Vec3& out);

  // Rotates `bone` (up to date) in world space; only recomputes its matrix.
  void rotateWorld(Bone* bone, const Quat& delta);

  const LocomotionConfig& config_;
  std::vector<ArmRuntime> arms_;
  Bone* neck_ = nullptr;
  Vec3 neckPosition_;
  Vec3 a_;
  Vec3 b_;
  Vec3 dir_;
  Vec3 target_;
  Vec3 side_;
  Vec3 right_;
  Vec3 axis_;
  Vec3 lateral_;
  Quat q_;
  Quat qWorld_;

  bool initialized_ = false;
  // Requested swing in the previous update and its rate (rad/s, smoothed),
  // to make up the lag.
  double lastTarget_ = 0;
  double targetRate_ = 0;
};

}  // namespace loco
