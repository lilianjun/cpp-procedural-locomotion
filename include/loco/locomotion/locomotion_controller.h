// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/LocomotionController.ts.
//
// Orchestrates the locomotion every frame:
//   BodyController (speed and advance of the body)
//   → GaitController (when: phase, states, take-offs/landings)
//   → FootstepPlanner (where each step lands) → swing of the feet
//   → BodyController (weight distribution → lateral shift)
//   → PelvisController (position, orientation and height of the hips) → leg IK
//   → TorsoController (spine, chest and head) → ArmController (arms)
//
// Member declaration order is the construction order: the foot placements
// and the leg runtimes are built before the planner / stairs that read them.
// `config` is a reference to the caller's config (as in the other
// controllers); the placements hold a *copy* of the placement config, so
// syncPlacementConfig() also writes it into both placements (in TS the
// FootPlacement shares the same object).
#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <vector>

#include "loco/body/arm_controller.h"
#include "loco/body/body_controller.h"
#include "loco/body/pelvis_controller.h"
#include "loco/body/torso_controller.h"
#include "loco/body/touch_controller.h"
#include "loco/body/twist_controller.h"
#include "loco/core/noise.h"
#include "loco/core/pose.h"
#include "loco/ik/leg_ik.h"
#include "loco/locomotion/foot_roll.h"
#include "loco/locomotion/foot_target.h"
#include "loco/locomotion/footstep_planner.h"
#include "loco/locomotion/gait_controller.h"
#include "loco/locomotion/jump_controller.h"
#include "loco/locomotion/jump_profile.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/locomotion/stair_planner.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/measure_back.h"
#include "loco/rig/measure_feet.h"
#include "loco/terrain/colliders.h"
#include "loco/terrain/foot_placement.h"
#include "loco/terrain/ground_detector.h"
#include "loco/terrain/ledge.h"
#include "loco/terrain/narrow_path.h"
#include "loco/terrain/surface_detector.h"

namespace loco {

class LocomotionController {
 private:
  struct LegRuntime {
    LegIK ik;
    FootRoll roll;
    // Angle between the shin (knee → ankle) and the foot (ankle → toes on
    // the ground) in the rest pose (rad).
    double restAnkle = 0;
    // Height of the ankle above the ground in the rest pose (m).
    double ankleHeight = 0;
    // Knee pole relative to the thigh, in root space.
    Vec3 poleOffsetLocal;
    std::optional<TwoBoneIKResult> result;

    LegRuntime(const LegBones& leg, Node* characterRoot, const Vec3& forward, const LocomotionConfig& config);
  };

  // A jump across a gap (see updateGapJump): requested (`pending`, until
  // take-off) with its horizontal speed and heading, and the height of the
  // other side (NaN when not jumping one): where it will land.
  struct LeapState {
    bool pending = false;
    bool oneFoot = false;
    double up = 0;
    double speed = 0;
    double heading = 0;
    double ground = std::numeric_limits<double>::quiet_NaN();
    Side lead = Side::kLeft;
    double split = 1;
    double time = 0;
    bool stride = false;
    double reach = 1;
    bool airStep = false;
  };

  // Variation of one jump across a gap (see rollLeap; offsets in leg lengths
  // and degrees).
  struct LeapVary {
    std::array<double, 2> lead{{0, 0}};
    std::array<double, 2> trail{{0, 0}};
    double trailLanding = 0;
    std::array<double, 2> drive{{0, 0}};
    std::array<double, 2> side{{0, 0}};
    std::array<double, 2> landing{{0, 0}};
    double lean = 0;
    std::array<std::array<double, 3>, 2> arm{};
    std::array<double, 2> elbow{{0, 0}};
    double split = 1;
    double tuck = 1;
    std::array<double, 2> tuckSide{{0, 0}};
    Side lateSide = Side::kLeft;
    double lateTime = 0;
  };

  // Pose and velocity of a foot at take-off in a jump; `previous`: position
  // in the previous frame.
  struct AirFoot {
    Vec3 start;
    Quat startRotation;
    Vec3 velocity;
    Vec3 previous;
  };

  struct SettleFrom {
    Vec3 position;
    Quat rotation;
  };

  struct SettleCheck {
    bool valid = false;
    bool settled = false;
    double age = 0;
    Mat4 root;
  };

  struct SwingIntent {
    double speed = 0;
    bool replanned = true;
  };

  // A jump asked for moving, waiting for the next support to take off from
  // (see strideFrom); `wait`, how long (s).
  struct StrideJump {
    std::optional<JumpIntent> intent;
    double wait = 0;
  };

  struct LedgeRays {
    int count = 0;
  };

  struct VariationNow {
    double lean = 0;
    double headYaw = 0;
    double headPitch = 0;
    double armLeft = 1;
    double armRight = 1;
  };

  enum class KeepOnPath { kOn, kMoved, kOff };

 public:
  LocomotionController(HumanRig& rig, const Vec3& forward, GroundDetector& detector,
                       const LocomotionConfig& config = defaultLocomotionConfig(), double seed = 1);

  // Desired speed (m/s), between 0 and config.runSpeed.
  double targetSpeed() const { return body.targetSpeed; }
  void setTargetSpeed(double value) { body.targetSpeed = value; }
  // Desired heading (rad, relative to the initial orientation; positive =
  // left).
  double targetHeading() const { return body.targetHeading; }
  void setTargetHeading(double value) { body.targetHeading = value; }
  // Current speed (m/s).
  double speed() const { return body.state.speed; }
  // Current velocity (world, m/s).
  const Vec3& velocity() const { return body.state.velocity; }

  const LocomotionConfig& config;

 private:
  HumanRig& rig_;
  GroundDetector& detector_;
  // Foot placement config (shared by both feet), synced with `config` every
  // update.
  FootPlacementConfig placementConfig_;
  FootPlacement placementLeft_;
  FootPlacement placementRight_;
  std::array<LegRuntime, 2> legs_;
  // Foot extent measured on the model's mesh (the longest of the two feet),
  // if any.
  std::optional<FootExtent> combinedExtent_;
  // Bands of the back (height above the ground, m) and how far it sticks out
  // behind the root there (m).
  BackBands backBand_;
  BackExtent backDepth_;

 public:
  FootstepPlanner planner;
  GaitController gait;
  PelvisController pelvis;
  TorsoController torso;
  ArmController arms;
  // Touching surfaces with the hand (columns, walls, railings).
  TouchController touch;
  // Surfaces that can be touched (null = none: it only touches with
  // `touch.touch`).
  SurfaceDetector* surfaces = nullptr;
  // Twist bones of arms and legs (if the mapping has them).
  TwistController twist;
  JumpController jumping;
  BodyController body;
  std::array<FootTarget, 2> feet;
  // Stairs and steps: where the feet land and the height the body follows
  // (see StairPlanner).
  StairPlanner stairs;
  // Narrow paths: what it found under and ahead of the body (see NarrowPath).
  NarrowPath narrowPath;
  // Ledges: what it found ahead of and beside the body (see Ledge).
  Ledge ledgePath;
  // How far the body will still travel (m; Infinity = no limit): with a
  // `moveTo`, up to the destination. The touch gesture predicts where the
  // shoulder will be with it (see predictTravel).
  double travelLimit = std::numeric_limits<double>::infinity();
  // Where it is about to stand (world; NaN x = nowhere in particular).
  Vec3 standTarget{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  // Where it is going to stop (world; NaN x = nowhere: it goes on).
  Vec3 stopPoint{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  // Obstacles that aren't ground (see Colliders): it doesn't go through
  // them; null = none.
  Colliders* colliders = nullptr;

  // Desired crouch (0 = standing, 1 = fully crouched).
  double targetCrouch = 0;
  // Current crouch: follows the desired one at a limited rate
  // (config.crouchRate).
  double crouch = 0;
  // How much it is balancing on a narrow path (0–1): follows the path at
  // `narrowRate`.
  double balance = 0;
  // Tilt of the arms balancing (degrees, + = right arm up), from the last
  // update.
  double balanceTilt = 0;
  // How much it is going along a ledge with its back to the wall (0–1):
  // follows the ledge at `ledgeRate`.
  double ledgeBlend = 0;

  // Moves the character by `offset` (world) without changing its motion.
  void shift(const Vec3& offset);
  // Stops the character and rests both feet in their neutral position
  // (keeps the desired crouch).
  void reset();
  // Returns the rig to the rest pose (when leaving this mode).
  void restPose();
  void update(double dt);

  // Requests a jump (with `intent`, as far or as high as that: see
  // JumpProfile). Returns false if it isn't possible (already jumping).
  bool requestJump(const std::optional<JumpIntent>& intent = std::nullopt);

  // What the touch gesture needs from the body at this moment.
  TouchMotion touchMotion(double dt = 0);

  // IK error of each leg in the last update (m).
  double ikError(Side side) const;

  // Room of the body round the root, from colliders (m).
  double bodyRadius() const;
  // Height of the character for colliders (m): what is higher above its
  // ground, it passes under.
  double bodyHeight() const;

 private:
  // The ground the body follows (`ground`: under the root, or the line over
  // the treads): never below the lower foot.
  double standingGround(const Vec3& position, double ground);
  bool betweenFeet(const Vec3& position);
  // World heading (rad, about +Y from +Z) of the heel → toe direction of a
  // foot with that rotation.
  double footYaw(Side side, const Quat& rotation);
  // World heading (rad, about +Y from +Z) the body is moving towards.
  double bodyYaw();
  // Pivot of the planted foot on the toes (see PIVOT_TWIST).
  void pivotStanceFoot(Side side, Vec3& position, Quat& rotation, double dt = std::numeric_limits<double>::quiet_NaN());
  JumpProfile predictJump(const std::optional<JumpIntent>& intent = std::nullopt, bool stride = false);
  // Jumping from standing, each arm a little differently (its own variation,
  // through its pendulum).
  std::array<double, 2> jumpReachSide();
  // Speed the gait and the pose go by.
  double jumpPoseSpeed();
  void pushForward(bool liftoff);
  void updateVariation(double dt);

  void slideOffColliders();
  void backOffWall(double dt);
  // Speed (m/s) at which each step is `length` long.
  double speedForStep(double length);
  double slopeSpeedLimit(double dt);
  double stairSpeedLimit(double dt);
  void updateStairDescent(double dt);
  void syncPlacementConfig();
  // The body's prediction (BodyController.predict) for the touch gesture.
  double predictTravel(double t, Vec3& out);
  void updateGaitMode(double dt);
  bool feetSettled();
  bool feetSettledIdle(double dt);
  void setGaitMode(GaitMode mode);
  // The foot takes off: its trajectory goes from where it is to the landing
  // point.
  void beginSwing(FootTarget& foot, double dt);
  void planSwingLanding(FootTarget& foot, double remaining, double angularSpeed);
  Vec3 probeDirection();
  // Balancing on a narrow path, with the body already at its level (not
  // stepping onto it).
  bool onNarrowPath();
  bool narrowDropsAway(int side);
  double narrowLine();
  double narrowRoom(const Vec3& direction);
  KeepOnPath keepOnPath(Vec3& target, double yaw);
  bool planStairLanding(Side side, const Vec3& start, double footYaw, Vec3& landing, Quat& landingRotation,
                        bool probe = true);
  const Vec3* turnCenter(Vec3& out);
  void retargetSwing(FootTarget& foot);
  // Curve of the heel in LIFT (0 → 1).
  double liftCurve(double progress);
  // Pose of the foot in LIFT with progress `u` (0–1).
  Vec3& liftPose(FootTarget& foot, double u, Vec3& outPosition, Quat& outRotation);
  bool canPushOff(Side side);
  // Pose of a foot in LIFT with the heel raised `angle` rad about the toe
  // joint.
  void pushOffPose(FootTarget& foot, double angle, Vec3& outPosition, Quat& outRotation);
  void pushOffStairs(double maxReach);
  void liftoffTangent(FootTarget& foot, double swingTime, double angularSpeed);
  void swingDetour(FootTarget& foot);
  void narrowDetour(FootTarget& foot, const FootTarget& other);
  void updateNarrow(double dt);
  void centerOnPath(double dt, double kb);
  // Ledges: looks across for one and `ledgeBlend` follows it at
  // `ledgeRate`. Returns true if it has to stop.
  bool updateLedge(double dt);
  bool leavesLedge();
  // Going along a ledge with its back to the wall, with the body already
  // turned (not still turning onto it).
  bool onLedge();
  void keepBackToWall(double dt, double kl);
  void braceOnWall(double kl);
  bool keepOnLedge(Vec3& target);
  // Height of the arc for this step.
  double swingHeight(FootTarget& foot);
  double stairSwingExtra(FootTarget& foot, double base);
  // Lead of the foot relative to its neutral position on landing (m).
  double landingLead(double speed);
  void updateGapJump();
  bool leapFor(double distance, double rise, double speed, double most = std::numeric_limits<double>::infinity());
  void rollLeap();
  // Length of a step at `speed` (m, ankle to ankle).
  double leapStep(double speed);
  void strideFrom(Side side);
  void updateStrideJump(double dt);
  double leapMost(const Vec3& from, const Vec3& dir, const GapJumpOut& gap);
  void leapFrom(Side side);
  // Jump: stores the pose of the feet and the height of the hips at
  // take-off (after solving that frame).
  void beginAir(double dt);
  void updateAirFeet(double dt);
  void land();
  void leapDrive(double progress);
  // Jumping from one foot to the other: the free leg, the one whose knee
  // comes up at take-off.
  Side leapFree();
  // How much the leg `side` goes in front (1) or behind (0).
  double leapFront(Side side);
  // How far into the flight (0–1); NaN if not.
  double leapProgress();
  void pointFoot(Side side, double angle, double weight);
  static double leapCurve(const std::array<double, 3>& values, double p, double at = 0.5);
  void landLeap(double dt);
  double leapLean();
  void leapArms(double dt, double bend);
  double heelLift() const;
  double heelStrike() const;
  // How much the foot rolls (heel strike, heel lift): along a ledge, barely.
  double ledgeRoll() const;
  // Desired height of the hips when running (m, relative to rest).
  double runHeight();
  // Desired height of the hips in the air (m, relative to rest).
  double airHeight();
  // Desired knee bend of a planted foot (rad).
  double stanceKnee(Side side);
  double pelvisObliquity();
  double pelvisRotation();
  double pelvisWave();
  double pelvisTiltWave();
  double landingAnticipation(Side side);
  void swingAnkle(Side side);
  double reachWeight(Side side);

  Vec3 hipShift;
  std::array<AirFoot, 2> air;
  double airTime = 0;
  LeapState leap;
  // It found it couldn't jump across the gap ahead moving: it brakes for it
  // and, stopped, jumps with both feet.
  bool leapRefused = false;
  // The foot that touched down last without a leap check.
  std::optional<Side> leapUnchecked;
  // How long (s) the edge guard has held it still while it wants to move.
  double heldTime = 0;
  // Heading it last looked ahead with before setting off (rad; NaN: since
  // it moved, not yet).
  double lookedOffHeading = std::numeric_limits<double>::quiet_NaN();
  // How many jumps across gaps so far, and this one's variation.
  int leapCount = 0;
  LeapVary leapVary;
  // Landing with both feet, the late one (see LANDING_LATE): where it was
  // against where it rests (m).
  Vec3 lateOffset;
  // Each arm's own reach in a jump from standing (degrees; see rollLeap).
  std::array<double, 2> reachSide{{0, 0}};
  // Each arm forward (degrees) and each elbow's extra bend; `leapArmsOn`
  // while the jump across a gap moves them.
  std::array<double, 2> leapArmSide{{0, 0}};
  std::array<double, 2> leapElbowSide{{0, 0}};
  bool leapArmsOn = false;
  // Progress of the preparation when the leading foot left the ground (NaN:
  // not yet).
  double driveFrom = std::numeric_limits<double>::quiet_NaN();
  std::optional<StrideJump> strideJump;
  // From standing, how far the body has moved forward pushing (m).
  double pushed = 0;
  // Speed the gait and the pose go by (m/s; see jumpPoseSpeed).
  double poseSpeed = 0;
  // Landing stuck from a jump from standing (see STICK_SHARE).
  bool sticking = false;
  // How much the arms are in a jump from standing (0–1).
  double jumpLimbs = 0;
  // How much the arms are in the jump's (0–1).
  double leapLimbs = 0;
  // Each arm forward when the preparation started (degrees).
  std::array<double, 2> leapArmStart{{0, 0}};
  GapJumpOut gapAhead;
  // Way a jump across a gap goes (horizontal, unit; see LEAP_TURN).
  Vec3 leapDirection;
  // Going idle: progress (0→1) of flattening the feet from their pose when
  // stopping.
  double settleBlend = 1;
  std::array<SettleFrom, 2> settleFrom;
  SettleCheck settleCheck;
  Vec3 settleOffset;
  // Desired speed with which the landing of each foot in the air was planned.
  std::array<SwingIntent, 2> swingIntent;
  // Where each foot is going to land, as it is following it now.
  std::array<Vec3, 2> landingEnds;
  // Whether the current stance of each foot started with a landing (and not
  // by standing still).
  std::array<bool, 2> landed{{false, false}};
  // Pivot applied to each planted foot (rad, see pivotStanceFoot).
  std::array<double, 2> pivotApplied{{0, 0}};
  Mat4 shiftMatrix;
  // Heel lift of the jump push-off applied to each foot (0–1).
  std::array<double, 2> toeOffLevel{{0, 0}};
  // Toe bend of each foot (rad).
  std::array<double, 2> toeBend{{0, 0}};
  // Highest ground under the toes along the planned swing of each foot (m,
  // world; see swingHeight).
  std::array<double, 2> swingGround{{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}};
  Vec3 ankleAxis;
  Vec3 ankleShin;
  Vec3 ankleFoot;
  Vec3 ankleToe;
  Quat ankleQ;
  Quat ankleRotation;
  // Toe bend at toe-off: it goes back to 0 in the air.
  std::array<double, 2> liftoffToeBend{{0, 0}};
  // Offset of the hips at take-off (m): it smoothly goes back to 0 in the
  // air.
  double airStartOffset = 0;
  // Pose of each foot's ankle in the previous frame (for its velocity at
  // toe-off).
  std::array<Vec3, 2> footPrevious;
  // Duration of the last frame with the feet on the ground (s); 0 = there is
  // no valid previous frame.
  double lastFootDt = 0;
  // Speed limit of the stairs (m/s; Infinity = none), released gradually.
  double stairLimit = std::numeric_limits<double>::infinity();
  // Slope of the ground under the body over the last SLOPE_WINDOW it went.
  double stepSlope = 0;
  // Slope of the step it last planned. 0 in the air.
  double plannedSlope = 0;
  // Where that window started: the root (x, z) and the ground under it (y);
  // x NaN: none.
  Vec3 slopeFrom{std::numeric_limits<double>::quiet_NaN(), 0, 0};
  // `stepSlope` smoothed (SLOPE_TIME).
  double groundSlope = 0;
  // Speed limit of the slope (m/s; Infinity = none), released gradually.
  double slopeLimit = std::numeric_limits<double>::infinity();
  // Extra lean of the trunk on stairs (rad), following the slope.
  double stairLean = 0;
  // Slope of the stairs under the body (rise / run, smoothed like
  // `stairLean`).
  double stairSlope = 0;
  // Glance down at the first step of a flight (rad, smoothed), the change of
  // level ahead (m) and when to look again (s).
  double glance = 0;
  double levelAhead = 0;
  double glanceProbe = 0;
  // Time left until the next look at the path across (s).
  double narrowProbe = 0;
  // Steps in a row without moving (recolocating the feet).
  int stillSteps = 0;
  Vec3 narrowAlong;
  // Time left until the next look across for a ledge (s), and which way it
  // looks standing still.
  double ledgeProbe = 0;
  // On a ledge (or one detected ahead) this frame: it brakes to
  // ledgeMaxSpeed at once, not as `ledgeBlend` rises.
  bool ledgeOn = false;
  // Leaving a ledge: steps left at ledgeMaxSpeed, and the speed limit as it
  // speeds up.
  int ledgeLeaving = 0;
  double ledgeExitLimit = std::numeric_limits<double>::infinity();
  bool ledgeIdleAcross = false;
  // Along a ledge: where the body faces (away from the wall; world, unit),
  // and whether it is set.
  Vec3 ledgeFacing;
  bool ledgeFaced = false;
  // Where the wall is behind the hips (m along `ledgeFacing`, world;
  // −Infinity = none within reach) in each band (hips, chest), behind them
  // and to each side: 6 samples, one measured each frame.
  std::array<double, 6> wallSamples{{-std::numeric_limits<double>::infinity(),
                                     -std::numeric_limits<double>::infinity(),
                                     -std::numeric_limits<double>::infinity(),
                                     -std::numeric_limits<double>::infinity(),
                                     -std::numeric_limits<double>::infinity(),
                                     -std::numeric_limits<double>::infinity()}};
  int wallSample = 0;
  // Where the wall is behind each hand along a ledge (m along
  // `ledgeFacing`); one measured per frame.
  std::array<double, 2> handWall{{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}};
  Side handWallSide = Side::kLeft;
  Vec3 handAt;
  Vec3 handRight;
  Vec3 handFingers;
  // Along an irregular wall: lean of the trunk (rad, + forward) and how far
  // the hips go back (m).
  double ledgeLean = 0;
  double ledgeHipBack = 0;
  LedgeRays ledgeRays;
  Vec3 ledgeExit;
  Vec3 ledgeTravel;
  Vec3 ledgeExitAlong;
  Vec3 ledgeExitProbe;
  Vec3 ledgeAlong;
  Vec3 wanted;
  // How much it is going down stairs (0–1), following the slope.
  double stairDescent = 0;
  // How fast the ground under the body rises (m/s, smoothed; − going down)
  // and the root height last frame.
  double climb = 0;
  double lastRootHeight = std::numeric_limits<double>::quiet_NaN();
  // Heel lift of each foot pushing off up some stairs (rad, 0 = none).
  std::array<double, 2> pushOff{{0, 0}};
  // Highest ankle of each foot for the reach limit of the hips.
  std::array<Vec3, 2> reachAnkles;
  Vec3 pushPosition;
  Vec3 pushHip;
  Vec3 stairCenter;
  Vec3 turnDirection;
  Vec3 landingDirection;
  Vec3 backOff;
  Vec3 away;
  Vec3 stairTangent;
  Quat pushRotation;

  // In the air: how far the legs have already extended towards the landing
  // (0–1).
  double landingPrep = 0;
  Quat qRoot;
  Vec3 tmp;
  Vec3 footAxis;
  Vec3 pole;
  Vec3 displacement;
  GroundHit sampleHit = createGroundHit();
  Vec3 samplePos;
  Vec3 samplePos2;
  Quat sampleRot;
  Vec3 sampleAxis;
  Vec3 tipDirection;
  std::array<Vec3, 3> solePoints;
  Vec3 landingVelocity;
  Vec3 midStanceDisplacement;
  Vec3 midStanceVelocity;
  Quat qPivot;
  // Heading of each foot relative to that of the body at rest (rad).
  std::array<double, 2> restFootYaw{{0, 0}};
  std::array<Vec3, 2> contacts;
  // Natural variation: deterministic noise from the character's seed, and its
  // clock (s).
  SmoothNoise noise_;
  double noiseTime = 0;
  VariationNow variationNow;
  Vec3 predictVelocity;
};

}  // namespace loco
