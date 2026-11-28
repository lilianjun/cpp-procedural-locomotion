// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/LocomotionController.ts.
#include "loco/locomotion/locomotion_controller.h"

#include <algorithm>
#include <cmath>

#include "loco/core/transforms.h"

namespace loco {
namespace {

constexpr double kDeg = kPi / 180.0;
// Moment of the stance (fraction) with the knee most bent when taking the
// weight, and the one at which it is straight again.
constexpr double kKneeLoadingPeak = 0.25;
constexpr double kKneeLoadingEnd = 0.6;
// Pre-swing: from this fraction of the stance the trailing knee bends before
// toe-off, up to PRE_SWING_BEND degrees more.
constexpr double kPreSwingStart = 0.75;
constexpr double kPreSwingBend = 30;
// Up to how many times `walkSpeed` the stance knee bend grows with speed.
constexpr double kMaxKneeSpeedFactor = 1;
// Hard reach limit of the legs (fraction of the length).
constexpr double kWalkMaxReach = 0.9995;
// Moment of the cycle (phase of the left foot) at which the maximum drop of
// the right side is requested.
constexpr double kPelvisDropPeak = 0.13;
// Lead (fraction of the cycle) of the pelvis rotation wave.
constexpr double kPelvisRotationLead = 0.03;
// Standing still, how far a foot can be ahead of or behind its neutral
// position without repositioning it (× stepLength).
constexpr double kIdleStagger = 0.2;
// Speed (× walkSpeed) below which the body is considered stopped.
constexpr double kIdleSpeed = 0.007;
// From standing, jumping forward without being asked to move on: it lands
// stuck, braking within this share of the cushioning with both feet on the
// ground.
constexpr double kStickShare = 0.5;
// Jumping forward from standing, the feet leave the ground with this share
// of the body's take-off speed.
constexpr double kStandingFootCarry = 0.7;
// Landing stuck, the trunk goes forward this much more for each walkSpeed it
// stops (degrees).
constexpr double kStickLean = 7;
// How far below the take-off it looks for where a jump will land (m).
constexpr double kJumpProbeDepth = 3;
// Fraction of walkSpeed from which the pelvis follows the gait wave fully.
constexpr double kPelvisWaveSpeed = 0.5;
// Moment of the cycle at which the maximum forward tilt is requested.
constexpr double kPelvisTiltPeak = -0.03;
// Swing progress from which the hips start lowering so that the foot about
// to land reaches the ground.
constexpr double kLandingAnticipationStart = 0.6;
constexpr double kRunMaxReach = 0.97;
// Foot velocity at toe-off (m/s) above which it is considered a jump in
// position, not a movement.
constexpr double kMaxLiftoffSpeed = 10;
// Maximum velocity at which the foot leaves at toe-off when walking, in
// swing paths per unit of progress.
constexpr double kMaxLiftoffTangent = 0.8;
constexpr int kClearanceSamples = 12;
// Minimum time to go from a flat foot to full push-off with the toes (s).
constexpr double kToeOffRamp = 0.1;
// Walking down a step, fraction of the swing during which the foot moves
// forward without dropping.
constexpr double kMinDropDelay = 0.45;
constexpr double kMaxDropDelay = 0.8;
// Extra forward lean requested for the trunk on stairs, per unit of slope
// (degrees): going up and going down.
constexpr double kStairLeanUp = 19;
constexpr double kStairLeanDown = 12;
// Time constant with which the lean follows the slope (s).
constexpr double kStairLeanTime = 0.3;
// Before the first step of a flight the head glances down at it.
constexpr double kGlance = 15 * kDeg;
constexpr double kGlanceTime = 0.3;
constexpr double kDownGaze = 15 * kDeg;
// It looks for the step ahead this far (× stepLength), every
// GLANCE_INTERVAL s; a change of level of more than GLANCE_STEP × maxStepUp
// is a step.
constexpr double kGlanceAhead = 1.75;
constexpr double kGlanceInterval = 0.25;
constexpr double kGlanceStep = 0.25;
// On stairs the head nods less: the nodding from `headInertia` is divided
// by 1 + this × the slope.
constexpr double kStairHeadSteady = 5;
// Going down a step, the foot lands on the ball with the heel raised this
// much (rad) and then lowers the heel.
constexpr double kStairToeStrike = 20 * kDeg;
// Going up stairs, the trailing foot can raise its heel up to this angle
// (rad) to push off.
constexpr double kStairMaxHeelLift = 70 * kDeg;
// Fraction of the reach limit of the leg the pushing foot is placed within.
constexpr double kPushOffMargin = 0.995;
// On stairs, while the body turns along an arc of radius below MAX
// (× stepLength), the ground is sampled along that arc; above it, in a
// straight line. The radius used is never below MIN (× stepLength).
constexpr double kMaxStairTurnRadius = 40;
constexpr double kMinStairTurnRadius = 0.4;
// Going down stairs: steps per second, fraction of the cycle with the foot
// on the ground, and knee bend of the stance leg (°).
constexpr double kStairDownFrequency = 1.57;
constexpr double kStairDownDuty = 0.56;
constexpr double kStairDownKnee = 33;
// Slope of the stairs (rise / run) from which it is fully going down.
constexpr double kStairDownSlope = 0.3;
// How fast the speed limit of the stairs is released when they end.
constexpr double kStairRelease = 0.4;
// On a slope, each step rises at most SLOPE_STEP_RISE × maxStepUp (falls, ×
// maxStepDown).
constexpr double kSlopeStepRise = 0.5;
// The body rises to the lower foot only for what goes past this (×
// stepLength): standing still, STAND_SLACK; moving, MOVE_SLACK.
constexpr double kStandSlack = 0.03;
constexpr double kMoveSlack = 0.05;
// Walking, the body is held up over a drop deeper than `maxStepDown`
// between the feet only if they are no farther apart than this times the
// longest step across a gap.
constexpr double kBridgeStretch = 1.35;
// And only over a drop no deeper than this times `maxStepDown`.
constexpr double kBridgeDepth = 2;
// Ground with a normal more vertical than this (cosine; 5°) is flat.
constexpr double kSlopeFlat = std::cos((5 * kPi) / 180.0);
constexpr double kSlopeWindow = 1;
constexpr double kSlopeTime = 0.15;
// Jumping across a gap (`maxGapJump`), it lands with the root this far past
// the other side (× the length of the foot).
constexpr double kGapJumpStill = 0.05;
constexpr double kGapJumpLanding = 1;
// That jump with both feet goes up as much as forward (at least
// GAP_TWO_MIN_UP and at most jumpSpeed).
constexpr double kGapTwoMinUp = 0.5;
constexpr double kGapTwoTuck = 0.35;
constexpr double kGapTwoDip = 0.3;
// What the legs can take: in the air the feet tuck at most TUCK_LIMIT leg
// lengths and on landing the hips go down at most LANDING_DIP_LIMIT.
constexpr double kTuckLimit = 0.5;
constexpr double kLandingDipLimit = 0.35;
// Moving (faster than GAP_MOVING × walkSpeed), it jumps from one foot to
// the other without stopping.
constexpr double kGapMoving = 0.3;
constexpr double kLeapShort = 0.6;
constexpr double kLeapPrep = 0.8;
constexpr double kLeapMaxSpeed = 0.75;
// It takes off with the root this far ahead of the ankle of the foot that
// pushes off (× the length of the foot), and at least this far from the
// edge; the preparation lasts at least LEAP_MIN_PREP s.
constexpr double kLeapTakeoffAhead = 0.5;
// Leaping while turning, it jumps towards where it is turning, up to this
// much off the way it goes (rad).
constexpr double kLeapTurn = kPi / 6;
// Past a gap it jumps, it looks this far (× stepLength) for the firm ground
// it lands and brakes on.
constexpr double kLeapRoomLook = 3;
// Standing, it looks ahead again before setting off if the heading it wants
// changed more than this (rad).
constexpr double kLookOffSame = kPi / 12;
// The body is held up over a gap this close (× gapReach, horizontally) to a
// foot on the ground.
constexpr double kBridgeNear = 0.5;
// Slower than this (× walkSpeed), a foot moved off a crevice goes first
// where it keeps the body held up.
constexpr double kFirmStill = 0.3;
// Held still this long (s) by the edge guard before a gap it can jump,
// wanting to move, it jumps standing.
constexpr double kGapHeld = 0.5;
constexpr double kLeapEdgeRoom = 0.2;
constexpr double kLeapMinPrep = 0.08;
// Positions of the ankles relative to the hip, along the way it goes and
// below it (× leg length): in the air, the leading one ahead and the
// trailing one behind; on landing, the trailing one at LEAP_TRAIL_LANDING.
constexpr std::array<double, 2> kLeapLead{{0.65, 0.65}};
constexpr std::array<double, 2> kLeapTrail{{-0.8, 0.5}};
constexpr std::array<double, 2> kLeapDrive{{0.35, 0.55}};
constexpr std::array<double, 2> kLeapTrailLanding{{-0.5, 0.5}};
constexpr double kLeapSplitTime = 0.2;
// The legs open that much in a jump as long as those of the captures (this
// many leg lengths) and in proportion in shorter ones, down to half.
constexpr double kLeapFull = 1.8;
// The trunk (degrees forward): at take-off, at the top and on landing. The
// arms (degrees forward) and the elbows (degrees bent).
constexpr std::array<double, 3> kLeapLean{{19, 7, -3}};
constexpr std::array<double, 3> kLeapArm{{10, 5, -5}};
constexpr std::array<double, 3> kLeapElbow{{75, 70, 65}};
// The arm opposite the leading leg this much further forward and the other
// one this much further back (degrees; take-off, at 35% of the flight,
// landing).
constexpr std::array<double, 3> kLeapArmOppose{{25, 40, 15}};
// Running, the arm on the leading leg's side goes back this share less.
constexpr double kLeapRunBack = 0.6;
constexpr double kLeapArmFade = 0.25;
// The forearm and the hand follow the arm this many times as fast, and less
// loose.
constexpr double kLeapLimbStiffness = 3;
// Jumping from standing, the elbows bend this much more (degrees).
constexpr double kStandingElbow = 25;
// The arms do all of that in a flight of LEAP_ARM_LONG s or more, and none
// of it in one of LEAP_ARM_SHORT or less.
constexpr double kLeapArmShort = 0.3;
constexpr double kLeapArmLong = 0.6;
// In the air across a gap the feet follow the shin, pointed (degrees from
// the rest angle between shin and foot): the leading one, the trailing one
// and both together.
constexpr std::array<double, 3> kLeapPoint{{-25, -37, -23}};
// Landing from it, the leading foot lands this share of the usual distance
// ahead of the body.
constexpr double kLeapLandingLead = 0.3;
constexpr double kLeapTrailStart = 1e-3;
// Each jump across a gap is a little different (with `variation` = 1).
constexpr double kLeapVaryFoot = 0.08;
constexpr double kLeapVarySide = 0.04;
constexpr double kLeapVaryLanding = 0.04;
constexpr double kLeapVaryLean = 4;
constexpr double kLeapVaryArm = 10;
constexpr double kLeapVaryElbow = 10;
constexpr double kLeapVarySplit = 0.25;
constexpr double kLeapVaryTuck = 0.35;
// With both feet, each leg tucks ±LEAP_VARY_TUCK_SIDE of the tuck on its own
// and one foot touches the ground LANDING_LATE[0] + up to LANDING_LATE[1] s
// after the other.
constexpr double kLeapVaryTuckSide = 0.15;
constexpr std::array<double, 2> kLandingLate{{0.02, 0.03}};
// Landing on one foot, the hips go down this share of what they do landing
// on both; and in the preparation, this share of a jump's.
constexpr double kLeapLandingDip = 0.35;
constexpr double kLeapRunCrouch = 0.3;
// A jump asked for moving takes off this share of the stance after the foot
// it takes off from lands; if no support comes in STRIDE_WAIT steps, it
// jumps from where it is.
constexpr double kStridePrep = 0.4;
constexpr std::array<double, 2> kStrideLeadReach{{0.25, 0.3}};
constexpr double kStrideWait = 1.5;
constexpr double kGapLeapMinUp = 0.4;
// Speeds tried looking for the leap that costs least (see leapFor).
constexpr int kLeapSearch = 32;
// Running over a gap it only jumps with a run-up, a long leap takes a step
// in the air, like a long jumper's hitch-kick.
constexpr double kAirStepSpeed = 0.9;
constexpr double kAirStepFlight = 0.4;
constexpr std::array<double, 2> kAirStep{{0.2, 0.75}};
// In a short leap the free knee comes up less: its ankle goes forward
// LEAP_DRIVE[0] × reach and down from LEAP_DRIVE[1] towards LEAP_DRIVE_LOW
// below the hip.
constexpr double kLeapDriveLow = 0.8;
// Stopped (below this speed) too close to a wall, it moves back from it at
// this speed (m/s × walkSpeed / 1.4).
constexpr double kWallBackOffBelow = 0.05;
constexpr double kWallBackOffSpeed = 0.3;
// Room of the body round the root, from colliders (× stepLength), and height
// of the character for them (× stepLength).
constexpr double kBodyRadius = 0.3;
constexpr double kBodyHeight = 2.2;
// Heel lift at toe-off (degrees) from which `walkLandingLead` applies in
// full.
constexpr double kFullHeelLift = 45;
// Fraction of the swing over which the toes, bent at toe-off, return to
// their rest pose.
constexpr double kToeRelax = 0.3;
// Time to flatten the feet (remove the heel/toe roll) when standing still
// (s).
constexpr double kIdleSettleTime = 0.2;
// Standing still, how often it checks again whether the feet are still
// settled even if the root hasn't moved (s).
constexpr double kIdleRecheckTime = 0.25;
// Fraction of walkSpeed below which the arms gradually go to the standing
// pose.
constexpr double kIdleArmsSpeed = 0.5;
// When walking, the arm swings further backward than forward: the center of
// the swing is this fraction of its amplitude behind the vertical.
constexpr double kArmSwingBack = 0.3;
// When jogging, with the elbows bent, the arm is almost always behind the
// body.
constexpr double kJogArmSwingBack = 1;
// Running, the arms swing further forward.
constexpr double kRunArmSwingBack = 0.5;
// Maximum of the increase of the arm swing with speed (×armSwing).
constexpr double kMaxArmSwingGain = 1.4;
// Running, the foot in the air limits the height of the hips during the
// first SWING_REACH_EARLY of the swing and from SWING_REACH_LATE on.
constexpr double kSwingReachEarly = 0.35;
constexpr double kSwingReachLate = 0.5;
constexpr double kFastSwingReach = 0.7;
// Running, the foot in the air follows the shin from SWING_ANKLE_IN of the
// swing on, and until SWING_ANKLE_OUT it blends back to the swing's own
// orientation.
constexpr double kSwingAnkleIn = 0.2;
constexpr double kSwingAnkleOut = 0.7;
constexpr double kSwingAnkleExtension = (25 * kPi) / 180.0;
// Landing from a jump, the leading foot lifts off at least this much (cycle
// fraction) after the trailing one.
constexpr double kLandingLiftGap = 0.03;
// Running, the hands close into a loose fist: `fingerCurl` times this.
constexpr double kRunFingerCurl = 3.2;
// Running blend from which it doesn't touch (and lets go).
constexpr double kTouchMaxRunBlend = 0.3;
// Smoothing of how fast the ground under the body rises or falls (s).
constexpr double kClimbTime = 0.2;
// Pivot of the planted foot: if the body turns more than PIVOT_TWIST
// relative to it, the foot rotates on the toes by however much exceeds that
// limit.
constexpr double kPivotTwist = 20 * kDeg;
constexpr double kPivotSoftness = 8 * kDeg;
// Maximum speed (rad/s) at which the planted foot pivots towards what the
// twist requires.
constexpr double kMaxPivotRate = 360 * kDeg;
// Minimum distance (× stepLength) from the ankle in the air to the center
// of the planted foot.
constexpr double kSwingClearance = 0.22;
// Maximum deviation of the swing (× stepLength).
constexpr double kMaxDetour = 0.2;
// Rotation of the foot during the swing (rad) from which the step goes
// around the planted foot.
constexpr double kDetourMinTurn = 45 * kDeg;
// Leg twist allowed when pivoting to turn around, before the planted foot
// rotates (rad).
constexpr double kPivotTwistTurning = 45 * kDeg;
// Replan the landing of a foot in the air: only in the first part of the
// swing and if the requested speed changed by at least this much (×
// walkSpeed).
constexpr double kRetargetMaxProgress = 0.4;
constexpr double kRetargetSpeedChange = 0.2;
// The most a foot lands pointing ahead of the body when turning (rad).
constexpr double kMaxLandingLead = 30 * kDeg;
// Turn rate (rad/s) below which the body is considered not to be turning.
constexpr double kPivotTurning = 10 * kDeg;
// Narrow paths: it measures the path this far ahead of the body (×
// stepLength), or where the body will be in NARROW_LOOKAHEAD s if that is
// further, every NARROW_PROBE_INTERVAL s while moving and every
// NARROW_IDLE_INTERVAL s standing still.
constexpr double kNarrowAhead = 0.5;
constexpr double kNarrowLookahead = 0.5;
constexpr double kNarrowProbeInterval = 0.25;
constexpr double kNarrowIdleInterval = 1;
// Balancing, the foot in the air passes the planted ankle at least this far
// to its own side (× stepLength).
constexpr double kNarrowSwingClearance = 0.1;
// Balancing and walking, how fast the body moves towards the middle of the
// path (1/s).
constexpr double kNarrowCentering = 2;
// Width of the foot (× its length from the back of the heel to the toe
// joint).
constexpr double kFootWidth = 0.5;
// Balancing, the fingers almost straight.
constexpr double kNarrowFingerCurl = 0.3;
// How often the balance corrections of the arms change (≈ times per second).
constexpr double kNarrowTiltRate = 0.6;
// On a narrow path, the body is turned off it beyond this angle (cosine;
// 15°).
constexpr double kNarrowTurned = std::cos(kPi / 12.0);
// On a narrow path, the sides it can't step down from.
constexpr double kNarrowAlong = std::sin((15 * kPi) / 180.0);
constexpr double kNarrowSideRoom = 0.25;
// Stopped facing such a side, it doesn't start again with less room than
// this (× foot length).
constexpr double kNarrowRestart = 0.1;
// Steps that land this close to `standTarget` (× stepLength) land there as
// planned.
constexpr double kStandReach = 0.5;
// …and no further ahead of it or behind it than this (× stepLength).
constexpr double kStandOvershoot = 0.06;
// Balancing, the feet are settled with this much less sideways error
// (fraction of idleStepThreshold), for the first NARROW_SETTLE_STEPS steps
// without moving.
constexpr double kNarrowSettle = 0.6;
constexpr int kNarrowSettleSteps = 4;
// Along a ledge: fewest steps per second, fraction of the cycle with each
// foot on the ground, how much more the body goes over the stance foot (×
// lateralShift), the swing height (× stepHeight) and how much the foot rolls.
constexpr double kLedgeStepFrequency = 2.2;
constexpr double kLedgeDuty = 0.72;
constexpr double kLedgeLateralShift = 1.8;
constexpr double kLedgeStepHeight = 0.6;
constexpr double kLedgeRoll = 0.15;
// It looks for the wall behind the body up to this far (× stepLength),
// behind the hips and this far to each side (× stepLength), and moves the
// body towards the distance at which its back touches it this fast (1/s).
constexpr double kLedgeWallReach = 0.8;
constexpr double kBackHalfWidth = 0.18;
// Along a ledge, the palms rest on the wall behind: each one
// LEDGE_HAND_SPREAD to the side of the hips and LEDGE_HAND_HEIGHT above
// them (× stepLength), the fingers pointing down and LEDGE_FINGERS_OUT out
// to the side (rad). The wall is looked for in a band of ±LEDGE_HAND_BAND
// (× stepLength) around that height.
constexpr double kLedgeHandSpread = 0.4;
constexpr double kLedgeHandHeight = -0.08;
constexpr double kLedgeFingersOut = (25 * kPi) / 180.0;
constexpr double kLedgeHandBand = 0.1;
constexpr double kLedgeCentering = 8;
// Against an irregular wall, how much the trunk leans (rad, at most), and
// how fast it follows the wall (s).
constexpr double kLedgeMaxLean = 10 * kDeg;
constexpr double kLedgeLeanTime = 0.2;
// …and how far the hips go back to touch a wall that the chest touches
// first (× stepLength, at most).
constexpr double kLedgeMaxHipBack = 0.12;
// Asked to go in a direction less than this (cosine; 70°) along the ledge,
// it doesn't move.
constexpr double kLedgeMinAlong = std::cos((70 * kPi) / 180.0);
// Asked to go off a ledge, it looks for ground that way beyond the edge of
// the ledge, this much further (× stepLength).
constexpr double kLedgeExitProbe = 0.3;
// The most it looks for ground that way (× stepLength).
constexpr double kLedgeExitMax = 2;
// Leaving a ledge, it keeps to ledgeMaxSpeed for this many steps, and then
// speeds up at this fraction of `acceleration`.
constexpr int kLedgeExitSteps = 2;
constexpr double kLedgeExitAcceleration = 1.0 / 3.0;
// Getting on a ledge, it turns its back to the wall only once it has slowed
// down to this many times ledgeMaxSpeed.
constexpr double kLedgeTurnSpeed = 1.3;
// Along a ledge, asked to go less than this off it (rad), it goes the way
// asked instead of exactly along it.
constexpr double kLedgeAskedSnap = (15 * kPi) / 180.0;
// Getting on a ledge, the facing follows the measures of the wall with this
// time constant (s).
constexpr double kLedgeFacingTime = 0.4;
// If the ledge turns more than this (cosine; 20°), the body turns with it.
constexpr double kLedgeReface = std::cos((20 * kPi) / 180.0);
// Along a ledge, the head looks this much down (rad), and the fingers are
// open.
constexpr double kLedgeGazeDown = 8 * kDeg;
constexpr double kLedgeFingerCurl = 0.45;
// The ankle at least this far from the wall, from the back of the heel, and
// from the edge, from the toes (m).
constexpr double kLedgeFootMargin = 0.01;
// Without the mesh, how far the back sticks out behind the hips bone: at
// the hips and at the chest (× height of the hips).
constexpr double kBackHips = 0.14;
constexpr double kBackChest = 0.13;
const Vec3 kUp(0, 1, 0);
// Difference relative to the step length below which two measurements are
// considered equal.
constexpr double kTieTolerance = 1e-9;

constexpr std::array<Side, 2> kSides{{Side::kLeft, Side::kRight}};

double signOf(double x) { return x > 0 ? 1 : (x < 0 ? -1 : 0); }

// The `x` (0–1) at which `smoothstep(x)` is `y`.
double inverseSmoothstep(double y) {
  return 0.5 - std::sin(std::asin(1 - 2 * clamp(y, 0.0, 1.0)) / 3);
}

// Angle (rad, about +Y; positive = to the left) from the horizontal
// direction `a` to `b`.
double signedAngle(const Vec3& a, const Vec3& b) {
  return std::atan2(a.z * b.x - a.x * b.z, a.x * b.x + a.z * b.z);
}

// Landing pose of a foot from its flat pose: on the heel with the toes
// raised `angle` rad, or, if `angle` is negative, on the ball of the foot
// with the heel raised.
void strikeRoll(FootRoll& roll, Vec3& position, Quat& rotation, double angle) {
  if (angle >= 0) roll.roll(position, rotation, RollAbout::kHeel, -angle);
  else roll.roll(position, rotation, RollAbout::kToe, -angle);
}

FootPlacementConfig makePlacementConfig(const LocomotionConfig& config) {
  FootPlacementConfig placement = defaultFootPlacementConfig();
  placement.castHeight = config.footProbeHeight;
  placement.castDepth = config.footProbeDepth;
  placement.toeTolerance = config.footProbeTolerance;
  return placement;
}

std::optional<FootExtent> makeCombinedExtent(HumanRig& rig, const Vec3& forward) {
  const std::array<std::optional<FootExtent>, 2> measured = measureFeet(rig, forward);
  if (measured[0] && measured[1]) {
    return FootExtent{std::max(measured[0]->front, measured[1]->front),
                      std::max(measured[0]->back, measured[1]->back)};
  }
  if (measured[0]) return measured[0];
  return measured[1];
}

BackExtent makeBackDepth(HumanRig& rig, const Vec3& forward, const BackBands& backBand) {
  const std::optional<BackExtent> measured = measureBack(rig, forward);
  if (measured) return *measured;
  const double hipsHeight = backBand.hips[1] / 1.1;
  return BackExtent{kBackHips * hipsHeight, kBackChest * hipsHeight};
}

// Length of the foot (heel under the ankle → toe joint), from a fresh
// FootRoll: the same locals the leg runtimes compute.
double footLengthOf(const LegBones& leg, Node* root) {
  const FootRoll roll(leg, root);
  return std::hypot(roll.toeLocal.x - roll.heelLocal.x, roll.toeLocal.y - roll.heelLocal.y,
                    roll.toeLocal.z - roll.heelLocal.z);
}

double footLengthBoth(HumanRig& rig) {
  return (footLengthOf(rig.left, rig.root) + footLengthOf(rig.right, rig.root)) / 2;
}

}  // namespace

LocomotionController::LegRuntime::LegRuntime(const LegBones& leg, Node* characterRoot, const Vec3& forward,
                                             const LocomotionConfig& config)
    : ik(leg, forward), roll(leg, characterRoot) {
  Vec3 thigh;
  leg.thigh->getWorldPosition(thigh);
  Vec3 shinPos;
  leg.shin->getWorldPosition(shinPos);
  Vec3 poleWorld = shinPos;
  poleWorld.addScaledVector(forward, config.kneePoleDistance);
  Vec3 ankle;
  leg.foot->getWorldPosition(ankle);
  Vec3 shin = ankle;
  shin.sub(shinPos);
  Quat footQ;
  leg.foot->getWorldQuaternion(footQ);
  Vec3 toe = roll.toeLocal;
  toe.applyQuaternion(footQ);
  restAnkle = shin.angleTo(toe);
  ankleHeight = -toe.y;
  Quat rootQInv;
  characterRoot->getWorldQuaternion(rootQInv);
  rootQInv.invert();
  poleOffsetLocal.copy(poleWorld).sub(thigh).applyQuaternion(rootQInv);
}

LocomotionController::LocomotionController(HumanRig& rig, const Vec3& forward, GroundDetector& detector,
                                           const LocomotionConfig& config, double seed)
    : config(config),
      rig_(rig),
      detector_(detector),
      placementConfig_(makePlacementConfig(config)),
      placementLeft_(&detector_, rig_.root, rig_.left, placementConfig_),
      placementRight_(&detector_, rig_.root, rig_.right, placementConfig_),
      legs_{LegRuntime(rig_.left, rig_.root, forward, config), LegRuntime(rig_.right, rig_.root, forward, config)},
      combinedExtent_(makeCombinedExtent(rig_, forward)),
      backBand_(backBands(rig_)),
      backDepth_(makeBackDepth(rig_, forward, backBand_)),
      planner(rig_, std::array<FootPlacement*, 2>{{&placementLeft_, &placementRight_}}, config, forward),
      gait(config),
      pelvis(rig_, config),
      torso(rig_, config),
      arms(rig_, config),
      touch(rig_, config),
      twist(rig_),
      jumping(config),
      body(rig_.root, forward, detector_, config),
      stairs(detector_, config, footLengthBoth(rig_),
             combinedExtent_ ? &*combinedExtent_ : nullptr),
      narrowPath(detector_),
      ledgePath(detector_),
      noise_(seed) {
  rig_.root->updateWorldMatrix(true, true);
  syncPlacementConfig();
  feet[sideIndex(Side::kLeft)] = createFootTarget(Side::kLeft);
  feet[sideIndex(Side::kRight)] = createFootTarget(Side::kRight);
  body.groundLine = [this](const Vec3& position, double ground) {
    return standingGround(position, stairs.groundHeight(position, ground));
  };
  body.gapLine = [this](double fromX, double fromZ, double toX, double toZ, double ground) {
    return stairs.gapLine(fromX, fromZ, toX, toZ, ground);
  };
}

double LocomotionController::standingGround(const Vec3& position, double ground) {
  if (!std::isfinite(ground)) return ground;
  const bool idle = gait.mode == GaitMode::kIdle;
  double lower = std::numeric_limits<double>::infinity();
  bool moving = false;
  for (Side side : kSides) {
    const FootTarget& foot = feet[sideIndex(side)];
    double y = foot.planted.y;
    if (foot.phase != FootPhase::kPlanted) {
      if (idle) {
        moving = true;
        continue;
      }
      y = std::min(y, foot.swing.landing.y);
    }
    lower = std::min(lower, y - planner.placement(side).ankleHeight);
  }
  // Standing still, repositioning a foot: the ground under the root. Unless
  // it is further below than what it goes down by one step from the
  // supporting foot.
  if (moving && !(lower - ground > config.maxStepDown)) return ground;
  // Walking, over a drop deeper than a hollow it could step into, only if
  // not much more (see BRIDGE_DEPTH) and with a foot on each side (the root
  // between where one supports and where the other will support, on ground).
  const double drop = lower - ground;
  const double down = config.maxStepDown;
  if (!idle && drop > down && (drop > kBridgeDepth * down || !betweenFeet(position))) return ground;
  // What goes past STAND_SLACK (standing still) / MOVE_SLACK (moving).
  return ground + std::max(lower - ground - (idle ? kStandSlack : kMoveSlack) * config.stepLength, 0.0);
}

bool LocomotionController::betweenFeet(const Vec3& position) {
  if (body.state.airborne || jumping.phase != JumpPhase::kGrounded) return false;
  // Next to a foot on the ground (supporting, landing or taking off), up to
  // half a step over a gap (see BRIDGE_NEAR), whatever the phase of the
  // other one and wherever it goes.
  const double near = kBridgeNear * stairs.gapReach();
  for (Side side : kSides) {
    const FootTarget& foot = feet[sideIndex(side)];
    if (foot.phase == FootPhase::kSwing) continue;
    if (std::hypot(position.x - foot.planted.x, position.z - foot.planted.z) <= near) return true;
  }
  for (Side side : kSides) {
    if (feet[sideIndex(side)].phase != FootPhase::kPlanted && !planner.landingGrounded[sideIndex(side)]) return false;
  }
  // And no more than the longest step across a gap (see BRIDGE_STRETCH).
  const double reach = kBridgeStretch * stairs.gapReach();
  const auto between = [&](const Vec3& a, const Vec3& b) {
    const double dx = b.x - a.x;
    const double dz = b.z - a.z;
    const double length2 = dx * dx + dz * dz;
    if (length2 < 1e-6 || length2 > reach * reach) return false;
    const double t = ((position.x - a.x) * dx + (position.z - a.z) * dz) / length2;
    return t > 0 && t < 1;
  };
  const FootTarget& left = feet[sideIndex(Side::kLeft)];
  const FootTarget& right = feet[sideIndex(Side::kRight)];
  const Vec3& a = left.phase == FootPhase::kPlanted ? left.planted : left.swing.landing;
  const Vec3& b = right.phase == FootPhase::kPlanted ? right.planted : right.swing.landing;
  if (between(a, b)) return true;
  if (left.phase != FootPhase::kPlanted && between(left.planted, b)) return true;
  return right.phase != FootPhase::kPlanted && between(a, right.planted);
}

void LocomotionController::shift(const Vec3& offset) {
  body.shift(offset);
  torso.shift(offset);
  touch.shift(offset);
  stairs.shift(offset);
  narrowPath.shift(offset);
  ledgePath.shift(offset);
  lastRootHeight += offset.y;
  // Where the jump in progress will land (from one foot to the other or
  // over a gap).
  if (!std::isnan(leap.ground)) leap.ground += offset.y;
  for (Side side : kSides) {
    FootTarget& foot = feet[sideIndex(side)];
    foot.position.add(offset);
    foot.planted.add(offset);
    foot.swing.start.add(offset);
    foot.swing.end.add(offset);
    foot.swing.landing.add(offset);
    foot.swing.previousEnd.add(offset);
    air[sideIndex(side)].start.add(offset);
    air[sideIndex(side)].previous.add(offset);
    settleFrom[sideIndex(side)].position.add(offset);
    footPrevious[sideIndex(side)].add(offset);
  }
  // The check of repositioned feet still holds in the new place (it doesn't
  // repeat raycasts).
  settleCheck.root.premultiply(shiftMatrix.makeTranslation(offset.x, offset.y, offset.z));
}

void LocomotionController::reset() {
  syncPlacementConfig();
  planner.widthOverride = std::nullopt;
  planner.syncStepWidth();
  crouch = clamp(targetCrouch, 0.0, 1.0);
  jumping.reset();
  strideJump = std::nullopt;
  leap.pending = false;
  leap.ground = std::numeric_limits<double>::quiet_NaN();
  landingPrep = 0;
  settleBlend = 1;
  settleCheck.valid = false;
  lastFootDt = 0;
  stairs.reset();
  narrowPath.reset();
  standTarget.x = std::numeric_limits<double>::quiet_NaN();
  narrowProbe = 0;
  stillSteps = 0;
  balance = 0;
  balanceTilt = 0;
  ledgePath.reset();
  ledgeBlend = 0;
  ledgeProbe = 0;
  ledgeFaced = false;
  ledgeOn = false;
  ledgeLeaving = 0;
  ledgeExitLimit = std::numeric_limits<double>::infinity();
  ledgeLean = 0;
  ledgeHipBack = 0;
  wallSamples.fill(-std::numeric_limits<double>::infinity());
  handWall[sideIndex(Side::kLeft)] = handWall[sideIndex(Side::kRight)] = -std::numeric_limits<double>::infinity();
  planner.landingShift.set(0, 0, 0);
  stairLimit = std::numeric_limits<double>::infinity();
  groundSlope = stepSlope = plannedSlope = 0;
  slopeFrom.x = std::numeric_limits<double>::quiet_NaN();
  slopeLimit = std::numeric_limits<double>::infinity();
  stairLean = 0;
  stairSlope = 0;
  glance = 0;
  levelAhead = 0;
  glanceProbe = 0;
  stairDescent = 0;
  climb = 0;
  lastRootHeight = std::numeric_limits<double>::quiet_NaN();
  gait.minFrequency = 0;
  pivotApplied[sideIndex(Side::kLeft)] = 0;
  pivotApplied[sideIndex(Side::kRight)] = 0;
  body.reset();
  pelvis.reset();
  pelvis.forgetMotion();
  torso.reset();
  arms.reset();
  touch.reset();
  twist.reset();
  gait.reset();
  for (Side side : kSides) {
    toeBend[sideIndex(side)] = 0;
    liftoffToeBend[sideIndex(side)] = 0;
    legs_[sideIndex(side)].roll.bendToe(0);
  }
  rig_.root->updateWorldMatrix(true, true);

  for (Side side : kSides) {
    FootTarget& foot = feet[sideIndex(side)];
    displacement.set(0, 0, 0);
    planner.planLanding(side, displacement, velocity(), 0, foot.planted, foot.plantedRotation);
    foot.position.copy(foot.planted);
    foot.rotation.copy(foot.plantedRotation);
    foot.phase = FootPhase::kPlanted;
    foot.swing.t = 0;
    foot.steps = 0;
    // Orientation of the foot relative to the body at rest: twist 0.
    restFootYaw[sideIndex(side)] = wrapAngle(footYaw(side, foot.plantedRotation) - bodyYaw());
  }
}

double LocomotionController::footYaw(Side side, const Quat& rotation) {
  const FootRoll& roll = legs_[sideIndex(side)].roll;
  const Vec3 d = tmp.subVectors(roll.toeLocal, roll.heelLocal).applyQuaternion(rotation);
  return std::atan2(d.x, d.z);
}

double LocomotionController::bodyYaw() {
  const Vec3& f = body.state.forward;
  return std::atan2(f.x, f.z);
}

void LocomotionController::pivotStanceFoot(Side side, Vec3& position, Quat& rotation, double dt) {
  // With `dt`, the pivot advances towards what the twist requires, at
  // MAX_PIVOT_RATE at most.
  if (!std::isnan(dt)) {
    const double twist = wrapAngle(bodyYaw() + restFootYaw[sideIndex(side)] - footYaw(side, rotation));
    const double turning = body.state.turnRate;
    // Pivoting to turn around (more turn per step), the hip allows more
    // twist before the foot turns on the ground, as in a person.
    const double pivoting = clamp((gait.turnPerStepScale - 1) / 2, 0.0, 1.0);
    const double excess = std::abs(twist) - (kPivotTwist + (kPivotTwistTurning - kPivotTwist) * pivoting);
    const double wanted =
        (std::abs(turning) > kPivotTurning && signOf(twist) != signOf(turning)) || excess <= -kPivotSoftness
            ? 0
            : signOf(twist) * (excess >= kPivotSoftness ? excess
                                                        : (excess + kPivotSoftness) * (excess + kPivotSoftness) /
                                                              (4 * kPivotSoftness));
    const double step = kMaxPivotRate * dt;
    pivotApplied[sideIndex(side)] += clamp(wanted - pivotApplied[sideIndex(side)], -step, step);
  }
  const double amount = pivotApplied[sideIndex(side)];
  if (amount == 0) return;
  const Quat q = qPivot.setFromAxisAngle(kUp, amount);
  const Vec3 toe = tmp.copy(legs_[sideIndex(side)].roll.toeLocal).applyQuaternion(rotation).add(position);
  position.sub(toe).applyQuaternion(q).add(toe);
  rotation.premultiply(q);
}

bool LocomotionController::requestJump(const std::optional<JumpIntent>& intent) {
  if (body.state.airborne) return false;
  // Moving: from one foot to the other, from the next support (see
  // strideFrom); until then, it keeps walking.
  if (body.state.speed >= standingSpeed(config)) {
    if (strideJump || leap.pending ||
        (jumping.phase != JumpPhase::kGrounded && jumping.phase != JumpPhase::kLanding)) {
      return false;
    }
    strideJump = StrideJump{intent, 0};
    return true;
  }
  if (!jumping.request(std::numeric_limits<double>::quiet_NaN(), predictJump(intent))) return false;
  jumping.crouchScale = 1;
  rollLeap();
  return true;
}

JumpProfile LocomotionController::predictJump(const std::optional<JumpIntent>& intent, bool stride) {
  const BodyState& s = body.state;
  const LocomotionConfig& cfg = config;
  const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
  JumpProfile profile = computeJumpProfile(cfg, JumpProfileInput{s.speed, intent, std::nullopt, std::nullopt, stride});
  for (int i = 0; i < 2; i++) {
    const double ahead = profile.vx * (profile.flight + profile.takeoffTime) +
                         (profile.vx > s.speed + 1e-3 ? 0.5 * (profile.vx - s.speed) * profile.pushTime : 0);
    const Vec3 probe = tmp.copy(s.position).addScaledVector(s.travel, ahead);
    // probe is a copy; set its height on a local.
    Vec3 probePos = probe;
    probePos.y = s.position.y + cfg.groundProbeHeight;
    if (!detector_.castDown(probePos, cfg.groundProbeHeight + kJumpProbeDepth, sampleHit)) break;
    // Always both (cutting with a threshold in metres broke the similarity
    // between sizes).
    const double rise = sampleHit.point.y - ground;
    profile = computeJumpProfile(cfg, JumpProfileInput{s.speed, intent, rise, std::nullopt, stride});
  }
  return profile;
}

std::array<double, 2> LocomotionController::jumpReachSide() {
  for (Side side : kSides) reachSide[sideIndex(side)] = leapVary.arm[sideIndex(side)][1] * jumpLimbs;
  return reachSide;
}

double LocomotionController::jumpPoseSpeed() {
  const JumpController& j = jumping;
  const JumpProfile& p = j.profile;
  const double speed = body.state.speed;
  const bool forward = j.standingTakeoff() && p.vx > p.approach && (j.phase != JumpPhase::kGrounded || sticking);
  return forward ? std::min(speed, p.approach) : speed;
}

void LocomotionController::pushForward(bool liftoff) {
  const JumpController& j = jumping;
  const JumpProfile& p = j.profile;
  const BodyState& s = body.state;
  if ((j.phase != JumpPhase::kTakeoff && !liftoff) || !j.standingTakeoff() || !(p.vx > p.approach)) {
    pushed = 0;
    return;
  }
  // In the take-off frame, what was left of the push and what already flew
  // at vx (the body carries on from the next one).
  const double u = liftoff ? 1 : clamp((j.time - p.descentTime) / p.pushTime, 0.0, 1.0);
  const double along = 0.5 * (p.vx - p.approach) * p.pushTime * u * u + (liftoff ? p.vx * j.liftoffElapsed : 0);
  if (along > pushed) body.shift(tmp.copy(s.forward).multiplyScalar(along - pushed));
  pushed = liftoff ? 0 : along;
}

void LocomotionController::updateVariation(double dt) {
  const double amount = config.variation;
  noiseTime += dt;
  const double t = noiseTime;
  const auto n = [&](int channel, double rate) {
    return amount > 0 ? amount * noise_.sample(channel, t * rate) : 0;
  };
  gait.frequencyScale = 1 + 0.03 * n(0, 0.4);
  VariationNow& v = variationNow;
  v.lean = 1.5 * kDeg * n(1, 0.25);
  v.headYaw = 4 * kDeg * n(2, 0.3);
  v.headPitch = 2 * kDeg * n(3, 0.35);
  v.armLeft = 1 + 0.12 * n(4, 0.35);
  v.armRight = 1 + 0.12 * n(5, 0.35);
}

void LocomotionController::restPose() {
  pelvis.reset();
  pelvis.forgetMotion();
  torso.reset();
  arms.reset();
  touch.reset();
  twist.reset();
  for (Side side : kSides) {
    legs_[sideIndex(side)].ik.resetToRest();
    legs_[sideIndex(side)].result = std::nullopt;
    toeBend[sideIndex(side)] = 0;
    liftoffToeBend[sideIndex(side)] = 0;
    legs_[sideIndex(side)].roll.bendToe(0);
  }
}

void LocomotionController::update(double dt) {
  updateVariation(dt);
  // On a narrow path, at its level: the ground is its own (see
  // StairPlanner.level).
  stairs.level = onNarrowPath();
  stairs.setMotion(gait.blend, body.state.speed);
  stairs.update(dt);
  updateStairDescent(dt);
  syncPlacementConfig();
  updateNarrow(dt);
  const bool ledgeStop = updateLedge(dt);
  planner.syncStepWidth();

  // 0. Crouch: the current level follows the desired one; crouched, it goes
  // more slowly.
  const double crouchTarget = clamp(targetCrouch, 0.0, 1.0);
  const double crouchStep = config.crouchRate * dt;
  crouch += std::max(-crouchStep, std::min(crouchStep, crouchTarget - crouch));
  const double k = smoothstep(crouch);
  const double kb = smoothstep(balance);
  const double kl = smoothstep(ledgeBlend);
  const double stairLim = stairSpeedLimit(dt);
  const double slopeLim = slopeSpeedLimit(dt);
  body.speedLimit = std::min({config.runSpeed + (config.crouchMaxSpeed - config.runSpeed) * k,
                              config.runSpeed + (config.narrowMaxSpeed - config.runSpeed) * kb,
                              ledgeExitLimit,
                              ledgeOn ? config.ledgeMaxSpeed
                                      : config.runSpeed + (config.ledgeMaxSpeed - config.runSpeed) * kl,
                              ledgeStop ? 0.0 : std::numeric_limits<double>::infinity(), stairLim, slopeLim});
  centerOnPath(dt, kb);
  keepBackToWall(dt, kl);
  // With its back to the wall, the body is already at the distance from it
  // that its back touches (it doesn't move away).
  if (kl <= 0) backOffWall(dt);
  slideOffColliders();

  // 1–2. Body: speed and advance of the root over the ground. The hips go
  // back to their rest pose without recomputing matrices: the body updates
  // the whole skeleton afterwards.
  pelvis.reset(false);
  body.update(dt);
  // It was stopped by a change of level it didn't know: it remembers it (to
  // keep the feet off it and back away from it).
  if (body.ledge.lengthSq() > 0) {
    stairs.noteLedge(body.state.position, body.ledge, body.state.groundHeight);
  }
  worldQuaternion(rig_.root, qRoot);

  // 2b. Jump: take-off (vertical velocity) and landing. The take-off frame
  // is still solved supported (end of the preparation); the body starts
  // rising from the next one.
  const bool held = body.state.speed <= kGapJumpStill * config.walkSpeed && targetSpeed() > 0 &&
                    body.speedLimit < kGapJumpStill * config.walkSpeed;
  heldTime = held ? heldTime + dt : 0;
  updateGapJump();
  updateStrideJump(dt);
  const std::optional<JumpEvent> jumpEvent =
      jumping.update(dt, body.state, targetSpeed() > 0 && body.speedLimit > 0);
  pushForward(jumpEvent == JumpEvent::kLiftoff);
  poseSpeed = jumpPoseSpeed();
  if (jumpEvent == JumpEvent::kLiftoff) {
    if (leap.pending) {
      body.leap(leap.up, leap.speed, leap.heading, jumping.liftoffElapsed);
    } else {
      // Faster forward than it was going (a long jump from standing): it
      // takes off at vx in the direction it faces.
      const JumpProfile& p = jumping.profile;
      const BodyState& s = body.state;
      if (p.vx > p.approach) body.leap(p.vy, p.vx, s.heading, jumping.liftoffElapsed);
      else body.jump(p.vy, jumping.liftoffElapsed);
    }
    if (!leap.pending) leap.ground = std::numeric_limits<double>::quiet_NaN();
    leap.pending = false;
  } else if (jumpEvent == JumpEvent::kLanded) {
    if (!std::isnan(leap.ground) && leap.oneFoot) landLeap(dt);
    else land();
    leap.ground = std::numeric_limits<double>::quiet_NaN();
    stairs.leaping = false;
    stairs.crossHeld = false;
  }
  const bool inAir = body.state.airborne && jumpEvent != JumpEvent::kLiftoff;

  if (inAir) {
    // 3–4 (in the air). Feet tucked; before touching the ground they extend
    // towards the landing.
    updateAirFeet(dt);
    lastFootDt = 0;
  } else {
    // 3. Gait: mode, phase and take-off/landing events.
    updateGaitMode(dt);
    const double angularSpeed = std::abs(body.state.turnRate);
    const std::vector<GaitEvent> events = gait.update(dt, poseSpeed, angularSpeed);
    for (const GaitEvent& event : events) {
      FootTarget& foot = feet[sideIndex(event.side)];
      if (event.type == GaitEventType::kTouchdown) {
        ledgeLeaving = std::max(ledgeLeaving - 1, 0);
        foot.planted.copy(foot.swing.landing);
        foot.plantedRotation.copy(foot.swing.landingRotation);
        if (stairs.leaping) leapFrom(event.side);
        else if (strideJump) strideFrom(event.side);
        leapUnchecked = stairs.leaping ? std::nullopt : std::optional<Side>(event.side);
        pivotApplied[sideIndex(event.side)] = 0;
        landed[sideIndex(event.side)] = true;
        foot.steps++;
        // Without moving or turning: turning in place, it isn't
        // repositioning its feet yet.
        const bool still = speed() < kIdleSpeed * config.walkSpeed && !body.isTurning();
        stillSteps = still ? stillSteps + 1 : 0;
        // Support according to the greater of the speed now and the one it
        // will have at take-off.
        const double stanceTime = gait.stanceDuration(speed(), angularSpeed);
        body.predict(stanceTime, midStanceDisplacement, midStanceVelocity);
        const double fastest = std::max(speed(), midStanceVelocity.length());
        const double duty = gait.dutyAt(fastest);
        // Going down a flight of stairs, the back foot takes off earlier
        // (less time supported). With its back to the wall, more time with
        // both feet supported: the weight goes from one foot to the other
        // slowly.
        const double stairDuty = duty + (std::min(kStairDownDuty, duty) - duty) * stairDescent;
        gait.duty[sideIndex(event.side)] =
            stairDuty + (std::max(kLedgeDuty, stairDuty) - stairDuty) * smoothstep(ledgeBlend);
      } else {
        beginSwing(foot, dt);
      }
    }

    if (settleBlend < 1) settleBlend = std::min(settleBlend + dt / kIdleSettleTime, 1.0);

    // 4. Feet: pose according to the state of the gait.
    //    PLANT: lands on the heel and lowers the toes · PLANTED: flat
    //    LIFT: raises the heel over the toes · SWING: trajectory in the air
    for (Side side : kSides) {
      FootTarget& foot = feet[sideIndex(side)];
      FootRoll& roll = legs_[sideIndex(side)].roll;
      footPrevious[sideIndex(side)].copy(foot.position);
      foot.phase = gait.footState(side);
      if (foot.phase == FootPhase::kSwing) {
        toeOffLevel[sideIndex(side)] = 0;
        foot.swing.t = gait.swingProgress(side);
        retargetSwing(foot);
        evaluateSwing(foot.swing, foot.swing.t, foot.swing.height, foot.position, foot.rotation, 1 - gait.blend,
                      gait.pace);
        // On a ledge, the foot in the air doesn't come closer to the wall
        // than where it supports (see keepOnLedge).
        if (ledgeFaced && ledgeBlend > 0) {
          const double min = stairs.heelBack() + kLedgeFootMargin;
          const double d = ledgePath.fromWall(foot.position);
          if (d < min) foot.position.addScaledVector(ledgePath.out, (min - d) * smoothstep(ledgeBlend));
        }
        // The toes, bent at toe-off, go back to their rest pose at the
        // start of the swing.
        toeBend[sideIndex(side)] = liftoffToeBend[sideIndex(side)] * (1 - smoothstep(foot.swing.t / kToeRelax));
        continue;
      }
      foot.position.copy(foot.planted);
      foot.rotation.copy(foot.plantedRotation);
      pivotStanceFoot(side, foot.position, foot.rotation, dt);
      if (settleBlend < 1) {
        // Just stopped: from the rolled foot to the flat supported one.
        const double s = smoothstep(settleBlend);
        foot.position.lerpVectors(settleFrom[sideIndex(side)].position, foot.position, s);
        foot.rotation.slerpQuaternions(settleFrom[sideIndex(side)].rotation, qPivot.copy(foot.rotation), s);
      }
      const double kk = smoothstep(gait.stateProgress(side));
      if (foot.phase != FootPhase::kLift) pushOff[sideIndex(side)] = 0;
      toeBend[sideIndex(side)] = foot.phase == FootPhase::kLift
                                     ? std::max(heelLift() * liftCurve(gait.stateProgress(side)),
                                                pushOff[sideIndex(side)])
                                     : 0;
      if (foot.phase == FootPhase::kLift) roll.roll(foot.position, foot.rotation, RollAbout::kToe, toeBend[sideIndex(side)]);
      // Only a foot that just landed lowers the toes from the heel: setting
      // off from standing still, the phase can resume inside the PLANT
      // window with the foot already flat (it jumped a frame). And from the
      // angle the swing ended with.
      if (foot.phase == FootPhase::kPlant && landed[sideIndex(side)]) {
        strikeRoll(roll, foot.position, foot.rotation, foot.swing.heelStrike * (1 - kk));
      }
      // Just fallen from a jump from standing: from the toes or the heel to
      // flat (see JumpController.landingRoll).
      if (foot.phase == FootPhase::kPlanted) strikeRoll(roll, foot.position, foot.rotation, jumping.landingRoll());
      // With both feet, the one that arrives late goes down to its place in
      // LANDING_LATE.
      const double late = leapVary.lateTime;
      if (foot.phase == FootPhase::kPlanted && side == leapVary.lateSide && late > 0 &&
          jumping.phase == JumpPhase::kLanding && jumping.time < late) {
        foot.position.addScaledVector(lateOffset, 1 - smoothstep(jumping.time / late));
      }
      // Jump: final push-off with the toes (the feet in LIFT already have
      // the heel raised). Each foot reaches it progressively from when it
      // supports.
      const double toeOff = std::min(jumping.toeOff(), toeOffLevel[sideIndex(side)] + dt / kToeOffRamp);
      toeOffLevel[sideIndex(side)] = toeOff;
      if (toeOff > 0 && foot.phase != FootPhase::kLift) {
        toeBend[sideIndex(side)] = ((jumping.profile.toeOff * kPi) / 180.0) * toeOff;
        roll.roll(foot.position, foot.rotation, RollAbout::kToe, toeBend[sideIndex(side)]);
      }
      liftoffToeBend[sideIndex(side)] = toeBend[sideIndex(side)];
    }
    lastFootDt = dt;
  }

  // Jumping a gap from one foot to the other, in the preparation: the knee
  // in front goes up (see LEAP_DRIVE). (Also in the take-off frame, fully:
  // the flight comes out of it.)
  if (!leap.pending && jumpEvent != JumpEvent::kLiftoff) driveFrom = std::numeric_limits<double>::quiet_NaN();
  if (leap.oneFoot && !inAir && (leap.pending || jumpEvent == JumpEvent::kLiftoff)) {
    leapDrive(jumpEvent == JumpEvent::kLiftoff ? 1 : jumping.takeoffProgress());
  }

  // 5. Weight: the body moves towards the supporting foot (or feet) (in the
  // air, none). Support point of each foot = contact of the heel with the
  // ground in its supported pose.
  for (Side side : kSides) {
    FootTarget& foot = feet[sideIndex(side)];
    contacts[sideIndex(side)]
        .copy(legs_[sideIndex(side)].roll.heelLocal)
        .applyQuaternion(foot.plantedRotation)
        .add(foot.planted);
  }
  body.updateWeightShift(dt, contacts,
                         std::array<double, 2>{{inAir ? 0 : gait.supportWeight(Side::kLeft),
                                                inAir ? 0 : gait.supportWeight(Side::kRight)}});

  // 6. Hips: moved towards the support, oriented according to the steps and
  // low enough to reach both feet. Crouching: lower, somewhat back (balance)
  // and tilted forward. Jumping: they sink preparing and cushioning; in the
  // air the legs don't limit the height until they prepare to land.
  const BodyState& bodyState = body.state;
  const LocomotionConfig& cfg = config;
  // With its back to an irregular wall, the hips back if the chest touches
  // it first (see keepBackToWall).
  hipShift.copy(bodyState.shift).addScaledVector(bodyState.forward, -k * cfg.crouchHipBack - ledgeHipBack);
  const double maxReach = kWalkMaxReach + (kRunMaxReach - kWalkMaxReach) * gait.blend;
  for (Side side : kSides) {
    Vec3& reachAnkle = reachAnkles[sideIndex(side)];
    reachAnkle.copy(feet[sideIndex(side)].position);
    if (canPushOff(side)) pushOffPose(feet[sideIndex(side)], kStairMaxHeelLift, reachAnkle, pushRotation);
  }
  {
    PelvisMotion motion;
    motion.forward = bodyState.forward;
    motion.supportWeights = bodyState.supportWeights;
    motion.speed = poseSpeed;
    motion.targetHeight = (inAir ? airHeight() : runHeight()) - k * cfg.crouchDepth + jumping.hipOffset();
    motion.standHeight = planner.standHeight();
    motion.extraPitch = (k * cfg.crouchPelvisTilt * kPi) / 180.0;
    motion.reachWeights = inAir ? std::array<double, 2>{{landingPrep, landingPrep}}
                                : std::array<double, 2>{{reachWeight(Side::kLeft), reachWeight(Side::kRight)}};
    // Supporting knees (only when walking; running, the reach limits rule
    // as before).
    motion.kneeBend = std::array<double, 2>{{stanceKnee(Side::kLeft), stanceKnee(Side::kRight)}};
    motion.kneeWeights = inAir ? std::array<double, 2>{{0, 0}}
                               : std::array<double, 2>{{gait.supportWeight(Side::kLeft) * (1 - gait.blend),
                                                        gait.supportWeight(Side::kRight) * (1 - gait.blend)}};
    motion.maxReach = maxReach;
    motion.reachAnkles = reachAnkles;
    // Running, the legs start and stop limiting abruptly (stretched
    // take-off, landing).
    motion.limitRounding = gait.blend;
    motion.dt = dt;
    motion.obliquity = inAir ? 0 : pelvisObliquity();
    // With its back to the wall, the pelvis doesn't turn or sway forward
    // (it goes sideways).
    if (gait.mode != GaitMode::kIdle) motion.rotation = pelvisRotation() * (1 - kl);
    motion.tilt = inAir ? 0 : pelvisTiltWave() * (1 - kl);
    if (!inAir) {
      effectiveSwingEnd(feet[sideIndex(Side::kLeft)].swing, feet[sideIndex(Side::kLeft)].swing.t,
                        landingEnds[sideIndex(Side::kLeft)]);
      effectiveSwingEnd(feet[sideIndex(Side::kRight)].swing, feet[sideIndex(Side::kRight)].swing.t,
                        landingEnds[sideIndex(Side::kRight)]);
      motion.landings = landingEnds;
    }
    motion.landingWeights =
        std::array<double, 2>{{landingAnticipation(Side::kLeft), landingAnticipation(Side::kRight)}};
    const std::array<Vec3, 2> ankles{{feet[sideIndex(Side::kLeft)].position, feet[sideIndex(Side::kRight)].position}};
    pelvis.update(ankles, &hipShift, &motion);
  }
  if (jumpEvent == JumpEvent::kLiftoff) beginAir(dt);
  for (Side side : kSides) air[sideIndex(side)].previous.copy(feet[sideIndex(side)].position);
  pushOffStairs(maxReach);

  // 7. IK of each leg.
  for (Side side : kSides) {
    LegRuntime& leg = legs_[sideIndex(side)];
    FootTarget& foot = feet[sideIndex(side)];
    worldPosition(leg.ik.leg.thigh, pole);
    pole.add(tmp.copy(leg.poleOffsetLocal).applyQuaternion(qRoot));
    leg.result = leg.ik.solve(foot.position, pole, foot.rotation);
    if (foot.phase == FootPhase::kSwing && gait.blend > 0 && !inAir) swingAnkle(side);
    // In the air after a jump, the toes go back to their rest pose.
    if (inAir) toeBend[sideIndex(side)] *= std::exp(-dt / (kToeRelax * jumping.profile.tuckTime));
    leg.roll.bendToe(toeBend[sideIndex(side)]);
  }

  // 8. Torso: counter-rotation, compensation, lean and stable head. On
  // stairs, somewhat more leaned (more going up than going down).
  const double slope = clamp(stairs.slope(bodyState.position, bodyState.travel), -1.0, 1.0);
  const double stairLeanTarget = (slope > 0 ? kStairLeanUp * slope : -kStairLeanDown * slope) * kDeg;
  stairLean += (stairLeanTarget - stairLean) * (1 - std::exp(-dt / kStairLeanTime));
  stairSlope += (slope - stairSlope) * (1 - std::exp(-dt / kStairLeanTime));
  // Looking at the first step: one step ahead and not yet on the stairs.
  const bool walking = !bodyState.airborne && bodyState.speed > 0.2 && gait.blend < 0.5;
  glanceProbe -= dt;
  if (!walking) {
    levelAhead = 0;
  } else if (glanceProbe <= 0) {
    glanceProbe = kGlanceInterval;
    tmp.copy(bodyState.position).addScaledVector(bodyState.travel, kGlanceAhead * cfg.stepLength);
    tmp.y = bodyState.groundHeight + cfg.groundProbeHeight;
    levelAhead = detector_.castDown(tmp, cfg.groundProbeHeight + cfg.groundProbeDepth, sampleHit)
                     ? sampleHit.point.y - bodyState.groundHeight
                     : 0;
  }
  const double glanceTarget =
      walking && std::abs(levelAhead) > kGlanceStep * cfg.maxStepUp && std::abs(stairSlope) < 0.25 ? kGlance : 0;
  glance += (glanceTarget - glance) * (1 - std::exp(-dt / kGlanceTime));
  // With its back to the wall: the trunk doesn't lean forward (except to
  // follow an irregular wall, ledgeLean) and the head looks a little where
  // it goes and down.
  const double gaze = -signOf(bodyState.facingOffset) * kl * cfg.ledgeGaze * kDeg;
  {
    TorsoMotion motion;
    motion.forward = bodyState.forward;
    TorsoPelvisAngles pa;
    pa.yaw = pelvis.angles.yaw;
    pa.roll = pelvis.angles.roll;
    pa.pitch = pelvis.angles.pitch;
    pa.tilt = pelvis.angles.tilt;
    motion.pelvis = pa;
    motion.acceleration = bodyState.acceleration * (1 - kl);
    motion.turnRemaining = body.turnRemaining();
    motion.speed = poseSpeed;
    motion.angularVelocity = bodyState.angularVelocity;
    motion.dt = dt;
    motion.extraLean = (((cfg.walkLean + (gait.run(cfg.jogLean, cfg.runLean) - cfg.walkLean) * gait.blend +
                          k * cfg.crouchLean) *
                             kPi) /
                            180.0 +
                        jumping.lean() + variationNow.lean + stairLean + leapLean()) *
                           (1 - kl) +
                       ledgeLean;
    motion.airborne = bodyState.airborne;
    TorsoHeadOffset headOffset;
    headOffset.yaw = variationNow.headYaw + gaze;
    headOffset.pitch = variationNow.headPitch + glance + jumping.gaze() +
                       kDownGaze * std::max(-stairSlope, 0.0) + kb * cfg.narrowGaze * kDeg + kl * kLedgeGazeDown;
    motion.headOffset = headOffset;
    motion.headNod = 1 / (1 + kStairHeadSteady * std::abs(stairSlope));
    motion.running = gait.blend;
    torso.update(motion);
  }

  // 9. Arms: relaxed and in opposition to the legs.
  const LocomotionConfig& c = cfg;
  const auto mix = [&](double walk, double run) { return gait.mix(walk, run); };
  // Standing still, the arms hang more relaxed; setting off, they go to the
  // walking pose.
  const double idle = 1 - smoothstep(poseSpeed / (kIdleArmsSpeed * c.walkSpeed));
  const auto relax = [&](double moving, double still) { return moving + (still - moving) * idle; };
  // Walking, the swing grows with speed more than the step does.
  const double walkSwing = c.armSwing * std::min(std::sqrt(poseSpeed / c.walkSpeed), kMaxArmSwingGain);
  // Touching: walking or standing, with the feet on the ground. Going up or
  // down (stairs, ramps), how much the ground under the body rises: where
  // the shoulder will be when the hand gets there.
  const double rootHeight = bodyState.position.y;
  if (bodyState.airborne) {
    climb = 0;
  } else if (dt > 0 && std::isfinite(lastRootHeight)) {
    climb += ((rootHeight - lastRootHeight) / dt - climb) * (1 - std::exp(-dt / kClimbTime));
  }
  lastRootHeight = rootHeight;
  touch.update(touchMotion(dt), surfaces);
  braceOnWall(kl);
  // Balancing, with a hand supported on something, it already holds itself:
  // the other arm goes down almost to the normal pose (narrowTouchRelax)
  // and stops correcting.
  const double steadied = std::max(touch.weight(Side::kLeft), touch.weight(Side::kRight)) * c.narrowTouchRelax;
  const double kArms = kb * (1 - steadied);
  // With its back to the wall: the arms hang by the body, somewhat open and
  // back (the hands on the wall), without swinging.
  const auto balancing = [&](double normal, double narrow, double ledge) {
    const double value = normal + (narrow - normal) * kArms;
    return value + (ledge - value) * kl;
  };
  // Jumping from standing, the arms go far and fast: forearm and hand,
  // firmer (see LEAP_LIMB_STIFFNESS).
  const bool fromStanding = jumping.phase != JumpPhase::kGrounded && jumping.standingTakeoff();
  jumpLimbs = fromStanding ? 1 - (1 - jumpLimbs) * std::exp(-dt / (kLeapArmFade / 2))
                           : jumpLimbs * std::exp(-dt / kLeapArmFade);
  const double elbowBend = balancing(relax(mix(c.elbowBend, c.runElbowBend), c.idleElbowBend), c.narrowElbowBend,
                                     c.ledgeElbowBend) +
                           k * c.crouchElbowBend + kStandingElbow * jumpLimbs;
  leapArms(dt, elbowBend);
  balanceTilt = kArms * c.narrowArmTilt * noise_.sample(20, noiseTime * kNarrowTiltRate);
  {
    ArmMotion motion;
    motion.forward = bodyState.forward;
    motion.feetAhead = tmp.subVectors(feet[sideIndex(Side::kRight)].position, feet[sideIndex(Side::kLeft)].position)
                           .dot(bodyState.forward);
    // Running fully, the stride at runSpeed (runStepLength is only the
    // maximum and would leave it short).
    motion.stepLength =
        mix(c.walkSpeed / c.stepFrequency, gait.run(c.jogStepLength, std::min(c.runSpeed / c.runStepFrequency, c.runStepLength)));
    motion.dt = dt;
    motion.acceleration = bodyState.acceleration;
    motion.swingScale = std::array<double, 2>{{variationNow.armLeft, variationNow.armRight}};
    motion.touch = std::array<double, 2>{{touch.weight(Side::kLeft), touch.weight(Side::kRight)}};
    motion.shoulderTilt = torso.shoulderLineTilt;
    // Running, the arms go in step with the opposite leg (walking, somewhat
    // behind, like pendulums).
    motion.lead = gait.blend;
    // Balancing: arms open, almost without swinging, with slow corrections
    // (one up and the other down).
    ArmPose pose;
    pose.armAbduction = balancing(relax(mix(c.armAbduction, c.runArmAbduction), c.idleArmAbduction),
                                  c.narrowArmAbduction, c.ledgeArmAbduction) +
                        jumping.armSpread();
    pose.elbowBend = elbowBend;
    pose.armSwing = balancing(mix(walkSwing, gait.run(c.jogArmSwing, c.runArmSwing)), c.narrowArmSwing, 0);
    pose.elbowSwingBend = balancing(mix(c.elbowSwingBend, c.runElbowSwingBend), 0, 0);
    pose.armForward = balancing(relax(c.armForward, c.idleArmForward) -
                                    mix(kArmSwingBack * walkSwing,
                                        gait.run(kJogArmSwingBack * c.jogArmSwing, kRunArmSwingBack * c.runArmSwing)),
                                c.narrowArmForward, c.ledgeArmForward) +
                      k * c.crouchArmForward;
    pose.armForwardSide = leapArmSide;
    pose.armReach = jumping.armReach();
    pose.armReachSide = jumpReachSide();
    pose.limbStiffness = 1 + (kLeapLimbStiffness - 1) * std::max(leapLimbs, jumpLimbs);
    pose.elbowBendSide = leapElbowSide;
    pose.abductionTilt = balanceTilt;
    pose.fingerCurl = balancing(mix(c.fingerCurl, c.fingerCurl * kRunFingerCurl), kNarrowFingerCurl, kLedgeFingerCurl);
    pose.armInward = balancing(mix(0.0, c.runArmInward), 0, 0);
    motion.pose = pose;
    arms.update(motion);
  }

  touch.apply();

  // 10. Twist of arms and legs: distributes the axial turn left by the IK
  // and the arms.
  twist.update();

  worldPosition(rig_.hips, body.state.com);
}

double LocomotionController::bodyRadius() const { return kBodyRadius * config.stepLength; }

double LocomotionController::bodyHeight() const { return kBodyHeight * config.stepLength; }

void LocomotionController::slideOffColliders() {
  Colliders* colliders = this->colliders;
  const BodyState& s = body.state;
  if (!colliders || s.airborne) return;
  colliders->update();
  const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
  const double room = bodyRadius();
  Vec3& away = this->away;
  const double d = colliders->distance(s.position.x, s.position.z, ground + config.maxStepUp, ground + bodyHeight(), &away);
  if (d >= room) return;
  body.drift.addScaledVector(away, room - d);
  const double into = -(s.travel.x * away.x + s.travel.z * away.z);
  if (into > 0) body.speedLimit = std::min(body.speedLimit, config.walkSpeed * (1 - into));
}

void LocomotionController::backOffWall(double dt) {
  const BodyState& s = body.state;
  const double unit = config.walkSpeed / 1.4;
  if (s.airborne || s.speed > kWallBackOffBelow * unit) return;
  const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
  const double push = stairs.wallPush(s.position, stairs.toeFront() + stairs.heelBack(), backOff, ground);
  if (push <= 0) return;
  body.drift.copy(backOff).multiplyScalar(std::min(kWallBackOffSpeed * unit * dt, push) / push);
}

double LocomotionController::speedForStep(double length) {
  double lo = 0;
  double hi = config.runSpeed;
  for (int i = 0; i < 20; i++) {
    const double v = (lo + hi) / 2;
    if (v / gait.stepFrequencyFor(v) > length) hi = v;
    else lo = v;
  }
  return lo;
}

double LocomotionController::slopeSpeedLimit(double dt) {
  const LocomotionConfig& cfg = config;
  const BodyState& s = body.state;
  // The ground under the body: how much it rose or fell over the last it
  // advanced (SLOPE_WINDOW).
  if (s.airborne || jumping.phase != JumpPhase::kGrounded || !std::isfinite(s.groundHeight)) {
    stepSlope = plannedSlope = 0;
    slopeFrom.x = std::numeric_limits<double>::quiet_NaN();
  } else if (std::isnan(slopeFrom.x)) {
    slopeFrom.set(s.position.x, s.groundHeight, s.position.z);
  } else {
    const double run = std::hypot(s.position.x - slopeFrom.x, s.position.z - slopeFrom.z);
    if (run >= kSlopeWindow * cfg.stepLength) {
      // More than one step besides what the steepest slope it walks would
      // go up or down over that stretch: an edge or a gap (the stairs take
      // care of them), not a slope.
      const double rise = s.groundHeight - slopeFrom.y;
      const double slope = run * std::tan((std::min(cfg.maxSlope, 60.0) * kPi) / 180.0);
      stepSlope = rise > cfg.maxStepUp + slope || rise < -cfg.maxStepDown - slope ? 0 : rise / run;
      slopeFrom.set(s.position.x, s.groundHeight, s.position.z);
    } else if (s.speed < kIdleSpeed * cfg.walkSpeed) {
      stepSlope = 0;
    }
  }
  // And the one it sees ahead (see StairPlanner.slopeAhead), to brake before
  // entering it.
  const double ahead = s.airborne ? 0 : stairs.slopeAhead(s.position, s.travel);
  // On stairs (with the ground under the body flat: a tread), the stairs
  // take it: one step per tread.
  const double treads = s.groundUp > kSlopeFlat ? stairs.blend : 0;
  // The steepest of the three: under the body, that of the planned step and
  // that ahead.
  const double edge = std::tan((std::min(cfg.maxSlope, 60.0) * kPi) / 180.0) + cfg.maxStepUp / cfg.stepLength;
  const double planned = std::abs(plannedSlope) > edge ? 0 : plannedSlope;
  double steepest = stepSlope;
  for (double v : {planned, ahead}) {
    if (std::abs(v) > std::abs(steepest)) steepest = v;
  }
  const double target = steepest * (1 - treads);
  groundSlope += (target - groundSlope) * (1 - std::exp(-dt / kSlopeTime));
  const double rise = kSlopeStepRise * (groundSlope > 0 ? cfg.maxStepUp : cfg.maxStepDown);
  const double slope = std::abs(groundSlope);
  double limit = slope > 1e-3 && rise > 0 ? speedForStep(rise / slope) : std::numeric_limits<double>::infinity();
  if (limit >= cfg.runSpeed) limit = std::numeric_limits<double>::infinity();
  // When the slope ends, it is released gradually (as when stairs end).
  if (limit > slopeLimit) limit = slopeLimit + kStairRelease * cfg.acceleration * dt;
  slopeLimit = limit >= cfg.runSpeed ? std::numeric_limits<double>::infinity() : limit;
  return slopeLimit;
}

double LocomotionController::stairSpeedLimit(double dt) {
  StairPlanner& stairs = this->stairs;
  double limit = std::numeric_limits<double>::infinity();
  if (stairs.run > 0 && stairs.blend > 0) {
    // Step equal to the tread.
    limit = config.runSpeed + (speedForStep(stairs.run) - config.runSpeed) * stairs.blend;
  }
  // Supporting the foot at the edge of a gap to cross it with the next step:
  // slowly until that step.
  if (stairs.gapWait) limit = std::min(limit, stairs.gapWaitSpeed());
  // Crossing it, without speeding up.
  if (stairs.gapCrossing) limit = std::min(limit, std::max(body.state.speed, stairs.gapWaitSpeed()));
  // When the stairs end (or the gap is crossed), the limit is released
  // gradually.
  if (limit > stairLimit) limit = stairLimit + kStairRelease * config.acceleration * dt;
  stairLimit = limit >= config.runSpeed ? std::numeric_limits<double>::infinity() : limit;
  // Where it goes and where it is turning: turning towards the wall very
  // close to it, when it had it in front it no longer had room to brake.
  const BodyState& s = body.state;
  // With its back to the wall of a ledge that continues ahead, its edges
  // (the wall and that of the drop) are taken by the ledge; where the ledge
  // ends (or a wall closes it), the guard returns.
  if (onLedge() && ledgePath.ledge) return limit;
  const Vec3& turning = turnDirection.copy(s.travel).applyAxisAngle(kUp, body.headingTarget() - s.heading);
  // It stops with the feet in front of the riser: the toes, a heel from it.
  // Measured perpendicular to the edge.
  const double clearance = stairs.toeFront() + stairs.heelBack();
  // From the ground under the root (on stairs, the root goes along a line
  // between the steps).
  const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
  // On a narrow path, also its sides that can't be stepped down from.
  const double side = std::min(narrowRoom(s.travel), narrowRoom(turning));
  const double ahead = std::min({stairs.wallAhead(s.position, s.travel, clearance, ground),
                                 stairs.wallAhead(s.position, turning, clearance, ground), side,
                                 // A slope steeper than maxSlope: like a wall.
                                 stairs.steepAhead(s.position, s.travel, clearance),
                                 stairs.steepAhead(s.position, turning, clearance)});
  if (std::isfinite(ahead)) {
    // With half the deceleration: the braking has a ramp (speedEasing) and
    // it overshot.
    const double room = std::max(ahead, 0.0);
    limit = std::min(limit, std::sqrt(config.deceleration * room));
  }
  return limit;
}

void LocomotionController::updateStairDescent(double dt) {
  const BodyState& s = body.state;
  const double target = clamp(-stairs.slope(s.position, s.travel) / kStairDownSlope, 0.0, 1.0);
  stairDescent += (target - stairDescent) * (1 - std::exp(-dt / kStairLeanTime));
  gait.minFrequency = kStairDownFrequency * stairDescent;
}

void LocomotionController::syncPlacementConfig() {
  placementConfig_.castHeight = config.footProbeHeight;
  placementConfig_.castDepth = config.footProbeDepth;
  placementConfig_.toeTolerance = config.footProbeTolerance;
  // The placements hold a copy of this config (see the header note), so the
  // sync is written into them too.
  placementLeft_.config = placementConfig_;
  placementRight_.config = placementConfig_;
}

double LocomotionController::predictTravel(double t, Vec3& out) {
  const double yaw = body.predict(t, out, predictVelocity);
  const double length = out.length();
  if (length > travelLimit) out.multiplyScalar(travelLimit / length);
  return yaw;
}

TouchMotion LocomotionController::touchMotion(double dt) {
  const BodyState& state = body.state;
  TouchMotion motion;
  motion.dt = dt;
  motion.forward = state.forward;
  motion.velocity = state.velocity;
  motion.climb = climb;
  // With its back to the wall of a ledge, no: the hands already go on it.
  motion.allowed = !state.airborne && jumping.phase == JumpPhase::kGrounded && gait.blend < kTouchMaxRunBlend &&
                   ledgeBlend <= 0;
  motion.still = gait.mode == GaitMode::kIdle;
  motion.position = state.position;
  motion.turnRate = state.turnRate;
  motion.predict = [this](double t, Vec3& out) { return predictTravel(t, out); };
  return motion;
}

double LocomotionController::ikError(Side side) const {
  const std::optional<TwoBoneIKResult>& result = legs_[sideIndex(side)].result;
  return result ? result->error : 0;
}

void LocomotionController::updateGaitMode(double dt) {
  // Taking off from standing still: the feet, supported (the body advances
  // pushing and doesn't have to take a step).
  if (jumping.phase == JumpPhase::kTakeoff && jumping.standingTakeoff() && gait.mode == GaitMode::kIdle) return;
  // Landing stuck: still (the feet supported) while it brakes; afterwards,
  // as usual.
  if (sticking) {
    if (speed() > kIdleSpeed * config.walkSpeed && jumping.phase == JumpPhase::kLanding) return;
    sticking = false;
    body.brakeBoost = 1;
  }
  // Braked completely by a limit (in front of a step it can't climb), it
  // doesn't want to move.
  const bool wantsToMove = (targetSpeed() > 0 && body.speedLimit > 0) || speed() > kIdleSpeed * config.walkSpeed ||
                           body.isTurning();
  if (wantsToMove) {
    setGaitMode(GaitMode::kWalk);
    return;
  }
  if (gait.mode == GaitMode::kIdle) {
    if (!feetSettledIdle(dt)) setGaitMode(GaitMode::kWalk);
  } else if (gait.doubleSupport() && feetSettled()) {
    setGaitMode(GaitMode::kIdle);
  }
}

bool LocomotionController::feetSettled() {
  const LocomotionConfig& c = config;
  const double maxAngle = (c.idleTurnThreshold * kPi) / 180.0;
  const Vec3& forward = body.state.forward;
  const double maxStagger = kIdleStagger * c.stepLength;
  // Balancing, the feet are repositioned with less sideways error: on a
  // narrow path, 2 cm is plenty. Only the first steps without moving (see
  // NARROW_SETTLE_STEPS).
  const double tight = stillSteps < kNarrowSettleSteps ? kNarrowSettle * smoothstep(balance) : 0;
  const double maxAcross = c.idleStepThreshold * (1 - tight);
  const bool onPath = onNarrowPath();
  double along = 0;
  for (Side side : kSides) {
    // On stairs, the place of the foot is that of the tread (without extra
    // raycasts, see StairPlanner); if it isn't where it is, it repositions
    // even if it is only a little ahead: it would be stepping on an edge.
    bool onTread = false;
    const SettleErrorResult e = planner.settleError(
        feet[sideIndex(side)], settleOffset, [&](Vec3& target, Quat& rotation) {
          if (onLedge()) {
            if (keepOnLedge(target)) planner.placeLanding(side, target, 0, target, rotation);
          } else if (!onPath) {
            onTread = planStairLanding(side, feet[sideIndex(side)].planted, 0, target, rotation, false);
          } else {
            keepOnPath(target, 0);
          }
        });
    const double ahead = settleOffset.dot(forward);
    const double across = std::sqrt(std::max(e.distance * e.distance - ahead * ahead, 0.0));
    const double maxAhead = onTread ? c.idleStepThreshold : maxStagger;
    if (across >= maxAcross || std::abs(ahead) >= maxAhead || e.angle >= maxAngle) return false;
    along += ahead / 2;
  }
  return std::abs(along) < std::max(maxStagger / 2, c.idleStepThreshold);
}

bool LocomotionController::feetSettledIdle(double dt) {
  SettleCheck& check = settleCheck;
  const Mat4& root = rig_.root->matrixWorld;
  check.age += dt;
  if (!check.valid || check.age >= kIdleRecheckTime || !root.equals(check.root)) {
    check.settled = feetSettled();
    check.valid = true;
    check.age = 0;
    check.root.copy(root);
  }
  return check.settled;
}

void LocomotionController::setGaitMode(GaitMode mode) {
  if (gait.mode == mode) return;
  gait.mode = mode;
  settleCheck.valid = false;
  if (mode == GaitMode::kIdle) {
    landed[sideIndex(Side::kLeft)] = false;
    landed[sideIndex(Side::kRight)] = false;
    settleBlend = 0;
    for (Side side : kSides) {
      settleFrom[sideIndex(side)].position.copy(feet[sideIndex(side)].position);
      settleFrom[sideIndex(side)].rotation.copy(feet[sideIndex(side)].rotation);
    }
  } else {
    settleBlend = 1;
  }
}

void LocomotionController::beginSwing(FootTarget& foot, double dt) {
  SwingState& swing = foot.swing;
  swing.t = 0;
  swing.retargetFrom = 1;
  swing.start.copy(foot.position);
  swing.startRotation.copy(foot.rotation);

  const double angularSpeed = std::abs(body.state.turnRate);
  const double swingTime = gait.swingDuration(speed(), angularSpeed, gait.duty[sideIndex(foot.side)]);
  // The take-off happened between the previous frame and this one: part of
  // the swing has already passed.
  const double sinceLiftoff = gait.swingProgress(foot.side) * swingTime;
  // `foot.position` is still that of the previous frame, and the take-off
  // happened between that frame and this one: the swing starts where the
  // foot was at that moment, following the velocity it had.
  if (foot.phase == FootPhase::kLift) {
    // Takes off from LIFT: the swing starts in the exact take-off pose (heel
    // fully raised over the toe joint), not in the previous frame's pose
    // extrapolated in a straight line.
    liftPose(foot, 1, swing.start, swing.startRotation);
  } else if (lastFootDt > 0) {
    const Vec3 velocity = tmp.subVectors(foot.position, footPrevious[sideIndex(foot.side)]).divideScalar(lastFootDt);
    // A jump in position (teleport, reset) is not a velocity.
    if (velocity.length() <= kMaxLiftoffSpeed) {
      swing.start.addScaledVector(velocity, std::max(dt - sinceLiftoff, 0.0));
    }
  }
  planSwingLanding(foot, std::max(swingTime - sinceLiftoff, 0.0), angularSpeed);
  liftoffTangent(foot, swingTime, angularSpeed);

  // The detour before the height: the clearance over the terrain is measured
  // where the foot will pass.
  swingDetour(foot);
  swing.height = swingHeight(foot);
  // The slope of this step (see SLOPE_STEP_RISE): from where the foot was
  // supported to where it lands.
  const double planned = std::hypot(swing.landing.x - foot.planted.x, swing.landing.z - foot.planted.z);
  plannedSlope = planned < 0.2 * config.stepLength ? 0 : (swing.landing.y - foot.planted.y) / planned;
}

void LocomotionController::planSwingLanding(FootTarget& foot, double remaining, double angularSpeed) {
  SwingState& swing = foot.swing;
  swingIntent[sideIndex(foot.side)].speed = body.targetSpeed;
  swingIntent[sideIndex(foot.side)].replanned = false;
  // Turning, the foot lands already oriented towards where the body will
  // face at mid-stance (it anticipates the turn).
  const double yaw = body.predict(remaining, displacement, landingVelocity);
  // The support, with the turn it will carry at landing.
  const double landingTurn = std::max(angularSpeed, std::abs(body.predictedAngularVelocity));
  const double midStance = remaining + gait.stanceDuration(landingVelocity.length(), landingTurn) / 2;
  const double footYaw = yaw + clamp(body.predict(midStance, midStanceDisplacement, midStanceVelocity) - yaw,
                                     -kMaxLandingLead, kMaxLandingLead);
  const double lead = landingLead(landingVelocity.length());
  planner.planLanding(foot.side, displacement, landingVelocity, lead, swing.landing, swing.landingRotation, yaw,
                      footYaw);
  // Already on a narrow path, no: the profile of the ground, diagonal to it
  // (turning), saw it as a step and put the foot on the ground beside it.
  // Going up onto it, yes (otherwise, the step could jump over a low beam).
  const Vec3& stand = standTarget;
  const bool standing = !std::isnan(stand.x) &&
                        std::hypot(swing.landing.x - stand.x, swing.landing.z - stand.z) < kStandReach * config.stepLength;
  if (standing) {
    // No more than STAND_OVERSHOOT from it, ahead or behind.
    const Vec3& f = body.state.travel;
    const double ahead = (swing.landing.x - stand.x) * f.x + (swing.landing.z - stand.z) * f.z;
    const double limit = kStandOvershoot * config.stepLength;
    const double past = ahead - clamp(ahead, -limit, limit);
    if (past != 0) {
      tmp.copy(swing.landing).addScaledVector(f, -past);
      planner.placeLanding(foot.side, tmp, footYaw, swing.landing, swing.landingRotation);
    }
  } else if (onLedge()) {
    // With its back to the wall of a ledge: the whole foot on it.
    if (keepOnLedge(swing.landing)) planner.placeLanding(foot.side, swing.landing, footYaw, swing.landing, swing.landingRotation);
  } else if (onNarrowPath()) {
    // On it, with the whole foot inside: turning towards a side, the step
    // (ahead of the body) fell outside, in the air. Coming down from it to
    // one side (a low beam), like a step: to the ground beside it.
    const KeepOnPath on = keepOnPath(swing.landing, footYaw);
    if (on == KeepOnPath::kMoved) planner.placeLanding(foot.side, swing.landing, footYaw, swing.landing, swing.landingRotation);
    else if (on == KeepOnPath::kOff) planStairLanding(foot.side, swing.start, footYaw, swing.landing, swing.landingRotation);
  } else {
    planStairLanding(foot.side, swing.start, footYaw, swing.landing, swing.landingRotation);
  }
  // Going up or down a step, the foot supports flat, and going down, it
  // advances before dropping (see evaluateSwing).
  const double level = stairs.active ? swing.landing.y - foot.planted.y : 0;
  swing.dropDelay = 0;
  if (level <= -stairs.edgeHeight()) {
    // It doesn't drop until the heel has passed the edge.
    const double pass = inverseSmoothstep(stairs.dropFraction(swing.start, swing.landing));
    swing.dropDelay = clamp(pass, kMinDropDelay, kMaxDropDelay);
  }

  // The swing ends with the toes raised: the PLANT will lower them pivoting
  // over the heel.
  swing.end.copy(swing.landing);
  swing.endRotation.copy(swing.landingRotation);
  swing.heelStrike = std::abs(level) >= stairs.edgeHeight() ? 0 : heelStrike();
  // Going down, on the ball of the foot: the extended ankle reaches further
  // down and the hips don't have to go down as much.
  if (swing.dropDelay > 0) swing.heelStrike = -kStairToeStrike;
  strikeRoll(legs_[sideIndex(foot.side)].roll, swing.end, swing.endRotation, swing.heelStrike);
}

Vec3 LocomotionController::probeDirection() {
  const Vec3& f = body.state.travel;
  if (!narrowPath.narrow) return f;
  const Vec3& a = narrowPath.across;
  const Vec3& along = narrowAlong.set(a.z, 0, -a.x);
  if (along.dot(f) < 0) narrowAlong.negate();
  return along.dot(f) > kNarrowTurned ? f : along;
}

bool LocomotionController::onNarrowPath() {
  const BodyState& s = body.state;
  if (balance < 0.5 || !narrowPath.narrow || !std::isfinite(s.groundHeight)) return false;
  return std::abs(s.groundHeight - narrowPath.center.y) < (NARROW_DROP / 2) * config.stepLength;
}

bool LocomotionController::narrowDropsAway(int side) {
  const double foot = stairs.toeFront() + stairs.heelBack();
  return narrowPath.dropsAway(side, config.maxStepDown, kFootWidth * foot, config.groundProbeHeight);
}

double LocomotionController::narrowLine() {
  const double foot = stairs.toeFront() + stairs.heelBack();
  return std::max(narrowPath.width / 2 - kNarrowSideRoom * foot, 0.0);
}

double LocomotionController::narrowRoom(const Vec3& direction) {
  if (!onNarrowPath()) return std::numeric_limits<double>::infinity();
  const NarrowPath& path = narrowPath;
  const double c = direction.x * path.across.x + direction.z * path.across.z;
  if (std::abs(c) < kNarrowAlong) return std::numeric_limits<double>::infinity();
  const double side = signOf(c);
  if (!narrowDropsAway(static_cast<int>(side))) return std::numeric_limits<double>::infinity();
  const BodyState& s = body.state;
  const double room = narrowLine() + side * path.offset(s.position);
  const double foot = stairs.toeFront() + stairs.heelBack();
  if (s.speed < kIdleSpeed * config.walkSpeed && room < kNarrowRestart * foot) return 0;
  return room / std::abs(c);
}

LocomotionController::KeepOnPath LocomotionController::keepOnPath(Vec3& target, double yaw) {
  const NarrowPath& path = narrowPath;
  const Vec3& a = path.across;
  const Vec3 f = footAxis.copy(body.state.forward).applyAxisAngle(kUp, yaw);
  // The foot, across the path: its length (heel to toe joint) and its width,
  // projected.
  const double fa = f.x * a.x + f.z * a.z;
  const double sideways = (kFootWidth * (stairs.toeFront() + stairs.heelBack()) *
                           std::sqrt(std::max(1 - fa * fa, 0.0))) /
                          2;
  const double back = -stairs.heelBack() * fa;
  const double front = stairs.toeFront() * fa;
  const double lo = std::min(back, front) - sideways;
  const double hi = std::max(back, front) + sideways;
  // Where the ankle can go, relative to the middle (towards `across`).
  const double edge = path.width / 2;
  double min = -edge - lo;
  double max = edge - hi;
  if (min > max) min = max = (min + max) / 2;
  min = std::min(min, -sideways);
  max = std::max(max, sideways);
  const double lateral = -path.offset(target);
  const double move = clamp(lateral, min, max) - lateral;
  if (move == 0) return KeepOnPath::kOn;
  if (!narrowDropsAway(-static_cast<int>(signOf(move)))) return KeepOnPath::kOff;
  target.addScaledVector(a, move);
  return KeepOnPath::kMoved;
}

bool LocomotionController::planStairLanding(Side side, const Vec3& start, double footYaw, Vec3& landing,
                                            Quat& landingRotation, bool probe) {
  const FootTarget& other = feet[sideIndex(side == Side::kLeft ? Side::kRight : Side::kLeft)];
  const FootPlacement& placement = planner.placement(side);
  const double stanceAnkle = planner.placement(other.side).ankleHeight;
  // How far it has to see a wall (or a change of level it can't go down)
  // to brake in time in front of it.
  const auto reachAt = [&](double speed) {
    return speed > 0 ? speed / gait.stepFrequencyFor(speed) + (speed * speed) / config.deceleration +
                           stairs.toeFront() + stairs.heelBack()
                     : 0;
  };
  const double now = body.state.speed;
  const double speed = std::max(now, now > 0 ? body.targetSpeed : 0);
  const double stride = speed > 0 ? speed / gait.stepFrequencyFor(speed) : 0;
  const double reach = reachAt(speed);
  const bool moved = stairs.planLanding(
      start, other.planted, other.planted.y - stanceAnkle, landing, placement.state, placement.ankleHeight,
      // Towards where the foot will point.
      landingDirection.copy(body.state.forward).applyAxisAngle(kUp, footYaw), turnCenter(stairCenter), tmp, probe,
      reach, stride, reachAt(now));
  if (moved) planner.placeLanding(side, tmp, footYaw, landing, landingRotation);
  // Falling into a dip between two rocks that the profile doesn't see (with
  // a face sloping down in a ramp): it crosses it.
  const double stanceGround = other.planted.y - stanceAnkle;
  bool changed = moved;
  if (stairs.crossDip(start, other.planted, stanceGround, landing, placement.ankleHeight, landingDirection, tmp)) {
    planner.placeLanding(side, tmp, footYaw, landing, landingRotation);
    changed = true;
  }
  // Falling on a face steeper than maxSlope (the side of a dip between two
  // rounded rocks), also where crossDip put it: to firm ground. Walking:
  // standing still, repositioning the feet, the moved foot stayed far from
  // its place and kept repositioning it, without ever stopping. With the
  // body almost still (FIRM_STILL), where it leaves it held up.
  const Vec3* still = body.state.speed < kFirmStill * config.walkSpeed ? &body.state.position : nullptr;
  if (probe && stairs.firmLanding(start, other.planted, stanceGround, landing, placement.state,
                                  placement.ankleHeight, landingDirection, tmp, still)) {
    planner.placeLanding(side, tmp, footYaw, landing, landingRotation);
    changed = true;
  }
  return changed;
}

const Vec3* LocomotionController::turnCenter(Vec3& out) {
  const BodyState& s = body.state;
  const double curvature = s.angularVelocity / std::max(s.speed, kIdleSpeed * config.walkSpeed);
  const double step = config.stepLength;
  if (std::abs(curvature) * kMaxStairTurnRadius * step < 1) return nullptr;
  const double radius = std::max(1 / std::abs(curvature), kMinStairTurnRadius * step) * signOf(curvature);
  // To the left (positive turn) or to the right of the advance.
  return &out.set(s.position.x + s.travel.z * radius, 0, s.position.z - s.travel.x * radius);
}

void LocomotionController::retargetSwing(FootTarget& foot) {
  SwingState& swing = foot.swing;
  const SwingIntent& intent = swingIntent[sideIndex(foot.side)];
  if (intent.replanned || swing.t > kRetargetMaxProgress || gait.blend > 0) return;
  // Only for the speed: with a change of heading, reorienting the foot in
  // the middle of the swing is more noticeable than what it gains.
  if (std::abs(intent.speed - body.targetSpeed) / config.walkSpeed < kRetargetSpeedChange) return;
  // The end of before is kept: evaluateSwing goes from it to the new one
  // from here, without jumps.
  swing.previousEnd.copy(swing.end);
  swing.previousEndRotation.copy(swing.endRotation);
  const bool wasGoingUp = swing.end.y > swing.start.y;
  const double angularSpeed = std::abs(body.state.turnRate);
  const double swingTime = gait.swingDuration(speed(), angularSpeed, gait.duty[sideIndex(foot.side)]);
  planSwingLanding(foot, (1 - swing.t) * swingTime, angularSpeed);
  swingIntent[sideIndex(foot.side)].replanned = true;
  swing.retargetFrom = swing.t;
  // Going up or not to a step changes the shape of the swing: that can't
  // change halfway.
  if ((swing.end.y > swing.start.y) != wasGoingUp) swing.end.y = swing.previousEnd.y;
}

double LocomotionController::liftCurve(double progress) {
  const double k = smoothstep(progress);
  return k + (progress * progress - k) * (1 - gait.blend);
}

Vec3& LocomotionController::liftPose(FootTarget& foot, double u, Vec3& outPosition, Quat& outRotation) {
  outPosition.copy(foot.planted);
  outRotation.copy(foot.plantedRotation);
  pivotStanceFoot(foot.side, outPosition, outRotation);
  legs_[sideIndex(foot.side)].roll.roll(outPosition, outRotation, RollAbout::kToe,
                                        std::max(heelLift() * liftCurve(u), pushOff[sideIndex(foot.side)]));
  return outPosition;
}

bool LocomotionController::canPushOff(Side side) {
  const FootTarget& foot = feet[sideIndex(side)];
  if (foot.phase != FootPhase::kLift || stairs.blend <= 0) return false;
  const FootTarget& other = feet[sideIndex(side == Side::kLeft ? Side::kRight : Side::kLeft)];
  const Vec3& ahead = other.phase == FootPhase::kSwing ? other.swing.landing : other.planted;
  return ahead.y - foot.planted.y >= stairs.edgeHeight();
}

void LocomotionController::pushOffPose(FootTarget& foot, double angle, Vec3& outPosition, Quat& outRotation) {
  outPosition.copy(foot.planted);
  outRotation.copy(foot.plantedRotation);
  pivotStanceFoot(foot.side, outPosition, outRotation);
  legs_[sideIndex(foot.side)].roll.roll(outPosition, outRotation, RollAbout::kToe, angle);
}

void LocomotionController::pushOffStairs(double maxReach) {
  for (Side side : kSides) {
    if (!canPushOff(side)) continue;
    FootTarget& foot = feet[sideIndex(side)];
    // Own: pushOffPose uses `tmp` (when pivoting the foot).
    const Vec3& hip = worldPosition(legs_[sideIndex(side)].ik.leg.thigh, pushHip);
    // With a margin: right at the limit, the IK stayed millimetres short.
    const double reach = pelvis.maxLegReach(side, maxReach) * kPushOffMargin;
    if (hip.distanceTo(foot.position) <= reach) continue;
    double lo = toeBend[sideIndex(side)];
    double hi = kStairMaxHeelLift;
    for (int i = 0; i < 12; i++) {
      const double mid = (lo + hi) / 2;
      pushOffPose(foot, mid, pushPosition, pushRotation);
      if (hip.distanceTo(pushPosition) > reach) lo = mid;
      else hi = mid;
    }
    pushOffPose(foot, hi, foot.position, foot.rotation);
    toeBend[sideIndex(side)] = hi;
    liftoffToeBend[sideIndex(side)] = hi;
    pushOff[sideIndex(side)] = hi;
  }
}

void LocomotionController::liftoffTangent(FootTarget& foot, double swingTime, double angularSpeed) {
  Vec3& tangent = foot.swing.startTangent;
  tangent.set(0, 0, 0);
  const double liftTime = gait.liftPhase(foot.side) / gait.cycleFrequency(speed(), angularSpeed);
  if (!(liftTime > 0)) return;
  const double h = 1e-3;
  liftPose(foot, 1, tangent, sampleRot);
  tangent.sub(liftPose(foot, 1 - h, samplePos, sampleRot)).multiplyScalar(swingTime / (h * liftTime));
  const double limit = kMaxLiftoffTangent * foot.swing.start.distanceTo(foot.swing.end);
  if (tangent.length() > limit) tangent.setLength(limit);
}

void LocomotionController::swingDetour(FootTarget& foot) {
  SwingState& swing = foot.swing;
  swing.detour.set(0, 0, 0);
  const FootTarget& other = feet[sideIndex(foot.side == Side::kLeft ? Side::kRight : Side::kLeft)];
  if (other.phase == FootPhase::kSwing) return;
  narrowDetour(foot, other);
  const double turn = std::abs(wrapAngle(footYaw(foot.side, swing.endRotation) - footYaw(foot.side, swing.startRotation)));
  if (turn < kDetourMinTurn) return;
  // Center of the supported foot: between the ankle and the toes.
  const Vec3 center = tmp.copy(legs_[sideIndex(other.side)].roll.toeLocal)
                          .applyQuaternion(other.plantedRotation)
                          .multiplyScalar(0.5)
                          .add(other.planted);
  const double ax = swing.end.x - swing.start.x;
  const double az = swing.end.z - swing.start.z;
  const double length2 = ax * ax + az * az;
  if (length2 < 1e-8) return;
  const double u = clamp(((center.x - swing.start.x) * ax + (center.z - swing.start.z) * az) / length2, 0.0, 1.0);
  // Only if it passes close in the central part of the swing.
  if (u < 0.2 || u > 0.8) return;
  const double px = swing.start.x + ax * u - center.x;
  const double pz = swing.start.z + az * u - center.z;
  const double distance = std::hypot(px, pz);
  const double clearance = kSwingClearance * config.stepLength;
  if (distance >= clearance) return;
  // Always towards this foot's own side (the left one goes round on the
  // left).
  const double side = foot.side == Side::kLeft ? -1 : 1;
  const Vec3& forward = body.state.forward;
  const double nx = -forward.z * side;
  const double nz = forward.x * side;
  const double along = px * nx + pz * nz;  // what is already towards that side
  const double across = std::sqrt(std::max(distance * distance - along * along, 0.0));
  const double needed = std::sqrt(std::max(clearance * clearance - across * across, 0.0)) - along;
  if (needed <= 0) return;
  const double amount =
      std::min(needed / (std::sin(kPi * u) * std::sin(kPi * u)), kMaxDetour * config.stepLength);
  if (amount > swing.detour.length()) swing.detour.set(nx * amount, 0, nz * amount);
}

void LocomotionController::narrowDetour(FootTarget& foot, const FootTarget& other) {
  const double kb = smoothstep(balance);
  if (kb <= 0) return;
  SwingState& swing = foot.swing;
  const Vec3& ankle = other.planted;
  const double ax = swing.end.x - swing.start.x;
  const double az = swing.end.z - swing.start.z;
  const double length2 = ax * ax + az * az;
  if (length2 < 1e-8) return;
  const double u = clamp(((ankle.x - swing.start.x) * ax + (ankle.z - swing.start.z) * az) / length2, 0.0, 1.0);
  if (u < 0.2 || u > 0.8) return;
  const double side = foot.side == Side::kLeft ? -1 : 1;
  const Vec3& forward = body.state.forward;
  const double nx = -forward.z * side;
  const double nz = forward.x * side;
  // What the straight line already passes towards this foot's side.
  const double along = (swing.start.x + ax * u - ankle.x) * nx + (swing.start.z + az * u - ankle.z) * nz;
  const double needed = kNarrowSwingClearance * config.stepLength - along;
  if (needed <= 0) return;
  const double amount = kb * std::min(needed / (std::sin(kPi * u) * std::sin(kPi * u)), kMaxDetour * config.stepLength);
  swing.detour.set(nx * amount, 0, nz * amount);
}

void LocomotionController::updateNarrow(double dt) {
  const LocomotionConfig& cfg = config;
  const BodyState& s = body.state;
  if (!(cfg.narrowWidth > 0)) {
    narrowPath.reset();
  } else if (!s.airborne) {
    narrowProbe -= dt;
    // Also with steps nearby (going up onto a beam from the ground, the
    // step at its end): on a wide flight of stairs the sides are at the
    // height of the middle and don't count as a drop.
    if (narrowProbe <= 0) {
      const bool moving = gait.mode != GaitMode::kIdle || s.speed > kIdleSpeed * cfg.walkSpeed;
      narrowProbe = moving ? kNarrowProbeInterval : kNarrowIdleInterval;
      const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
      const Vec3 along = probeDirection();
      NarrowProbe probe;
      probe.forward = along;
      probe.point.copy(s.position).addScaledVector(along, std::max(kNarrowAhead * cfg.stepLength, kNarrowLookahead * s.speed));
      probe.ground = ground;
      probe.width = cfg.narrowWidth;
      probe.drop = NARROW_DROP * cfg.stepLength;
      probe.rayHeight = cfg.groundProbeHeight;
      // With a step ahead (the end of a beam higher than the ground), at
      // the level of what's ahead.
      probe.levelAhead = stairs.active;
      narrowPath.probe(probe);
    }
  }
  // Until it passes where the path ends (the probe looks ahead of the body).
  const double target = narrowPath.onPath(s.position, probeDirection()) ? 1 : 0;
  const double step = cfg.narrowRate * dt;
  balance += clamp(target - balance, -step, step);
  const double kb = smoothstep(balance);
  if (kb <= 0) {
    planner.widthOverride = std::nullopt;
    return;
  }
  const double natural = planner.naturalStepWidth();
  const double footWidth = kFootWidth * (stairs.toeFront() + stairs.heelBack());
  // Stopping (the last steps are already planned like this) and stopped, the
  // feet at their width; setting off, they come together.
  const double standing = 1 - smoothstep(std::min(s.speed, body.targetSpeed) / (kIdleArmsSpeed * cfg.walkSpeed));
  const double narrow = cfg.narrowStepWidth + std::max(footWidth - cfg.narrowStepWidth, 0.0) * standing;
  planner.widthOverride = natural + (narrow - natural) * kb;
}

void LocomotionController::centerOnPath(double dt, double kb) {
  Vec3& shift = planner.landingShift;
  const BodyState& s = body.state;
  if (kb <= 0 || !narrowPath.narrow || s.airborne) {
    shift.set(0, 0, 0);
    return;
  }
  // Across the path (as measured), not across the body: turned, what is
  // ahead on the path seemed to one side.
  const Vec3& right = narrowPath.across;
  const double half = config.narrowWidth / 2;
  const double offset = clamp(narrowPath.offset(s.position), -half, half);
  shift.copy(right).multiplyScalar(offset * kb);
  const double moving = clamp(s.speed / config.narrowMaxSpeed, 0.0, 1.0);
  const double drift = offset * kb * moving * (1 - std::exp(-kNarrowCentering * dt));
  body.drift.addScaledVector(right, drift);
  // Towards a side it can't step down from, the body doesn't go past
  // narrowLine (the brake, see narrowRoom, was overshot: the braking has a
  // ramp and the place is a matter of centimetres), and beyond it (it got
  // there turning, or the path was measured again), it comes back, also
  // stopped or turning in place.
  if (!onNarrowPath()) return;
  const double now = -narrowPath.offset(s.position);
  const double next = now + body.drift.dot(right) + s.velocity.dot(right) * dt;
  const double side = signOf(next);
  const double line = narrowLine();
  if (std::abs(next) <= line || !narrowDropsAway(static_cast<int>(side))) return;
  const double away = std::abs(now);
  const double limit = away > line ? away - (away - line) * (1 - std::exp(-kNarrowCentering * dt)) : line;
  if (std::abs(next) > limit) body.drift.addScaledVector(right, -side * (std::abs(next) - limit));
}

bool LocomotionController::updateLedge(double dt) {
  const LocomotionConfig& cfg = config;
  BodyController& body = this->body;
  const BodyState& s = body.state;
  if (!(cfg.ledgeWidth > 0) || balance > 0) {
    ledgePath.reset();
  } else if (!s.airborne) {
    ledgeProbe -= dt;
    if (ledgeProbe <= 0) {
      const bool moving = gait.mode != GaitMode::kIdle || s.speed > kIdleSpeed * cfg.walkSpeed;
      ledgeProbe = moving ? kNarrowProbeInterval : kNarrowIdleInterval;
      const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
      // Standing still outside a ledge, it looks alternating along and
      // across the body: it may already be with its back to the wall.
      Vec3 along = s.travel;
      if (!moving && !ledgePath.ledge) {
        ledgeIdleAcross = !ledgeIdleAcross;
        if (ledgeIdleAcross) along = ledgeAlong.set(s.forward.z, 0, -s.forward.x);
      }
      const double ahead = moving ? std::max(kNarrowAhead * cfg.stepLength, kNarrowLookahead * s.speed) : 0;
      LedgeProbe probe;
      probe.forward = along;
      probe.point.copy(s.position).addScaledVector(along, ahead);
      probe.ground = ground;
      probe.width = cfg.ledgeWidth;
      probe.drop = cfg.maxStepDown;
      probe.wall = std::min(LEDGE_WALL * cfg.stepLength, cfg.groundProbeHeight);
      probe.rayHeight = cfg.groundProbeHeight;
      ledgePath.probe(probe);
    }
  }
  // Asked across the ledge, but with ground at its height that way (the
  // platform where it ends): it leaves it.
  const bool on = ledgePath.onLedge(s.position, s.travel) && !(ledgeFaced && leavesLedge());
  // Leaving it: a few steps still slowly, and then it speeds up smoothly
  // (see LEDGE_EXIT_STEPS).
  if (ledgeOn && !on && ledgeFaced) {
    ledgeLeaving = kLedgeExitSteps;
    ledgeExitLimit = cfg.ledgeMaxSpeed;
  } else if (on || ledgeExitLimit >= std::max(body.targetSpeed, s.speed) + 0.01) {
    ledgeLeaving = 0;
    ledgeExitLimit = std::numeric_limits<double>::infinity();
  } else if (ledgeLeaving <= 0) {
    ledgeExitLimit += kLedgeExitAcceleration * cfg.acceleration * dt;
  }
  ledgeOn = on;
  const double step = cfg.ledgeRate * dt;
  ledgeBlend += clamp((on ? 1 : 0) - ledgeBlend, -step, step);
  const double kl = smoothstep(ledgeBlend);
  if (kl > 0) {
    // Short, quick steps; the feet come together (ledgeStepWidth) and
    // separate by what it advances in one cycle.
    gait.minFrequency = std::max(gait.minFrequency, kLedgeStepFrequency * kl);
    const double natural = planner.widthOverride ? *planner.widthOverride : planner.naturalStepWidth();
    const double speed = std::min(s.speed, cfg.ledgeMaxSpeed);
    const double open = cfg.ledgeStepWidth + (speed > 0 ? speed / gait.cycleFrequency(speed) / 2 : 0);
    planner.widthOverride = natural + (open - natural) * kl;
  }
  body.shiftScale = 1 + (kLedgeLateralShift - 1) * kl;
  if (!on) {
    body.headingOverride = std::numeric_limits<double>::quiet_NaN();
    body.facingTarget = 0;
    if (s.facingOffset == 0) ledgeFaced = false;
    return false;
  }

  // With its back to the wall: always facing the same way while the ledge
  // doesn't turn.
  const Vec3& out = ledgePath.out;
  if (!ledgeFaced || ledgeFacing.dot(out) < kLedgeReface) {
    ledgeFacing.copy(out);
    wallSamples.fill(-std::numeric_limits<double>::infinity());
    ledgeFaced = true;
  } else if (ledgeBlend < 1) {
    // Entering, gradually towards the last measure: the first one, in the
    // corner where the ledge starts, can come out skewed (about 8°). Once
    // on it, no: on an irregular wall the measure varies and the body turned
    // with it.
    ledgeFacing.lerp(out, 1 - std::exp(-dt / kLedgeFacingTime)).normalize();
  }
  const Vec3& facing = ledgeFacing;
  // Along the ledge, to the left of where it faces; the direction, the one
  // asked (targetHeading).
  Vec3& along = ledgeAlong;
  along.set(facing.z, 0, -facing.x);
  const Vec3& wanted = this->wanted.copy(s.travel).applyAxisAngle(kUp, body.targetHeading - s.heading);
  const double asked = wanted.dot(along);
  const double going = s.travel.dot(along);
  const double want = std::abs(asked) < kLedgeMinAlong ? 0 : signOf(asked);
  bool stop = want == 0;
  double sign = want != 0 ? want : (signOf(going) != 0 ? signOf(going) : 1);
  // To the other side of the ledge: it brakes and, once stopped, turns its
  // direction of travel round (not the body).
  if (want != 0 && std::abs(going) > 0.7 && signOf(going) != want) {
    if (s.speed > kIdleSpeed * cfg.walkSpeed) {
      stop = true;
      sign = signOf(going);
    } else {
      body.reverseTravel();
    }
  }
  if (sign < 0) along.negate();
  // It advances parallel to the wall according to the last measure (the
  // body, with its back according to `ledgeFacing`, which doesn't turn with
  // the rocks).
  const Vec3& latest = ledgePath.out;
  Vec3& travelAlong = ledgeTravel.set(latest.z, 0, -latest.x);
  if (travelAlong.dot(along) < 0) travelAlong.negate();
  const Vec3& travel = travelAlong.dot(along) > kLedgeReface ? travelAlong : along;
  body.headingOverride = s.heading + signedAngle(s.travel, travel);
  // With its back to the wall (relative to where it advances, so that the
  // body doesn't turn with the measure), once braked (if it still goes fast,
  // it carries on facing forward for a few steps).
  if (s.facingOffset != 0 || s.speed <= kLedgeTurnSpeed * cfg.ledgeMaxSpeed) {
    body.facingTarget = signedAngle(travel, facing);
  }
  return stop && ledgeBlend > 0.5;
}

bool LocomotionController::leavesLedge() {
  const BodyState& s = body.state;
  const LocomotionConfig& cfg = config;
  if (!(body.targetSpeed > 0) || !std::isfinite(s.groundHeight)) return false;
  const Vec3& facing = ledgeFacing;
  Vec3& along = ledgeExitAlong.set(facing.z, 0, -facing.x);
  const Vec3& wanted = ledgeExit.copy(s.travel).applyAxisAngle(kUp, body.targetHeading - s.heading);
  // Out of the ledge (towards the wall, never) and off it by more than
  // LEDGE_ASKED_SNAP: also in a diagonal.
  const double across = std::abs(wanted.x * along.z - wanted.z * along.x);
  if (wanted.dot(facing) <= 0 || across < std::sin(kLedgeAskedSnap)) return false;
  // As far as needed to pass the edge of a ledge (on it, the drop), and no
  // more than LEDGE_EXIT_MAX.
  const double width = std::isfinite(ledgePath.width) ? ledgePath.width : cfg.ledgeWidth;
  const double reach = std::min((width + kLedgeExitProbe * cfg.stepLength) / across, kLedgeExitMax * cfg.stepLength);
  const double ground = s.groundHeight;
  Vec3& probe = ledgeExitProbe.copy(s.position).addScaledVector(wanted, reach);
  probe.y = ground + cfg.groundProbeHeight;
  ledgeRays.count++;
  if (!detector_.castDown(probe, cfg.groundProbeHeight + cfg.maxStepDown, sampleHit)) return false;
  const double y = sampleHit.point.y;
  return y >= ground - cfg.maxStepDown && y <= ground + cfg.maxStepUp;
}

bool LocomotionController::onLedge() { return ledgeBlend > 0.5 && ledgeFaced; }

void LocomotionController::keepBackToWall(double dt, double kl) {
  const BodyState& s = body.state;
  const double follow = 1 - std::exp(-dt / kLedgeLeanTime);
  double lean = 0;
  double hipBack = 0;
  if (kl > 0 && ledgeFaced && !s.airborne) {
    const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
    const Vec3& out = ledgeFacing;
    const int k = wallSample;
    wallSample = (k + 1) % 6;
    const std::array<double, 2>& band = k < 3 ? backBand_.hips : backBand_.chest;
    const double lo = band[0];
    const double hi = band[1];
    const double reach = kLedgeWallReach * config.stepLength;
    Vec3& at = wanted;
    worldPosition(rig_.hips, at);
    at.addScaledVector(s.forward, ledgeHipBack);
    // The samples, as the position of the wall along `out` (not as the
    // distance to the hips, which move between one measure and the next).
    const double base = at.x * out.x + at.z * out.z;
    at.x += out.z * ((k % 3) - 1) * kBackHalfWidth * config.stepLength;
    at.z -= out.x * ((k % 3) - 1) * kBackHalfWidth * config.stepLength;
    std::array<double, 6>& w = wallSamples;
    w[k] = base - ledgePath.wallDistance(at, out, ground + lo, ground + hi, reach, base - w[k], ledgeRays.count);
    const double hips = base - std::max({w[0], w[1], w[2]}) - backDepth_.hips;
    const double chest = base - std::max({w[3], w[4], w[5]}) - backDepth_.chest;
    const double move = std::min(hips, chest);
    if (std::isfinite(move)) {
      // Towards the wall (or away from it, if the back goes through it),
      // gradually, and as it turns its back to it.
      const double turned = move > 0 ? smoothstep(std::max(s.forward.dot(out), 0.0)) : 1;
      body.drift.addScaledVector(out, -move * kl * turned * (1 - std::exp(-kLedgeCentering * dt)));
      const double rise = (backBand_.chest[0] + backBand_.chest[1] - backBand_.hips[0] - backBand_.hips[1]) / 2;
      const double chestGap = std::isfinite(chest) ? chest - move : 0;
      hipBack = std::isfinite(hips) ? std::min(hips - move, kLedgeMaxHipBack * config.stepLength) : 0;
      lean = clamp(std::atan2(hipBack - chestGap, rise), -kLedgeMaxLean, kLedgeMaxLean);
    }
  } else {
    wallSamples.fill(-std::numeric_limits<double>::infinity());
  }
  ledgeLean += (lean * kl - ledgeLean) * follow;
  ledgeHipBack += (hipBack * kl - ledgeHipBack) * follow;
}

void LocomotionController::braceOnWall(double kl) {
  const BodyState& s = body.state;
  const Side measured = handWallSide;
  handWallSide = measured == Side::kLeft ? Side::kRight : Side::kLeft;
  const bool active = kl > 0 && ledgeFaced && !s.airborne;
  for (Side side : kSides) {
    if (!active) {
      handWall[sideIndex(side)] = -std::numeric_limits<double>::infinity();
      touch.brace(side, handAt, kUp, kUp, 0);
      continue;
    }
    const Vec3& out = ledgeFacing;
    const double unit = config.stepLength;
    const double sign = side == Side::kRight ? 1 : -1;
    Vec3& right = handRight.crossVectors(out, kUp).normalize();
    Vec3& at = handAt;
    worldPosition(rig_.hips, at);
    at.addScaledVector(right, sign * kLedgeHandSpread * unit);
    at.y += kLedgeHandHeight * unit;
    const double base = at.x * out.x + at.z * out.z;
    if (side == measured) {
      const double band = kLedgeHandBand * unit;
      const double reach = kLedgeWallReach * unit;
      handWall[sideIndex(side)] =
          base - ledgePath.wallDistance(at, out, at.y - band, at.y + band, reach, base - handWall[sideIndex(side)],
                                        ledgeRays.count);
    }
    const double wall = handWall[sideIndex(side)];
    if (!std::isfinite(wall)) {
      touch.brace(side, at, out, kUp, 0);
      continue;
    }
    at.addScaledVector(out, wall - base);
    Vec3& fingers = handFingers.copy(kUp).multiplyScalar(-std::cos(kLedgeFingersOut)).addScaledVector(
        right, sign * std::sin(kLedgeFingersOut));
    touch.brace(side, at, out, fingers, kl);
  }
}

bool LocomotionController::keepOnLedge(Vec3& target) {
  const Ledge& path = ledgePath;
  const double d = path.fromWall(target);
  const double min = stairs.heelBack() + kLedgeFootMargin;
  const double max = std::max(path.width - stairs.toeFront() - kLedgeFootMargin, min);
  const double kept = clamp(d, min, max);
  if (kept == d) return false;
  target.addScaledVector(path.out, kept - d);
  return true;
}

double LocomotionController::swingHeight(FootTarget& foot) {
  const double base = gait.mix(config.stepHeight, gait.run(config.jogStepHeight, config.runStepHeight)) *
                      (1 - (1 - kLedgeStepHeight) * smoothstep(ledgeBlend));
  // Balancing and without changing height, as on normal terrain: looking
  // towards the side of a narrow path, the stairs saw a step in it and each
  // step raised the knee to the maximum (maxExtraStepHeight).
  const bool level = (balance > 0.5 || narrowPath.narrow) &&
                     std::abs(foot.swing.landing.y - foot.planted.y) < stairs.edgeHeight();
  swingGround[sideIndex(foot.side)] =
      std::max(foot.swing.start.y, foot.swing.landing.y) - legs_[sideIndex(foot.side)].ankleHeight;
  if (stairs.active && !level) return base + std::min(stairSwingExtra(foot, base), config.maxExtraStepHeight);
  const FootRoll& roll = legs_[sideIndex(foot.side)].roll;
  const int n = kClearanceSamples;
  std::vector<double> toeY;
  std::vector<double> groundY;
  // Sample 0 (the foot still on the ground, at take-off) is not used: no
  // raycast.
  toeY.push_back(0);
  groundY.push_back(-std::numeric_limits<double>::infinity());
  for (int i = 1; i <= n; i++) {
    evaluateSwing(foot.swing, static_cast<double>(i) / n, base, samplePos, sampleRot, 1 - gait.blend, gait.pace);
    const Vec3 toe = tmp.copy(roll.toeLocal).applyQuaternion(sampleRot).add(samplePos);
    toeY.push_back(toe.y);
    Vec3 toeRay = toe;
    toeRay.y += 1;
    groundY.push_back(detector_.castDown(toeRay, 3, sampleHit) ? sampleHit.point.y
                                                               : -std::numeric_limits<double>::infinity());
  }
  swingGround[sideIndex(foot.side)] =
      std::max(swingGround[sideIndex(foot.side)], *std::max_element(groundY.begin(), groundY.end()));
  double extra = 0;
  for (int i = 1; i < n; i++) {
    const double ground = std::max(groundY[i], groundY[i + 1]);
    const double deficit = ground + config.toeClearance - toeY[i];
    if (deficit > 0) {
      extra = std::max(extra, deficit / std::max(swingArc(static_cast<double>(i) / n, 1 - gait.blend), 0.05));
    }
  }
  return base + std::min(extra, config.maxExtraStepHeight);
}

double LocomotionController::stairSwingExtra(FootTarget& foot, double base) {
  const FootRoll& roll = legs_[sideIndex(foot.side)].roll;
  GroundProfile& profile = stairs.profile;
  const int n = kClearanceSamples;
  const double walk = 1 - gait.blend;
  // Without changing level, no clearance is asked over the ground of that
  // level: the foot takes off from it and supports on it.
  const double edge = stairs.edgeHeight();
  const SwingState& swing = foot.swing;
  const double counts = std::abs(swing.landing.y - foot.planted.y) < edge
                            ? std::max(swing.landing.y, foot.planted.y) - planner.placement(foot.side).ankleHeight + edge
                            : -std::numeric_limits<double>::infinity();
  const Vec3& along = sampleAxis.subVectors(roll.toeLocal, roll.heelLocal);
  const double toes = stairs.toeFront() - along.length();
  sampleAxis.normalize();
  // Points of the sole in the foot's space: behind the heel, the toe joint
  // and (from it) the tips of the toes.
  std::array<Vec3, 3>& points = solePoints;
  points[0].copy(roll.heelLocal).addScaledVector(sampleAxis, -stairs.heelBack());
  points[1].copy(roll.toeLocal);
  points[2].copy(roll.toeLocal);
  double extra = 0;
  for (int k = 0; k < 3; k++) {
    double previousU = std::numeric_limits<double>::quiet_NaN();
    double previousY = 0;
    for (int i = 1; i <= n; i++) {
      evaluateSwing(swing, static_cast<double>(i) / n, base, samplePos, sampleRot, walk, gait.pace);
      const Vec3 p = tmp.copy(points[k]).applyQuaternion(sampleRot).add(samplePos);
      double u = profile.along(p);
      if (k == 2) {
        const Vec3 d = tipDirection.copy(sampleAxis).applyQuaternion(sampleRot).setY(0);
        const double length = d.length();
        const Vec3& t = profile.tangent(u, stairTangent);
        if (length > 1e-6) u += (toes * (d.x * t.x + d.z * t.z)) / length / profile.pathScale(p);
      }
      if (!std::isnan(previousU)) {
        // The previous sample must clear the ground between it and this one.
        const double ground = profile.maxHeight(previousU, u);
        const double deficit = ground + config.toeClearance - previousY;
        if (deficit > 0 && ground >= counts) {
          extra = std::max(extra, deficit / std::max(swingArc(static_cast<double>(i - 1) / n, walk), 0.05));
        }
      }
      previousU = u;
      previousY = p.y;
    }
  }
  return extra;
}

double LocomotionController::landingLead(double speed) {
  const double run = gait.runFactor(speed);
  // Walking, the support is shifted back as much as the heel rises at
  // take-off (that is what lengthens the back leg).
  const double heel = clamp(config.heelLiftAngle / kFullHeelLift, 0.0, 1.0);
  const double walkLead = 1 - (1 - config.walkLandingLead) * heel;
  const double leadFactor = walkLead + (config.runLandingLead - walkLead) * run;
  return (speed * gait.stanceDuration(speed) * leadFactor) / 2 + config.ankleBack * run;
}

void LocomotionController::updateGapJump() {
  const BodyState& s = body.state;
  const LocomotionConfig& cfg = config;
  if (leap.pending || jumping.phase != JumpPhase::kGrounded || s.airborne) return;
  stairs.leaping = false;
  if (s.speed <= kGapJumpStill * cfg.walkSpeed) leapRefused = false;
  if (!(cfg.maxGapJump > 0 || cfg.maxGapJumpRun > 0) || !(targetSpeed() > 0)) return;
  if (ledgeBlend > 0 || balance > 0 || crouch > 0) return;
  const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
  GapJumpOut& gap = gapAhead;
  const double foot = stairs.heelBack() + stairs.toeFront();
  if (s.speed > kGapMoving * cfg.walkSpeed) {
    lookedOffHeading = std::numeric_limits<double>::quiet_NaN();
    if (leapRefused) return;
    // As far as what it would take to brake before it (the guard) plus one
    // more step.
    const double step = leapStep(s.speed);
    const double look = step + (s.speed * s.speed) / cfg.deceleration + cfg.stepLength;
    if (!stairs.gapAhead(s.position, s.travel, ground, look, gap)) return;
    // Taking off next to the edge, does it reach?
    if (!leapFor((1 + kGapJumpLanding) * foot + gap.width, gap.far - ground, s.speed,
                 leapMost(s.position, s.travel, gap))) {
      return;
    }
    stairs.leaping = true;
    // With the take-off foot already supported (it saw it late): from it,
    // now.
    const std::optional<Side> late = leapUnchecked;
    leapUnchecked = std::nullopt;
    if (late && feet[sideIndex(*late)].phase == FootPhase::kPlanted) leapFrom(*late);
    return;
  }
  // Standing still at the edge with the feet together: with both feet. Also
  // with the walk going, if the guard holds it still wanting to advance
  // (see GAP_HELD).
  if ((gait.mode != GaitMode::kIdle && heldTime < kGapHeld) || s.speed > kGapJumpStill * cfg.walkSpeed) return;
  const double heading = body.headingTarget();
  const Vec3 direction = tmp.copy(s.travel).applyAxisAngle(kUp, heading - s.heading);
  // Before setting off, it looks whether there is a gap ahead (once per
  // start and heading; see lookBeforeSetting).
  if (!(std::abs(wrapAngle(heading - lookedOffHeading)) < kLookOffSame)) {
    lookedOffHeading = heading;
    stairs.lookBeforeSetting(s.position, ground, direction,
                             std::max(stairs.jumpWidth(), cfg.maxGapStep) + 2 * foot + cfg.stepLength);
  }
  if (!stairs.gapJump(s.position, direction, ground, gap)) return;
  const double distance = gap.edge + gap.width + kGapJumpLanding * foot;
  const double up = clamp(std::sqrt((cfg.gravity * distance) / 2), kGapTwoMinUp * cfg.jumpSpeed, cfg.jumpSpeed);
  const double root = up * up - 2 * cfg.gravity * (gap.far - ground);
  if (!(root > 0)) return;
  const double time = (up + std::sqrt(root)) / cfg.gravity;
  // Its profile: up `up` and forward `distance` to the other side, `gap.far
  // − ground` higher.
  JumpIntent intent;
  intent.height = (up * up) / (2 * cfg.gravity);
  intent.distance = distance;
  const JumpProfile profile = computeJumpProfile(
      cfg, JumpProfileInput{0, intent, gap.far - ground, std::nullopt, false});
  if (!jumping.request(std::numeric_limits<double>::quiet_NaN(), profile)) return;
  jumping.crouchScale = 1;
  rollLeap();
  leap.pending = true;
  leap.oneFoot = false;
  leap.up = up;
  leap.speed = distance / time;
  leap.heading = heading;
  leap.ground = gap.far;
}

bool LocomotionController::leapFor(double distance, double rise, double speed, double most) {
  const LocomotionConfig& cfg = config;
  const double g = cfg.gravity;
  // Up to the maximum effort of a jump (see JUMP_MAX_EFFORT).
  const double top = cfg.jumpSpeed * JUMP_MAX_EFFORT;
  const double root = top * top - 2 * g * rise;
  if (!(root > 0)) return false;
  const double longest = (top + std::sqrt(root)) / g;
  const double lo = std::max(speed, distance / longest);
  const double hi = std::min(std::max(speed, kLeapMaxSpeed * cfg.jogSpeed), most);
  if (lo > hi) return false;
  // The one that costs least (see JumpProfile.effort): faster forward (what
  // goes past what it had costs JUMP_FORWARD_COST) and less up.
  const auto upFor = [&](double forward) {
    const double t = distance / forward;
    return clamp(rise / t + (g * t) / 2, kGapLeapMinUp * cfg.jumpSpeed, top);
  };
  double forward = lo;
  double best = std::numeric_limits<double>::infinity();
  for (int i = 0; i <= kLeapSearch; i++) {
    const double v = lo + ((hi - lo) * i) / kLeapSearch;
    const double effort = (JUMP_FORWARD_COST * (v - speed)) * (JUMP_FORWARD_COST * (v - speed)) + upFor(v) * upFor(v);
    if (effort < best) {
      best = effort;
      forward = v;
    }
  }
  const double time = distance / forward;
  leap.time = time;
  leap.up = upFor(forward);
  leap.speed = forward;
  leap.reach = clamp(distance / (kLeapFull * pelvis.maxLegReach(Side::kLeft, 1)), 0.5, 1.0);
  return true;
}

void LocomotionController::rollLeap() {
  const double amount = config.variation;
  const int i = ++leapCount;
  const auto r = [&](int k) { return amount > 0 ? amount * noise_.sample(200 + k, i) : 0; };
  LeapVary& v = leapVary;
  v.lead[0] = kLeapVaryFoot * r(0);
  v.lead[1] = 0.75 * kLeapVaryFoot * r(1);
  v.trail[0] = 1.25 * kLeapVaryFoot * r(2);
  v.trail[1] = kLeapVaryFoot * r(3);
  v.trailLanding = 1.25 * kLeapVaryFoot * r(4);
  v.drive[0] = kLeapVaryFoot * r(5);
  v.drive[1] = 0.75 * kLeapVaryFoot * r(6);
  v.side[sideIndex(Side::kLeft)] = kLeapVarySide * r(7);
  v.side[sideIndex(Side::kRight)] = kLeapVarySide * r(8);
  v.landing[sideIndex(Side::kLeft)] = kLeapVaryLanding * r(9);
  v.landing[sideIndex(Side::kRight)] = kLeapVaryLanding * r(10);
  v.lean = kLeapVaryLean * r(11);
  for (int k = 0; k < 3; k++) {
    v.arm[sideIndex(Side::kLeft)][k] = kLeapVaryArm * r(14 + k);
    v.arm[sideIndex(Side::kRight)][k] = kLeapVaryArm * r(17 + k);
  }
  v.elbow[sideIndex(Side::kLeft)] = kLeapVaryElbow * r(20);
  v.elbow[sideIndex(Side::kRight)] = kLeapVaryElbow * r(21);
  v.split = 1 + kLeapVarySplit * r(22);
  v.tuck = 1 + kLeapVaryTuck * r(23);
  // With both feet: each leg tucks in its own way and one foot touches the
  // ground a little after the other.
  v.tuckSide[sideIndex(Side::kLeft)] = kLeapVaryTuckSide * r(24);
  v.tuckSide[sideIndex(Side::kRight)] = kLeapVaryTuckSide * r(25);
  v.lateSide = r(26) >= 0 ? Side::kLeft : Side::kRight;
  v.lateTime = amount > 0 ? amount * kLandingLate[0] + kLandingLate[1] * std::abs(r(27)) : 0;
}

double LocomotionController::leapStep(double speed) {
  return speed / std::max(gait.stepFrequencyFor(speed), 1e-3);
}

void LocomotionController::strideFrom(Side side) {
  const BodyState& s = body.state;
  const std::optional<StrideJump> request = strideJump;
  if (!request || leap.pending || (jumping.phase != JumpPhase::kGrounded && jumping.phase != JumpPhase::kLanding)) return;
  const JumpProfile profile = predictJump(request->intent, true);
  const double preparation = kStridePrep * gait.stanceDuration(s.speed);
  if (!jumping.request(preparation, profile)) return;
  strideJump = std::nullopt;
  const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
  jumping.crouchScale = kLeapRunCrouch;
  rollLeap();
  leap.pending = true;
  leap.oneFoot = true;
  leap.stride = true;
  leap.airStep = false;
  // The one that lands: the free one, or, taking a step in the air (see
  // AIR_STEP), the one it pushed off with.
  leap.lead = leap.airStep ? side : (side == Side::kLeft ? Side::kRight : Side::kLeft);
  // Walking, the free one still supports (double support): it takes off now,
  // to raise the knee before the jump.
  const Side lead = leapFree();
  if (gait.isStance(lead) && feet[sideIndex(lead)].phase != FootPhase::kLift) {
    gait.duty[sideIndex(lead)] = std::min(gait.duty[sideIndex(lead)], gait.footPhase(lead) + 1e-3);
  }
  leap.heading = s.heading;
  leap.up = profile.vy;
  leap.speed = std::max(s.speed, profile.vx);
  leap.ground = ground + profile.rise;
  // For how much of the jump's pose the arms carry (see LEAP_ARM_SHORT) and
  // the free knee (see LEAP_DRIVE_LOW).
  leap.time = profile.flight;
  leap.reach = clamp(profile.distance / (kLeapFull * pelvis.maxLegReach(Side::kLeft, 1)), 0.5, 1.0);
}

void LocomotionController::updateStrideJump(double dt) {
  const std::optional<StrideJump>& request = strideJump;
  if (!request) return;
  // `request` is a copy of the optional; advance the stored one.
  strideJump->wait += dt;
  const double steps = strideJump->wait * gait.stepFrequencyFor(body.state.speed);
  if (steps < kStrideWait && body.state.speed >= standingSpeed(config)) return;
  const std::optional<JumpIntent> intent = strideJump->intent;
  strideJump = std::nullopt;
  if (!body.state.airborne && jumping.request(std::numeric_limits<double>::quiet_NaN(), predictJump(intent))) rollLeap();
}

double LocomotionController::leapMost(const Vec3& from, const Vec3& dir, const GapJumpOut& gap) {
  const double foot = stairs.heelBack() + stairs.toeFront();
  const double far = gap.edge + gap.width;
  double room = stairs.firmRun(from.x + dir.x * far, from.z + dir.z * far, dir, gap.far,
                               kLeapRoomLook * config.stepLength);
  if (!std::isnan(stopPoint.x)) {
    const double along = (stopPoint.x - from.x) * dir.x + (stopPoint.z - from.z) * dir.z - far;
    if (along >= 0) room = std::min(room, along + foot);
  }
  if (room >= kLeapRoomLook * config.stepLength) return std::numeric_limits<double>::infinity();
  return std::sqrt(2 * config.deceleration * std::max(room - (1 + kGapJumpLanding) * foot, 0.0));
}

void LocomotionController::leapFrom(Side side) {
  const BodyState& s = body.state;
  if (leap.pending || jumping.phase != JumpPhase::kGrounded) return;
  const Vec3& ankle = feet[sideIndex(side)].planted;
  const double ground = std::isfinite(s.groundHeight) ? s.groundHeight : s.position.y;
  const double foot = stairs.heelBack() + stairs.toeFront();
  GapJumpOut& gap = gapAhead;
  const double step = leapStep(s.speed);
  // Towards where it wants to go (see LEAP_TURN).
  const double turn = clamp(wrapAngle(body.headingTarget() - s.heading), -kLeapTurn, kLeapTurn);
  const Vec3& dir = leapDirection.copy(s.travel).applyAxisAngle(kUp, turn);
  if (!stairs.gapAhead(ankle, dir, ground, step + (1 + kLeapEdgeRoom) * stairs.toeFront() + foot, gap)) return;
  // It takes off with the root LEAP_TAKEOFF_AHEAD ahead of the ankle, without
  // passing the edge. At most LEAP_PREP of its support.
  const double toAnkle = (ankle.x - s.position.x) * dir.x + (ankle.z - s.position.z) * dir.z;
  const double ahead = std::min(toAnkle + kLeapTakeoffAhead * foot, toAnkle + gap.edge - kLeapEdgeRoom * foot);
  const double preparation =
      std::min(std::max(ahead / std::max(s.speed, 1e-3), kLeapMinPrep), kLeapPrep * gait.stanceDuration(s.speed));
  // From the edge to the root at take-off: from the ankle, less what the
  // root will have advanced.
  const double fromRoot = gap.edge + toAnkle - s.speed * preparation;
  const bool fits = leapFor(std::max(fromRoot, 0.0) + gap.width + kGapJumpLanding * foot, gap.far - ground, s.speed,
                            leapMost(ankle, dir, gap));
  // Or the other foot supports at the edge (the ankle, with the toes
  // LEAP_EDGE_ROOM feet from it) and takes off from there.
  const double toEdge = gap.edge - stairs.toeFront() - kLeapEdgeRoom * foot;
  const bool safe = toEdge > 0 &&
                    s.speed * (1 / std::max(gait.stepFrequencyFor(s.speed), 1e-3) + kLeapMinPrep) <
                        gap.edge + toAnkle - kLeapEdgeRoom * foot;
  if (safe && (toEdge >= kLeapShort * step || !fits)) return;
  if (!fits || !jumping.request(preparation)) {
    leapRefused = true;
    stairs.leaping = false;
    return;
  }
  jumping.crouchScale = kLeapRunCrouch;
  rollLeap();
  leap.pending = true;
  leap.oneFoot = true;
  leap.stride = false;
  // Only in one that only jumps with a run-up (wider than maxGapJump).
  leap.airStep = gap.width > config.maxGapJump && s.speed >= kAirStepSpeed * config.jogSpeed &&
                 leap.time >= kAirStepFlight;
  // The one that lands: the free one, or, taking a step in the air (see
  // AIR_STEP), the one it pushed off with.
  leap.lead = leap.airStep ? side : (side == Side::kLeft ? Side::kRight : Side::kLeft);
  // Walking, the free one still supports (double support): it takes off now,
  // to raise the knee before the jump (see leapDrive).
  const Side lead = leapFree();
  if (gait.isStance(lead)) gait.duty[sideIndex(lead)] = std::min(gait.duty[sideIndex(lead)], gait.footPhase(lead) + 1e-3);
  leap.heading = s.heading + turn;
  leap.ground = gap.far;
}

void LocomotionController::beginAir(double dt) {
  airTime = 0;
  landingPrep = 0;
  // Jumping a gap from one foot to the other: how far the legs open,
  // according to how long the jump is (see LEAP_FULL).
  if (leap.oneFoot && !std::isnan(leap.ground)) {
    const double time = body.timeToLand(leap.ground);
    const double L = pelvis.maxLegReach(Side::kLeft, 1);
    leap.split = clamp((body.state.speed * time) / (kLeapFull * L), 0.5, 1.0);
  }
  // Without the crouch part, which in the air is still applied separately.
  airStartOffset = pelvis.offset + smoothstep(crouch) * config.crouchDepth;
  for (Side side : kSides) {
    AirFoot& airFoot = air[sideIndex(side)];
    airFoot.start.copy(feet[sideIndex(side)].position);
    airFoot.startRotation.copy(feet[sideIndex(side)].rotation);
    // A foot in mid-swing (running) keeps moving; a supported one doesn't.
    airFoot.velocity.subVectors(airFoot.start, airFoot.previous).divideScalar(std::max(dt, 1e-6));
    airFoot.velocity.y = std::max(airFoot.velocity.y, 0.0);  // one going down doesn't keep going down towards the ground
    // From standing still forward, the feet (supported until take-off) leave
    // with part of the body's speed.
    const JumpProfile& p = jumping.profile;
    if (jumping.standingTakeoff() && p.vx > p.approach) {
      airFoot.velocity.addScaledVector(body.state.forward, kStandingFootCarry * (p.vx - p.approach));
    }
  }
}

void LocomotionController::updateAirFeet(double dt) {
  const BodyState& body = this->body.state;
  airTime += dt;
  const double tLand = this->body.timeToLand(leap.ground);
  const JumpProfile& profile = jumping.profile;
  const double tuckTime = profile.tuckTime;
  // From the reference jump, smooth; otherwise, decided at the start and
  // braking on reaching the top.
  const double tuckShare = clamp((airTime - profile.tuckDelay) / std::max(tuckTime - profile.tuckDelay, 1e-6), 0.0, 1.0);
  const double lift = profile.tuckDelay > 0 ? 1 - (1 - tuckShare) * (1 - tuckShare) : smoothstep(tuckShare);
  landingPrep = smoothstep(1 - tLand / profile.landingPrep);
  displacement.copy(body.velocity).multiplyScalar(tLand);
  // Jumping a gap, over it the ground under the body is the bottom (or
  // none): the other side counts.
  const double drop = body.position.y - (std::isnan(leap.ground) ? body.groundHeight : leap.ground);
  // What is left to fall, also when looking for where to support: otherwise,
  // with the body high the foot looked for the ground out of reach of its
  // ray and, on reaching it, jumped towards it.
  if (!jumping.profile.stride && std::isnan(leap.ground)) displacement.y = -drop;
  // Jumping a gap from one foot to the other, the foot lands closer to the
  // body (see LEAP_LANDING_LEAD).
  const double lead = landingLead(body.speed) * (leap.oneFoot && !std::isnan(leap.ground) ? kLeapLandingLead : 1);

  for (Side side : kSides) {
    FootTarget& foot = feet[sideIndex(side)];
    AirFoot& airFoot = air[sideIndex(side)];
    foot.phase = FootPhase::kSwing;

    // Tucked: neutral position (it follows the root) raised.
    planner.homePosition(side, tmp);
    const double tuck = profile.tuck * (std::isnan(leap.ground) ? 1 : kGapTwoTuck * leapVary.tuck) *
                        (leap.oneFoot ? 1 : 1 + leapVary.tuckSide[sideIndex(side)]);
    tmp.y += std::min(tuck, kTuckLimit * pelvis.maxLegReach(side, 1));
    // From take-off: it carries on with its velocity, which fades while it
    // tucks (displacement = v · ∫(1 − smoothstep)), so as not to brake
    // abruptly.
    const double x = std::min(airTime / tuckTime, 1.0);
    const double drift = airTime > tuckTime ? tuckTime / 2 : airTime - tuckTime * (x * x * x - (x * x * x * x) / 2);
    samplePos.copy(airFoot.start).addScaledVector(airFoot.velocity, drift);
    // Jumping a gap: one ahead with the knee up and the other behind with
    // the heel up (see LEAP_LEAD_REACH).
    const bool leaping = !std::isnan(leap.ground) && leap.oneFoot;
    const bool leads = side == leap.lead;
    if (leaping) {
      // Relative to the hip (see LEAP_LEAD): along the advance and below;
      // sideways, where it normally goes.
      const Vec3 hip = worldPosition(rig_.leg(side).thigh, samplePos2);
      const double L = pelvis.maxLegReach(side, 1);
      const double p = smoothstep(clamp(leapProgress() * 2 - 1, 0.0, 1.0));
      const LeapVary& v = leapVary;
      const double trailA = kLeapTrail[0] + v.trail[0];
      // A jump asked for moving: the leg in front stretches towards the
      // landing (see STRIDE_LEAD_REACH).
      const double reach = leap.stride ? smoothstep(leapProgress()) : 1;
      const double leadA = (kLeapLead[0] + v.lead[0]) * (leap.stride ? 1 - kStrideLeadReach[0] * (1 - reach) : 1);
      const double leadB = (kLeapLead[1] + v.lead[1]) * (leap.stride ? 1 + kStrideLeadReach[1] * (reach - 0.5) : 1);
      // How far ahead (1) or behind (0): taking a step in the air, they swap
      // (see leapFront).
      const double front = leapFront(side);
      const double trailNow = trailA + (kLeapTrailLanding[0] + v.trailLanding - trailA) * p;
      const auto mix = [&](double behind, double ahead) {
        return front == 1 ? ahead : front == 0 ? behind : behind + (ahead - behind) * front;
      };
      const double a = mix(trailNow, leadA) * leap.split;
      const double trailB = kLeapTrail[1] + v.trail[1];
      const double trailBNow = trailB + (kLeapTrailLanding[1] - trailB) * p;
      const double b = mix(trailBNow, leadB);
      const double along = (hip.x - tmp.x) * body.forward.x + (hip.z - tmp.z) * body.forward.z + a * L;
      tmp.addScaledVector(body.forward, along);
      tmp.y = hip.y - b * L;
      // And sideways, each one a little out or in.
      tmp.x += body.forward.z * v.side[sideIndex(side)] * L;
      tmp.z -= body.forward.x * v.side[sideIndex(side)] * L;
    }
    // Jumping a gap, quickly from the start (the body rises abruptly and the
    // leg that pushed off stretched too far).
    const double split = 1 - (1 - std::min(airTime / (kLeapSplitTime * leapVary.split), 1.0)) *
                                   (1 - std::min(airTime / (kLeapSplitTime * leapVary.split), 1.0)) *
                                   (1 - std::min(airTime / (kLeapSplitTime * leapVary.split), 1.0));
    foot.position.lerpVectors(samplePos, tmp, leaping ? split : lift);
    foot.rotation.copy(airFoot.startRotation);
    if (!std::isnan(leap.ground)) {
      pointFoot(side, leaping ? kLeapPoint[leads ? 0 : 1] : kLeapPoint[2], leaping ? split : lift);
    }
    // The one behind doesn't prepare to land: it stays in the air and takes
    // the next step (see landLeap).
    if (leaping && !leads) continue;

    // Preparation of the landing: the support point is computed where the
    // body will be when it touches the ground, but the foot goes to that
    // pose *relative to the body* (subtracting what the body still has to
    // advance and fall): so it gets there just as it lands, without
    // stretching the leg further than it reaches while the body is still
    // high. In the air, the landing follows the fall (see updateAirFeet):
    // without looking for the ground further below.
    planner.deepLanding = false;
    planner.planLanding(side, displacement, body.velocity, lead, foot.swing.landing, foot.swing.landingRotation);
    planner.deepLanding = true;
    // Jumping a gap, each foot lands a little more ahead or behind (see
    // rollLeap).
    if (!std::isnan(leap.ground) || jumping.standingTakeoff()) {
      foot.swing.landing.addScaledVector(body.forward, leapVary.landing[sideIndex(side)] * pelvis.maxLegReach(side, 1));
    }
    samplePos.copy(foot.swing.landing).sub(displacement);
    samplePos.y += drop + displacement.y;
    // With both feet, the one that arrives late (see LANDING_LATE) prepares
    // that much later.
    const double late = !leap.oneFoot && side == leapVary.lateSide ? leapVary.lateTime : 0;
    const double prep = late > 0 ? smoothstep(1 - (tLand + late) / profile.landingPrep) : landingPrep;
    foot.position.lerp(samplePos, prep);
    foot.rotation.slerp(foot.swing.landingRotation, prep);
    // Jumping from standing still, it arrives on the toes (jumping high) or
    // on the heel (jumping far): see landingRoll.
    strikeRoll(legs_[sideIndex(side)].roll, foot.position, foot.rotation, jumping.landingRoll() * prep);
  }
}

void LocomotionController::land() {
  landingPrep = 0;
  jumping.dipScale = std::isnan(leap.ground) ? 1 : kGapTwoDip;
  jumping.maxDip = kLandingDipLimit * std::min(pelvis.maxLegReach(Side::kLeft, 1), pelvis.maxLegReach(Side::kRight, 1));
  for (Side side : kSides) {
    FootTarget& foot = feet[sideIndex(side)];
    // The one that arrives late hasn't touched the ground yet: it goes from
    // where it is (see LANDING_LATE).
    if (side == leapVary.lateSide) lateOffset.subVectors(foot.position, foot.swing.landing);
    foot.planted.copy(foot.swing.landing);
    foot.plantedRotation.copy(foot.swing.landingRotation);
    foot.position.copy(foot.planted);
    foot.rotation.copy(foot.plantedRotation);
    foot.phase = FootPhase::kPlanted;
  }

  GaitController& gait = this->gait;
  const LocomotionConfig& cfg = config;
  gait.reset();
  gait.blend = gait.runFactor(speed());
  gait.pace = gait.paceFactor(speed());
  const double duty = gait.dutyFor(gait.blend, gait.pace);
  const double ahead = tmp.subVectors(feet[sideIndex(Side::kRight)].planted, feet[sideIndex(Side::kLeft)].planted)
                           .dot(body.state.forward);
  // Jumping still, the feet fall together (ahead ≈ ±1e-16): the sign would
  // be numerical noise and would decide at random which foot leaves first.
  // A tie → left.
  const Side lead = ahead > kTieTolerance * config.stepLength ? Side::kRight : Side::kLeft;
  const Side trail = lead == Side::kLeft ? Side::kRight : Side::kLeft;
  gait.duty[sideIndex(lead)] = duty;
  const double plant = std::min(cfg.plantFraction, duty * 0.25);
  // Support of the back one such that its LIFT starts just now (phase 0.5 +
  // plant): d = 0.5 + plant + lift, with lift = min(liftFraction, d · cap).
  const double start = 0.5 + plant;
  const double share = gait.maxLiftShare();
  const double trailDuty = cfg.liftFraction <= share * (start + cfg.liftFraction) ? start + cfg.liftFraction
                                                                                   : start / (1 - share);
  gait.duty[sideIndex(trail)] = std::max(duty, trailDuty);
  // The front one doesn't take off before the back one: running fast, its
  // support (runDutyFactor) is shorter than what the back one still has to
  // take off, and they took off in the wrong order (the same foot twice in a
  // row).
  gait.duty[sideIndex(lead)] = std::max(duty, plant + gait.duty[sideIndex(trail)] - start + kLandingLiftGap);
  gait.phase = fract(plant - gait.offsets[sideIndex(lead)]);
  // From standing still forward, without being asked to advance: it lands
  // stuck (see STICK_SHARE).
  const JumpProfile& p = jumping.profile;
  // Or with the place where it is going to stop (see stopPoint) closer than
  // it would take to brake.
  const Vec3& stop = stopPoint;
  const bool stopNear =
      !std::isnan(stop.x) &&
      std::hypot(stop.x - body.state.position.x, stop.z - body.state.position.z) <
          (speed() * speed()) / (2 * std::max(cfg.deceleration, 1e-6));
  if (jumping.standingTakeoff() && p.vx > p.approach && (targetSpeed() <= p.approach || stopNear)) {
    gait.reset();
    setGaitMode(GaitMode::kIdle);
    sticking = true;
    const double brake = speed() / std::max(kStickShare * p.landingTime, 1e-3);
    body.brakeBoost = std::max(brake / std::max(cfg.deceleration, 1e-6), 1.0);
    jumping.stopLean = (kStickLean * kDeg * speed()) / std::max(cfg.walkSpeed, 1e-6);
  }
}

void LocomotionController::leapDrive(double progress) {
  const Side side = leapFree();
  FootTarget& foot = feet[sideIndex(side)];
  if (foot.phase != FootPhase::kSwing) {
    driveFrom = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  // From when the foot leaves the air (if it leaves halfway through the
  // preparation, the knee rises from there, without jumps).
  if (std::isnan(driveFrom)) driveFrom = leap.stride ? progress : 0;
  const double k = smoothstep((progress - driveFrom) / std::max(1 - driveFrom, 1e-3));
  const Vec3& f = body.state.forward;
  const Vec3 hip = worldPosition(rig_.leg(side).thigh, samplePos2);
  const double L = pelvis.maxLegReach(side, 1);
  Vec3& target = samplePos.copy(foot.position);
  const double reach = leap.reach;
  target.addScaledVector(f, (hip.x - target.x) * f.x + (hip.z - target.z) * f.z +
                                (kLeapDrive[0] + leapVary.drive[0]) * reach * L);
  const double below = kLeapDrive[1] + (kLeapDriveLow - kLeapDrive[1]) * 2 * (1 - reach) + leapVary.drive[1];
  target.y = std::max(hip.y - below * L, foot.position.y);
  foot.position.lerp(target, k);
}

Side LocomotionController::leapFree() {
  const Side lead = leap.lead;
  return leap.airStep ? (lead == Side::kLeft ? Side::kRight : Side::kLeft) : lead;
}

double LocomotionController::leapFront(Side side) {
  const double free = side == leapFree() ? 1 : 0;
  if (!leap.airStep) return free;
  const double p = leapProgress();
  const double swap = std::isnan(p) ? 0 : smoothstep((p - kAirStep[0]) / (kAirStep[1] - kAirStep[0]));
  return free + (1 - 2 * free) * swap;
}

double LocomotionController::leapProgress() {
  if (!leap.oneFoot || std::isnan(leap.ground) || !body.state.airborne) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double left = body.timeToLand(leap.ground);
  return std::min(airTime / std::max(airTime + left, 1e-6), 1.0);
}

void LocomotionController::pointFoot(Side side, double angle, double weight) {
  if (!(weight > 0)) return;
  LegRuntime& leg = legs_[sideIndex(side)];
  const LegBones& bones = leg.ik.leg;
  FootTarget& foot = feet[sideIndex(side)];
  const Vec3 ankle = worldPosition(bones.foot, ankleFoot);
  const Vec3 shin = ankleShin.subVectors(ankle, worldPosition(bones.shin, ankleToe)).normalize();
  const Vec3 footDir = ankleToe.copy(leg.roll.toeLocal).applyQuaternion(foot.rotation).normalize();
  const Vec3 axis = ankleAxis.crossVectors(shin, footDir);
  if (axis.lengthSq() < 1e-10) return;
  ankleAxis.normalize();
  const double delta = (leg.restAnkle + angle * kDeg - shin.angleTo(footDir)) * std::min(weight, 1.0);
  foot.rotation.premultiply(ankleQ.setFromAxisAngle(ankleAxis, delta));
}

double LocomotionController::leapCurve(const std::array<double, 3>& values, double p, double at) {
  if (p <= at) return values[0] + (values[1] - values[0]) * smoothstep(p / at);
  return values[1] + (values[2] - values[1]) * smoothstep((p - at) / (1 - at));
}

void LocomotionController::landLeap(double dt) {
  landingPrep = 0;
  const Side lead = leap.lead;
  const Side trail = lead == Side::kLeft ? Side::kRight : Side::kLeft;
  jumping.dipScale = kLeapLandingDip;
  jumping.maxDip = kLandingDipLimit * std::min(pelvis.maxLegReach(Side::kLeft, 1), pelvis.maxLegReach(Side::kRight, 1));
  FootTarget& leading = feet[sideIndex(lead)];
  leading.planted.copy(leading.swing.landing);
  leading.plantedRotation.copy(leading.swing.landingRotation);
  leading.position.copy(leading.planted);
  leading.rotation.copy(leading.plantedRotation);
  leading.phase = FootPhase::kPlanted;

  GaitController& gait = this->gait;
  gait.reset();
  setGaitMode(GaitMode::kWalk);
  gait.blend = gait.runFactor(speed());
  gait.pace = gait.paceFactor(speed());
  const double duty = gait.dutyFor(gait.blend, gait.pace);
  const double plant = std::min(config.plantFraction, duty * 0.25);
  gait.duty[sideIndex(lead)] = duty;
  // The back one starts its swing now (from where it is in the air).
  gait.duty[sideIndex(trail)] = 0.5 + plant - kLeapTrailStart;
  gait.phase = fract(plant - gait.offsets[sideIndex(lead)]);
  landed[sideIndex(lead)] = true;
  // Its last support, to plan the steps (the support foot of the other one):
  // not the one from before the jump, on the other side.
  FootTarget& trailing = feet[sideIndex(trail)];
  trailing.planted.copy(leading.planted);
  trailing.plantedRotation.copy(leading.plantedRotation);
  trailing.phase = FootPhase::kSwing;
  lastFootDt = 0;
  beginSwing(trailing, dt);
}

double LocomotionController::leapLean() {
  const double p = leapProgress();
  if (std::isnan(p)) return 0;
  const LocomotionConfig& c = config;
  const double usual = c.walkLean + (gait.run(c.jogLean, c.runLean) - c.walkLean) * gait.blend;
  return (leapCurve(kLeapLean, p) + leapVary.lean * std::sin(kPi * p) - usual) * kDeg;
}

void LocomotionController::leapArms(double dt, double bend) {
  std::array<double, 2>& arm = leapArmSide;
  std::array<double, 2>& elbow = leapElbowSide;
  const LeapVary& v = leapVary;
  const double jump = jumping.armForward();
  const bool air = !std::isnan(leap.ground) && body.state.airborne;
  const double p = air ? std::min(airTime / std::max(airTime + body.timeToLand(leap.ground), 1e-6), 1.0)
                       : std::numeric_limits<double>::quiet_NaN();
  const bool preparing = leap.pending && leap.oneFoot && jumping.phase == JumpPhase::kTakeoff;
  const double fade = std::exp(-dt / kLeapArmFade);
  const double amount = smoothstep((leap.time - kLeapArmShort) / (kLeapArmLong - kLeapArmShort));
  bool settled = true;
  const double back = 1 - kLeapRunBack * gait.blend;
  const double limbs = leapLimbs;
  leapLimbs = 1;
  for (Side side : kSides) {
    // Against the legs: the one on the side of the leg in front, back (taking
    // a step in the air, they swap: arm swing).
    const double front = leapFront(side);
    const double oppose = front == 1 ? -back : front == 0 ? 1 : 1 + (-back - 1) * front;
    if (!std::isnan(p) && leap.oneFoot) {
      arm[sideIndex(side)] = amount * (leapCurve(kLeapArm, p, 0.35) + oppose * leapCurve(kLeapArmOppose, p, 0.35) +
                                       leapCurve(v.arm[sideIndex(side)], p, 0.35));
      elbow[sideIndex(side)] =
          amount * (leapCurve(kLeapElbow, p, 0.35) - bend + v.elbow[sideIndex(side)] * smoothstep(std::min(p / 0.3, 1.0)));
    } else if (!std::isnan(p)) {
      const double bump = std::sin(kPi * p);
      arm[sideIndex(side)] = jump + v.arm[sideIndex(side)][1] * bump;
      elbow[sideIndex(side)] = v.elbow[sideIndex(side)] * bump;
    } else if (preparing) {
      // Without throwing them back as if jumping from standing still: in a
      // run, from where they were going.
      if (!leapArmsOn) leapArmStart[sideIndex(side)] = arm[sideIndex(side)];
      const double start = leapArmStart[sideIndex(side)];
      const double target = amount * (kLeapArm[0] + oppose * kLeapArmOppose[0] + v.arm[sideIndex(side)][0]);
      arm[sideIndex(side)] = start + (target - start) * smoothstep(jumping.takeoffProgress());
      elbow[sideIndex(side)] = amount * (kLeapElbow[0] - bend) * smoothstep(jumping.takeoffProgress());
    } else if (leapArmsOn) {
      leapLimbs = limbs * fade;
      arm[sideIndex(side)] = jump + (arm[sideIndex(side)] - jump) * fade;
      elbow[sideIndex(side)] *= std::sqrt(fade);
      settled = settled && std::abs(arm[sideIndex(side)] - jump) < 0.1 && std::abs(elbow[sideIndex(side)]) < 0.1;
      continue;
    } else {
      leapLimbs = 0;
      arm[sideIndex(side)] = jump;
      // From standing still, each elbow in its own way (see rollLeap).
      elbow[sideIndex(side)] = leapVary.elbow[sideIndex(side)] * jumpLimbs;
      continue;
    }
    settled = false;
  }
  leapArmsOn = !settled;
}

double LocomotionController::heelLift() const {
  return ((gait.mix(config.heelLiftAngle, config.runHeelLiftAngle) * kPi) / 180.0) * ledgeRoll();
}

double LocomotionController::heelStrike() const {
  return ((gait.mix(config.heelStrikeAngle, config.runHeelStrikeAngle) * kPi) / 180.0) * ledgeRoll();
}

double LocomotionController::ledgeRoll() const { return 1 - (1 - kLedgeRoll) * smoothstep(ledgeBlend); }

double LocomotionController::runHeight() {
  const double r = gait.blend;
  if (r <= 0) return 0;
  const double p = gait.footPhase(Side::kLeft);
  const double midStance = gait.duty[sideIndex(Side::kLeft)] / 2;
  const double bounce = -std::cos(4 * kPi * (p - midStance));  // −1 at mid-stance
  return r * (-config.runCrouch + config.runBounce * bounce);
}

double LocomotionController::airHeight() {
  const double takeoff = airStartOffset * (1 - smoothstep(airTime / jumping.profile.tuckTime));
  const double landing = -gait.runFactor(speed()) * config.runCrouch;
  return takeoff + (landing - takeoff) * landingPrep;
}

double LocomotionController::stanceKnee(Side side) {
  const LocomotionConfig& cfg = config;
  double bend = cfg.standKneeBend;
  if (gait.mode != GaitMode::kIdle && gait.isStance(side)) {
    const double u = gait.footPhase(side) / gait.duty[sideIndex(side)];
    const double loading = u < kKneeLoadingPeak ? smoothstep(u / kKneeLoadingPeak)
                                                : 1 - smoothstep((u - kKneeLoadingPeak) / (kKneeLoadingEnd - kKneeLoadingPeak));
    const double speed = std::min(this->speed() / cfg.walkSpeed, kMaxKneeSpeedFactor);
    bend += (cfg.stanceKneeBend - cfg.standKneeBend + cfg.loadingKneeBend * loading) * speed;
    bend += kPreSwingBend * smoothstep((u - kPreSwingStart) / (1 - kPreSwingStart));
    // Going down a flight of stairs, the supporting knee stays bent the
    // whole support.
    bend += (std::max(bend, kStairDownKnee) - bend) * stairDescent;
  }
  // With its back to the wall, with the knees somewhat bent (also standing
  // still).
  bend += cfg.ledgeKneeBend * smoothstep(ledgeBlend);
  return (bend * kPi) / 180.0;
}

double LocomotionController::pelvisObliquity() {
  const double still = gait.supportWeight(Side::kLeft) - gait.supportWeight(Side::kRight);
  if (gait.mode == GaitMode::kIdle) return still;
  const double wave = std::cos(2 * kPi * (gait.footPhase(Side::kLeft) - kPelvisDropPeak));
  return still + (wave - still) * pelvisWave();
}

double LocomotionController::pelvisRotation() {
  const double ahead = tmp.subVectors(feet[sideIndex(Side::kRight)].position, feet[sideIndex(Side::kLeft)].position)
                           .dot(body.state.forward);
  const double still = clamp(ahead / config.stepLength, -1.0, 1.0);
  const double wave = -std::cos(2 * kPi * (gait.footPhase(Side::kLeft) + kPelvisRotationLead));
  return still + (wave - still) * pelvisWave();
}

double LocomotionController::pelvisWave() {
  return smoothstep(body.state.speed / (kPelvisWaveSpeed * config.walkSpeed));
}

double LocomotionController::pelvisTiltWave() {
  if (gait.mode == GaitMode::kIdle) return 0;
  return std::cos(4 * kPi * (gait.footPhase(Side::kLeft) - kPelvisTiltPeak)) * (1 - gait.blend);
}

double LocomotionController::landingAnticipation(Side side) {
  const FootTarget& foot = feet[sideIndex(side)];
  if (foot.phase != FootPhase::kSwing) return 0;
  return smoothstep((foot.swing.t - kLandingAnticipationStart) / (1 - kLandingAnticipationStart)) * (1 - gait.blend);
}

void LocomotionController::swingAnkle(Side side) {
  FootTarget& foot = feet[sideIndex(side)];
  const double t = foot.swing.t;
  const double weight = gait.blend * smoothstep(t / kSwingAnkleIn) * (1 - smoothstep((t - kSwingAnkleOut) / (1 - kSwingAnkleOut)));
  if (weight <= 0) return;
  LegRuntime& leg = legs_[sideIndex(side)];
  const LegBones& bones = leg.ik.leg;
  const Vec3 ankle = worldPosition(bones.foot, ankleFoot);
  const Vec3 shin = ankleShin.subVectors(ankle, worldPosition(bones.shin, ankleToe)).normalize();
  const Vec3 toeLocal = leg.roll.toeLocal;
  const Vec3 footDir = ankleToe.copy(toeLocal).applyQuaternion(foot.rotation).normalize();
  const Vec3 axis = ankleAxis.crossVectors(shin, footDir);
  if (axis.lengthSq() < 1e-10) return;
  ankleAxis.normalize();
  // Extended at the start (toes down) and neutral towards the end.
  const double extension = kSwingAnkleExtension * (1 - smoothstep((t - 0.15) / 0.6));
  const double delta = (leg.restAnkle + extension - shin.angleTo(footDir)) * weight;
  // The tips of the toes, never lower than the ground of the route +
  // toeClearance (nor than where it was going, if it was already lower).
  const auto toeY = [&](double k) {
    return ankleToe.copy(toeLocal)
               .applyQuaternion(ankleRotation.setFromAxisAngle(ankleAxis, delta * k).multiply(foot.rotation))
               .y +
           ankle.y;
  };
  const double limit = std::min(swingGround[sideIndex(side)] + config.toeClearance, toeY(0));
  double k = 1;
  if (toeY(1) < limit) {
    double lo = 0;
    double hi = 1;
    for (int i = 0; i < 8; i++) {
      const double mid = (lo + hi) / 2;
      if (toeY(mid) >= limit) lo = mid;
      else hi = mid;
    }
    k = lo;
  }
  if (k <= 0) return;
  setWorldQuaternionNode(bones.foot, ankleQ.setFromAxisAngle(ankleAxis, delta * k).multiply(foot.rotation));
}

double LocomotionController::reachWeight(Side side) {
  const FootTarget& foot = feet[sideIndex(side)];
  if (foot.phase != FootPhase::kSwing) return 1;
  const double t = foot.swing.t;
  // Running fast (pace), the foot in the air limits the hips for less time
  // after take-off and before landing.
  const double pace = gait.pace;
  const double early = kSwingReachEarly * (1 - kFastSwingReach * pace);
  const double late = kSwingReachLate + (1 - kSwingReachLate) * kFastSwingReach * 0.6 * pace;
  const double swingWeight = std::max(1 - smoothstep(t / early), smoothstep((t - late) / (1 - late)));
  return 1 - gait.blend * (1 - swingWeight);
}

}  // namespace loco
