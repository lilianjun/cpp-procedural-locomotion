// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/JumpProfile.ts.
#include "loco/locomotion/jump_profile.h"
#include "loco/math.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace loco {
namespace {

// Least vertical take-off speed (x jumpSpeed): below that it isn't a jump.
constexpr double kJumpMinUp = 0.2;
// Take-off angle of a standing long jump (degrees above the horizontal;
// biomechanics: ~20-30°).
constexpr double kStandingAngle = 25;
// Below this share of walkSpeed (0.3 m/s at 1.4), a jump starts from standing
// (with both feet; with a distance, with STANDING_ANGLE). Relative, like
// everything that depends on the size: with speedScale, speeds go with it.
constexpr double kStandingShare = 0.3 / 1.4;
// Moving, a jump without an intent goes up less the faster it goes (x
// jumpSpeed, at runSpeed): the push is short and the speed it brings is
// kept, so a running jump is long and fairly low (biomechanics).
constexpr double kMovingUpDrop = 0.5;
// Reference jump: arms back in the preparation, forward in the air (in
// ARM_AIR_TIME s) and on landing (degrees).
constexpr double kArmBack = 35;
constexpr double kArmForward = 40;
constexpr double kArmAirTime = 0.5;
constexpr double kArmLanding = 20;
// Reference jump: lean of the trunk in the preparation (degrees) and time to
// tuck the feet after take-off (s).
constexpr double kLean = 12;
constexpr double kTuckTime = 0.15;
// How the depth of the preparation grows with the effort (crouch =
// jumpCrouch * effort^CROUCH_EXPONENT).
constexpr double kCrouchExponent = 1.5;
// From standing: the depth grows faster (knees at ~30° in a hop, ~90° in the
// hardest jump), but at least what pushing up for STANDING_PUSH_MIN s needs
// to reach vy (d = vy * t / 2, accelerating evenly).
constexpr double kStandingCrouchExponent = 2.5;
constexpr double kStandingPushMin = 0.184;
// From standing: going down takes STANDING_DESCENT * sqrt(effort) (with the
// push, ~0.25 s in the reference jump). These two times, in units of
// jumpSpeed / gravity (0.33 s by default), which go with the size like every
// duration.
constexpr double kStandingDescent = 0.552;
// From standing: arms back (ARM_BACK * effort^ARM_BACK_EXPONENT: 40-60° in
// the hardest jumps).
constexpr double kArmBackExponent = 1.5;
// From standing, arms at take-off in the reference jump (degrees forward):
// jumping up, ARM_UP_VERTICAL (above the head); jumping far, at
// STANDING_ANGLE, ARM_UP_LONG (~forward). x effort, at most ARM_UP_MAX.
constexpr double kArmUpVertical = 130;
constexpr double kArmUpLong = 80;
constexpr double kArmUpMax = 170;
// From standing, jumping far: the trunk leans this much more at the bottom
// and keeps this much at take-off (degrees).
constexpr double kLongLean = 15;
constexpr double kLongLeanTakeoff = 20;
// The tuck grows with the flight up to this many times the reference one.
constexpr double kTuckMax = 1.5;
// In the air (shares of the flight): the legs stay extended for TUCK_DELAY
// (the push isn't over at once), are tucked at TUCK_PEAK (near the top) and
// from there go towards the landing (LANDING_PREP): no pause between them.
// Before, they were tucked at 0.15 s whatever the flight and held there
// until 0.22 s before landing (up to 16 frames still).
constexpr double kTuckDelay = 0.03;
constexpr double kTuckPeak = 0.5;
constexpr double kLandingPrep = 0.55;
// In the air the trunk leans forward towards the landing (AIR_LEAN * effort,
// degrees; jumping far, AIR_LEAN_LONG more) and the head looks down at it
// (GAZE, degrees). Before, both stood still for the whole flight.
constexpr double kAirLean = 6;
constexpr double kAirLeanLong = 8;
constexpr double kGaze = 12;
// Landing: the hips go down LANDING_PREFLEX * jumpCrouch before touching
// the ground (x the impact squared, against jumpSpeed, between 0.5 and 2:
// knees at ~15-30° on contact; before, 5-6°, straight), the arms open
// ARM_SPREAD° (x the impact) and, from standing, it lands on the ball of the
// foot (LANDING_BALL°) jumping up and on the heel (LANDING_HEEL°) jumping
// far.
constexpr double kLandingPreflex = 0.1;
constexpr double kArmSpread = 12;
constexpr double kLandingBall = 8;
constexpr double kLandingHeel = 20;
// The cushioning lasts landingTime * sqrt(impact / jumpSpeed), between these
// shares of landingTime.
constexpr double kLandingTimeMin = 0.5;
constexpr double kLandingTimeMax = 1.5;

double flightTime(double vy, double rise, double g) {
  const double root = vy * vy - 2 * g * rise;
  return root < 0 ? std::numeric_limits<double>::quiet_NaN() : (vy + std::sqrt(root)) / g;
}

}  // namespace

double standingSpeed(const LocomotionConfig& config) { return kStandingShare * config.walkSpeed; }

double landingTimeFor(const LocomotionConfig& config, double impact) {
  return config.landingTime *
         clamp(std::sqrt(impact / std::max(config.jumpSpeed, 1e-6)), kLandingTimeMin, kLandingTimeMax);
}

JumpProfile computeJumpProfile(const LocomotionConfig& config, const JumpProfileInput& input) {
  const double g = std::max(config.gravity, 1e-6);
  const double top = std::max(config.jumpSpeed, 1e-6);
  const double speed = std::max(input.speed, 0.0);
  const double rise = input.rise.value_or(0);
  const JumpIntent intent = input.intent.value_or(JumpIntent{});
  const double lowest =
      std::max(kJumpMinUp * top, std::sqrt(std::max(2 * g * rise, 0.0)) + 1e-3);
  bool reachable = true;
  double vx = speed;
  const double unit = top / g;
  double vy = speed >= standingSpeed(config)
                  ? top * (1 - kMovingUpDrop * std::min(speed / std::max(config.runSpeed, 1e-6), 1.0))
                  : top;
  const std::optional<double> height = intent.height;
  const std::optional<double> distance = intent.distance;
  if (height.has_value() && height.value() > 0) vy = std::sqrt(2 * g * height.value());
  if (distance.has_value() && distance.value() > 0) {
    if (height.has_value() && height.value() > 0) {
      double ft = flightTime(std::max(vy, lowest), rise, g);
      if (!(ft > 0)) ft = 1;
      vx = distance.value() / ft;
    } else if (speed >= standingSpeed(config)) {
      // Moving it keeps its speed: the flight it needs at that speed says
      // how much to go up.
      const double t = distance.value() / speed;
      vy = rise / t + (g * t) / 2;
    } else {
      // From standing, with the angle of a long jump: the speed, by
      // bisection.
      const double a = (kStandingAngle * kPi) / 180;
      double lo = 0;
      double hi = 4 * top;
      for (int i = 0; i < 40; i++) {
        const double v = (lo + hi) / 2;
        const double t = flightTime(v * std::sin(a), rise, g);
        if (!(v * std::cos(a) * t >= distance.value()))
          lo = v;
        else
          hi = v;
      }
      vx = hi * std::cos(a);
      vy = hi * std::sin(a);
    }
  }
  if (vy < lowest) {
    if (height.has_value() || rise > 0) reachable = false;
    vy = lowest;
  }
  // More than JUMP_MAX_EFFORT it can't: what the legs ask for is cut in the
  // same direction.
  auto push = [&](double dx, double dy) {
    return std::hypot(JUMP_FORWARD_COST * dx, dy) / top;
  };
  double effort = push(vx - speed, vy);
  if (effort > JUMP_MAX_EFFORT) {
    reachable = false;
    const double k = JUMP_MAX_EFFORT / effort;
    vx = speed + (vx - speed) * k;
    vy = std::max(vy * k, lowest);
    effort = push(vx - speed, vy);
  }
  double flight = flightTime(vy, rise, g);
  if (std::isnan(flight)) {
    reachable = false;
    flight = vy / g;
  }
  if (distance.has_value() && vx * flight < distance.value() - 1e-6) reachable = false;
  const double impact = std::sqrt(std::max(vy * vy - 2 * g * rise, 0.0));
  // Curves: equal to the configuration in the reference jump (effort 1,
  // flight 2*jumpSpeed/g, impact jumpSpeed).
  const double share = flight / ((2 * top) / g);
  const bool stride = input.stride;
  const bool standing = !stride && input.standing.value_or(speed < standingSpeed(config));
  double crouch = config.jumpCrouch * std::pow(effort, kCrouchExponent);
  // That of the hip curve -k*u^2(1-u), of depth k*4/27 and ending at vy
  // (k = vy * duration).
  double takeoffTime = (27 * crouch) / (4 * vy);
  double descentTime = (takeoffTime * 2) / 3;
  double pushTime = takeoffTime / 3;
  double armBack = kArmBack * effort;
  double armUp = 0;
  double lean = kLean * effort * (kPi / 180);
  double leanTakeoff = 0;
  double up = 1;
  if (standing) {
    // How much of what the legs push goes up: 0 of a long jump
    // (STANDING_ANGLE), 1 of a vertical one.
    const double angle =
        std::atan2(vy, JUMP_FORWARD_COST * std::max(vx - speed, 0.0)) / (kPi / 180);
    up = clamp((angle - kStandingAngle) / (90 - kStandingAngle), 0.0, 1.0);
    crouch = std::max(config.jumpCrouch * std::pow(effort, kStandingCrouchExponent),
                      (vy * kStandingPushMin * unit) / 2);
    pushTime = (2 * crouch) / vy;
    descentTime = kStandingDescent * unit * std::sqrt(effort);
    takeoffTime = descentTime + pushTime;
    armBack = kArmBack * std::pow(effort, kArmBackExponent);
    armUp = std::min((kArmUpLong + (kArmUpVertical - kArmUpLong) * up) * effort, kArmUpMax);
    lean = (kLean + kLongLean * (1 - up)) * effort * (kPi / 180);
    leanTakeoff = kLongLeanTakeoff * (1 - up) * effort * (kPi / 180);
  }
  JumpProfile p;
  p.approach = speed;
  p.vx = vx;
  p.vy = vy;
  p.flight = flight;
  p.distance = vx * flight;
  p.height = (vy * vy) / (2 * g);
  p.rise = rise;
  p.impact = impact;
  p.reachable = reachable;
  p.effort = effort;
  p.standing = standing;
  p.stride = stride;
  p.crouch = crouch;
  p.takeoffTime = takeoffTime;
  p.descentTime = descentTime;
  p.pushTime = pushTime;
  p.armBack = armBack;
  p.armUp = armUp;
  p.lean = lean;
  p.leanTakeoff = leanTakeoff;
  p.toeOff = config.jumpToeOff * std::min(effort, 1.0);
  p.armForward = kArmForward * effort;
  p.armAirTime = stride ? kArmAirTime * share : flight;
  p.tuck = config.jumpTuck * std::min(share, kTuckMax);
  p.tuckDelay = stride ? 0 : kTuckDelay * flight;
  p.tuckTime = stride ? kTuckTime * share : kTuckPeak * flight;
  p.landingPrep = stride ? config.jumpLandingPrep * share : kLandingPrep * flight;
  p.airLean = stride ? 0 : (kAirLean + kAirLeanLong * (1 - up)) * effort * (kPi / 180);
  p.gaze = stride ? 0 : kGaze * (kPi / 180);
  p.armLanding = kArmLanding * (impact / top);
  p.landingTime = landingTimeFor(config, impact);
  p.preflex = stride ? 0 : config.jumpCrouch * kLandingPreflex * clamp((impact / top) * (impact / top), 0.5, 2.0);
  p.armSpread = stride ? 0 : kArmSpread * std::min(impact / top, 1.5);
  p.landingRoll = standing ? (kLandingHeel * (1 - up) - kLandingBall * up) * (kPi / 180) : 0;
  return p;
}

}  // namespace loco
