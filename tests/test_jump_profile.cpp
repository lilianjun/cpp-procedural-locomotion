// Tests for JumpProfile (port of src/locomotion/JumpProfile.ts).
//
// The reference numbers are the exact outputs of the TS implementation
// (`computeJumpProfile` with `defaultConfig`, taken in node from
// ~/workspace/tpl-ue-port); the C++ port must reproduce them to 1e-9.
#include <cmath>

#include "loco/locomotion/jump_profile.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "test_harness.h"

using namespace loco;

namespace {

const LocomotionConfig& c = defaultLocomotionConfig();

JumpProfile profile(double speed) {
  JumpProfileInput in;
  in.speed = speed;
  return computeJumpProfile(c, in);
}

JumpProfile profileIntent(double speed, JumpIntent intent, double rise = 0) {
  JumpProfileInput in;
  in.speed = speed;
  in.intent = intent;
  in.rise = rise;
  return computeJumpProfile(c, in);
}

void checkNearProfile(const JumpProfile& p, const JumpProfile& ref, double tol = 1e-9) {
  LOCO_CHECK_NEAR(p.approach, ref.approach, tol);
  LOCO_CHECK_NEAR(p.vx, ref.vx, tol);
  LOCO_CHECK_NEAR(p.vy, ref.vy, tol);
  LOCO_CHECK_NEAR(p.flight, ref.flight, tol);
  LOCO_CHECK_NEAR(p.distance, ref.distance, tol);
  LOCO_CHECK_NEAR(p.height, ref.height, tol);
  LOCO_CHECK_NEAR(p.rise, ref.rise, tol);
  LOCO_CHECK_NEAR(p.impact, ref.impact, tol);
  LOCO_CHECK(p.reachable == ref.reachable);
  LOCO_CHECK_NEAR(p.effort, ref.effort, tol);
  LOCO_CHECK(p.standing == ref.standing);
  LOCO_CHECK(p.stride == ref.stride);
  LOCO_CHECK_NEAR(p.crouch, ref.crouch, tol);
  LOCO_CHECK_NEAR(p.takeoffTime, ref.takeoffTime, tol);
  LOCO_CHECK_NEAR(p.descentTime, ref.descentTime, tol);
  LOCO_CHECK_NEAR(p.pushTime, ref.pushTime, tol);
  LOCO_CHECK_NEAR(p.armBack, ref.armBack, tol);
  LOCO_CHECK_NEAR(p.armUp, ref.armUp, tol);
  LOCO_CHECK_NEAR(p.lean, ref.lean, tol);
  LOCO_CHECK_NEAR(p.leanTakeoff, ref.leanTakeoff, tol);
  LOCO_CHECK_NEAR(p.toeOff, ref.toeOff, tol);
  LOCO_CHECK_NEAR(p.armForward, ref.armForward, tol);
  LOCO_CHECK_NEAR(p.armAirTime, ref.armAirTime, tol);
  LOCO_CHECK_NEAR(p.tuck, ref.tuck, tol);
  LOCO_CHECK_NEAR(p.tuckDelay, ref.tuckDelay, tol);
  LOCO_CHECK_NEAR(p.tuckTime, ref.tuckTime, tol);
  LOCO_CHECK_NEAR(p.landingPrep, ref.landingPrep, tol);
  LOCO_CHECK_NEAR(p.airLean, ref.airLean, tol);
  LOCO_CHECK_NEAR(p.gaze, ref.gaze, tol);
  LOCO_CHECK_NEAR(p.armLanding, ref.armLanding, tol);
  LOCO_CHECK_NEAR(p.landingTime, ref.landingTime, tol);
  LOCO_CHECK_NEAR(p.preflex, ref.preflex, tol);
  LOCO_CHECK_NEAR(p.armSpread, ref.armSpread, tol);
  LOCO_CHECK_NEAR(p.landingRoll, ref.landingRoll, tol);
}

}  // namespace

LOCO_TEST(jump_reference_standing) {
  // TS: {speed: 0} -> vy = jumpSpeed, effort 1, crouch = jumpCrouch.
  const JumpProfile p = profile(0);
  LOCO_CHECK(p.standing && !p.stride);
  LOCO_CHECK_NEAR(p.vy, c.jumpSpeed, 1e-12);
  LOCO_CHECK_NEAR(p.vx, 0, 1e-12);
  LOCO_CHECK_NEAR(p.effort, 1, 1e-12);
  LOCO_CHECK_NEAR(p.crouch, c.jumpCrouch, 1e-12);
  LOCO_CHECK_NEAR(p.armBack, 35, 1e-12);
  LOCO_CHECK_NEAR(p.armUp, 130, 1e-12);
  LOCO_CHECK_NEAR(p.flight, 2 * c.jumpSpeed / c.gravity, 1e-12);
  LOCO_CHECK_NEAR(p.distance, 0, 1e-12);
  LOCO_CHECK_NEAR(p.height, c.jumpSpeed * c.jumpSpeed / (2 * c.gravity), 1e-12);
  LOCO_CHECK_NEAR(p.impact, c.jumpSpeed, 1e-12);
  LOCO_CHECK(p.reachable);
  LOCO_CHECK_NEAR(p.landingTime, c.landingTime, 1e-12);
  LOCO_CHECK_NEAR(p.toeOff, c.jumpToeOff, 1e-12);
  LOCO_CHECK_NEAR(p.lean, 12 * kPi / 180, 1e-12);
  // Full-field match against the TS output.
  JumpProfile ref;
  ref.approach = 0; ref.vx = 0; ref.vy = 3.2; ref.flight = 0.6523955147808359;
  ref.distance = 0; ref.height = 0.5219164118246687; ref.rise = 0; ref.impact = 3.2;
  ref.reachable = true; ref.effort = 1; ref.standing = true; ref.stride = false;
  ref.crouch = 0.12; ref.takeoffTime = 0.25506116207951074; ref.descentTime = 0.18006116207951073;
  ref.pushTime = 0.075; ref.armBack = 35; ref.armUp = 130; ref.lean = 0.20943951023931956;
  ref.leanTakeoff = 0; ref.toeOff = 30; ref.armForward = 40; ref.armAirTime = 0.6523955147808359;
  ref.tuck = 0.22; ref.tuckDelay = 0.019571865443425075; ref.tuckTime = 0.32619775739041795;
  ref.landingPrep = 0.3588175331294598; ref.airLean = 0.10471975511965978;
  ref.gaze = 0.20943951023931956; ref.armLanding = 20; ref.landingTime = 0.45;
  ref.preflex = 0.012; ref.armSpread = 12; ref.landingRoll = -0.13962634015954636;
  checkNearProfile(p, ref);
}

LOCO_TEST(jump_reference_stride) {
  // TS: {speed: 0, stride: true, standing: false} keeps the reference curves.
  JumpProfileInput in;
  in.speed = 0;
  in.stride = true;
  in.standing = false;
  const JumpProfile p = computeJumpProfile(c, in);
  LOCO_CHECK(!p.standing && p.stride);
  LOCO_CHECK_NEAR(p.vy, c.jumpSpeed, 1e-12);
  LOCO_CHECK_NEAR(p.effort, 1, 1e-12);
  LOCO_CHECK_NEAR(p.crouch, c.jumpCrouch, 1e-12);
  LOCO_CHECK_NEAR(p.takeoffTime, (27 * c.jumpCrouch) / (4 * c.jumpSpeed), 1e-12);
  LOCO_CHECK_NEAR(p.tuck, c.jumpTuck, 1e-12);
  LOCO_CHECK_NEAR(p.landingPrep, c.jumpLandingPrep, 1e-12);
  LOCO_CHECK_NEAR(p.landingTime, c.landingTime, 1e-12);
  LOCO_CHECK_NEAR(p.toeOff, c.jumpToeOff, 1e-12);
  LOCO_CHECK_NEAR(p.armAirTime, 0.5, 1e-12);
  LOCO_CHECK_NEAR(p.tuckTime, 0.15, 1e-12);
  LOCO_CHECK_NEAR(p.tuckDelay, 0, 1e-12);
  LOCO_CHECK_NEAR(p.airLean, 0, 1e-12);
  LOCO_CHECK_NEAR(p.gaze, 0, 1e-12);
  LOCO_CHECK_NEAR(p.preflex, 0, 1e-12);
  LOCO_CHECK_NEAR(p.armSpread, 0, 1e-12);
  LOCO_CHECK_NEAR(p.landingRoll, 0, 1e-12);
}

LOCO_TEST(jump_long_standing_ts) {
  // TS: {speed: 0, intent: {distance: 1.5}}.
  JumpIntent intent;
  intent.distance = 1.5;
  const JumpProfile p = profileIntent(0, intent);
  LOCO_CHECK(p.reachable);
  LOCO_CHECK_NEAR(p.distance, 1.5, 1e-9);
  LOCO_CHECK_NEAR(p.vx, 3.9721794606624474, 1e-9);
  LOCO_CHECK_NEAR(p.vy, 1.8522577020728912, 1e-9);
  LOCO_CHECK_NEAR(p.flight, 0.37762644282831626, 1e-9);
  LOCO_CHECK_NEAR(p.effort, 0.9432642621701757, 1e-9);
  LOCO_CHECK_NEAR(p.crouch, 0.10369664302884098, 1e-9);
  LOCO_CHECK_NEAR(p.takeoffTime, 0.28684646430811117, 1e-9);
  LOCO_CHECK_NEAR(p.armUp, 84.78756960327179, 1e-9);
  LOCO_CHECK_NEAR(p.leanTakeoff, 0.26415058700937505, 1e-9);
  LOCO_CHECK_NEAR(p.landingRoll, 0.25242797234276165, 1e-9);
  // Take-off angle of a standing long jump: 20-30°.
  const double angle = std::atan2(p.vy, p.vx) * 180 / kPi;
  LOCO_CHECK(angle > 20 && angle < 30);
}

LOCO_TEST(jump_high_standing_ts) {
  // TS: {speed: 0, intent: {height: 0.4}}.
  JumpIntent intent;
  intent.height = 0.4;
  const JumpProfile p = profileIntent(0, intent);
  LOCO_CHECK(p.reachable);
  LOCO_CHECK_NEAR(p.height, 0.4, 1e-9);
  LOCO_CHECK_NEAR(p.vy, 2.8014282071829006, 1e-9);
  LOCO_CHECK_NEAR(p.flight, 0.5711372491708258, 1e-9);
  LOCO_CHECK_NEAR(p.effort, 0.8754463147446564, 1e-9);
  LOCO_CHECK_NEAR(p.crouch, 0.08605082594965043, 1e-9);
  LOCO_CHECK_NEAR(p.armUp, 113.80802091680533, 1e-9);
  LOCO_CHECK_NEAR(p.landingTime, 0.4210437966955373, 1e-9);
}

LOCO_TEST(jump_moving_ts) {
  // TS: {speed: 2, rise: -0.5} and {speed: 3, intent: {distance: 1.5}}.
  JumpProfileInput in;
  in.speed = 2;
  in.rise = -0.5;
  const JumpProfile p = computeJumpProfile(c, in);
  LOCO_CHECK(p.reachable && !p.standing);
  LOCO_CHECK_NEAR(p.vx, 2, 1e-12);
  LOCO_CHECK_NEAR(p.vy, 2.56, 1e-12);
  LOCO_CHECK_NEAR(p.flight, 0.6733124036810608, 1e-9);
  LOCO_CHECK_NEAR(p.distance, 1.3466248073621216, 1e-9);
  LOCO_CHECK_NEAR(p.effort, 0.8, 1e-12);
  LOCO_CHECK_NEAR(p.impact, 4.045194680111206, 1e-9);
  LOCO_CHECK_NEAR(p.landingTime, 0.5059495783680299, 1e-9);

  JumpIntent intent;
  intent.distance = 1.5;
  const JumpProfile q = profileIntent(3, intent);
  LOCO_CHECK(q.reachable);
  LOCO_CHECK_NEAR(q.vx, 3, 1e-12);
  LOCO_CHECK_NEAR(q.vy, 2.4525, 1e-12);
  LOCO_CHECK_NEAR(q.distance, 1.5, 1e-9);
  LOCO_CHECK_NEAR(q.flight, 0.5, 1e-12);
  LOCO_CHECK_NEAR(q.effort, 0.76640625, 1e-12);
}

LOCO_TEST(jump_unreachable_ts) {
  // TS: {speed: 0, intent: {distance: 5}} and {height: 2}: max effort, not
  // reachable.
  JumpIntent far;
  far.distance = 5;
  const JumpProfile p = profileIntent(0, far);
  LOCO_CHECK(!p.reachable);
  LOCO_CHECK_NEAR(p.effort, JUMP_MAX_EFFORT, 1e-9);
  LOCO_CHECK(p.distance < 5);
  LOCO_CHECK_NEAR(p.vx, 5.2638741071399515, 1e-9);
  LOCO_CHECK_NEAR(p.vy, 2.4545848077231653, 1e-9);

  JumpIntent high;
  high.height = 2;
  const JumpProfile q = profileIntent(0, high);
  LOCO_CHECK(!q.reachable);
  LOCO_CHECK_NEAR(q.effort, JUMP_MAX_EFFORT, 1e-9);
  LOCO_CHECK_NEAR(q.vy, 4, 1e-9);
  LOCO_CHECK_NEAR(q.height, 0.8154943934760448, 1e-9);

  // A step higher than it jumps up.
  LOCO_CHECK(!profileIntent(0, JumpIntent{}, 1).reachable);
}

LOCO_TEST(jump_ballistic) {
  // y(t) = vy*t - g*t^2/2 reaches `rise` at the end of the flight; distance,
  // height and impact follow from the ballistics.
  const double g = c.gravity;
  for (double rise : {-0.5, 0.0, 0.2}) {
    const JumpProfile p = profileIntent(2, JumpIntent{}, rise);
    LOCO_CHECK_NEAR(p.vy * p.flight - (g * p.flight * p.flight) / 2 - rise, 0, 1e-9);
    LOCO_CHECK_NEAR(p.distance, p.vx * p.flight, 1e-9);
    LOCO_CHECK_NEAR(p.height, (p.vy * p.vy) / (2 * g), 1e-9);
    LOCO_CHECK_NEAR(p.impact, std::abs(p.vy - g * p.flight), 1e-9);
    LOCO_CHECK_FINITE(p.flight);
    LOCO_CHECK_FINITE(p.vx);
    LOCO_CHECK_FINITE(p.vy);
  }
  LOCO_CHECK(profileIntent(0, JumpIntent{}, -0.5).flight > profile(0).flight);
  LOCO_CHECK(profileIntent(0, JumpIntent{}, -0.5).impact > profile(0).impact);
}

LOCO_TEST(jump_moving_lower) {
  // Moving, a jump without intent goes up less the faster it goes: long and
  // fairly low. (TS: speeds 0, 1, 3, 5.)
  const JumpProfile p1 = profile(1);
  const JumpProfile p3 = profile(3);
  const JumpProfile p5 = profile(5);
  LOCO_CHECK(p3.vy < p1.vy);
  LOCO_CHECK(p5.vy < p3.vy);
  LOCO_CHECK(p1.vy <= c.jumpSpeed);
  LOCO_CHECK(p5.vy >= 0.4 * c.jumpSpeed);
  LOCO_CHECK(p3.distance > p1.distance);
  LOCO_CHECK(p5.distance > p3.distance);
  LOCO_CHECK(std::atan2(p5.vy, p5.vx) < std::atan2(p3.vy, p3.vx));
  // TS: {speed: 5} spot values.
  LOCO_CHECK_NEAR(p5.vy, 1.6, 1e-12);
  LOCO_CHECK_NEAR(p5.flight, 0.32619775739041795, 1e-9);
  LOCO_CHECK_NEAR(p5.effort, 0.5, 1e-12);
  LOCO_CHECK_NEAR(p5.crouch, 0.042426406871192854, 1e-9);
  LOCO_CHECK_NEAR(p5.landingTime, 0.3181980515339464, 1e-9);
}

LOCO_TEST(jump_higher_more_effort) {
  // Higher: more effort, deeper crouch, longer preparation, more arms, more
  // tuck. (TS: heights 0.1, 0.25, 0.4, 0.6 from standing.)
  JumpProfile prev;
  bool first = true;
  for (double h : {0.1, 0.25, 0.4, 0.6}) {
    JumpIntent intent;
    intent.height = h;
    const JumpProfile p = profileIntent(0, intent);
    LOCO_CHECK(p.reachable);
    LOCO_CHECK_NEAR(p.height, h, 1e-9);
    if (!first) {
      LOCO_CHECK(p.effort > prev.effort);
      LOCO_CHECK(p.crouch > prev.crouch);
      LOCO_CHECK(p.takeoffTime > prev.takeoffTime);
      LOCO_CHECK(p.armBack > prev.armBack);
      LOCO_CHECK(p.tuck > prev.tuck);
      LOCO_CHECK(p.landingTime > prev.landingTime);
    }
    LOCO_CHECK(p.pushTime >= 0.06 - 1e-9);
    prev = p;
    first = false;
  }
}

LOCO_TEST(jump_landing_time_for) {
  LOCO_CHECK_NEAR(landingTimeFor(c, c.jumpSpeed), c.landingTime, 1e-12);
  LOCO_CHECK_NEAR(landingTimeFor(c, 0), c.landingTime * 0.5, 1e-12);  // clamped below
  LOCO_CHECK_NEAR(landingTimeFor(c, 4 * c.jumpSpeed), c.landingTime * 1.5, 1e-12);  // clamped above
  LOCO_CHECK_NEAR(standingSpeed(c), 0.3, 1e-12);
}
