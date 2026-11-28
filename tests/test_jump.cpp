// Tests for JumpController (port of src/locomotion/JumpController.ts).
//
// Hand-made BodyState + default config: jump requests, take-off / airborne /
// landing phase advance, and landing spot. The full jump.test.ts behaviour
// suite is ported in the integration stage.
#include <cmath>
#include <optional>

#include "loco/body/body_controller.h"
#include "loco/locomotion/jump_controller.h"
#include "loco/locomotion/jump_profile.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "test_harness.h"

using namespace loco;

namespace {

const LocomotionConfig& c = defaultLocomotionConfig();
constexpr double kDt = 1.0 / 60.0;

// Drives a controller through a standing jump: request, take-off, some air
// time, landing. Returns false if any step misbehaves.
struct JumpDriver {
  JumpController jc;
  BodyState body;
  explicit JumpDriver(const LocomotionConfig& cfg) : jc(cfg) {}

  bool takeoff() {
    for (int i = 0; i < 600; i++) {
      const std::optional<JumpEvent> ev = jc.update(kDt, body);
      if (ev == JumpEvent::kLiftoff) return true;
    }
    return false;
  }

  bool land(double airTime, double landingSpeed) {
    body.airborne = true;
    for (double t = 0; t < airTime; t += kDt) {
      if (jc.update(kDt, body).has_value()) return false;
    }
    body.airborne = false;
    body.landingSpeed = landingSpeed;
    body.timeSinceLanding = 0.016;
    return jc.update(kDt, body) == JumpEvent::kLanded;
  }

  bool settle() {
    for (int i = 0; i < 600; i++) {
      if (jc.update(kDt, body).has_value()) return false;
      if (jc.phase == JumpPhase::kGrounded) return true;
    }
    return false;
  }
};

}  // namespace

LOCO_TEST(jump_request_accept_reject) {
  JumpController jc(c);
  LOCO_CHECK(jc.phase == JumpPhase::kGrounded);
  LOCO_CHECK(jc.request());
  LOCO_CHECK(jc.phase == JumpPhase::kTakeoff);
  // Another one during the preparation: refused.
  LOCO_CHECK(!jc.request());
  LOCO_CHECK(jc.phase == JumpPhase::kTakeoff);
  jc.reset();
  LOCO_CHECK(jc.phase == JumpPhase::kGrounded);
  LOCO_CHECK_NEAR(jc.time, 0, 1e-12);
  LOCO_CHECK_NEAR(jc.impactSpeed, 0, 1e-12);
  // Reference profile from standing (see test_jump_profile.cpp).
  LOCO_CHECK(jc.profile.standing);
  LOCO_CHECK_NEAR(jc.takeoffTime(), 0.25506116207951074, 1e-9);
  LOCO_CHECK_NEAR(jc.takeoffProgress(), 0, 1e-12);
}

LOCO_TEST(jump_takeoff_standing_pose) {
  JumpController jc(c);
  LOCO_CHECK(jc.request());
  BodyState body;
  // 8 frames in: still going down, hips sunk, arms still back, no toe-off.
  for (int i = 0; i < 8; i++) LOCO_CHECK(!jc.update(kDt, body).has_value());
  LOCO_CHECK(jc.phase == JumpPhase::kTakeoff);
  LOCO_CHECK_NEAR(jc.time, 8 * kDt, 1e-12);
  const double hip = jc.hipOffset();
  LOCO_CHECK(hip < -0.09 && hip > -0.11);  // -crouch * smoothstep(descent)
  LOCO_CHECK(jc.lean() > 0);               // leaning into the crouch
  LOCO_CHECK_NEAR(jc.armForward(), 0, 1e-12);  // standing: arms go by pendulum
  LOCO_CHECK(jc.armReach() < 0);           // arms back while going down
  LOCO_CHECK_NEAR(jc.toeOff(), 0, 1e-12);  // toes push off late in the push
  LOCO_CHECK(jc.takeoffProgress() > 0.4 && jc.takeoffProgress() < 0.6);
  // 15 frames in: pushing up, arms swinging forward and up, toes off.
  for (int i = 0; i < 7; i++) LOCO_CHECK(!jc.update(kDt, body).has_value());
  LOCO_CHECK(jc.hipOffset() > -0.03);  // nearly back up at take-off
  LOCO_CHECK(jc.armReach() > 120 && jc.armReach() < 131);  // ~armUp (130)
  LOCO_CHECK(jc.toeOff() > 0.9);
  // 16th frame: liftoff.
  const std::optional<JumpEvent> ev = jc.update(kDt, body);
  LOCO_CHECK(ev == JumpEvent::kLiftoff);
  LOCO_CHECK(jc.phase == JumpPhase::kAirborne);
  LOCO_CHECK_NEAR(jc.time, 0, 1e-12);
  LOCO_CHECK(jc.liftoffElapsed >= 0 && jc.liftoffElapsed < kDt);
  LOCO_CHECK_NEAR(jc.toeOff(), 1, 1e-12);  // heels still raised in this frame
  LOCO_CHECK_NEAR(jc.armReach(), 130, 1e-9);  // arms overhead at take-off
  LOCO_CHECK_NEAR(jc.takeoffProgress(), 0, 1e-12);
}

LOCO_TEST(jump_airborne_then_landing) {
  JumpDriver d(c);
  LOCO_CHECK(d.jc.request());
  LOCO_CHECK(d.takeoff());
  // In the air: no event while airborne; gaze grows, landing roll is the
  // profile's, hips barely down early in the flight.
  d.body.airborne = true;
  for (int i = 0; i < 18; i++) LOCO_CHECK(!d.jc.update(kDt, d.body).has_value());
  LOCO_CHECK(d.jc.phase == JumpPhase::kAirborne);
  LOCO_CHECK(d.jc.gaze() > 0.05);  // looking down at the landing
  LOCO_CHECK_NEAR(d.jc.landingRoll(), d.jc.profile.landingRoll, 1e-12);
  LOCO_CHECK(d.jc.hipOffset() > -0.001 && d.jc.hipOffset() <= 0);
  // A second request in the air: refused.
  LOCO_CHECK(!d.jc.request());
  // Touch down at the reference impact speed.
  d.body.airborne = false;
  d.body.landingSpeed = c.jumpSpeed;
  d.body.timeSinceLanding = 0.016;
  const std::optional<JumpEvent> ev = d.jc.update(kDt, d.body);
  LOCO_CHECK(ev == JumpEvent::kLanded);
  LOCO_CHECK(d.jc.phase == JumpPhase::kLanding);
  LOCO_CHECK_NEAR(d.jc.impactSpeed, c.jumpSpeed, 1e-12);
  LOCO_CHECK_NEAR(d.jc.time, 0.016, 1e-12);
  LOCO_CHECK(d.jc.hipOffset() < -0.05);  // cushioning dip
  LOCO_CHECK(d.jc.landingRoll() < -0.1);  // lands on the ball, rolls flat
  LOCO_CHECK(d.jc.armSpread() > 0);
  // Cushioning lasts landingTime (0.45 s at this impact); then grounded.
  LOCO_CHECK(d.settle());
  LOCO_CHECK(d.jc.phase == JumpPhase::kGrounded);
  LOCO_CHECK_NEAR(d.jc.hipOffset(), 0, 1e-12);
  LOCO_CHECK_NEAR(d.jc.lean(), 0, 1e-12);
  LOCO_CHECK_NEAR(d.jc.gaze(), 0, 1e-12);
  LOCO_CHECK_NEAR(d.jc.landingRoll(), 0, 1e-12);
}

LOCO_TEST(jump_chain_during_landing) {
  // A new jump requested during the cushioning is accepted (chaining) and
  // carries the pose of the previous one, fading out during the take-off.
  JumpDriver d(c);
  LOCO_CHECK(d.jc.request());
  LOCO_CHECK(d.takeoff());
  LOCO_CHECK(d.land(0.3, c.jumpSpeed));
  const double dipAtRequest = d.jc.hipOffset();
  LOCO_CHECK(dipAtRequest < -0.03);
  LOCO_CHECK(d.jc.request());  // accepted while LANDING
  LOCO_CHECK(d.jc.phase == JumpPhase::kTakeoff);
  // At the start of the new preparation the carried dip is still there.
  LOCO_CHECK_NEAR(d.jc.hipOffset(), dipAtRequest, 1e-9);
  LOCO_CHECK(d.takeoff());
  LOCO_CHECK(d.land(0.3, c.jumpSpeed));
  LOCO_CHECK(d.settle());
  LOCO_CHECK(d.jc.phase == JumpPhase::kGrounded);
}

LOCO_TEST(jump_stride_request) {
  JumpController jc(c);
  // A preparation given: a jump from one foot to the other (stride profile).
  LOCO_CHECK(jc.request(0.2));
  LOCO_CHECK(jc.profile.stride);
  LOCO_CHECK(!jc.standingTakeoff());
  LOCO_CHECK_NEAR(jc.takeoffTime(), 0.2, 1e-12);
  BodyState body;
  LOCO_CHECK(!jc.update(0.1, body).has_value());
  // Halfway through the preparation: -vy * t * u^2 (1 - u), u = 0.5.
  LOCO_CHECK_NEAR(jc.hipOffset(), -jc.profile.vy * 0.2 * 0.25 * 0.5, 1e-9);
  LOCO_CHECK(jc.armForward() < -20);  // arms back mid-preparation
  LOCO_CHECK_NEAR(jc.toeOff(), 0, 1e-12);
  // With an explicit profile, that profile is used as-is.
  JumpController jc2(c);
  JumpProfileInput in;
  in.speed = 0;
  JumpIntent intent;
  intent.distance = 1.5;
  in.intent = intent;
  const JumpProfile wanted = computeJumpProfile(c, in);
  LOCO_CHECK(jc2.request(std::numeric_limits<double>::quiet_NaN(), wanted));
  LOCO_CHECK_NEAR(jc2.profile.distance, 1.5, 1e-9);
}

LOCO_TEST(jump_max_dip_limits_landing) {
  // With maxDip the landing dip is capped; without it, the full dip.
  JumpDriver capped(c);
  capped.jc.maxDip = 0.1;
  LOCO_CHECK(capped.jc.request());
  LOCO_CHECK(capped.takeoff());
  LOCO_CHECK(capped.land(0.3, c.jumpSpeed));
  double minHip = 0;
  for (int i = 0; i < 600 && capped.jc.phase == JumpPhase::kLanding; i++) {
    minHip = std::min(minHip, capped.jc.hipOffset());
    capped.jc.update(kDt, capped.body);
  }
  LOCO_CHECK(capped.jc.phase == JumpPhase::kGrounded);
  LOCO_CHECK(minHip >= -0.11);  // dip capped at maxDip (0.1) + contact flex

  JumpDriver full(c);
  LOCO_CHECK(full.jc.request());
  LOCO_CHECK(full.takeoff());
  LOCO_CHECK(full.land(0.3, c.jumpSpeed));
  minHip = 0;
  for (int i = 0; i < 600 && full.jc.phase == JumpPhase::kLanding; i++) {
    minHip = std::min(minHip, full.jc.hipOffset());
    full.jc.update(kDt, full.body);
  }
  // dip = min(maxLandingDip, landingAbsorb * impact) = 0.16.
  LOCO_CHECK(minHip < -0.14 && minHip > -0.18);
}

LOCO_TEST(jump_reset_and_moving_on) {
  JumpDriver d(c);
  LOCO_CHECK(d.jc.request());
  LOCO_CHECK(d.takeoff());
  d.jc.reset();
  LOCO_CHECK(d.jc.phase == JumpPhase::kGrounded);
  LOCO_CHECK_NEAR(d.jc.time, 0, 1e-12);
  LOCO_CHECK_NEAR(d.jc.impactSpeed, 0, 1e-12);
  // Landing while wanting to move on: it still stands up and goes grounded.
  LOCO_CHECK(d.jc.request());
  LOCO_CHECK(d.takeoff());
  LOCO_CHECK(d.land(0.3, c.jumpSpeed));
  for (int i = 0; i < 600; i++) {
    d.jc.update(kDt, d.body, true);
    if (d.jc.phase == JumpPhase::kGrounded) break;
  }
  LOCO_CHECK(d.jc.phase == JumpPhase::kGrounded);
}
