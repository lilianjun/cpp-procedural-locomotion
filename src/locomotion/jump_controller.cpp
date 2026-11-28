// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/JumpController.ts.
#include "loco/locomotion/jump_controller.h"

#include <algorithm>
#include <cmath>

#include "loco/math.h"

namespace loco {
namespace {

// From standing (JumpProfile.standing): the arms go back during the first
// kStandingArmTurn of the going down and swing forward and up from there to
// take-off, overlapping with the push (they arrive a little after it: they go
// through the arm's pendulum). The toes push off from kStandingToeStart of
// the push on: the ankle, last.
constexpr double kStandingArmTurn = 0.7;
// From standing, the arms start coming down after this share of the flight.
constexpr double kStandingArmHold = 0.2;
// On landing, the foot rolls flat (from the ball or the heel) in this share
// of the cushioning.
constexpr double kLandingRollShare = 0.25;
// Wanting to move on (moveTo, a speed), the cushioning lasts at most this
// (s): it stands up as it starts walking, and with a long `landingTime` it
// no longer walks crouched. Above the longest with the defaults
// (0.45 x 1.5).
constexpr double kLandingMovingOn = 0.7;
constexpr double kStandingToeStart = 0.4;

constexpr double kDeg = kPi / 180.0;

}  // namespace

JumpController::JumpController(const LocomotionConfig& config) : config_(config) {
  JumpProfileInput input;
  input.speed = 0;
  profile = computeJumpProfile(config_, input);
}

void JumpController::reset() {
  phase = JumpPhase::kGrounded;
  time = 0;
  impactSpeed = 0;
  carry_.hip = 0;
  carry_.arm = 0;
  carry_.lean = 0;
}

bool JumpController::request(double preparation, const std::optional<JumpProfile>& profileIn) {
  if (phase != JumpPhase::kGrounded && phase != JumpPhase::kLanding) return false;
  preparation_ = preparation;
  // What is left of the previous one, with its profile.
  carry_.hip = hipOffset();
  carry_.arm = armForward();
  carry_.lean = lean();
  // Without a profile, the reference one; with a preparation given, that of
  // a jump from one foot to the other (see JumpProfile.stride).
  if (profileIn.has_value()) {
    profile = *profileIn;
  } else {
    JumpProfileInput input;
    input.speed = 0;
    input.stride = preparation > 0;
    profile = computeJumpProfile(config_, input);
  }
  stopLean = 0;
  phase = JumpPhase::kTakeoff;
  time = 0;
  return true;
}

std::optional<JumpEvent> JumpController::update(double dt, const BodyState& body, bool movingOn) {
  // Wanting to go on, the rest of the cushioning goes faster (without jumps:
  // it changes the rhythm, not the pose).
  const double rate =
      phase == JumpPhase::kLanding && movingOn ? std::max(1.0, landingDuration_ / kLandingMovingOn) : 1;
  time += dt * rate;
  switch (phase) {
    case JumpPhase::kTakeoff:
      if (time >= takeoffTime()) {
        liftoffElapsed = time - takeoffTime();
        enter(JumpPhase::kAirborne);
        return JumpEvent::kLiftoff;
      }
      return std::nullopt;
    case JumpPhase::kAirborne:
      if (!body.airborne) {
        contactFlex_ = airFlex();
        impactSpeed = body.landingSpeed;
        landingDuration_ =
            profile.stride ? profile.landingTime : landingTimeFor(config_, impactSpeed);
        enter(JumpPhase::kLanding);
        time = body.timeSinceLanding;  // the cushioning started at contact, within this frame
        return JumpEvent::kLanded;
      }
      return std::nullopt;
    case JumpPhase::kLanding:
      if (time >= landingDuration_) enter(JumpPhase::kGrounded);
      return std::nullopt;
    default:
      return std::nullopt;
  }
}

double JumpController::hipOffset() const {
  const LocomotionConfig& c = config_;
  const JumpProfile& p = profile;
  if (phase == JumpPhase::kTakeoff && standing()) {
    // From standing: it goes down to the flexion (smoothly, stopping at the
    // bottom) and pushes accelerating evenly up to vy: -d*(1 - s^2).
    const double d = p.crouch * crouchScale;
    const bool down = time < p.descentTime;
    const double q = std::min((time - p.descentTime) / p.pushTime, 1.0);
    const double hip = down ? -d * smoothstep(time / p.descentTime) : -d * (1 - q * q);
    return hip + carried(carry_.hip);
  }
  if (phase == JumpPhase::kTakeoff) {
    // -k*u^2(1-u): it starts at rest, goes down to the flexion of the profile
    // (at u = 2/3) and comes up ending at the speed of the jump
    // (k = vy * duration).
    const double u = progress(takeoffTime());
    return -p.vy * takeoffTime() * u * u * (1 - u) * crouchScale + carried(carry_.hip);
  }
  if (phase == JumpPhase::kLanding) {
    const double dip =
        std::min({c.maxLandingDip, c.landingAbsorb * impactSpeed, std::max(maxDip - contactFlex_, 0.0)}) *
        dipScale;
    // From what it had already gone down on touching the ground (see
    // airFlex), without jumps.
    return -dip * landingCurve() - contactFlex_ * (1 - smoothstep(progress(landingDuration_)));
  }
  return -airFlex();
}

double JumpController::airFlex() const {
  if (phase != JumpPhase::kAirborne) return 0;
  const JumpProfile& p = profile;
  return p.preflex * smoothstep((time - (p.flight - p.landingPrep)) / p.landingPrep);
}

double JumpController::toeOff() const {
  if (phase == JumpPhase::kTakeoff && standing()) {
    const JumpProfile& p = profile;
    return smoothstep((time - p.descentTime - kStandingToeStart * p.pushTime) /
                      ((1 - kStandingToeStart) * p.pushTime));
  }
  if (phase == JumpPhase::kTakeoff) {
    const double x = std::min(std::max((progress(takeoffTime()) - 0.5) / 0.5, 0.0), 1.0);
    return x * x * (3 - 2 * x);
  }
  return phase == JumpPhase::kAirborne && time == 0 ? 1 : 0;
}

double JumpController::armForward() const {
  if (standing()) return phase == JumpPhase::kTakeoff ? carried(carry_.arm) : 0;
  switch (phase) {
    case JumpPhase::kTakeoff:
      return -profile.armBack * std::sin(kPi * progress(takeoffTime())) + carried(carry_.arm);
    case JumpPhase::kAirborne:
      return profile.armForward * std::sin(kPi * std::min(time / profile.armAirTime, 1.0));
    case JumpPhase::kLanding:
      // On landing, through the pendulum (see armReach), except from one foot
      // to the other.
      return profile.stride ? profile.armLanding * landingCurve() : 0;
    default:
      return 0;
  }
}

double JumpController::armSpread() const {
  return phase == JumpPhase::kLanding ? profile.armSpread * landingCurve() : 0;
}

double JumpController::armReach() const {
  const JumpProfile& p = profile;
  // On landing, also running: forward, through the pendulum (damped bounce,
  // not a fixed curve).
  if (phase == JumpPhase::kLanding && !p.stride && !standing()) return p.armLanding * landingCurve();
  if (!standing()) return 0;
  switch (phase) {
    case JumpPhase::kTakeoff: {
      const double turn = kStandingArmTurn * p.descentTime;
      if (time < turn) return -p.armBack * smoothstep(time / turn);
      return -p.armBack + (p.armUp + p.armBack) * smoothstep((time - turn) / (takeoffTime() - turn));
    }
    case JumpPhase::kAirborne:
      // Still up for a while, and they come down forward to land.
      return p.armUp + (p.armForward - p.armUp) *
                             smoothstep((time - kStandingArmHold * p.flight) /
                                        ((1 - kStandingArmHold) * p.flight));
    case JumpPhase::kLanding:
      return p.armForward * (1 - smoothstep(progress(landingDuration_))) +
             p.armLanding * landingCurve();
    default:
      return 0;
  }
}

double JumpController::lean() const {
  const JumpProfile& p = profile;
  if (phase == JumpPhase::kTakeoff && standing()) {
    // From standing: it leans going down and straightens pushing (jumping
    // far, not quite).
    const double leanValue =
        time < p.descentTime
            ? p.lean * smoothstep(time / p.descentTime)
            : p.lean + (p.leanTakeoff - p.lean) * smoothstep((time - p.descentTime) / p.pushTime);
    return leanValue + carried(carry_.lean);
  }
  if (phase == JumpPhase::kAirborne) {
    // What there was at take-off goes in the first half of the flight and in
    // the second it leans towards the landing.
    const double half = p.flight / 2;
    return (standing() ? p.leanTakeoff * (1 - smoothstep(time / half)) : 0) +
           p.airLean * smoothstep((time - half) / half);
  }
  if (phase == JumpPhase::kTakeoff) {
    return profile.lean * std::sin(kPi * progress(takeoffTime())) + carried(carry_.lean);
  }
  if (phase == JumpPhase::kLanding) {
    const double settle = 1 - smoothstep(progress(landingDuration_));
    return (std::min(15.0, 4 * impactSpeed) * kDeg + stopLean) * landingCurve() + p.airLean * settle;
  }
  return 0;
}

double JumpController::gaze() const {
  const JumpProfile& p = profile;
  if (phase == JumpPhase::kAirborne) return p.gaze * smoothstep(time / p.flight);
  if (phase == JumpPhase::kLanding) return p.gaze * (1 - smoothstep(progress(landingDuration_)));
  return 0;
}

double JumpController::landingRoll() const {
  if (phase == JumpPhase::kAirborne) return profile.landingRoll;
  if (phase != JumpPhase::kLanding) return 0;
  return profile.landingRoll * (1 - smoothstep(time / (kLandingRollShare * landingDuration_)));
}

}  // namespace loco
