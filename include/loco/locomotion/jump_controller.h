// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/JumpController.ts.
#pragma once

#include <cmath>
#include <limits>
#include <optional>

#include "loco/body/body_controller.h"
#include "loco/locomotion/jump_profile.h"
#include "loco/locomotion/locomotion_config.h"

namespace loco {

// Phases of the jump:
//  - kGrounded: no jump in progress.
//  - kTakeoff:  preparation (the hips sink, the arms go back);
//               the steps continue if it was walking or running.
//  - kAirborne: in the air (ballistic trajectory of the BodyController).
//  - kLanding:  cushioning after touching the ground (the locomotion already
//               continues).
enum class JumpPhase { kGrounded, kTakeoff, kAirborne, kLanding };

// Event returned by JumpController::update: liftoff in the frame in which it
// has to take off, landed in the one in which the body has touched the
// ground (nullopt otherwise).
enum class JumpEvent { kLiftoff, kLanded };

// State machine of the jump and its effect on the pose:
// sinking of the hips, forward movement of the arms and lean of the torso.
// The motion in the air is integrated by the BodyController (kinematic).
class JumpController {
 public:
  explicit JumpController(const LocomotionConfig& config);

  JumpPhase phase = JumpPhase::kGrounded;
  // Time within the current phase (s).
  double time = 0;
  // Falling speed on landing (m/s).
  double impactSpeed = 0;
  // In the take-off frame: time elapsed since take-off (s).
  double liftoffElapsed = 0;
  // How much the hips go down on landing, x the usual (landing on one foot,
  // less: see LocomotionController).
  double dipScale = 1;
  // The lowest the hips go on landing (m): what the legs can take
  // (LocomotionController sets it from their length), so that no
  // `maxLandingDip` or `landingAbsorb` sits it on the ground.
  double maxDip = std::numeric_limits<double>::infinity();
  // Landing stuck from a jump forward: the trunk goes forward this much more
  // (rad; see LocomotionController.land).
  double stopLean = 0;
  // How much they go down in the preparation, x the usual (running, a jump
  // in stride: less).
  double crouchScale = 1;
  // Profile of the jump in progress (or of the last one): its physics and
  // the parameters of its pose.
  JumpProfile profile;

  void reset();

  // Requests a jump with `profile` (by default, the reference one:
  // `jumpSpeed` up), with a preparation of `preparation` s (by default, the
  // profile's). Only accepted if there isn't another one in progress.
  bool request(double preparation = std::numeric_limits<double>::quiet_NaN(),
               const std::optional<JumpProfile>& profile = std::nullopt);

  // Advances the state machine. Returns kLiftoff in the frame in which it
  // has to take off and kLanded in the one in which the body has touched the
  // ground.
  std::optional<JumpEvent> update(double dt, const BodyState& body, bool movingOn = false);

  // Offset of the hips relative to their normal height (m, <= 0).
  double hipOffset() const;

  // Push-off with the toes (0-1): the heels rise in the second half of the
  // preparation and are still raised in the take-off frame.
  double toeOff() const;

  // Forward movement of the arms written straight onto the pose (degrees;
  // negative = backward): that of a jump in stride. From standing, 0 (they
  // go through the arm's pendulum: see `armReach`), but for what is left of
  // the previous jump.
  double armForward() const;

  // Arms opening to the sides on landing (degrees): for balance, more the
  // harder it lands.
  double armSpread() const;

  // From standing, where the arms go (degrees forward; negative = backward):
  // a target for the arm's pendulum, which follows it with its weight and
  // lag. Back while going down, forward and up to take-off
  // (JumpProfile.armUp), down to forward in the air (`armForward`) and, on
  // landing, forward a little more and back to rest. 0 in a jump in stride.
  double armReach() const;

  // Extra forward lean of the torso (rad).
  double lean() const;

  // Head looking down at the landing (rad): more and more in the air, and
  // back on landing.
  double gaze() const;

  // On landing, on what part of the foot it rests (rad, see
  // JumpProfile.landingRoll): all on contact, flat in a moment.
  double landingRoll() const;

  // Progress of the preparation (0-1; 0 outside it).
  double takeoffProgress() const {
    return phase == JumpPhase::kTakeoff ? progress(takeoffTime()) : 0;
  }

  // From standing (see JumpProfile.standing): with its own curves; if not,
  // those of a jump in stride.
  bool standingTakeoff() const { return profile.standing && !(preparation_ > 0); }

  // Duration of the preparation (s): the one requested, or the profile's
  // (see JumpProfile.takeoffTime).
  double takeoffTime() const { return preparation_ > 0 ? preparation_ : profile.takeoffTime; }

 private:
  bool standing() const { return standingTakeoff(); }

  // In the air, preparing the landing: the hips go down towards the
  // profile's `preflex` (m, >= 0), so that the knees touch the ground
  // already bent.
  double airFlex() const;

  // Cushioning curve: 0 when touching the ground, maximum around 30 %, 0 at
  // the end.
  double landingCurve() const { return std::sin(kPi * std::pow(progress(landingDuration_), 0.6)); }

  // Value carried over from the previous jump, fading out during the
  // take-off.
  double carried(double value) const {
    const double u = progress(takeoffTime());
    return value * (1 - u * u * (3 - 2 * u));
  }

  double progress(double duration) const {
    return std::min(std::max(time / duration, 0.0), 1.0);
  }

  void enter(JumpPhase next) {
    phase = next;
    time = 0;
  }

  const LocomotionConfig& config_;
  // How long this cushioning lasts (s): with the impact it really had
  // (dropping lower than expected, more).
  double landingDuration_ = 0;
  // Hips already down when touching the ground (m; see JumpProfile.preflex).
  double contactFlex_ = 0;
  // Duration of the preparation of this jump (s; NaN: the usual one).
  double preparation_ = std::numeric_limits<double>::quiet_NaN();
  // Pose of the previous jump when a new one is requested during the
  // cushioning (hips, arms, torso): it fades out during the take-off,
  // without jumps.
  struct Carry {
    double hip = 0;
    double arm = 0;
    double lean = 0;
  };
  Carry carry_;
};

}  // namespace loco
