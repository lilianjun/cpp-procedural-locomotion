// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/ArmController.ts.
#include "loco/body/arm_controller.h"

#include <algorithm>
#include <cmath>

#include "loco/body/touch_controller.h"
#include "loco/core/pose.h"

namespace loco {
namespace {

constexpr double kDeg = kPi / 180.0;
// Joint limits (rad): the elbow doesn't hyperextend and the wrist doesn't
// bend too far.
constexpr double kMaxElbow = 150 * kPi / 180.0;
constexpr double kMaxWrist = 35 * kPi / 180.0;
// Swing (degrees) below which the extra elbow bend is no longer distributed
// in proportion to it.
constexpr double kMinSwingForBend = 5;
// How much the arm opens for each degree of forward swing (and closes going
// backward).
constexpr double kArmSwingAbduction = 0.2;
// The most the fingers lag behind the hand (rad).
constexpr double kMaxFingerLag = 20 * kPi / 180.0;
// The most the clavicle turns, back or forward, to put the shoulder at
// `shoulderForward` (rad).
constexpr double kMaxShoulderPlacement = 30 * kPi / 180.0;
// Raising the arm sideways beyond kShoulderRhythmFrom degrees, the clavicle
// rises kShoulderRhythm of what exceeds it (the shoulder blade turns up with
// the arm). Below it (hanging, walking, running), nothing.
constexpr double kShoulderRhythmFrom = 30;
constexpr double kShoulderRhythm = 0.25;
// Damping of forearm and hand: some overshoot, like a loose segment.
constexpr double kLimbDamping = 0.55;

// Maximum integration step of the swing (s): stable and independent of the
// frame rate.
constexpr double kMaxArmStep = 1.0 / 120.0;
// Maximum distance between the feet, in `stepLength`, that still increases
// the swing of the arms.
constexpr double kMaxSwingRatio = 1.3;
// Smoothing of the rate of the requested swing (s), with which the lag is
// made up (`lead`).
constexpr double kLeadSmoothing = 0.03;
// The most the requested swing is brought forward to make up the lag (rad).
constexpr double kMaxLead = 30 * kPi / 180.0;
// With the arm swung back, fraction of `armInward` that remains (forward,
// all of it).
constexpr double kInwardBack = 0.3;

// JS `Math.sign(x) || fallback`: 0 (or -0) falls back.
double signOr(double x, double fallback) {
  const double s = x > 0 ? 1 : (x < 0 ? -1 : 0);
  return s == 0 ? fallback : s;
}

}  // namespace

ArmPose ArmPose::fromConfig(const LocomotionConfig& config) {
  ArmPose pose;
  pose.armAbduction = config.armAbduction;
  pose.elbowBend = config.elbowBend;
  pose.armSwing = config.armSwing;
  pose.elbowSwingBend = config.elbowSwingBend;
  pose.armForward = config.armForward;
  pose.fingerCurl = config.fingerCurl;
  return pose;
}

ArmController::ArmController(HumanRig& rig, const LocomotionConfig& config) : config_(config) {
  neck_ = rig.neck;
  const auto add = [&](const std::optional<ArmBones>& bones, double sign) {
    if (!bones.has_value()) return;
    ArmRuntime arm;
    arm.bones = *bones;
    arm.restUpper = bones->upperArm->quaternion.clone();
    arm.restForearm = bones->forearm->quaternion.clone();
    arm.sign = sign;
    arm.shoulder = createSpring();
    arm.forearm = createSpring();
    arm.hand = createSpring();
    if (bones->shoulder != nullptr) arm.restShoulder = bones->shoulder->quaternion.clone();
    arm.restHand = bones->hand->quaternion.clone();
    if (bones->fingers.has_value()) arm.fingers.emplace(bones->hand, *bones->fingers, sign);
    arm.fingerSwing = createSpring();
    arm.reach = createSpring();
    arms_.push_back(std::move(arm));
  };
  add(rig.leftArm, -1);
  add(rig.rightArm, 1);
}

void ArmController::reset() {
  resetPose();
  initialized_ = false;
  swing = 0;
  swingTarget = 0;
}

void ArmController::resetPose() {
  for (ArmRuntime& arm : arms_) {
    arm.bones.upperArm->quaternion.copy(arm.restUpper);
    arm.bones.forearm->quaternion.copy(arm.restForearm);
    arm.bones.hand->quaternion.copy(arm.restHand);
    if (arm.bones.shoulder != nullptr && arm.restShoulder.has_value()) {
      arm.bones.shoulder->quaternion.copy(arm.restShoulder.value());
    }
    if (arm.fingers.has_value()) arm.fingers->resetPose();
  }
}

void ArmController::integrate(double target, const std::optional<double>& dt, double acceleration,
                              const std::array<double, 2>* scale, double lead) {
  const auto scaleOf = [&](const ArmRuntime& arm) {
    return scale != nullptr ? (arm.sign > 0 ? (*scale)[1] : (*scale)[0]) : 1.0;
  };
  const LocomotionConfig& c = config_;
  const double inertia = -c.armInertia * kDeg * acceleration;
  if (!initialized_ || !dt.has_value() || !(dt.value() > 0)) {
    for (ArmRuntime& arm : arms_) {
      arm.angle = target * arm.sign * scaleOf(arm) + (dt.has_value() ? inertia : 0.0);
      arm.velocity = 0;
    }
    initialized_ = dt.has_value();
    lastTarget_ = target;
    targetRate_ = 0;
    return;
  }
  const double w = 2 * kPi * c.armSwingFrequency;
  // Recover the lag: a damped pendulum chasing u = θ + θ'·2ζ/ω (instead of θ)
  // follows θ almost without phase shift (what remains is of order
  // (Ω/ω)²). The velocity of the requested swing, smoothed: the feet don't
  // move like a sinusoid and their derivative has corners.
  targetRate_ += ((target - lastTarget_) / dt.value() - targetRate_) * (1 - std::exp(-dt.value() / kLeadSmoothing));
  lastTarget_ = target;
  const double ahead = clamp(lead * ((2 * c.armSwingDamping) / w) * targetRate_, -kMaxLead, kMaxLead);
  target += ahead;
  // Steps of at most 1/120 s and short enough for the frequency (w·h ≤ 0.5):
  // always stable.
  const int steps = std::max(static_cast<int>(std::ceil(dt.value() / kMaxArmStep - 1e-9)),
                             static_cast<int>(std::ceil((dt.value() * w) / 0.5)));
  const double h = dt.value() / steps;
  for (ArmRuntime& arm : arms_) {
    const double goal = target * arm.sign * scaleOf(arm) + inertia;
    for (int i = 0; i < steps; i++) {
      // Semi-implicit: first the velocity, then the angle (stable with these
      // steps).
      arm.velocity += (w * w * (goal - arm.angle) - 2 * c.armSwingDamping * w * arm.velocity) * h;
      arm.angle += arm.velocity * h;
    }
  }
}

void ArmController::update(const ArmMotion& motion) {
  resetPose();
  const ArmPose pose = motion.pose.has_value() ? motion.pose.value() : ArmPose::fromConfig(config_);
  const ArmPose& c = pose;
  const Vec3& F = motion.forward;
  right_.crossVectors(F, Vec3(0, 1, 0)).normalize();
  const Vec3& R = right_;

  // Right arm forward when the left foot is ahead (feetAhead < 0).
  const double k = clamp(-motion.feetAhead / (motion.stepLength.has_value() ? motion.stepLength.value() : config_.stepLength),
                         -kMaxSwingRatio, kMaxSwingRatio);
  swingTarget = c.armSwing * kDeg * k;
  // Forearm, hand and shoulder only move with inertia if the swing was
  // already in motion.
  const bool dynamic = initialized_ && motion.dt.has_value() && motion.dt.value() > 0;
  integrate(swingTarget, motion.dt, motion.acceleration.has_value() ? motion.acceleration.value() : 0.0,
            motion.swingScale.has_value() ? &motion.swingScale.value() : nullptr,
            motion.lead.has_value() ? motion.lead.value() : 0.0);
  swing = swingTarget;
  for (const ArmRuntime& arm : arms_) {
    if (arm.sign > 0) {
      swing = arm.angle;
      break;
    }
  }

  const LocomotionConfig& cfg = config_;
  for (ArmRuntime& arm : arms_) {
    Bone* shoulder = arm.bones.shoulder;
    Bone* upperArm = arm.bones.upperArm;
    Bone* forearm = arm.bones.forearm;
    Bone* hand = arm.bones.hand;
    const double swingAngle = arm.angle;
    const double touch = motion.touch.has_value() ? (arm.sign > 0 ? (*motion.touch)[1] : (*motion.touch)[0]) : 0.0;
    // Relaxed hand (in the local space of the fingers: the arm carries them
    // afterwards); touching, open.
    const double curl = c.fingerCurl.has_value() ? c.fingerCurl.value() : cfg.fingerCurl;
    if (arm.fingers.has_value()) arm.fingers->pose(curl + (TOUCH_FINGER_CURL - curl) * touch);
    const int sideIndex = arm.sign > 0 ? 1 : 0;
    arm.reach.target = ((c.armReach.has_value() ? c.armReach.value() : 0.0) +
                        (c.armReachSide.has_value() ? (*c.armReachSide)[sideIndex] : 0.0)) *
                       kDeg;
    if (dynamic) {
      stepSpring(arm.reach, 2 * kPi * cfg.armSwingFrequency, cfg.armSwingDamping, motion.dt.value());
    } else {
      snapSpring(arm.reach);
    }
    const double forward = ((c.armForward.has_value() ? c.armForward.value() : 0.0) +
                            (c.armForwardSide.has_value() ? (*c.armForwardSide)[sideIndex] : 0.0)) *
                               kDeg +
                           arm.reach.value;
    const double armAbduction = c.armAbduction + (c.abductionTilt.has_value() ? c.abductionTilt.value() : 0.0) * arm.sign;

    // 0. Shoulder: in its place (shoulderForward), follows the intention of
    //    the swing (faster than the arm: it gets there first) and drops a
    //    little under the weight of the arm.
    arm.shoulder.target = swingTarget * arm.sign * cfg.shoulderSwing *
                          (motion.swingScale.has_value()
                               ? (arm.sign > 0 ? (*motion.swingScale)[1] : (*motion.swingScale)[0])
                               : 1.0);
    if (dynamic) {
      stepSpring(arm.shoulder, 2 * 2 * kPi * cfg.armSwingFrequency, cfg.armSwingDamping, motion.dt.value());
    } else {
      snapSpring(arm.shoulder);
    }
    // Each bone is recomputed only when read or rotated (its parent is
    // already up to date); what hangs from the arm, once at the end.
    if (shoulder != nullptr) {
      updateNode(shoulder);
      boneDirection(shoulder, upperArm, dir_);  // clavicle: from the chest towards the shoulder
      // Bring the shoulder forward: rotation about the vertical in the sense
      // that carries its end forward.
      const double forwardSign = signOr(axis_.crossVectors(Vec3(0, 1, 0), dir_).dot(F), 1.0);
      const double placement = shoulderPlacement(shoulder, F);
      rotateWorld(shoulder, q_.setFromAxisAngle(Vec3(0, 1, 0), (placement + arm.shoulder.value) * forwardSign));
      // Lower it: rotation about the forward axis in the sense that lowers
      // its end.
      boneDirection(shoulder, upperArm, dir_);
      // JS `-Math.sign(x) || 1`: -0 falls back to 1 (not -1).
      const double downRaw = axis_.crossVectors(F, dir_).dot(Vec3(0, 1, 0));
      const double downSign = downRaw > 0 ? -1 : (downRaw < 0 ? 1 : 1);
      const double raise = std::max(armAbduction - kShoulderRhythmFrom, 0.0) * kShoulderRhythm;
      rotateWorld(shoulder, q_.setFromAxisAngle(F, (cfg.shoulderDrop - raise) * kDeg * downSign));
      // Tilt the line of the shoulders: both clavicles, the same rotation
      // about the forward axis.
      if (motion.shoulderTilt.has_value() && motion.shoulderTilt.value() != 0) {
        rotateWorld(shoulder, q_.setFromAxisAngle(F, motion.shoulderTilt.value()));
      }
    }

    // 1. Arm: from its current direction to hanging with a small separation
    //    outwards...
    if (shoulder != nullptr) {
      updateDown(shoulder, upperArm);
    } else {
      updateNode(upperArm);
    }
    boneDirection(upperArm, forearm, dir_);
    side_.copy(R).multiplyScalar(signOr(dir_.dot(R), arm.sign));
    // The swing is not a plane: forward the arm opens a little and backward
    // it closes (in the motion captures the wrist sits ~3 cm further from
    // the body forward than backward).
    const double abduction = std::max(armAbduction * kDeg + kArmSwingAbduction * swingAngle, 0.0);
    target_.copy(Vec3(0, 1, 0)).multiplyScalar(-std::cos(abduction)).addScaledVector(side_, std::sin(abduction));
    q_.setFromUnitVectors(dir_, target_);
    rotateWorld(upperArm, q_);
    // Hinge of the elbow: that of the hanging arm (perpendicular to it and
    // forward), which turns with it.
    lateral_.crossVectors(target_, F).normalize();

    // ...and swing forward/backward about the lateral axis (positive angle =
    // forward).
    rotateWorld(upperArm, q_.setFromAxisAngle(R, swingAngle + forward));
    lateral_.applyAxisAngle(R, swingAngle + forward);

    // ...and internal rotation about its own axis (running): with the elbow
    // bent, the forearm goes towards the midline (in the jogging mocap the
    // wrist approaches it going forward). All of it with the arm forward;
    // backward, a part.
    const double reach = clamp(swingAngle / (std::max(c.armSwing, kMinSwingForBend) * kDeg), -1.0, 1.0);
    const double inward = -arm.sign * (c.armInward.has_value() ? c.armInward.value() : 0.0) * kDeg *
                          (kInwardBack + ((1 - kInwardBack) * (reach + 1)) / 2);
    if (inward != 0) {
      boneDirection(upperArm, forearm, dir_);
      rotateWorld(upperArm, q_.setFromAxisAngle(dir_, inward));
    }

    // 2. Elbow: the forearm is a pendulum whose absolute angle (in the swing
    //    plane) chases that of the arm + the requested bend; the difference
    //    is the bend of the elbow.
    const double upperAngle = swingAngle + forward;
    // Fraction of the requested swing that carries the arm forward. When
    // braking, the requested swing fades with the speed while the arm still
    // oscillates: without the minimum, the quotient shot up (the elbow bent
    // too much) and on reaching 0 it fell abruptly (whip of the forearm when
    // stopping).
    const double swingShare = clamp(swingAngle / (std::max(c.armSwing, kMinSwingForBend) * kDeg), 0.0, 1.0);
    const double bendTarget =
        (c.elbowBend + (c.elbowBendSide.has_value() ? (*c.elbowBendSide)[sideIndex] : 0.0) +
         c.elbowSwingBend * swingShare) *
        kDeg;
    arm.forearm.target = upperAngle + bendTarget;
    const double stiff = std::max(c.limbStiffness.has_value() ? c.limbStiffness.value() : 1.0, 1.0);
    const double limbDamping = kLimbDamping + (1 - kLimbDamping) * (1 - 1 / stiff);
    if (dynamic) {
      stepSpring(arm.forearm, 2 * kPi * cfg.forearmFrequency * stiff, limbDamping, motion.dt.value());
    } else {
      snapSpring(arm.forearm);
    }
    const double bend = clamp(arm.forearm.value - upperAngle, 0.0, kMaxElbow);
    // Forearm straight relative to the arm before bending it: the requested
    // bend is absolute, even if the model has the elbow bent at rest (the
    // Rigify metarig, ~22°; Mixamo, straight).
    boneDirection(upperArm, forearm, target_);
    boneDirection(forearm, hand, dir_);
    rotateWorld(forearm, q_.setFromUnitVectors(dir_, target_));
    // Hinge axis of the elbow (also used by wrist and fingers).
    boneDirection(forearm, hand, dir_);
    // That of the hanging arm rotated with the swing (see above). Before,
    // forearm x forward: with the arm forward (jumping, at 90° or more) it
    // vanished and changed sign, the elbow bent abruptly inwards and the
    // hand crossed in front of the chest.
    axis_.copy(lateral_);
    const bool hinge = axis_.lengthSq() > 1e-8;
    if (hinge) {
      // With the internal rotation, the hinge turns with the arm (about its
      // axis, which is that of the forearm still straight).
      axis_.normalize();
      if (inward != 0) axis_.applyAxisAngle(dir_, inward);
      rotateWorld(forearm, q_.setFromAxisAngle(axis_, bend));
    }

    // 3. Wrist: the hand follows the forearm with a little more lag.
    const double forearmAngle = upperAngle + bend;
    arm.hand.target = forearmAngle;
    if (dynamic) {
      stepSpring(arm.hand, 2 * kPi * cfg.handFrequency * stiff, limbDamping, motion.dt.value());
    } else {
      snapSpring(arm.hand);
    }
    const double wrist = clamp(arm.hand.value - forearmAngle, -kMaxWrist, kMaxWrist);
    // Same axis as the elbow (it stays perpendicular to the forearm after
    // bending it). Before it was computed as forearm x forward, which with
    // the elbow at ~90° (running) is almost zero: its direction was decided
    // by noise and the hand whipped from one frame to the next.
    // The hand, up to date after bending the elbow (rotateWorld starts from
    // its current world orientation).
    updateDown(forearm, hand);
    if (hinge) rotateWorld(hand, q_.setFromAxisAngle(axis_, wrist));

    // 4. Fingers: follow the hand with a small lag (about the same axis as
    //    the wrist).
    if (arm.fingers.has_value() && arm.fingers->active()) {
      const double handAngle = forearmAngle + wrist;
      arm.fingerSwing.target = handAngle;
      if (dynamic) {
        stepSpring(arm.fingerSwing, 2 * kPi * cfg.fingerFrequency, kLimbDamping, motion.dt.value());
      } else {
        snapSpring(arm.fingerSwing);
      }
      // With the hand closed (running, in a fist) the fingers barely swing:
      // they go clenched.
      const double lag =
          (clamp(arm.fingerSwing.value - handAngle, -kMaxFingerLag, kMaxFingerLag) * (1 - touch)) / std::max(curl, 1.0);
      if (hinge) arm.fingers->sway(axis_, lag);
    }
    updateSubtree(shoulder != nullptr ? shoulder : upperArm);
  }
}

double ArmController::shoulderPlacement(Bone* shoulder, const Vec3& F) {
  if (neck_ == nullptr) return 0;
  if (shoulder->parent != nullptr) {
    updateDown(shoulder->parent, neck_);
  } else {
    updateNode(neck_);
  }
  worldPosition(neck_, neckPosition_).sub(b_);
  const double front = -neckPosition_.dot(F);
  // End of the clavicle in the horizontal plane: its forward component is
  // horizontal·sin(angle).
  Vec3 clavicle = b_.clone().sub(a_);
  const double ahead = clavicle.dot(F);
  const double horizontal = std::hypot(clavicle.x, clavicle.z);
  if (horizontal < 1e-6) return 0;
  const double from = std::asin(clamp(ahead / horizontal, -1.0, 1.0));
  const double to = std::asin(clamp((ahead + config_.shoulderForward - front) / horizontal, -1.0, 1.0));
  return clamp(to - from, -kMaxShoulderPlacement, kMaxShoulderPlacement);
}

Vec3 ArmController::boneDirection(Bone* from, Bone* to, Vec3& out) {
  updateDown(from, to);
  worldPosition(from, a_);
  worldPosition(to, b_);
  return out.subVectors(b_, a_).normalize();
}

void ArmController::rotateWorld(Bone* bone, const Quat& delta) {
  worldQuaternion(bone, qWorld_);
  setWorldQuaternionNode(bone, qWorld_.premultiply(delta));
}

}  // namespace loco
