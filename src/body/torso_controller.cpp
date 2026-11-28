// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/TorsoController.ts.
#include "loco/body/torso_controller.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "loco/core/pose.h"

namespace loco {
namespace {

constexpr double kDeg = kPi / 180.0;
// Time constant (s) used to smooth the acceleration of the hips for the
// inertia of the trunk.
constexpr double kHipAccelerationSmoothing = 0.06;
// The same for the head (s): longer, so it settles with the step and doesn't
// shake with each jolt of the hips (going up a step).
constexpr double kHeadAccelerationSmoothing = 0.25;
// Spring of the head: frequency (x `trunkFrequency`) and damping. Slow and
// almost without overshoot, so it moves smoothly, at most as fast as in the
// CMU captures (~10 °/s nodding).
constexpr double kHeadFrequency = 0.5;
constexpr double kHeadDamping = 0.9;
// The head tilts sideways this many times more than it nods per unit of
// acceleration (`headInertia`): the neck holds it less sideways (CMU,
// walking: ±1.3° sideways and ±1° forward, with smaller lateral
// accelerations).
constexpr double kHeadRollRatio = 3;
// Frequency of the line of the shoulders (x `trunkFrequency`): it arrives
// well after the pelvis, as in the CMU captures (its tilt peaks ~10 % of the
// cycle after the pelvis').
constexpr double kShoulderTiltFrequency = 0.25;
// Running, the head tilts sideways this fraction of what it does walking,
// and the shoulders keep this fraction of `shoulderTilt` (CMU, jogging at
// 3 m/s: the head ±0.6° sideways and the shoulders ±1.5°, with lateral
// accelerations three times larger).
constexpr double kRunHeadRoll = 0.25;
constexpr double kRunShoulderTilt = 0.5;

}  // namespace

TorsoController::TorsoController(HumanRig& rig, const LocomotionConfig& config) : config_(config) {
  root_ = rig.root;
  hips_ = rig.hips;
  spine_ = rig.spine;
  chest_ = rig.chest;
  head_ = rig.head;
  for (Bone* bone : {rig.spine, rig.chest, rig.neck, rig.head}) {
    if (bone != nullptr) bones_.push_back({bone, bone->quaternion.clone()});
  }
  if (rig.head != nullptr) {
    rig.root->updateWorldMatrix(true, true);
    Quat rootQ;
    rig.root->getWorldQuaternion(rootQ);
    Quat headQ;
    rig.head->getWorldQuaternion(headQ);
    headRestRelative_.copy(rootQ.invert().multiply(headQ));
  }
}

void TorsoController::reset() {
  resetPose();
  turnLead = 0;
  initialized_ = false;
  hipSamples_ = 0;
  hipAcceleration_.set(0, 0, 0);
  hipAccelerationSmooth_.set(0, 0, 0);
  headAcceleration_.set(0, 0, 0);
}

void TorsoController::trackHips(double dt) {
  worldPosition(hips_, tmp_);
  if (hipSamples_ > 0 && dt > 0) {
    velocity_.copy(tmp_).sub(hipPosition_).divideScalar(dt);
    if (hipSamples_ > 1) hipAcceleration_.subVectors(velocity_, hipVelocity_).divideScalar(dt);
    hipVelocity_.copy(velocity_);
  }
  hipPosition_.copy(tmp_);
  hipSamples_ = std::min(hipSamples_ + 1, 2);
  // Exponential average (~60 ms): in double support the acceleration frame
  // by frame oscillates ±10 m/s² although the net change of velocity is
  // small.
  if (dt > 0) {
    hipAccelerationSmooth_.lerp(hipAcceleration_, 1 - std::exp(-dt / kHipAccelerationSmoothing));
    headAcceleration_.lerp(hipAcceleration_, 1 - std::exp(-dt / kHeadAccelerationSmoothing));
  }
}

void TorsoController::resetPose() {
  for (const BoneRest& entry : bones_) entry.bone->quaternion.copy(entry.rest);
  lean = 0;
  turnLean = 0;
  shoulderLineTilt = 0;
}

void TorsoController::update(const TorsoMotion& motion) {
  resetPose();
  const LocomotionConfig& c = config_;
  const Vec3& F = motion.forward;
  right_.crossVectors(F, Vec3(0, 1, 0)).normalize();
  const Vec3& R = right_;
  const double yaw = motion.pelvis.yaw;
  const double roll = motion.pelvis.roll;

  lean = clamp(c.leanPerAcceleration * motion.acceleration, -c.maxLean, c.maxLean) * kDeg +
         (motion.extraLean.has_value() ? motion.extraLean.value() : 0.0);
  // Lean towards the inside of the curve (left if turning left).
  turnLean = clamp(std::atan((motion.speed * motion.angularVelocity) / 9.81), -c.maxTurnLean * kDeg,
                   c.maxTurnLean * kDeg);
  // Anticipation: follows the pending turn smoothly.
  turnLead += (motion.turnRemaining - turnLead) * (1 - std::exp(-6 * motion.dt));

  // Inertia: when the descent of the hips is braked (upward acceleration, on
  // receiving the weight) the trunk keeps going down and leans forward; when
  // accelerating sideways it stays behind.
  trackHips(motion.dt);
  const double inertia = c.trunkInertia * kDeg;
  const double maxInertia = c.maxLean * kDeg;
  const bool airborne = motion.airborne.has_value() && motion.airborne.value();
  const double pitchInertia =
      airborne ? 0 : clamp(inertia * hipAccelerationSmooth_.y, -maxInertia, maxInertia);
  const double rollInertia = clamp(inertia * hipAccelerationSmooth_.dot(R), -maxInertia, maxInertia);

  // Desired angles (as if the trunk were rigid)...
  const double chestLead = clamp(turnLead * c.chestTurnLead, -c.maxChestTurn * kDeg, c.maxChestTurn * kDeg);
  Springs& s = springs_;
  s.spineYaw.target = -yaw * c.spineCounterRotation;
  // The compensation of the drop of the pelvis is postural and immediate (the
  // trunk stays upright); what goes with a delay is the rest: lean in curves
  // and inertia and, in the line of the shoulders, the part of the tilt of
  // the pelvis it keeps (the hip that rises raises its shoulder, a little
  // afterwards).
  s.spineRoll.target = -turnLean + rollInertia;
  s.spinePitch.target = -lean - pitchInertia;
  s.chestYaw.target = -yaw * c.chestCounterRotation + chestLead;
  const double running = clamp(motion.running.has_value() ? motion.running.value() : 0.0, 0.0, 1.0);
  s.shoulderTilt.target = roll * c.shoulderTilt * (1 + (kRunShoulderTilt - 1) * running);
  // The head, like a weight on the neck: when the descent of the hips is
  // braked it nods forward; when accelerating sideways it stays behind.
  const double headInertia = c.headInertia * kDeg;
  const Vec3& a = headAcceleration_;
  s.headPitch.target = airborne ? 0
                                : -clamp(headInertia * (motion.headNod.has_value() ? motion.headNod.value() : 1.0) *
                                             a.y,
                                         -maxInertia, maxInertia);
  const double sway = kHeadRollRatio * (1 + (kRunHeadRoll - 1) * running);
  s.headRoll.target = clamp(sway * headInertia * a.dot(R), -maxInertia, maxInertia);
  // ...which spine and chest follow with a delay (the chest, at 3/4 of the
  // frequency of the spine).
  const double w = 2 * kPi * c.trunkFrequency;
  if (!initialized_ || !(motion.dt > 0)) {
    for (Spring* spring : {&s.spineYaw, &s.spineRoll, &s.spinePitch, &s.chestYaw, &s.shoulderTilt, &s.headPitch,
                           &s.headRoll}) {
      snapSpring(*spring);
    }
    initialized_ = true;
  } else {
    stepSpring(s.spineYaw, w, c.trunkDamping, motion.dt);
    stepSpring(s.spineRoll, w, c.trunkDamping, motion.dt);
    stepSpring(s.spinePitch, w, c.trunkDamping, motion.dt);
    stepSpring(s.chestYaw, 0.75 * w, c.trunkDamping, motion.dt);
    stepSpring(s.shoulderTilt, kShoulderTiltFrequency * w, c.trunkDamping, motion.dt);
    stepSpring(s.headPitch, kHeadFrequency * w, kHeadDamping, motion.dt);
    stepSpring(s.headRoll, kHeadFrequency * w, kHeadDamping, motion.dt);
  }

  // Spine: partial counter-rotation, undoes the drop of the pelvis, leans
  // with the acceleration (about R; negative angle = forward) and into the
  // curve (about F; negative angle = to the left).
  // Each bone is updated on its own (with what is between it and the previous
  // one, at rest); what hangs from the spine, once at the end.
  // Without a chest (or without a spine) the bone there is does all the
  // compensation.
  const double chestShare = spine_ != nullptr && chest_ != nullptr ? c.chestRollShare : (chest_ != nullptr ? 1 : 0);
  Node* above = hips_;
  if (spine_ != nullptr) {
    q_.setFromAxisAngle(Vec3(0, 1, 0), s.spineYaw.value);
    q_.multiply(qAxis_.setFromAxisAngle(F, -roll * (1 - chestShare) + s.spineRoll.value));
    // The lower spine absorbs the rocking of the pelvis with the steps: the
    // trunk doesn't nod with it.
    q_.multiply(qAxis_.setFromAxisAngle(
        R, s.spinePitch.value - (motion.pelvis.tilt.has_value() ? motion.pelvis.tilt.value() : 0.0)));
    rotateWorld(above, spine_, q_);
    above = spine_;
  }

  // Chest: completes the counter-rotation (shoulders opposite to the pelvis),
  // looks ahead into the turn and finishes undoing the drop of the pelvis.
  if (chest_ != nullptr) {
    q_.setFromAxisAngle(Vec3(0, 1, 0), s.chestYaw.value);
    q_.multiply(qAxis_.setFromAxisAngle(F, -roll * chestShare));
    rotateWorld(above, chest_, q_);
    above = chest_;
  }

  shoulderLineTilt = s.shoulderTilt.value;

  // Head: approaches its rest orientation relative to the character and looks
  // towards the turn; on top, what it nods and tilts by inertia.
  if (head_ != nullptr) {
    const double headLead =
        clamp(turnLead * c.headTurnLead, -c.maxHeadTurn * kDeg, c.maxHeadTurn * kDeg);
    worldQuaternion(root_, qTarget_)
        .premultiply(q_.setFromAxisAngle(Vec3(0, 1, 0),
                                         headLead + (motion.headOffset.has_value() ? motion.headOffset->yaw : 0.0)));
    if (motion.headOffset.has_value() && motion.headOffset->pitch != 0) {
      qTarget_.premultiply(q_.setFromAxisAngle(R, -motion.headOffset->pitch));
    }
    qTarget_.multiply(headRestRelative_);
    updateDown(above, head_);
    worldQuaternion(head_, qWorld_);
    qWorld_.slerp(qTarget_, c.headStabilization);
    qWorld_.premultiply(q_.setFromAxisAngle(R, s.headPitch.value));
    qWorld_.premultiply(q_.setFromAxisAngle(F, s.headRoll.value));
    setWorldQuaternionNode(head_, qWorld_);
  }
  Node* top = spine_ != nullptr ? spine_ : (chest_ != nullptr ? chest_ : head_);
  if (top != nullptr) updateSubtree(top);
}

void TorsoController::rotateWorld(Node* above, Bone* bone, const Quat& delta) {
  updateDown(above, bone);
  worldQuaternion(bone, qWorld_);
  setWorldQuaternionNode(bone, qWorld_.premultiply(delta));
}

}  // namespace loco
