// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/TorsoController.ts.
//
// The TS `TorsoConfig` interface is folded into the flat `LocomotionConfig`
// (see loco/locomotion/locomotion_config.h); field access
// (`config.spineCounterRotation`, ...) is identical.
#pragma once

#include <optional>
#include <vector>

#include "loco/core/spring.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// Angles of the pelvis (rad), as published by PelvisController (`tilt`: its
// tilt oscillation with the steps).
struct TorsoPelvisAngles {
  double yaw = 0;
  double roll = 0;
  double pitch = 0;
  std::optional<double> tilt;
};

// Gaze offset (rad): turn (positive = left) and tilt (positive = down).
struct TorsoHeadOffset {
  double yaw = 0;
  double pitch = 0;
};

// Motion data that orients the torso.
struct TorsoMotion {
  // Horizontal direction of travel (unit, world).
  Vec3 forward;
  // Angles of the pelvis (rad).
  TorsoPelvisAngles pelvis;
  // Acceleration of the body in the direction of travel (m/s², smoothed).
  double acceleration = 0;
  // Turn remaining to reach the desired heading (rad, positive = left).
  double turnRemaining = 0;
  // Linear (m/s) and angular (rad/s) velocity of the body, for leaning into
  // curves.
  double speed = 0;
  double angularVelocity = 0;
  // Frame time (s), to smooth the anticipation and move the trunk with
  // inertia.
  double dt = 0;
  // Additional forward lean (rad), e.g. when running. 0 by default.
  std::optional<double> extraLean;
  // In the air (jump): in free fall the whole body falls together and there
  // is no vertical inertia.
  std::optional<bool> airborne;
  // Gaze offset (rad).
  std::optional<TorsoHeadOffset> headOffset;
  // Fraction of the nodding from `headInertia` (1 by default; less on
  // stairs: the head watches the steps).
  std::optional<double> headNod;
  // From walking (0) to running (1): running, the head and the shoulders tilt
  // less sideways.
  std::optional<double> running;
};

// Procedural torso (spine, chest, head):
//  - counter-rotation: the spine and chest rotate opposite to the pelvis;
//  - lateral compensation: spine and chest undo the drop of the pelvis
//    (upright torso);
//  - lean: forward when accelerating, backward when braking;
//  - stabilization: the head tends to its rest orientation relative to the
//    character;
//  - turn anticipation: head and chest look towards the desired heading
//    first;
//  - lean into curves: the trunk leans towards the inside (atan(v*w/g)).
//
// The rotations are applied about the character's axes in world space, so it
// doesn't depend on how the local axes of each bone are oriented.
//
// Weight and lag: the spine and chest angles are not applied instantly; each
// one chases its own like a damped spring (the chest more slowly than the
// spine), so the trunk arrives a little after the pelvis instead of moving
// with it as a block. It also leans by inertia with the accelerations of the
// hips, the shoulders keep part of the tilt of the pelvis, and the head nods
// and tilts a little with each step.
class TorsoController {
 public:
  TorsoController(HumanRig& rig, const LocomotionConfig& config);

  // Lean applied in the last update (rad, positive = forward).
  double lean = 0;
  // Lateral lean into curves (rad, positive = to the left).
  double turnLean = 0;
  // Turn anticipation, smoothed (rad, positive = left).
  double turnLead = 0;
  // Tilt of the line of the shoulders (rad, about the direction of travel,
  // like the pelvis roll): the clavicles apply it (see ArmController).
  double shoulderLineTilt = 0;

  // Chest twist spring value (rad), i.e. `springs_.chestYaw.value`. The
  // springs stay private, but the TS trunk test reads this one through a
  // cast (`torso.springs.chestYaw.value`), so it is exposed for tests.
  // (The geometric shoulder-line proxy is NOT the same quantity: it peaks
  // at lag 0 in both TS and C++, while the spring peaks at lag 3.)
  double chestYaw() const { return springs_.chestYaw.value; }

  // Returns spine, chest, neck and head to their rest pose (local).
  void reset();

  // The character was shifted by `offset` (world) without moving: the
  // acceleration of the hips must not notice it.
  void shift(const Vec3& offset) { hipPosition_.add(offset); }

  // Must be called after orienting the pelvis.
  void update(const TorsoMotion& motion);

 private:
  // World acceleration of the hips (m/s²), from differences between updates.
  void trackHips(double dt);

  // Only the pose (without forgetting the smoothed state).
  void resetPose();

  // Rotates `bone` in world space, with its chain from `above` (up to date)
  // updated; only recomputes `bone`.
  void rotateWorld(Node* above, Bone* bone, const Quat& delta);

  const LocomotionConfig& config_;
  Node* root_ = nullptr;
  struct BoneRest {
    Bone* bone = nullptr;
    Quat rest;
  };
  std::vector<BoneRest> bones_;
  Bone* spine_ = nullptr;
  Bone* chest_ = nullptr;
  Bone* head_ = nullptr;
  // World rotation of the head at rest, relative to the character's root.
  Quat headRestRelative_;

  Vec3 right_;
  Quat q_;
  Quat qAxis_;
  Quat qWorld_;
  Quat qTarget_;

  Bone* hips_ = nullptr;
  // State of the springs: spine (turn, side, forward), chest (turn), line of
  // the shoulders and head (forward, side).
  struct Springs {
    Spring spineYaw;
    Spring spineRoll;
    Spring spinePitch;
    Spring chestYaw;
    Spring shoulderTilt;
    Spring headPitch;
    Spring headRoll;
  };
  Springs springs_;
  bool initialized_ = false;
  Vec3 hipPosition_;
  Vec3 hipVelocity_;
  Vec3 hipAcceleration_;
  Vec3 tmp_;
  Vec3 velocity_;
  int hipSamples_ = 0;
  // Filtered acceleration of the hips (m/s²): what the trunk "feels",
  // without one-frame spikes.
  Vec3 hipAccelerationSmooth_;
  // The same, smoothed longer: what the head feels.
  Vec3 headAcceleration_;
};

}  // namespace loco
