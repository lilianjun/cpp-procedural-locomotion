// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/PelvisController.ts.
//
// The TS `PelvisConfig` interface is folded into the flat `LocomotionConfig`
// (see loco/locomotion/locomotion_config.h); field access
// (`config.pelvisRotation`, ...) is identical.
#pragma once

#include <array>
#include <optional>

#include "loco/core/spring.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// Motion data that orients the pelvis.
struct PelvisMotion {
  // Horizontal direction of travel (unit, world).
  Vec3 forward;
  // Fraction of the weight on each foot (sums to 1), indexed by sideIndex().
  std::array<double, 2> supportWeights{{0.5, 0.5}};
  // Speed of the body (m/s).
  double speed = 0;
  // Maximum desired height of the hips relative to the standing height (m,
  // <= 0). 0 by default.
  std::optional<double> targetHeight;
  // Standing height of the hips relative to the rest height (m, >= 0): the
  // rest height, or a little more if, with the feet in their neutral
  // position, the legs end up more vertical than at rest. 0 by default.
  std::optional<double> standHeight;
  // Additional forward tilt of the pelvis (rad), e.g. when crouching.
  std::optional<double> extraPitch;
  // How much each leg must be able to reach its ankle (0-1). 1 for both by
  // default. 0 = that leg doesn't limit the height (e.g., in the air while
  // running).
  std::optional<std::array<double, 2>> reachWeights;
  // Desired knee bend (rad) of each supporting leg: the height of the hips
  // comes from the knees (they cushion when taking the weight and straighten
  // at mid-stance).
  std::optional<std::array<double, 2>> kneeBend;
  // How much each leg decides the height with its `kneeBend` (0-1, e.g. its
  // share of the weight). 0 = it doesn't decide it.
  std::optional<std::array<double, 2>> kneeWeights;
  // Fraction of the leg length that is never exceeded (hard limit).
  // `reachFactor` by default.
  std::optional<double> maxReach;
  // How much the corner between the desired height and the limit of the legs
  // is rounded (0-1; e.g. how much it runs). 0 = exact minimum. Rounding
  // lowers the hips a little near the corner.
  std::optional<double> limitRounding;
  // Frame time (s): with it, the rotation and drop of the pelvis follow the
  // steps with damping; without it, instantly.
  std::optional<double> dt;
  // Desired lateral drop (-1..1, positive = lowers the right side), e.g. a
  // smooth wave with the step cycle. By default, according to the weight
  // distribution (left - right).
  std::optional<double> obliquity;
  // Desired rotation (-1..1, positive = brings the right side forward), e.g.
  // a wave with the cycle that peaks at each heel strike. By default,
  // according to which foot is ahead.
  std::optional<double> rotation;
  // Desired tilt oscillation (-1..1, positive = forward), e.g. a wave with
  // the cycle that peaks at each heel strike. 0 by default.
  std::optional<double> tilt;
  // Landing anticipation: where the ankle of each foot in the air will be
  // when it lands (world) and how much it is already taken into account
  // (0-1). The hips start lowering in time for that leg to reach the ground,
  // instead of dropping abruptly in the last frames of the step.
  std::optional<std::array<Vec3, 2>> landings;
  std::optional<std::array<double, 2>> landingWeights;
  // Ankle of each leg for the height of the hips (reach limit and knees;
  // world), if not the one given: e.g. a foot that can still raise its heel
  // further (pushing off on stairs) only needs the hips within reach of its
  // highest ankle.
  std::optional<std::array<Vec3, 2>> reachAnkles;
};

// Angles applied in the last update (rad): rotation, drop and forward tilt
// (`tilt`: the part of the forward tilt that oscillates with the steps).
struct PelvisAngles {
  double yaw = 0;
  double roll = 0;
  double pitch = 0;
  double tilt = 0;
};

// Procedural pelvis: position, height and orientation of the hips.
//
//  - Position: the horizontal shift it receives (weight distribution).
//  - Orientation (about the character's axes, in world space):
//      rotation  -> turns towards the leading foot;
//      drop      -> lowers on the side of the leg that doesn't bear weight;
//      forward tilt proportional to the speed, oscillating with each step.
//  - Height: the desired one (`targetHeight`, 0 = standing: the rest height
//    + `standHeight`), lowering just enough for the legs that must support
//    to reach their ankles (`maxReach` or `reachFactor` of the leg length).
//    If knees are given (`kneeBend`), the supporting legs also set the
//    height at which their knee has that bend, blended according to
//    `kneeWeights` (their share of the weight). Never above the standing
//    height. When the limiting leg changes (in double support), the height
//    would make a corner: it is rounded with a smooth minimum.
class PelvisController {
 public:
  PelvisController(HumanRig& rig, const LocomotionConfig& config);

  // Fraction of the leg length it is allowed to stretch (0-1).
  double reachFactor = 0.97;
  // Vertical offset applied in the last update relative to the standing
  // height (m, negative = down).
  double offset = 0;
  // Angles applied in the last update (rad).
  PelvisAngles angles;

  // Hip -> ankle distance at the reach limit of a leg (m): its length x
  // `maxReach`.
  double maxLegReach(Side side, double maxReach) const { return legLength_[sideIndex(side)] * maxReach; }
  double maxLegReach(Side side) const { return maxLegReach(side, reachFactor); }

  // Forgets the damped motion (after a teleport or when returning to the rest
  // pose).
  void forgetMotion();

  // Returns the hips to their rest pose (local). With `updateMatrices` false
  // it doesn't recompute their matrices (whoever moves the root or the hips
  // afterwards will).
  void reset(bool updateMatrices = true);

  // Places and orients the hips so that they reach the given ankles (world).
  // `shift` moves the hips horizontally (world); `motion` orients them.
  // Must be called with the character's root already placed (and with it the
  // skeleton's matrices, with the hips at rest: `reset` and then move the
  // root) and before IK.
  void update(const std::array<Vec3, 2>& ankles, const Vec3* shift = nullptr,
              const PelvisMotion* motion = nullptr);

 private:
  // Hip -> ankle distance of a leg with the knee bent `bend` rad
  // (0 = straight).
  double reachWithKnee(Side side, double bend) const;

  // The hips drop as much and as fast as the legs require, but rise following
  // the requested height with a critically damped spring.
  double smoothRise(double height, const std::optional<double>& dt);

  // Orientation of the pelvis. Character axes: F = forward, R = F x UP
  // (right).
  //  - yaw  (about UP): a positive angle brings the right side forward.
  //  - roll (about F):  a positive angle lowers the right side.
  //  - pitch (about R): a negative angle tilts forward.
  void orient(const std::array<Vec3, 2>& ankles, const PelvisMotion& motion);

  HumanRig& rig_;
  const LocomotionConfig& config_;
  Vec3 restLocal_;
  Quat restRotation_;
  std::array<double, 2> legLength_{{0, 0}};
  // Lengths of thigh (hip -> knee) and shin (knee -> ankle) (m).
  struct Segments {
    double upper = 0;
    double lower = 0;
  };
  std::array<Segments, 2> segments_{};
  Vec3 hip_;
  Vec3 tmp_;
  Vec3 right_;
  Quat q_;
  Quat qAxis_;
  Quat qWorld_;
  // Rotation and drop of the pelvis: springs that chase what the steps ask
  // for.
  Spring yawSpring_ = createSpring();
  Spring rollSpring_ = createSpring();
  // Tilt oscillation with the steps: a spring so that it fades in and out
  // smoothly (when stopping, when jumping).
  Spring tiltSpring_ = createSpring();
  bool springsReady_ = false;
  // Height (relative to rest) and vertical velocity of the hips in the
  // previous frame, to smooth the rises.
  bool riseReady_ = false;
  double lastHeight_ = 0;
  double lastRiseSpeed_ = 0;
};

}  // namespace loco
