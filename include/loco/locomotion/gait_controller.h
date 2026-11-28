// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/GaitController.ts.
#pragma once

#include <array>
#include <vector>

#include "loco/locomotion/foot_target.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/rig/human_rig.h"

namespace loco {

enum class GaitMode { kIdle, kWalk };

enum class GaitEventType { kLiftoff, kTouchdown };

struct GaitEvent {
  Side side = Side::kLeft;
  // liftoff: the foot takes off (the swing starts). touchdown: it lands.
  GaitEventType type = GaitEventType::kLiftoff;
};

/**
 * Phase-based procedural gait, from walking to running.
 *
 * A global phase phi in [0, 1) advances at the frequency of the cycle (one
 * cycle = one step of each foot). Each foot has its own phase p = phi + offset
 * (left 0, right 0.5). Within each foot's cycle:
 *
 *   p: 0 -- plant -- PLANTED -- beta-lift -- LIFT -- beta -- SWING -- 1
 *        (landing)   (on the ground)      (heel)        (in the air)
 *
 * where beta is the duty factor (fraction of the cycle with the foot on the
 * ground):
 *  - walking: beta > 0.5 -> there is double support;
 *  - running: beta < 0.5 -> there are flight phases (no foot on the ground).
 *
 * Walking <-> running is gradual: the running factor `blend` (0 -> 1) grows
 * with speed and interpolates the parameters. Running itself goes from
 * jogging (up to `jogSpeed`, the `jog*` parameters) to a full run (at
 * `runSpeed`, the `run*` ones) with the pace `pace` (0 -> 1). Each foot fixes
 * its beta when it lands and keeps it during its cycle, so that a change of
 * beta doesn't make it change state abruptly (for example, "landing" in the
 * air).
 *
 * Modes:
 *  - walk: the phase advances (walking or running).
 *  - idle: the phase stops (only in double support) and both feet are PLANTED.
 */
/** Maximum change of the cadence (cycles/s per second). */
inline constexpr double kMaxFrequencyRate = 1.5;
/** Maximum fraction of the stance that LIFT lasts, walking and running. */
inline constexpr double kWalkMaxLift = 0.45;
inline constexpr double kRunMaxLift = 0.3;

class GaitController {
 public:
  explicit GaitController(const LocomotionConfig& config) : config_(config) { reset(); }

  GaitMode mode = GaitMode::kIdle;
  /** Global phase of the cycle, 0 -> 1. */
  double phase = 0;
  /** Current frequency of the cycle (cycles/s). */
  double frequency = 0;
  /** Factor de carrera actual: 0 = caminar, 1 = correr. */
  double blend = 0;
  /** Ritmo de la carrera: 0 = trote (hasta jogSpeed), 1 = carrera (en runSpeed). */
  double pace = 0;
  /** Duty factor of each foot, fixed at its last landing. Indexed by sideIndex(side). */
  std::array<double, 2> duty = {0, 0};
  /** Phase offset of each foot. Indexed by sideIndex(side). */
  std::array<double, 2> offsets = {0, 0.5};
  const LocomotionConfig& config_;

  /** Multiplier of the cadence (1 = the configuration's). The natural
   * variation moves it a little, slowly; it affects everything that uses the
   * cadence (including where each step is planned), so the steps still add up. */
  double frequencyScale = 1;
  /** Multiplier of `maxTurnPerStep` (e.g. when pivoting to turn around, set by MoveToController). */
  double turnPerStepScale = 1;
  /** Fewest steps per second (e.g. going down stairs, set by LocomotionController); 0 = no minimum. */
  double minFrequency = 0;

  /** Idle mode with the phase in the middle of a double support. */
  void reset();

  /** Running factor (0-1) for a speed: rises from 0 to 1 above runStartSpeed. */
  double runFactor(double speed) const;

  /**
   * Pace of the run (0-1) for a speed: 0 jogging, up to `jogSpeed`; from there it rises to 1 (a full run) at
   * `runSpeed`. If runSpeed <= jogSpeed it only jogs.
   */
  double paceFactor(double speed) const;

  /** Interpolates a parameter between its walking value and its running value with the current factor. */
  double mix(double walkValue, double runValue) const;

  /** A running parameter at the current pace: between its jogging value and its full-run value. */
  double run(double jogValue, double runValue) const;
  double run(double jogValue, double runValue, double pace) const;

  /** Duty factor for a running factor and a pace. */
  double dutyFor(double blend, double pace = 0) const;

  /** Duty factor of a foot landing at this speed. */
  double dutyAt(double speed) const;

  /** Phase of the foot, 0 -> 1 (0 = landing). */
  double footPhase(Side side) const;

  bool isStance(Side side) const;

  /** Duration (in phase) of a foot's LIFT. */
  double liftPhase(Side side) const;

  /** Maximum fraction of the stance that LIFT can last with the current running factor. */
  double maxLiftShare() const;

  FootPhase footState(Side side) const;

  /** Progress of the swing (0 -> 1); 0 if the foot is on the ground. */
  double swingProgress(Side side) const;

  /** Progress within a specific state (0 -> 1), useful for LIFT and PLANT. */
  double stateProgress(Side side) const;

  /**
   * Steps per second for a speed:
   *  - walking: stepFrequency at walkSpeed, proportional to sqrt(speed) (the relation motion capture follows:
   *    at higher speed, steps a little faster and quite a lot longer), never below minStepFrequency;
   *  - running: from the walking one at the start of the transition up to jogStepFrequency (at jogSpeed) and
   *    from there up to runStepFrequency (at runSpeed), according to the running factor;
   *  - never fewer than needed so as not to exceed the maximum step length (interpolated between
   *    stepLength and jogStepLength, and then runStepLength), nor to turn more than maxTurnPerStep degrees
   *    per step.
   */
  double stepFrequencyFor(double speed, double angularSpeed = 0) const;

  /** Swing duration (s) of a foot with duty factor `duty`. */
  double swingDuration(double speed, double angularSpeed, double duty) const;

  /** Stance duration (s) a foot landing at this speed would have. */
  double stanceDuration(double speed, double angularSpeed = 0) const;

  /** Cycles per second (each cycle contains one step of each foot). */
  double cycleFrequency(double speed, double angularSpeed = 0) const;

  /**
   * Fraction of the weight a foot bears (0-1).
   *  - still: 0.5 each;
   *  - only one foot on the ground: 1 for it;
   *  - double support: the weight shifts from the back foot to the one that just landed;
   *  - flight (running): 0 for both.
   */
  double supportWeight(Side side) const;

  /** Are both feet on the ground right now? */
  bool doubleSupport() const;

  /** Advances the phase (only in walk mode) and returns the take-offs/landings that happened. */
  std::vector<GaitEvent> update(double dt, double speed, double angularSpeed = 0);

 private:
  struct LiftAndPlant {
    double lift;
    double plant;
  };

  /**
   * Durations (in phase) of LIFT and PLANT for a foot, adjusted to its stance. When walking, the heel can
   * start rising earlier (in motion capture, around mid-stance).
   */
  LiftAndPlant liftAndPlant(Side side) const;

  std::vector<GaitEvent> events_;
};

}  // namespace loco
