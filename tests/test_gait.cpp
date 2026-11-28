// Tests for GaitController (port of src/locomotion/GaitController.ts).
// Expected values are computed from the TS formulas with the default config.
#include <cmath>

#include "loco/config.h"
#include "loco/locomotion/gait_controller.h"
#include "test_harness.h"

using namespace loco;

namespace {

GaitController makeGait() { return GaitController(defaultConfig()); }

}  // namespace

LOCO_TEST(gait_reset) {
  GaitController g = makeGait();
  LOCO_CHECK(g.mode == GaitMode::kIdle);
  LOCO_CHECK_NEAR(g.phase, 0.055, 1e-12);  // (0.61 - 0.5) / 2: middle of the first double support
  LOCO_CHECK_NEAR(g.frequency, 0, 0);
  LOCO_CHECK_NEAR(g.blend, 0, 0);
  LOCO_CHECK_NEAR(g.pace, 0, 0);
  LOCO_CHECK_NEAR(g.duty[sideIndex(Side::kLeft)], 0.61, 0);
  LOCO_CHECK_NEAR(g.duty[sideIndex(Side::kRight)], 0.61, 0);
  LOCO_CHECK_NEAR(g.offsets[sideIndex(Side::kLeft)], 0, 0);
  LOCO_CHECK_NEAR(g.offsets[sideIndex(Side::kRight)], 0.5, 0);
  LOCO_CHECK_NEAR(g.frequencyScale, 1, 0);
  LOCO_CHECK_NEAR(g.turnPerStepScale, 1, 0);
  LOCO_CHECK_NEAR(g.minFrequency, 0, 0);
  // Idle: both feet planted, weight shared.
  LOCO_CHECK(g.footState(Side::kLeft) == FootPhase::kPlanted);
  LOCO_CHECK(g.footState(Side::kRight) == FootPhase::kPlanted);
  LOCO_CHECK(g.isStance(Side::kLeft));
  LOCO_CHECK(g.isStance(Side::kRight));
  LOCO_CHECK_NEAR(g.supportWeight(Side::kLeft), 0.5, 0);
  LOCO_CHECK_NEAR(g.supportWeight(Side::kRight), 0.5, 0);
  // Idle update: no events, frequency stays 0, phase frozen.
  const std::vector<GaitEvent> events = g.update(0.5, 1.4);
  LOCO_CHECK(events.empty());
  LOCO_CHECK_NEAR(g.frequency, 0, 0);
  LOCO_CHECK_NEAR(g.phase, 0.055, 1e-12);
  // reset() restores the idle state after walking.
  g.mode = GaitMode::kWalk;
  g.phase = 0.7;
  g.reset();
  LOCO_CHECK(g.mode == GaitMode::kIdle);
  LOCO_CHECK_NEAR(g.phase, 0.055, 1e-12);
}

LOCO_TEST(gait_run_and_pace_factors) {
  GaitController g = makeGait();
  // runFactor: 0 below runStartSpeed (1.7), smoothstep over runTransition (0.6).
  LOCO_CHECK_NEAR(g.runFactor(1.4), 0, 0);
  LOCO_CHECK_NEAR(g.runFactor(1.7), 0, 0);
  LOCO_CHECK_NEAR(g.runFactor(2.0), 0.5, 1e-12);
  LOCO_CHECK_NEAR(g.runFactor(2.3), 1, 0);
  LOCO_CHECK_NEAR(g.runFactor(5.0), 1, 0);
  // paceFactor: 0 up to jogSpeed (3.0), smoothstep to 1 at runSpeed (5.0).
  LOCO_CHECK_NEAR(g.paceFactor(1.4), 0, 0);
  LOCO_CHECK_NEAR(g.paceFactor(3.0), 0, 0);
  LOCO_CHECK_NEAR(g.paceFactor(4.0), 0.5, 1e-12);
  LOCO_CHECK_NEAR(g.paceFactor(5.0), 1, 0);
  // mix / run interpolate with the current blend / pace.
  g.blend = 0.5;
  LOCO_CHECK_NEAR(g.mix(10, 20), 15, 1e-12);
  g.pace = 0.25;
  LOCO_CHECK_NEAR(g.run(10, 20), 12.5, 1e-12);
  LOCO_CHECK_NEAR(g.run(10, 20, 0.5), 15, 1e-12);
  LOCO_CHECK_NEAR(g.maxLiftShare(), 0.45 + (0.3 - 0.45) * 0.5, 1e-12);
  g.blend = 1;
  LOCO_CHECK_NEAR(g.maxLiftShare(), 0.3, 1e-12);
}

LOCO_TEST(gait_duty_factors) {
  GaitController g = makeGait();
  // dutyFor: walk 0.61, jog 0.35, run 0.28.
  LOCO_CHECK_NEAR(g.dutyFor(0), 0.61, 1e-12);
  LOCO_CHECK_NEAR(g.dutyFor(1, 0), 0.35, 1e-12);
  LOCO_CHECK_NEAR(g.dutyFor(1, 1), 0.28, 1e-12);
  LOCO_CHECK_NEAR(g.dutyFor(1, 0.5), 0.315, 1e-12);
  LOCO_CHECK_NEAR(g.dutyFor(0.5, 0), 0.48, 1e-12);  // 0.61 + (0.35 - 0.61) * 0.5
  // dutyAt: walk speed -> 0.61; jog speed (3.0) -> 0.35; run speed (5.0) -> 0.28.
  LOCO_CHECK_NEAR(g.dutyAt(1.4), 0.61, 1e-12);
  LOCO_CHECK_NEAR(g.dutyAt(3.0), 0.35, 1e-12);
  LOCO_CHECK_NEAR(g.dutyAt(5.0), 0.28, 1e-12);
}

LOCO_TEST(gait_step_frequency) {
  GaitController g = makeGait();
  // At walkSpeed (1.4 m/s): stepFrequency (1.9 steps/s).
  LOCO_CHECK_NEAR(g.stepFrequencyFor(1.4), 1.9, 1e-12);
  LOCO_CHECK_NEAR(g.cycleFrequency(1.4), 0.95, 1e-12);  // one cycle = two steps
  // Slower walk: proportional to sqrt(speed), never below minStepFrequency (1.4).
  LOCO_CHECK_NEAR(g.stepFrequencyFor(0.35), 1.4, 1e-12);  // 1.9*sqrt(0.25) = 0.95 -> clamped
  LOCO_CHECK_NEAR(g.stepFrequencyFor(1.0), 1.9 * std::sqrt(1.0 / 1.4), 1e-12);
  // Running: jog cadence at jogSpeed, full-run cadence at runSpeed.
  LOCO_CHECK_NEAR(g.stepFrequencyFor(3.0), 2.9, 1e-9);
  LOCO_CHECK_NEAR(g.stepFrequencyFor(5.0), 3.2, 1e-9);
  // frequencyScale scales the cycle frequency.
  g.frequencyScale = 2;
  LOCO_CHECK_NEAR(g.cycleFrequency(1.4), 1.9, 1e-12);
  g.frequencyScale = 1;
  // minFrequency is a floor on the step frequency.
  g.minFrequency = 2.5;
  LOCO_CHECK_NEAR(g.stepFrequencyFor(1.4), 2.5, 1e-12);
  g.minFrequency = 0;
  // Step-length floor: with a short stepLength the cadence must rise so the
  // speed does not exceed the maximum step length (speed / maxStep).
  LocomotionConfig shortSteps = defaultConfig();
  shortSteps.stepLength = 0.4;
  GaitController gs(shortSteps);
  LOCO_CHECK_NEAR(gs.stepFrequencyFor(1.4), 1.4 / 0.4, 1e-12);
  // Turn limit: 2*|omega| / (maxTurnPerStep * turnPerStepScale) in rad.
  LOCO_CHECK_NEAR(g.stepFrequencyFor(1.4, 60), 114.59155902616466, 1e-9);
  g.turnPerStepScale = 2;  // doubling the allowance halves the required cadence
  LOCO_CHECK_NEAR(g.stepFrequencyFor(1.4, 60), 57.29577951308233, 1e-9);
  g.turnPerStepScale = 1;
  // Swing / stance durations at walk speed (cycle frequency 0.95 Hz).
  LOCO_CHECK_NEAR(g.swingDuration(1.4, 0, 0.61), 0.39 / 0.95, 1e-12);
  LOCO_CHECK_NEAR(g.stanceDuration(1.4), 0.61 / 0.95, 1e-12);
}

LOCO_TEST(gait_phase_advance) {
  GaitController g = makeGait();
  g.mode = GaitMode::kWalk;
  // First update jumps straight to the target cycle frequency (0.95 Hz at 1.4 m/s).
  // The right foot starts at phase 0.555 and crosses its duty boundary (0.61),
  // so this first step also lifts it off.
  const std::vector<GaitEvent> e0 = g.update(0.1, 1.4);
  LOCO_CHECK(e0.size() == 1);
  LOCO_CHECK(e0[0].side == Side::kRight);
  LOCO_CHECK(e0[0].type == GaitEventType::kLiftoff);
  LOCO_CHECK_NEAR(g.frequency, 0.95, 1e-12);
  LOCO_CHECK_NEAR(g.phase, 0.055 + 0.095, 1e-12);
  LOCO_CHECK_NEAR(g.footPhase(Side::kLeft), 0.15, 1e-12);
  LOCO_CHECK_NEAR(g.footPhase(Side::kRight), 0.65, 1e-12);  // left + 0.5 offset
  // Phase wraps at 1 and keeps advancing.
  g.phase = 0.99;
  g.update(0.1, 1.4);
  LOCO_CHECK(g.phase >= 0 && g.phase < 1);
  LOCO_CHECK_NEAR(g.phase, 0.085, 1e-12);
  // blend / pace track the speed on every update.
  g.update(0.1, 5.0);
  LOCO_CHECK_NEAR(g.blend, 1, 0);
  LOCO_CHECK_NEAR(g.pace, 1, 0);
  g.update(0.1, 1.4);
  LOCO_CHECK_NEAR(g.blend, 0, 0);
  LOCO_CHECK_NEAR(g.pace, 0, 0);
}

LOCO_TEST(gait_frequency_rate_limit) {
  GaitController g = makeGait();
  g.mode = GaitMode::kWalk;
  // Rising: at most MAX_FREQUENCY_RATE (1.5 cycles/s^2) * dt per update.
  g.frequency = 0.5;
  g.update(0.1, 1.4);  // target 0.95, max change 0.15
  LOCO_CHECK_NEAR(g.frequency, 0.65, 1e-12);
  // Falling: same limit downwards.
  g.frequency = 2.0;
  g.update(0.1, 1.4);
  LOCO_CHECK_NEAR(g.frequency, 1.85, 1e-12);
  // Within the limit the target is reached exactly.
  g.frequency = 0.9;
  g.update(0.1, 1.4);
  LOCO_CHECK_NEAR(g.frequency, 0.95, 1e-12);
  // A zero frequency jumps straight to the target (first step after idle).
  g.frequency = 0;
  g.update(0.1, 1.4);
  LOCO_CHECK_NEAR(g.frequency, 0.95, 1e-12);
}

LOCO_TEST(gait_foot_states) {
  GaitController g = makeGait();
  g.mode = GaitMode::kWalk;
  // With duty 0.61, lift 0.22, plant 0.08:
  //   PLANT p < 0.08, PLANTED p < 0.39, LIFT p < 0.61, SWING p >= 0.61.
  LOCO_CHECK_NEAR(g.liftPhase(Side::kLeft), 0.22, 1e-12);
  const double phases[] = {0.0, 0.2, 0.5, 0.8};
  const FootPhase expected[] = {FootPhase::kPlant, FootPhase::kPlanted, FootPhase::kLift, FootPhase::kSwing};
  for (int i = 0; i < 4; ++i) {
    g.phase = phases[i];
    LOCO_CHECK(g.footState(Side::kLeft) == expected[i]);
  }
  // The right foot is half a cycle ahead: at phase 0 it is mid-stance (LIFT).
  g.phase = 0;
  LOCO_CHECK(g.footState(Side::kRight) == FootPhase::kLift);
  LOCO_CHECK(g.footState(Side::kLeft) == FootPhase::kPlant);
  // isStance follows the duty factor; swingProgress is 0 on the ground.
  g.phase = 0.2;
  LOCO_CHECK(g.isStance(Side::kLeft));
  LOCO_CHECK(!g.isStance(Side::kRight));
  LOCO_CHECK_NEAR(g.swingProgress(Side::kLeft), 0, 0);
  LOCO_CHECK_NEAR(g.swingProgress(Side::kRight), (0.7 - 0.61) / 0.39, 1e-12);
  // stateProgress: mid-PLANT, mid-LIFT, mid-SWING.
  g.phase = 0.04;
  LOCO_CHECK_NEAR(g.stateProgress(Side::kLeft), 0.5, 1e-12);
  g.phase = 0.5;
  LOCO_CHECK_NEAR(g.stateProgress(Side::kLeft), (0.5 - 0.39) / 0.22, 1e-12);
  g.phase = 0.8;
  LOCO_CHECK_NEAR(g.stateProgress(Side::kLeft), (0.8 - 0.61) / 0.39, 1e-12);
  g.phase = 0.2;
  LOCO_CHECK_NEAR(g.stateProgress(Side::kLeft), 0, 0);  // PLANTED reports 0
  // doubleSupport only while both feet are in stance.
  g.phase = 0.055;
  LOCO_CHECK(g.doubleSupport());
  g.phase = 0.2;
  LOCO_CHECK(!g.doubleSupport());
}

LOCO_TEST(gait_events) {
  GaitController g = makeGait();
  g.mode = GaitMode::kWalk;
  // Crossing the duty boundary (0.61) lifts the foot off.
  g.phase = 0.60;
  std::vector<GaitEvent> events = g.update(0.05, 1.4);  // advance 0.0475 -> left p 0.6475
  LOCO_CHECK(events.size() == 1);
  LOCO_CHECK(events[0].side == Side::kLeft);
  LOCO_CHECK(events[0].type == GaitEventType::kLiftoff);
  // Crossing the wrap (1 -> 0) lands the foot and fixes its duty for the cycle.
  g.phase = 0.99;
  events = g.update(0.05, 1.4);  // left p wraps 0.99 -> 0.0375
  LOCO_CHECK(events.size() == 1);
  LOCO_CHECK(events[0].side == Side::kLeft);
  LOCO_CHECK(events[0].type == GaitEventType::kTouchdown);
  LOCO_CHECK_NEAR(g.duty[sideIndex(Side::kLeft)], 0.61, 1e-12);  // walk duty at 1.4 m/s
  // At run speed the landing fixes the running duty factor (0.28).
  g.phase = 0.99;
  events = g.update(0.05, 5.0);  // cycle frequency 1.6 Hz, advance 0.08
  LOCO_CHECK(events.size() == 1);
  LOCO_CHECK(events[0].type == GaitEventType::kTouchdown);
  LOCO_CHECK_NEAR(g.duty[sideIndex(Side::kLeft)], 0.28, 1e-12);
  // About one cycle at 1.4 m/s (0.95 Hz, 105 x 0.01 s = 0.9975 cycles)
  // produces one liftoff + one touchdown per foot.
  g.reset();
  g.mode = GaitMode::kWalk;
  int liftoffs = 0, touchdowns = 0;
  for (int i = 0; i < 105; ++i) {
    for (const GaitEvent& e : g.update(0.01, 1.4)) {
      if (e.type == GaitEventType::kLiftoff) ++liftoffs;
      if (e.type == GaitEventType::kTouchdown) ++touchdowns;
    }
  }
  LOCO_CHECK(liftoffs == 2);
  LOCO_CHECK(touchdowns == 2);
}

LOCO_TEST(gait_support_weight) {
  GaitController g = makeGait();
  g.mode = GaitMode::kWalk;
  // Single support: the stance foot carries everything.
  g.phase = 0.2;  // left stance (p 0.2), right swing (p 0.7)
  LOCO_CHECK_NEAR(g.supportWeight(Side::kLeft), 1, 0);
  LOCO_CHECK_NEAR(g.supportWeight(Side::kRight), 0, 0);
  g.phase = 0.7;  // left swing, right stance
  LOCO_CHECK_NEAR(g.supportWeight(Side::kLeft), 0, 0);
  LOCO_CHECK_NEAR(g.supportWeight(Side::kRight), 1, 0);
  // Double support: the weight transfers from the trailing foot to the leading one.
  // At phase 0 the left foot has just landed: it carries 0, the right foot 1.
  g.phase = 0.0;
  LOCO_CHECK_NEAR(g.supportWeight(Side::kLeft), 0, 1e-12);
  LOCO_CHECK_NEAR(g.supportWeight(Side::kRight), 1, 1e-12);
  // Mid double support (phase 0.05): smoothstep(0.05 / 0.11) of the weight has shifted.
  g.phase = 0.05;
  LOCO_CHECK_NEAR(g.supportWeight(Side::kLeft), 0.43200601051840726, 1e-12);
  LOCO_CHECK_NEAR(g.supportWeight(Side::kRight), 1 - 0.43200601051840726, 1e-12);
  // The two weights always add up to 1 while walking.
  for (double ph = 0; ph < 1; ph += 0.05) {
    g.phase = ph;
    LOCO_CHECK_NEAR(g.supportWeight(Side::kLeft) + g.supportWeight(Side::kRight), 1, 1e-12);
  }
  // Flight (running duty 0.28 < 0.5): no double support, weight is 0/1 only.
  g.duty[sideIndex(Side::kLeft)] = 0.28;
  g.duty[sideIndex(Side::kRight)] = 0.28;
  g.phase = 0.1;  // left stance, right swing (p 0.6)
  LOCO_CHECK_NEAR(g.supportWeight(Side::kLeft), 1, 0);
  LOCO_CHECK_NEAR(g.supportWeight(Side::kRight), 0, 0);
}
