// Port of tests/run.test.ts.
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

#include "helpers/sim.h"
#include "loco/config.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

struct SteadyRun {
  World world;  // kept alive: the recorder points at its human
  std::optional<Recorder> recorder;
  double runPace = 0;
  double speed = 0;
  double flight = 0;
  double steps = 0;
  double armRange = 0;
};

// Runs at `v` in a straight line and measures a steady stretch: flight,
// cadence, pace and arm swing amplitude.
SteadyRun steadyRun(double v, const WorldOptions& options = {}) {
  SteadyRun out;
  out.world = createWorld(options);
  ProceduralHuman& human = *out.world.human;
  simulate(out.world, 3.5, {{0, [v](ProceduralHuman& h) { h.setTargetSpeed(v); }}});
  int flight = 0;
  int frames = 0;
  double low = std::numeric_limits<double>::infinity();
  double high = -std::numeric_limits<double>::infinity();
  SimulateOptions opts;
  opts.start = 3.5;
  opts.onFrame = [&](double) {
    frames++;
    if (human.footPhase(Side::kLeft) == FootPhase::kSwing &&
        human.footPhase(Side::kRight) == FootPhase::kSwing) {
      flight++;
    }
    low = std::min(low, human.locomotion.arms.swing);
    high = std::max(high, human.locomotion.arms.swing);
  };
  out.recorder = simulate(out.world, 4, {}, opts);
  out.runPace = human.runPace();
  out.speed = human.speed();
  out.flight = frames > 0 ? static_cast<double>(flight) / frames : 0;
  out.steps = 2 * human.locomotion.gait.frequency;
  out.armRange = (high - low) / kDeg;
  return out;
}

void assertClean(const Recorder& r) {
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
}

}  // namespace

LOCO_TEST(ts_run_jog_vs_run) {
  const LocomotionConfig& cfg = defaultConfig();
  SteadyRun jog = steadyRun(cfg.jogSpeed);
  SteadyRun run = steadyRun(cfg.runSpeed);
  LOCO_CHECK(jog.runPace == 0);
  LOCO_CHECK(run.runPace > 0.999);
  assertClean(*jog.recorder);
  assertClean(*run.recorder);
  // Running without pauses in the foot's flight (see evaluateSwing), the
  // hips barely drop more than at a jog.
  LOCO_CHECK(run.recorder->hipDrop > -0.22);
  LOCO_CHECK(std::abs(run.steps - cfg.runStepFrequency) < 0.15);
  LOCO_CHECK(run.flight > jog.flight + 0.08);
  LOCO_CHECK(run.armRange > jog.armRange * 1.3);
}

LOCO_TEST(ts_run_jump_at_run_speed) {
  const LocomotionConfig& cfg = defaultConfig();
  World world = createWorld();
  Recorder r = simulate(world, 10,
                         {{0, [v = cfg.runSpeed](ProceduralHuman& h) { h.setTargetSpeed(v); }},
                          {5, [](ProceduralHuman& h) { h.jump(); }}});
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
}

LOCO_TEST(ts_run_athletic_6ms) {
  WorldOptions options;
  options.human.preset = "athletic";
  SteadyRun run = steadyRun(6, options);
  LOCO_CHECK(std::abs(run.speed - 6) < 1e-6);
  LOCO_CHECK(run.runPace > 0.999);
  assertClean(*run.recorder);
  LOCO_CHECK(run.recorder->hipDrop > -0.32);
}

LOCO_TEST(ts_run_3ms_full_run) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 2.5, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(3); }}});
  int flight = 0;
  int frames = 0;
  SimulateOptions opts;
  opts.start = 2.5;
  opts.onFrame = [&](double) {
    frames++;
    if (human.footPhase(Side::kLeft) == FootPhase::kSwing &&
        human.footPhase(Side::kRight) == FootPhase::kSwing) {
      flight++;
    }
  };
  Recorder r = simulate(world, 4, {}, opts);
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(human.runBlend() > 0.99);
  LOCO_CHECK(static_cast<double>(flight) / frames > 0.15);
  double cadence = static_cast<double>(r.liftoffs.size()) / 4;
  LOCO_CHECK(std::abs(cadence - defaultConfig().jogStepFrequency) < 0.3);
  LOCO_CHECK(r.hipDrop > -0.2);
  LOCO_CHECK(r.hipJerk < 0.025);
}

LOCO_TEST(ts_run_turn_180) {
  World world = createWorld();
  Recorder r = simulate(world, 8,
                         {{0, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
                          {2.5, [](ProceduralHuman& h) { h.setTargetHeading(180 * kDeg); }}});
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(r.hipDrop > -0.2);
  LOCO_CHECK(std::abs(angleDiff(world.human->heading(), 180 * kDeg)) < 1 * kDeg);
}

LOCO_TEST(ts_run_fast_turns_45ms) {
  // Without the limit (omega <= a/v), depending on when in the step the
  // turn starts, the hips fell to -0.7 x leg. The result depends on where
  // in the step the turn starts and how the frames fall on the step (the
  // hip drop in the flight phase is narrow): 40 combinations are tried and
  // the typical case (p10) and a loose limit for the worst are required.
  std::vector<double> drops;
  const double firstFrames[] = {0.25, 0.5, 0.75, 1};
  for (double firstFrame : firstFrames) {
    for (int k = 0; k < 10; ++k) {
      double t0 = 4.5 + k * 0.07;
      WorldOptions options;
      options.human.config.emplace_back("runSpeed", 4.5);
      options.human.config.emplace_back("turnSpeed", 120.0);
      options.human.config.emplace_back("turnAcceleration", 480.0);
      options.human.config.emplace_back("turnSlowdown", 0.0);
      World world = createWorld(options);
      bool first = true;
      SimulateOptions opts;
      opts.dt = [firstFrame, &first](double) {
        if (!first) return 1.0 / 60.0;
        first = false;
        return firstFrame / 60.0;
      };
      Recorder r = simulate(world, t0 + 3,
                             {{0, [](ProceduralHuman& h) { h.setTargetSpeed(4.5); }},
                              {t0, [](ProceduralHuman& h) { h.setTargetHeading(90 * kDeg); }}},
                             opts);
      LOCO_CHECK(r.slip < 1e-6);
      LOCO_CHECK(r.stanceIK < 0.001);
      LOCO_CHECK(r.alternates());
      drops.push_back(r.hipDrop);
    }
  }
  std::sort(drops.begin(), drops.end());
  LOCO_CHECK(drops[4] > -0.36);
  LOCO_CHECK(drops[0] > -0.6);
}

LOCO_TEST(ts_run_bumpy) {
  WorldOptions options;
  options.terrain = TerrainKind::kBumpy;
  World world = createWorld(options);
  Recorder r = simulate(world, 5,
                         {{0, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
                          {2.6, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                          {4.2, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}});
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(r.toeClearance > -0.005);
}
