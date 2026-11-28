// Port of tests/walk.test.ts.
#include <cmath>

#include "helpers/sim.h"
#include "loco/config.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Common checks for any gait: feet don't slide, exact IK, alternating
// feet, clear toes.
void assertCleanGait(const Recorder& r, double toeMargin = -0.005) {
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.toeClearance > toeMargin);
}
}  // namespace

LOCO_TEST(ts_walk_clean_gait_and_stop) {
  World world = createWorld();
  simulate(world, 2, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  Recorder steady = simulate(world, 4, {}, withStart(2));
  Recorder stop = simulate(world, 4, {{6, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}}, withStart(6));
  assertCleanGait(steady);
  assertCleanGait(stop);
  // Reaches the requested speed with the configured cadence (+/-10 %).
  LOCO_CHECK(std::abs(steady.maxSpeed - 1) < 1e-6);
  double cadence = static_cast<double>(steady.liftoffs.size()) / 4;
  double stepFrequency = defaultConfig().stepFrequency;
  LOCO_CHECK(std::abs(cadence - stepFrequency) < 0.2 * stepFrequency * 0.5);
  // Hips barely drop while walking and don't jerk.
  LOCO_CHECK(steady.hipDrop > -0.1);
  LOCO_CHECK(steady.hipJerk < 0.006);
  // Feet move without jerks, also when coming to a stop.
  LOCO_CHECK(steady.footJerk < 0.025);
  LOCO_CHECK(stop.footJerk < 0.025);
  // When stopping it stands still in under 2 s and with at most 3 steps.
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(!stop.idleTimes.empty() && stop.idleTimes[0] - 6 < 2);
  LOCO_CHECK(stop.liftoffs.size() <= 3);
}

LOCO_TEST(ts_walk_hip_jerk_at_any_walk_speed) {
  // Hips don't jerk in double support at any walk speed (regression).
  const std::pair<double, double> cases[] = {{0.3, 0.005}, {0.5, 0.005}, {0.8, 0.005}, {1.2, 0.006}, {1.4, 0.012}};
  for (const auto& [speed, limit] : cases) {
    World w = createWorld();
    simulate(w, 3, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}});
    Recorder r = simulate(w, 3, {}, withStart(3));
    LOCO_CHECK(r.hipJerk < limit);
    assertCleanGait(r);
  }
}

LOCO_TEST(ts_walk_turn_in_place_90) {
  World world = createWorld();
  Recorder r = simulate(world, 7, {{0, [](ProceduralHuman& h) { h.setTargetHeading(90 * kDeg); }}});
  assertCleanGait(r);
  LOCO_CHECK(std::abs(angleDiff(world.human->heading(), 90 * kDeg)) < 1 * kDeg);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
  int minSteps = static_cast<int>(std::ceil(90 / defaultConfig().maxTurnPerStep));
  LOCO_CHECK(static_cast<int>(r.liftoffs.size()) >= minSteps &&
             static_cast<int>(r.liftoffs.size()) <= minSteps * 2 + 2);
  LOCO_CHECK(std::hypot(world.human->position().x, world.human->position().z) < 0.01);
}

LOCO_TEST(ts_walk_turn_in_place_180) {
  World world = createWorld();
  Recorder r = simulate(world, 7, {{0, [](ProceduralHuman& h) { h.setTargetHeading(180 * kDeg); }}});
  assertCleanGait(r);
  LOCO_CHECK(std::abs(angleDiff(world.human->heading(), 180 * kDeg)) < 1 * kDeg);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
  int minSteps = static_cast<int>(std::ceil(180 / defaultConfig().maxTurnPerStep));
  LOCO_CHECK(static_cast<int>(r.liftoffs.size()) >= minSteps &&
             static_cast<int>(r.liftoffs.size()) <= minSteps * 2 + 2);
  LOCO_CHECK(std::hypot(world.human->position().x, world.human->position().z) < 0.01);
}

LOCO_TEST(ts_walk_slope_side) {
  WorldOptions options;
  options.terrain = TerrainKind::kSlopeSide;
  World world = createWorld(options);
  Recorder r = simulate(world, 8,
                         {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                          {4, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}});
  assertCleanGait(r);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
}

LOCO_TEST(ts_walk_slope_front) {
  WorldOptions options;
  options.terrain = TerrainKind::kSlopeFront;
  World world = createWorld(options);
  Recorder r = simulate(world, 8,
                         {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                          {4, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}});
  assertCleanGait(r);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
}

LOCO_TEST(ts_walk_bumpy) {
  WorldOptions options;
  options.terrain = TerrainKind::kBumpy;
  World world = createWorld(options);
  Recorder r = simulate(world, 8,
                         {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                          {5.5, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}});
  assertCleanGait(r);
  LOCO_CHECK(world.human->position().z < -5);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
}
