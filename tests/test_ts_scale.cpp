// Port of tests/scale.test.ts.
#include <algorithm>
#include <cmath>
#include <vector>

#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "loco/config.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Parameters with metres in their units that are not lengths: speeds and
// accelerations (m/s, m/s^2; multiplied by the scale, like lengths).
// (TS: SPEED_PARAMS + ACCELERATION_PARAMS from src/config.ts.)
ConfigPatch scaledSpeedConfig(double s) {
  const ProceduralHumanConfig& d = defaultConfig();
  return {{"walkSpeed", d.walkSpeed * s},
          {"runSpeed", d.runSpeed * s},
          {"jogSpeed", d.jogSpeed * s},
          {"runStartSpeed", d.runStartSpeed * s},
          {"runTransition", d.runTransition * s},
          {"crouchMaxSpeed", d.crouchMaxSpeed * s},
          {"narrowMaxSpeed", d.narrowMaxSpeed * s},
          {"ledgeMaxSpeed", d.ledgeMaxSpeed * s},
          {"jumpSpeed", d.jumpSpeed * s},
          {"acceleration", d.acceleration * s},
          {"deceleration", d.deceleration * s},
          {"gravity", d.gravity * s},
          {"maxLateralAcceleration", d.maxLateralAcceleration * s}};
}

// Positions (root, hips, feet) each frame, divided by the scale.
std::vector<std::vector<double>> normalizedTrajectory(double s, TerrainKind terrain,
                                                      const std::function<std::vector<Step>(double)>& script,
                                                      double seconds) {
  WorldOptions options;
  options.terrain = terrain;
  options.terrainScale = s;
  options.modelScale = s;
  // Geometric similarity (same clock, speeds and accelerations x s by hand):
  // without the automatic speed scaling.
  options.human.speedScale = "off";
  options.human.config = scaledSpeedConfig(s);
  World world = createWorld(options);
  std::vector<std::vector<double>> frames;
  ProceduralHuman& h = *world.human;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    Vec3 hips;
    h.rig.hips->getWorldPosition(hips);
    std::vector<double> row;
    const Vec3* const points[] = {&h.position(), &hips, &h.locomotion.feet[0].position, &h.locomotion.feet[1].position};
    for (const Vec3* v : points) {
      row.push_back(v->x / s);
      row.push_back(v->y / s);
      row.push_back(v->z / s);
    }
    frames.push_back(row);
  };
  simulate(world, seconds, script(s), opts);
  return frames;
}

double maxDifference(const std::vector<std::vector<double>>& a, const std::vector<std::vector<double>>& b) {
  double max = 0;
  for (size_t i = 0; i < a.size(); ++i) {
    for (size_t j = 0; j < a[i].size(); ++j) max = std::max(max, std::abs(a[i][j] - b[i][j]));
  }
  return max;
}

int countLiftoffs(const Recorder& r) {
  int n = 0;
  for (char c : r.liftoffs) {
    if (c == 'L' || c == 'R') n++;
  }
  return n;
}

std::vector<Step> flatScript(double s) {
  return {{0, [s](ProceduralHuman& h) { h.setTargetSpeed(s * 1); }},
          {3, [s](ProceduralHuman& h) { h.setTargetSpeed(s * 3); }},
          {5, [](ProceduralHuman& h) { h.setTargetHeading(60 * kDeg); }},
          {7, [](ProceduralHuman& h) { h.jump(); }},
          {8.5, [s](ProceduralHuman& h) { h.setTargetCrouch(1); h.setTargetSpeed(s * 0.6); }},
          {11, [](ProceduralHuman& h) { h.setTargetCrouch(0); h.setTargetSpeed(0); }},
          {13, [s](ProceduralHuman& h) { h.moveTo(Vec3(-4 * s, 0, -14 * s)); }}};
}

std::vector<Step> bumpyScript(double s) {
  return {{0, [s](ProceduralHuman& h) { h.setTargetSpeed(s * 1); }},
          {5.5, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}};
}
}  // namespace

LOCO_TEST(ts_scale_detects_model_scale) {
  LOCO_CHECK(createWorld().human->bodyScale == 1);
  WorldOptions smallOptions;
  smallOptions.modelScale = 0.6;
  World smallWorld = createWorld(smallOptions);
  ProceduralHuman& small = *smallWorld.human;
  LOCO_CHECK(std::abs(small.bodyScale - 0.6) < 1e-6 * 0.6);  // relative: the .glb stores float32
  LOCO_CHECK(std::abs(small.legLength - 0.6 * kReferenceLegLength) < 1e-6 * small.legLength);
  WorldOptions forcedOptions;
  forcedOptions.modelScale = 0.6;
  forcedOptions.human.bodyScale = 1;
  LOCO_CHECK(createWorld(forcedOptions).human->bodyScale == 1);
}

LOCO_TEST(ts_scale_geometric_similarity_flat) {
  std::vector<std::vector<double>> reference = normalizedTrajectory(1, TerrainKind::kFlat, flatScript, 16);
  for (double s : {0.6, 1.5}) {
    LOCO_CHECK(maxDifference(normalizedTrajectory(s, TerrainKind::kFlat, flatScript, 16), reference) < 1e-6);
  }
}

LOCO_TEST(ts_scale_geometric_similarity_bumpy) {
  std::vector<std::vector<double>> reference = normalizedTrajectory(1, TerrainKind::kBumpy, bumpyScript, 8);
  for (double s : {0.6, 1.5}) {
    LOCO_CHECK(maxDifference(normalizedTrajectory(s, TerrainKind::kBumpy, bumpyScript, 8), reference) < 1e-6);
  }
}

LOCO_TEST(ts_scale_speeds_in_real_ms) {
  WorldOptions options;
  options.modelScale = 0.64;
  options.human.speedScale = "auto";
  World world = createWorld(options);
  ProceduralHuman& h = *world.human;
  LOCO_CHECK(std::abs(h.speedScale - 0.8) < 1e-6);
  h.setTargetSpeed(0.7);
  LOCO_CHECK(std::abs(h.targetSpeed() - 0.7) < 1e-12);
  simulate(world, 5, {});
  LOCO_CHECK(std::abs(h.speed() - 0.7) < 0.01);
  LOCO_CHECK(std::abs(h.velocity().length() - h.speed()) < 1e-9);
  // With 'off', the size does not change the speeds.
  WorldOptions offOptions;
  offOptions.modelScale = 0.64;
  offOptions.human.speedScale = "off";
  LOCO_CHECK(createWorld(offOptions).human->speedScale == 1);
}

LOCO_TEST(ts_scale_walk_run_jump_at_size) {
  for (double s : {0.6, 1.5}) {
    WorldOptions options;
    options.modelScale = s;
    options.human.speedScale = "off";
    World world = createWorld(options);
    bool arrived = false;
    auto unsub = world.human->onArrive([&](const ArriveEvent&) { arrived = true; });
    Recorder r = simulate(world, 20,
                           {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                            {3, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
                            {6, [](ProceduralHuman& h) { h.jump(); }},
                            {8, [](ProceduralHuman& h) { h.setTargetSpeed(0.5); h.setTargetCrouch(1); }},
                            {10, [](ProceduralHuman& h) { h.setTargetCrouch(0); h.moveTo(Vec3(0, 0, h.position().z + 4)); }}});
    LOCO_CHECK(r.finiteOK);
    LOCO_CHECK(r.alternates());
    LOCO_CHECK(r.slip < 1e-6);
    LOCO_CHECK(r.stanceIK < 0.001 * s);
    LOCO_CHECK(r.toeClearance > -0.005 * s);
    LOCO_CHECK(arrived);
    LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
    (void)unsub;
  }
}

LOCO_TEST(ts_scale_dynamic_similarity) {
  // Script for a character at scale `s` with dynamic similarity: speeds
  // x sqrt(s), distances x s and times x sqrt(s). With sqrt(s) = 1 it is the
  // reference character's.
  auto script = [](double s) {
    double r = std::sqrt(s);
    std::vector<Step> steps = {{0, [r](ProceduralHuman& h) { h.setTargetSpeed(r * 1); }},
                               {3, [r](ProceduralHuman& h) { h.setTargetSpeed(r * 3); }},
                               {5, [](ProceduralHuman& h) { h.setTargetHeading(60 * kDeg); }},
                               {7, [](ProceduralHuman& h) { h.jump(); }},
                               {8.5, [r](ProceduralHuman& h) { h.setTargetCrouch(1); h.setTargetSpeed(r * 0.6); }},
                               {11, [](ProceduralHuman& h) { h.setTargetCrouch(0); h.setTargetSpeed(0); }},
                               {13, [s](ProceduralHuman& h) { h.moveTo(Vec3(-4 * s, 0, -14 * s)); }}};
    for (Step& step : steps) step.t *= r;
    return steps;
  };
  // Positions (root, hips, feet) divided by the scale, frame by frame
  // (60 frames per sqrt(s) seconds).
  auto trajectory = [&](double s, TerrainKind terrain, double seconds) {
    double r = std::sqrt(s);
    // Exact bodyScale: the measured one comes from the .glb (float32) with a
    // relative error of ~2e-8, and the hip height with the leg almost
    // straight amplifies it to tenths of a mm in 16 s.
    WorldOptions options;
    options.terrain = terrain;
    options.terrainScale = s;
    options.modelScale = s;
    options.human.speedScale = "auto";
    options.human.bodyScale = s;
    World world = createWorld(options);
    ProceduralHuman& h = *world.human;
    std::vector<std::vector<double>> frames;
    SimulateOptions opts;
    opts.dt = [r](double) { return r / 60; };
    opts.onFrame = [&](double) {
      Vec3 hips;
      h.rig.hips->getWorldPosition(hips);
      std::vector<double> row;
      const Vec3* const points[] = {&h.position(), &hips, &h.locomotion.feet[0].position, &h.locomotion.feet[1].position};
      for (const Vec3* v : points) {
        row.push_back(v->x / s);
        row.push_back(v->y / s);
        row.push_back(v->z / s);
      }
      frames.push_back(row);
    };
    simulate(world, seconds * r, script(s), opts);
    return frames;
  };
  for (TerrainKind terrain : {TerrainKind::kFlat, TerrainKind::kBumpy}) {
    double seconds = terrain == TerrainKind::kFlat ? 16 : 8;
    std::vector<std::vector<double>> reference = trajectory(1, terrain, seconds);
    for (double s : {0.6, 1.5}) {
      LOCO_CHECK(maxDifference(trajectory(s, terrain, seconds), reference) < 1e-6);
    }
  }
}

LOCO_TEST(ts_scale_cadence_at_size) {
  for (double s : {0.6, 1.5}) {
    WorldOptions options;
    options.modelScale = s;
    options.human.speedScale = "auto";
    World world = createWorld(options);
    ProceduralHuman& h = *world.human;
    bool arrived = false;
    auto unsub = h.onArrive([&](const ArriveEvent&) { arrived = true; });
    // Cadence at its walking speed (walkSpeed x sqrt(s)): stepFrequency / sqrt(s).
    simulate(world, 4, {{0, [&](ProceduralHuman& x) { x.setTargetSpeed(x.config.walkSpeed * x.speedScale); }}});
    Recorder walkRec = simulate(world, 4, {}, withStart(4));
    double cadence = countLiftoffs(walkRec) / 4.0;
    double expected = h.config.stepFrequency / std::sqrt(s);
    LOCO_CHECK(std::abs(cadence - expected) < 0.1 * expected);
    Recorder r = simulate(world, 20,
                           {{8, [](ProceduralHuman& x) { x.setTargetSpeed(3); }},
                            {11, [](ProceduralHuman& x) { x.jump(); }},
                            {13, [](ProceduralHuman& x) { x.setTargetSpeed(0.5); x.setTargetCrouch(1); }},
                            {15, [](ProceduralHuman& x) { x.setTargetCrouch(0); x.moveTo(Vec3(0, 0, x.position().z + 4)); }}},
                           withStart(8));
    LOCO_CHECK(r.finiteOK);
    LOCO_CHECK(r.alternates());
    LOCO_CHECK(r.slip < 1e-6);
    LOCO_CHECK(r.stanceIK < 0.001 * s);
    LOCO_CHECK(r.toeClearance > -0.005 * s);
    LOCO_CHECK(arrived);
    LOCO_CHECK(h.gaitMode() == GaitMode::kIdle);
    (void)unsub;
  }
}
