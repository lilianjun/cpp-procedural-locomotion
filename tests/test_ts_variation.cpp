// Port of tests/variation.test.ts.
#include <algorithm>
#include <cmath>
#include <vector>

#include "helpers/sim.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Step lengths (cm) walking at 1 m/s for 10 s, and the gait recorder.
struct WalkResult {
  World world;
  std::vector<double> steps;
  Recorder recorder;
};

WalkResult walk(double seed, double variation) {
  WorldOptions options;
  options.human.seed = seed;
  options.human.config.emplace_back("variation", variation);
  World world = createWorld(options);
  std::vector<Vec3> landings;
  auto unsub = world.human->onFootstep([&](const FootstepEvent& e) { landings.push_back(e.position); });
  simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  landings.clear();
  Recorder recorder = simulate(world, 10, {}, withStart(3));
  std::vector<double> steps;
  for (size_t i = 1; i < landings.size(); ++i) steps.push_back(landings[i].distanceTo(landings[i - 1]) * 100);
  (void)unsub;
  return {std::move(world), steps, recorder};
}

double stddev(const std::vector<double>& a) {
  double mean = 0;
  for (double x : a) mean += x;
  mean /= static_cast<double>(a.size());
  double var = 0;
  for (double x : a) var += (x - mean) * (x - mean);
  return std::sqrt(var / static_cast<double>(a.size()));
}

// Sagittal swing angle of an arm (rad) from the skeleton: the shoulder-to-
// elbow direction in the body frame. Proxy for the internal arm spring angle
// (ArmController::arms_ is private); the variation-induced left/right
// asymmetry shows up in it the same way.
double armSwingAngle(ProceduralHuman& human, Side side) {
  const ArmBones& arm = side == Side::kLeft ? *human.rig.leftArm : *human.rig.rightArm;
  Node* shoulder = arm.shoulder != nullptr ? arm.shoulder : arm.upperArm->parent;
  Vec3 s, e;
  shoulder->getWorldPosition(s);
  arm.forearm->getWorldPosition(e);
  Vec3 dir = e - s;
  dir.normalize();
  Vec3 fwd = human.locomotion.body.state.forward;
  Vec3 up(0, 1, 0);
  return std::atan2(dir.dot(fwd), -dir.dot(up));
}
}  // namespace

LOCO_TEST(ts_variation_step_lengths) {
  WalkResult exact = walk(1, 0);
  WalkResult natural = walk(1, 1);
  LOCO_CHECK(stddev(exact.steps) < 0.05);
  // A walking person: step-length variability of a few cm.
  LOCO_CHECK(stddev(natural.steps) > 0.2 && stddev(natural.steps) < 4);
}

LOCO_TEST(ts_variation_clean_gait) {
  WalkResult natural = walk(1, 1);
  LOCO_CHECK(natural.recorder.slip < 1e-6);
  LOCO_CHECK(natural.recorder.stanceIK < 0.001);
  LOCO_CHECK(natural.recorder.alternates());
}

LOCO_TEST(ts_variation_deterministic_seed) {
  auto head = [](double seed) {
    WalkResult w = walk(seed, 1);
    Vec3 p;
    w.world.human->rig.head->getWorldPosition(p);
    return p;
  };
  LOCO_CHECK(head(7).distanceTo(head(7)) < 1e-12);
  LOCO_CHECK(head(7).distanceTo(head(8)) > 0.001);
}

LOCO_TEST(ts_variation_arms_not_exact_mirror) {
  World world = createWorld();
  simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  double left = 0;
  double right = 0;
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double) {
    right = std::max(right, armSwingAngle(*world.human, Side::kRight));
    left = std::max(left, -armSwingAngle(*world.human, Side::kLeft));
  };
  simulate(world, 8, {}, opts);
  LOCO_CHECK(std::abs(left - right) > 0.002);
}
