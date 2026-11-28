// Port of tests/legs.test.ts.
#include <algorithm>
#include <cmath>
#include <vector>

#include "helpers/sim.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Knee flexion (degrees, 0 = straight) measured on the skeleton.
double kneeAngle(ProceduralHuman& human, Side side) {
  const LegBones& leg = human.rig.leg(side);
  Vec3 a, b, c;
  leg.thigh->getWorldPosition(a);
  leg.shin->getWorldPosition(b);
  leg.foot->getWorldPosition(c);
  Vec3 upper = b - a;
  upper.normalize();
  Vec3 lower = c - b;
  lower.normalize();
  return std::acos(std::min(1.0, upper.dot(lower))) * 180 / M_PI;
}
}  // namespace

LOCO_TEST(ts_legs_stance_knee) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  // At 1 m/s (pure walk; above that the blend with running starts, which
  // lowers the hips on purpose).
  simulate(world, 4, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  // One full stance of the left foot: from landing (PLANT) to liftoff (SWING).
  std::vector<double> stance;
  FootPhase previous = human.footPhase(Side::kLeft);
  bool recording = false;
  bool done = false;
  SimulateOptions opts;
  opts.start = 4;
  opts.onFrame = [&](double) {
    FootPhase phase = human.footPhase(Side::kLeft);
    if (!recording && phase == FootPhase::kPlant && previous == FootPhase::kSwing) recording = true;
    else if (recording && phase == FootPhase::kSwing) done = true;
    previous = phase;
    if (recording && !done) stance.push_back(kneeAngle(human, Side::kLeft));
  };
  simulate(world, 3, {}, opts);
  LOCO_CHECK(!stance.empty());
  if (stance.empty()) return;
  auto at = [&](double u) {
    return stance[std::min(static_cast<int>(std::round(u * stance.size())), static_cast<int>(stance.size()) - 1)];
  };
  double loading = *std::max_element(stance.begin(), stance.begin() + static_cast<int>(std::round(stance.size() * 0.35)));
  double mid = *std::min_element(stance.begin() + static_cast<int>(std::round(stance.size() * 0.35)),
                                 stance.begin() + static_cast<int>(std::round(stance.size() * 0.7)));
  // Human: ~5 deg at landing, ~18 deg loading the weight, ~5 deg mid-stance,
  // ~38 deg at liftoff.
  LOCO_CHECK(loading - at(0) >= 4);
  LOCO_CHECK(loading - mid >= 4);
  LOCO_CHECK(mid < 15);
  // At liftoff it no longer bears weight: its flexion is set by the foot
  // geometry (Mixamo > 30 deg; the Rigify metarig, ~29 deg).
  LOCO_CHECK(stance.back() > 25);
}

LOCO_TEST(ts_legs_standing_knees_straight) {
  World world = createWorld();
  simulate(world, 1);
  for (Side side : kSides) {
    LOCO_CHECK(kneeAngle(*world.human, side) < 12);
  }
}
