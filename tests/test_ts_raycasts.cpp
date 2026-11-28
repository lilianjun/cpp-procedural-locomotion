// Port of the two portable tests of tests/raycasts.test.ts (TS: "raycasts").
//
// The budget test ("por frame: parado ≤ 1,3, caminando ≤ 1,62, corriendo
// ≤ 2") is NOT portable: it monkey-patches castDown on the
// RaycastGroundDetector/StaticGroundDetector prototypes to count calls, and
// C++ has no prototype patching. It is recorded as not done in
// docs/deviations_tests.md. The two re-placement tests below are portable.
//
// C++ adaptations (see docs/deviations_tests.md):
// - TS uses createWorld({ staticGround: false }) so the ground detector is
//   the raycast one (StaticGroundDetector would need rebuild() to see the
//   new step). The C++ Terrain ground is live — Terrain::addBox rebuilds
//   its mesh detector — so the default world is used.
#include <string>

#include "helpers/sim.h"
#include "loco/math.h"
#include "loco/procedural_human.h"
#include "test_harness.h"

using namespace loco;
using namespace loco::test;

LOCO_TEST(ts_raycasts_step_under_toe_replaces) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 1);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  // A 6 cm step under the left toe only (not under the root: the body does
  // not move).
  Vec3 toe;
  human.rig.leg(Side::kLeft).toe->getWorldPosition(toe);
  world.terrain->addBox(Vec3(toe.x, 0.03, toe.z), Vec3(0.1, 0.06, 0.12));
  Recorder r = simulate(world, 1.5, {}, withStart(1));
  LOCO_CHECK(r.liftoffs.find('L') != std::string::npos);
}

LOCO_TEST(ts_raycasts_step_width_change_replaces) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 1);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  Recorder r = simulate(world, 1.5, {{1, [](ProceduralHuman& h) { h.setConfig({{"stepWidth", 0.45}}); }}},
                        withStart(1));
  LOCO_CHECK(!r.liftoffs.empty());
}
