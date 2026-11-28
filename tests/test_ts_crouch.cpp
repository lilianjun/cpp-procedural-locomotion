// Port of tests/crouch.test.ts.
#include <cmath>

#include "helpers/sim.h"
#include "loco/config.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;
}  // namespace

LOCO_TEST(ts_crouch_standing) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 0.5);
  double standing = human.locomotion.pelvis.offset;
  Recorder down = simulate(world, 2, {{0.5, [](ProceduralHuman& h) { h.setTargetCrouch(1); }}}, withStart(0.5));
  LOCO_CHECK(down.liftoffs.empty());
  LOCO_CHECK(std::abs(human.crouch() - 1) < 1e-9);
  double drop = human.locomotion.pelvis.offset - standing;
  LOCO_CHECK(std::abs(drop + defaultConfig().crouchDepth) < 0.03);
  simulate(world, 2, {{2.5, [](ProceduralHuman& h) { h.setTargetCrouch(0); }}}, withStart(2.5));
  LOCO_CHECK(std::abs(human.locomotion.pelvis.offset - standing) < 1e-6);
}

LOCO_TEST(ts_crouch_walk_and_turn) {
  World world = createWorld();
  Recorder r = simulate(world, 8,
                         {{0, [](ProceduralHuman& h) { h.setTargetCrouch(1); }},
                          {1, [](ProceduralHuman& h) { h.setTargetSpeed(2); }},
                          {4, [](ProceduralHuman& h) { h.setTargetHeading(90 * kDeg); }},
                          {6, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}});
  LOCO_CHECK(r.maxSpeed <= defaultConfig().crouchMaxSpeed + 1e-9);
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.hipDrop > -(defaultConfig().crouchDepth / kReferenceLegLength) - 0.12);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
}
