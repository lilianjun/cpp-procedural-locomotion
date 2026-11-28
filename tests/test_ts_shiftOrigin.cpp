// Port of tests/shiftOrigin.test.ts.
//
// TS createWorld takes { staticGround: false } here (raycast ground
// instead of the static heightfield detector); C++ has no raycast-ground
// option — the Terrain ground is used for both runs, which is what the
// comparison needs. See docs/deviations_tests.md.
#include <cmath>
#include <vector>

#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Body points compared: root, hips, ankles, head and hands.
std::vector<Vec3> bodyPoints(World& world) {
  ProceduralHuman& h = *world.human;
  std::vector<Vec3> out;
  out.push_back(h.position());
  for (Node* o : {h.rig.hips, h.rig.left.foot, h.rig.right.foot, h.rig.head, h.rig.leftArm->hand,
                   h.rig.rightArm->hand}) {
    Vec3 p;
    o->getWorldPosition(p);
    out.push_back(p);
  }
  return out;
}

// Route with everything: walk, run, turn, jump, crouch, stop and go to a
// point (relative to where it is).
std::vector<Step> kScript = {
    {0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
    {3, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
    {5, [](ProceduralHuman& h) { h.setTargetHeading(90 * kDeg); }},
    {6.5, [](ProceduralHuman& h) { h.jump(); }},
    {8, [](ProceduralHuman& h) { h.setTargetSpeed(0.6); h.setTargetCrouch(1); }},
    {10, [](ProceduralHuman& h) { h.setTargetCrouch(0); h.setTargetSpeed(0); }},
    {12, [](ProceduralHuman& h) { h.moveTo(h.position() + Vec3(-2, 0, 3)); }},
};

// Simulates the route twice: as-is, and shifting every frame with `shift`
// (which returns the shift applied). Returns the largest difference
// between the two, discounting the shift applied.
struct CompareResult {
  double diff;
  World shifted;
};

CompareResult compare(TerrainKind terrain, double seconds,
                      const std::function<Vec3(World&, int)>& shift) {
  WorldOptions options;
  options.terrain = terrain;
  World freeWorld = createWorld(options);
  World shiftedWorld = createWorld(options);
  std::vector<std::vector<Vec3>> reference;
  SimulateOptions refOpts;
  refOpts.onFrame = [&](double) { reference.push_back(bodyPoints(freeWorld)); };
  simulate(freeWorld, seconds, kScript, refOpts);
  Vec3 total;
  int frame = 0;
  double diff = 0;
  SimulateOptions shiftOpts;
  shiftOpts.onFrame = [&](double) {
    std::vector<Vec3> pts = bodyPoints(shiftedWorld);
    for (size_t k = 0; k < pts.size(); ++k) {
      diff = std::max(diff, (pts[k] - total).distanceTo(reference[frame][k]));
    }
    total.add(shift(shiftedWorld, frame));
    frame++;
  };
  simulate(shiftedWorld, seconds, kScript, shiftOpts);
  return {diff, std::move(shiftedWorld)};
}
}  // namespace

LOCO_TEST(ts_shiftOrigin_treadmill) {
  Vec3 start;
  double maxAway = 0;
  CompareResult result = compare(TerrainKind::kFlat, 16, [&](World& world, int) {
    ProceduralHuman& h = *world.human;
    Vec3 offset(start.x - h.position().x, 0, start.z - h.position().z);
    h.shiftOrigin(offset);
    maxAway = std::max(maxAway, std::hypot(h.position().x - start.x, h.position().z - start.z));
    return offset;
  });
  LOCO_CHECK(result.diff < 1e-6);
  LOCO_CHECK(maxAway < 1e-9);
}

LOCO_TEST(ts_shiftOrigin_floating) {
  Vec3 offset(7, 1.5, -4);
  CompareResult result = compare(TerrainKind::kBumpy, 8, [&](World& world, int frame) {
    if (frame % 45 != 44) return Vec3();
    world.terrain->offset().add(offset);
    world.human->shiftOrigin(offset);
    return offset;
  });
  LOCO_CHECK(result.diff < 1e-6);
}
