// Port of tests/rocks.test.ts.
//
// Adaptation: the rocks are THREE IcosahedronGeometry(1, 1) meshes
// added to the terrain; C++ has no meshes, so each rock is a triangle
// list from makeIcosahedronMesh (detail-1 subdivision, 80 faces,
// Euler XYZ, as in THREE) added to the Terrain with addTriangles.
// The TS test measures foot clearance with a separate
// RaycastGroundDetector over the terrain meshes; here a
// RaycastMeshDetector over the same triangles (plane + rocks) is used.
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "helpers/mesh_ground.h"
#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// mulberry32, identical to the TS rocks() helper.
struct Mulberry32 {
  uint32_t a;
  double next() {
    a = a + 0x6d2b79f5u;
    uint32_t t = (a ^ (a >> 15)) * (1u | a);
    t = (t + (t ^ (t >> 7)) * (61u | t)) ^ t;
    return ((t ^ (t >> 14))) / 4294967296.0;
  }
};

// A mound of rocks along -Z (from z = -1 to -6), ~0.6 m high in the
// middle. Returns the rock triangles.
std::vector<MeshTriangle> rocks(double top) {
  Mulberry32 r{5};
  std::vector<MeshTriangle> out;
  for (double z = -1; z >= -6; z -= 0.45) {
    for (double x = -1.2; x <= 1.2; x += 0.45) {
      double size = 0.3 + r.next() * 0.15;
      double height = top * std::sin(M_PI * (-1 - z) / 5) + (r.next() - 0.5) * 0.12;
      // NB: the random calls MUST be hoisted into named locals in source
      // order: C++ does not specify the evaluation order of constructor
      // arguments, and GCC evaluates them right-to-left, which swapped
      // rot.x/rot.z and the x/z position jitters vs TS (the streams are
      // identical, but the values landed on the wrong components — the
      // rocks ended up in different places and the standing test never
      // settled on the 0.8 mound). See docs/deviations_tests.md.
      double scaleZ = size * (0.8 + r.next() * 0.4);
      double rotX = (r.next() - 0.5) * 0.4;
      double rotY = r.next() * M_PI;
      double rotZ = (r.next() - 0.5) * 0.4;
      double jitterX = (r.next() - 0.5) * 0.15;
      double jitterZ = (r.next() - 0.5) * 0.15;
      Vec3 scale(size, size * 0.6, scaleZ);
      Vec3 rotation(rotX, rotY, rotZ);
      Vec3 position(x + jitterX, height - size * 0.6 * 0.55, z + jitterZ);
      for (auto& t : makeIcosahedronMesh(scale, rotation, position)) out.push_back(t);
    }
  }
  return out;
}
}  // namespace

LOCO_TEST(ts_rocks_cross_mound) {
  for (auto [top, walkSpeed] :
       {std::pair<double, std::optional<double>>{0.4, std::nullopt},
        {0.6, std::nullopt},
        {0.8, std::nullopt},
        {0.4, 0.6},
        {0.6, 0.6},
        {0.8, 0.6}}) {
    std::vector<MeshTriangle> rockTris = rocks(top);
    std::vector<MeshTriangle> allTris = makePlaneMesh(100, 0);
    for (auto& t : rockTris) allTris.push_back(t);
    RaycastMeshDetector detector(allTris);
    WorldOptions options;
    options.buildTerrain = [&](Terrain& g) { g.addTriangles(rockTris); };
    if (walkSpeed.has_value()) options.human.config = {{"walkSpeed", *walkSpeed}};
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    auto ground = [&](const Vec3& p) {
      Vec3 from = p;
      from.y += 1;
      GroundHit hit = createGroundHit();
      return detector.castDown(from, 3, hit) ? hit.point.y : -std::numeric_limits<double>::infinity();
    };
    double worstFoot = 0, maxY = 0;
    bool arrived = false;
    human.onArrive([&](const ArriveEvent&) { arrived = true; });
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      maxY = std::max(maxY, human.position().y);
      for (Side side : kSides) {
        FootTarget& foot = loco.feet[sideIndex(side)];
        if (foot.phase != FootPhase::kPlanted) continue;
        double sole = foot.planted.y - loco.planner.placement(side).ankleHeight;
        worstFoot = std::max(worstFoot, ground(foot.planted) - sole);
      }
    };
    Recorder& rec = simulate(world, walkSpeed.has_value() ? 24 : 14,
                             {{0, [](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, -8)); }}}, opts);
    LOCO_CHECK(arrived);
    // Over the top, not around it: on the rocks the root follows the
    // line of the supports (see StairPlanner), a little below the
    // summits, and slower on the climb (see SLOPE_STEP_RISE), a little
    // lower: 0.66 m on the 0.8 one.
    LOCO_CHECK(maxY > top - 0.2);
    // With the heel on the flank of a rock, the foot tilts and the
    // ankle moves away from its ray, onto the neighbouring rock:
    // FootPlacement also looks at the ground under it (before, sunk up
    // to 8 cm in the 0.8 one at 0.6 m/s).
    LOCO_CHECK(worstFoot < 0.025);
    LOCO_CHECK(rec.slip < 1e-6 && rec.stanceIK < 0.001 && rec.alternates());
  }
}

LOCO_TEST(ts_rocks_standing_on_mound) {
  for (auto [top, x, z] : {std::tuple<double, double, double>{0.8, 0.4, -3.1},
                           {0.6, 0.9, -2},
                           {0.6, -0.4, -5},
                           {0.8, -0.9, -4}}) {
    std::vector<MeshTriangle> rockTris = rocks(top);
    WorldOptions options;
    options.buildTerrain = [&](Terrain& g) { g.addTriangles(rockTris); };
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    simulate(world, 12, {{0, [x, top, z](ProceduralHuman& h) { h.moveTo(Vec3(x, top, z)); }}});
    std::array<double, 2> soles = {
        loco.feet[0].planted.y - loco.planner.placement(Side::kLeft).ankleHeight,
        loco.feet[1].planted.y - loco.planner.placement(Side::kRight).ankleHeight};
    LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
    // Up to STAND_SLACK (0.03 x stepLength) below, and a little more:
    // on flat ground it does not move for millimetres.
    LOCO_CHECK(human.position().y > std::min(soles[0], soles[1]) - 0.04);
  }
}

