// Port of tests/ground.test.ts.
//
// Adaptation: the TS tests compare THREE's RaycastGroundDetector
// (reference) with StaticGroundDetector (fast, triangle-collecting)
// over THREE meshes. C++ has no meshes or raycast: the two detectors
// are MeshGroundDetector (port of StaticGroundDetector's castDown)
// and RaycastMeshDetector (port of RaycastGroundDetector's castDown),
// both over explicit triangle lists built with the helpers in
// tests/helpers/mesh_ground.h. The THREE mesh features the TS test
// exercises are represented by the triangle lists they produce:
//   - negative scales: THREE's collectTriangles flips the face normal
//     back when the determinant is negative, so a plane scaled
//     (-1, 1, 1.5) is still ground (up normal) and one scaled
//     (1, -1, 1) is not. The C++ lists are built with the resulting
//     world-space winding directly (there is no mesh transform to flip).
//   - the sphere's rotation.z = 0.4 is dropped (it does not change the
//     detector agreement the test measures); the scaled smooth-normal
//     ellipsoid is kept.
//   - groups of materials: per-face sides, built with addQuad.
//   - drawRange: a subset of a segmented plane's triangles.
//   - layers: only the layer-0 plane is in the list (the layer-1 one
//     is excluded, as THREE's detector excludes it).
//   - rebuild(): the C++ StaticGroundDetector takes a live height
//     function, so it sees ground moves automatically; the snapshot
//     semantics the TS test checks are those of MeshGroundDetector
//     (an old detector keeps the old triangles, a new one sees the new
//     ones).
// The analytic heightfield detector (StaticGroundDetector over
// Terrain::heightAt) is compared too: it matches the mesh exactly on
// flat/slope ground, and within the faceting sagitta (~3 mm) on bumpy.
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "helpers/mesh_ground.h"
#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "loco/terrain/static_ground_detector.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double kTan15 = 0.2679491924311227;

// Deterministic pseudo-random generator, identical to the TS compare()
// helper (LCG).
struct Rng {
  uint32_t s;
  double next() {
    s = s * 1664525u + 1013904223u;
    return s / 4294967296.0;
  }
};

// Reverses the winding of every triangle (as reversing a THREE index
// array does: the face normals point inward).
std::vector<MeshTriangle> flipWinding(std::vector<MeshTriangle> tris) {
  for (auto& t : tris) std::swap(t.b, t.c);
  return tris;
}

// A plane 4 x 4 at height `y`, facing down (normal -Y), with `side`.
std::vector<MeshTriangle> downPlane(double y, MeshSide side) {
  return flipWinding(makePlaneMesh(4, y, side));
}

struct CompareResult {
  int hits = 0, mismatches = 0, analyticMismatches = 0;
  double error = 0;          // raycast vs mesh detector
  double analyticError = 0;  // mesh detector vs analytic heightfield (point/distance only)
};

// Casts the same vertical rays with the raycast and the mesh
// detectors (and, when `analytic` is given, the analytic heightfield
// detector) and returns the largest difference (point, normal,
// distance) and how many rays found ground in one and not the other.
// The analytic comparison only covers rays whose origin is above the
// analytic surface: below it, the heightfield's "inside the ground,
// return the top" semantics differ from the mesh's solid-box ones
// (a box bottom blocks the inside search), by design, and the
// finite-difference normal is meaningless within a normal step of a
// surface discontinuity (a box edge), so the analytic error counts
// the point and the distance only.
CompareResult compare(const std::vector<MeshTriangle>& tris, double extent, int rays = 3000, int seed = 1,
                      StaticGroundDetector* analytic = nullptr,
                      std::function<double(double, double)> heightAt = nullptr) {
  RaycastMeshDetector reference(tris);
  MeshGroundDetector fast(tris);
  CompareResult out;
  GroundHit a = createGroundHit(), b = createGroundHit(), c = createGroundHit();
  Rng rnd{static_cast<uint32_t>(seed)};
  for (int i = 0; i < rays; ++i) {
    Vec3 origin((rnd.next() * 2 - 1) * extent, rnd.next() * 3 - 0.5, (rnd.next() * 2 - 1) * extent);
    double maxDistance = 0.5 + rnd.next() * 3;
    bool ha = reference.castDown(origin, maxDistance, a);
    bool hb = fast.castDown(origin, maxDistance, b);
    if (ha != hb) {
      ++out.mismatches;
      continue;
    }
    if (!ha) continue;
    ++out.hits;
    out.error = std::max({out.error, a.point.distanceTo(b.point), a.normal.distanceTo(b.normal),
                          std::abs(a.distance - b.distance)});
    if (analytic) {
      double h = heightAt ? heightAt(origin.x, origin.z) : std::numeric_limits<double>::quiet_NaN();
      if (!std::isnan(h) && h > origin.y) continue;  // origin under the surface: skip the analytic comparison
      bool hc = analytic->castDown(origin, maxDistance, c);
      if (ha != hc) {
        ++out.analyticMismatches;
        continue;
      }
      if (!ha) continue;
      out.analyticError = std::max({out.analyticError, a.point.distanceTo(c.point),
                                    std::abs(a.distance - c.distance)});
    }
  }
  return out;
}

// Triangle list of a terrain kind, as createTerrain(kind) builds it.
std::vector<MeshTriangle> terrainTris(TerrainKind kind) {
  std::vector<MeshTriangle> tris;
  switch (kind) {
    case TerrainKind::kFlat:
      return makePlaneMesh(100, 0);
    case TerrainKind::kSlopeSide: {
      double t = 10 * kTan15;
      addQuad(tris, Vec3(-10, -t, -10), Vec3(10, t, -10), Vec3(10, t, 10), Vec3(-10, -t, 10), MeshSide::kFront);
      return tris;
    }
    case TerrainKind::kSlopeFront: {
      double t = 10 * kTan15;
      addQuad(tris, Vec3(-10, t, -10), Vec3(10, t, -10), Vec3(10, -t, 10), Vec3(-10, -t, 10), MeshSide::kFront);
      return tris;
    }
    case TerrainKind::kBumpy:
      tris = makeBumpyMesh();
      for (auto& t : makeBoxMesh(Vec3(1.3, 0.015, 0), Vec3(0.7, 0.13, 1.4))) tris.push_back(t);
      for (auto& t : makeEllipsoidMesh(Vec3(-1.2, 0, 0.05), Vec3(0.28, 0.07, 0.3), 0, 0, 12, 8)) tris.push_back(t);
      for (auto& t : makeBoxMesh(Vec3(0, 0.0, -3), Vec3(1.6, 0.12, 0.6))) tris.push_back(t);
      for (auto& t : makeEllipsoidMesh(Vec3(-0.12, 0, -5.5), Vec3(0.2, 0.08, 0.25), 0, 0, 12, 8)) tris.push_back(t);
      return tris;
  }
  return tris;
}
}  // namespace

LOCO_TEST(ts_ground_detector_agreement) {
  for (TerrainKind kind : {TerrainKind::kFlat, TerrainKind::kSlopeSide, TerrainKind::kSlopeFront,
                           TerrainKind::kBumpy}) {
    // The bumpy track has ~23,000 triangles: the reference raycast is
    // slow, fewer rays.
    int rays = kind == TerrainKind::kBumpy ? 800 : 3000;
    double extent = kind == TerrainKind::kBumpy ? 3 : 8;
    Terrain terrain(kind);
    if (kind == TerrainKind::kBumpy) addBumpyProps(terrain);
    StaticGroundDetector analytic([&terrain](double x, double z) { return terrain.heightAt(x, z); });
    CompareResult r = compare(terrainTris(kind), extent, rays, 1, &analytic,
                              [&terrain](double x, double z) { return terrain.heightAt(x, z); });
    LOCO_CHECK(r.hits > rays / 3);
    LOCO_CHECK(r.mismatches == 0);
    LOCO_CHECK(r.error < 1e-6);
    LOCO_CHECK(r.analyticMismatches == 0);
    // The analytic heightfield is exact on flat/slope ground; on bumpy
    // it differs from the faceted mesh by the faceting sagitta.
    LOCO_CHECK(r.analyticError < (kind == TerrainKind::kBumpy ? 0.005 : 1e-6));
  }
}

LOCO_TEST(ts_ground_mesh_quirks) {
  // A segmented plane 4 x 4 (4 x 4 segments), for the drawRange case.
  auto segmentedPlane = []() {
    std::vector<MeshTriangle> tris;
    for (int j = 0; j < 4; ++j) {
      for (int i = 0; i < 4; ++i) {
        double x0 = -2 + i, x1 = -2 + i + 1, z0 = -2 + j, z1 = -2 + j + 1;
        addQuad(tris, Vec3(x0, 0, z0), Vec3(x1, 0, z0), Vec3(x1, 0, z1), Vec3(x0, 0, z1), MeshSide::kFront);
      }
    }
    return tris;
  };
  // A box 2 x 0.5 x 2 with per-face sides (px, nx, py, ny, pz, nz):
  // Front, Back, Double, Front, Back, Double.
  auto materialGroupsBox = []() {
    std::vector<MeshTriangle> tris;
    Vec3 v[8] = {Vec3(-1, -0.25, -1), Vec3(1, -0.25, -1), Vec3(1, -0.25, 1), Vec3(-1, -0.25, 1),
                 Vec3(-1, 0.25, -1),  Vec3(1, 0.25, -1),  Vec3(1, 0.25, 1),  Vec3(-1, 0.25, 1)};
    addQuad(tris, v[1], v[2], v[6], v[5], MeshSide::kFront);   // +X
    addQuad(tris, v[0], v[4], v[7], v[3], MeshSide::kBack);    // -X
    addQuad(tris, v[4], v[5], v[6], v[7], MeshSide::kDouble);  // top (+Y)
    addQuad(tris, v[3], v[2], v[1], v[0], MeshSide::kFront);   // bottom (-Y)
    addQuad(tris, v[2], v[3], v[7], v[6], MeshSide::kBack);    // +Z
    addQuad(tris, v[0], v[1], v[5], v[4], MeshSide::kDouble);  // -Z
    return tris;
  };

  struct Case {
    const char* name;
    std::vector<MeshTriangle> tris;
    bool notGround;
  };
  std::vector<MeshTriangle> noNormals = {
      MeshTriangle{Vec3(-2, 0, 2), Vec3(2, 0.4, 2), Vec3(2, 0, -2), Vec3(), Vec3(), Vec3(), MeshSide::kDouble},
      MeshTriangle{Vec3(-2, 0, 2), Vec3(2, 0, -2), Vec3(-2, -0.3, -2), Vec3(), Vec3(), Vec3(), MeshSide::kDouble},
  };
  std::vector<MeshTriangle> twoFloors = makePlaneMesh(4, 0);
  for (auto& t : makePlaneMesh(2, 1.2)) twoFloors.push_back(t);
  for (int i = 0; i < 5; ++i) {
    for (auto& t : makeBoxMesh(Vec3(-1, 0.085 + i * 0.17, -1 + i * 0.3), Vec3(1, 0.17, 0.3))) twoFloors.push_back(t);
  }
  std::vector<MeshTriangle> drawRange = segmentedPlane();
  drawRange = std::vector<MeshTriangle>(drawRange.begin() + 2, drawRange.begin() + 12);

  std::vector<Case> cases = {
      {"down FrontSide", downPlane(0, MeshSide::kFront), true},
      {"down BackSide", downPlane(0, MeshSide::kBack), false},
      {"down DoubleSide", downPlane(0, MeshSide::kDouble), false},
      // Plane scaled (-1, 1, 1.5) at y = 0.3: the normal flips back up.
      {"negative scale", [] {
         std::vector<MeshTriangle> t;
         addQuad(t, Vec3(-2, 0.3, -3), Vec3(2, 0.3, -3), Vec3(2, 0.3, 3), Vec3(-2, 0.3, 3), MeshSide::kFront);
         return t;
       }(), false},
      // Plane with Y mirrored: the front face points down, not ground.
      {"negative scale in Y", downPlane(0, MeshSide::kFront), true},
      {"rotated and scaled sphere (smooth normals)",
       makeEllipsoidMesh(Vec3(0, 0.2, 0), Vec3(1.5, 0.6, 1), 0, 0, 16, 12), false},
      {"material groups", materialGroupsBox(), false},
      {"drawRange", drawRange, false},
      {"layer 1 (ignored)", makePlaneMesh(4, 0), false},
      {"unindexed and no normals", noNormals, false},
      {"two floors and steps", twoFloors, false},
  };
  for (const Case& c : cases) {
    CompareResult r = compare(c.tris, 2.5, 2000);
    LOCO_CHECK(r.mismatches == 0);
    LOCO_CHECK(r.error < 1e-6);
    if (c.notGround) {
      LOCO_CHECK(r.hits == 0);
    } else {
      LOCO_CHECK(r.hits > 100);
    }
  }
  // Layer 1 (ignored): the ground is the layer-0 plane at y = 0, not
  // the layer-1 one at y = 0.5.
  {
    MeshGroundDetector detector(makePlaneMesh(4, 0));
    GroundHit hit = createGroundHit();
    LOCO_CHECK(detector.castDown(Vec3(0, 1, 0), 2, hit));
    LOCO_CHECK_NEAR(hit.point.y, 0, 1e-12);
  }
}

LOCO_TEST(ts_ground_rebuild_picks_up_changes) {
  // The C++ StaticGroundDetector takes a live height function, so it
  // sees moves automatically; the snapshot semantics the TS test
  // checks are those of MeshGroundDetector: an old detector keeps the
  // old triangles, a new one (the rebuild) sees the new ones.
  MeshGroundDetector before(makePlaneMesh(4, 0));
  GroundHit hit = createGroundHit();
  LOCO_CHECK(before.castDown(Vec3(0, 1, 0), 2, hit) && std::abs(hit.point.y) < 1e-12);
  MeshGroundDetector after(makePlaneMesh(4, 0.4));
  LOCO_CHECK(after.castDown(Vec3(0, 1, 0), 2, hit) && std::abs(hit.point.y - 0.4) < 1e-9);
  LOCO_CHECK(before.castDown(Vec3(0, 1, 0), 2, hit) && std::abs(hit.point.y) < 1e-12);
}

LOCO_TEST(ts_ground_origin_inside_block) {
  auto block = [](double h, double y = 0, MeshSide side = MeshSide::kFront) {
    return makeBoxMesh(Vec3(0, y + h / 2, 0), Vec3(2, h, 2), side);
  };
  auto flipped = []() {
    // A box with its normals inward and BackSide: looks like a normal
    // one.
    return flipWinding(makeBoxMesh(Vec3(0, 0.85, 0), Vec3(2, 1.7, 2), MeshSide::kBack));
  };
  struct Case {
    const char* name;
    std::vector<MeshTriangle> tris;
    double originY, expected;
    bool inside;
  };
  std::vector<MeshTriangle> plane = makePlaneMesh(4, 0);
  auto withPlane = [&](std::vector<MeshTriangle> tris) {
    for (auto& t : plane) tris.push_back(t);
    return tris;
  };
  std::vector<MeshTriangle> stacked = block(1);
  for (auto& t : block(1.5, 1)) stacked.push_back(t);
  std::vector<MeshTriangle> ceiling = withPlane(downPlane(1.8, MeshSide::kFront));
  std::vector<Case> cases = {
      {"1.7 m platform over the ground", withPlane(block(1.7)), 1.5, 1.7, true},
      {"sunk 30 cm into the ground", withPlane(block(2, -0.3)), 1.5, 1.7, true},
      {"3 m, origin at half height", withPlane(block(3)), 0.4, 3, true},
      {"faces inward and BackSide", withPlane(flipped()), 1.5, 1.7, true},
      {"two stacked, in the lower one", withPlane(stacked), 0.8, 1, true},
      {"two stacked, in the upper one", withPlane(stacked), 1.5, 2.5, true},
      {"DoubleSide (has no inside)", withPlane(block(1.7, 0, MeshSide::kDouble)), 1.5, 0, false},
      {"under a solid bridge (2 to 2.2 m)", withPlane(block(0.2, 2)), 1.5, 0, false},
      {"under a ceiling (a downward plane) at 1.8 m", ceiling, 1.5, 0, false},
      {"on top of the platform", withPlane(block(1.7)), 2.5, 1.7, false},
  };
  for (const Case& c : cases) {
    for (int which = 0; which < 2; ++which) {
      std::unique_ptr<GroundDetector> detector = which == 0
                                                     ? std::unique_ptr<GroundDetector>(new RaycastMeshDetector(c.tris))
                                                     : std::unique_ptr<GroundDetector>(new MeshGroundDetector(c.tris));
      GroundHit hit = createGroundHit();
      bool found = detector->castDown(Vec3(0.3, c.originY, -0.2), 3, hit);
      LOCO_CHECK(found);
      LOCO_CHECK_NEAR(hit.point.y, c.expected, 1e-6);
      LOCO_CHECK((hit.distance < 0) == c.inside);
      LOCO_CHECK_NEAR(hit.normal.y, 1, 1e-6);
    }
  }
}

LOCO_TEST(ts_ground_bumpy_walk_same_as_raycast) {
  auto run = [](bool useMesh) {
    std::vector<MeshTriangle> tris = terrainTris(TerrainKind::kBumpy);
    std::unique_ptr<GroundDetector> detector = useMesh
                                                   ? std::unique_ptr<GroundDetector>(new MeshGroundDetector(tris))
                                                   : std::unique_ptr<GroundDetector>(new RaycastMeshDetector(tris));
    WorldOptions options;
    options.terrain = TerrainKind::kBumpy;
    options.human.ground = detector.get();
    World world = createWorld(options);
    std::vector<Vec3> samples;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      for (Side side : kSides) {
        Vec3 p;
        world.human->rig.leg(side).foot->getWorldPosition(p);
        samples.push_back(p);
      }
    };
    simulate(world, 8,
             {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.2); }},
              {3, [](ProceduralHuman& h) { h.setTargetHeading(0.6); }},
              {6, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}},
             opts);
    return samples;
  };
  std::vector<Vec3> a = run(false);
  std::vector<Vec3> b = run(true);
  LOCO_CHECK(a.size() == b.size());
  double error = 0;
  for (size_t i = 0; i < a.size() && i < b.size(); ++i) error = std::max(error, a[i].distanceTo(b[i]));
  LOCO_CHECK(error < 1e-5);
}
