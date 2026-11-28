// Port of tests/profile.test.ts (TS: "GroundProfile").
//
// C++ adaptations (see docs/deviations_tests.md):
// - TS samples with `new RaycastGroundDetector([group])` over a THREE box
//   mesh; C++ has no RaycastGroundDetector over meshes, so the test uses the
//   test helper RaycastMeshDetector over the same box triangulated with
//   makeBoxMesh (the port of RaycastGroundDetector::castDown).
#include <cmath>
#include <vector>

#include "helpers/mesh_ground.h"
#include "loco/math.h"
#include "loco/terrain/ground_profile.h"
#include "test_harness.h"

using namespace loco;
using namespace loco::test;

LOCO_TEST(ts_profile_line_no_dive_to_no_ground) {
  // A deck that ends before the end of the profile, with no ground after
  // (the bottom of a crack between two rocks, with no ground below): that
  // groundless stretch is the last tread, not a gap between two, and the
  // line used to dive toward the height it aims at (the root, on the
  // diorama's island, up to 180 m).
  std::vector<MeshTriangle> tris = makeBoxMesh(Vec3(0, -0.5, -0.35), Vec3(2, 1, 1.3));
  RaycastMeshDetector detector(tris);
  GroundProfile profile;
  profile.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  profile.sample(detector, -0.8, 0.6, 0.05, 0.03, 0, 0.5, 0.5);
  LOCO_CHECK(profile.count >= 2);
  for (double u = -0.8; u <= 0.6; u += 0.05) {
    const double y = profile.line(u, 0.2);
    LOCO_CHECK(std::isnan(y) || y > -0.01);
  }
}
