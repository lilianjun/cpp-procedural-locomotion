// Port of tests/bvh.test.ts.
//
// BVH reader of the mocap tools (tests/helpers/bvh.ts, for the SFU takes).
// With a minimal file written here; the real take is only tested if it has
// been downloaded (not versioned, see docs/en/naturalness.md).
#include <cmath>

#include "helpers/bvh.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const char* kBvh = R"BVH(HIERARCHY
ROOT Hips
{
  OFFSET 0 0 0
  CHANNELS 6 Xposition Yposition Zposition Xrotation Yrotation Zrotation
  JOINT Arm
  {
    OFFSET 0 10 0
    CHANNELS 3 Xrotation Yrotation Zrotation
    JOINT Hand
    {
      OFFSET 0 0 10
      CHANNELS 3 Xrotation Yrotation Zrotation
      End Site
      {
        OFFSET 0 0 5
      }
    }
  }
}
MOTION
Frames: 3
Frame Time: 0.008333
0 0 0 0 0 0 0 0 0 0 0 0
1 2 3 0 0 0 0 0 90 0 0 0
0 0 0 0 0 0 90 90 0 0 0 0
)BVH";
}  // namespace

LOCO_TEST(ts_bvh_hierarchy) {
  BvhMotion motion = parseBvh(kBvh);
  LOCO_CHECK(motion.joints.size() == 3);
  LOCO_CHECK(motion.joints[0].name == "Hips");
  LOCO_CHECK(motion.joints[1].name == "Arm");
  LOCO_CHECK(motion.joints[2].name == "Hand");
  LOCO_CHECK(motion.joints[0].parent == -1);
  LOCO_CHECK(motion.joints[1].parent == 0);
  LOCO_CHECK(motion.joints[2].parent == 1);
  LOCO_CHECK(motion.joints[0].first == 0);
  LOCO_CHECK(motion.joints[1].first == 6);
  LOCO_CHECK(motion.joints[2].first == 9);
  LOCO_CHECK(motion.frames.size() == 3);
  LOCO_CHECK(std::abs(motion.dt - 1.0 / 120) < 1e-5);
}

LOCO_TEST(ts_bvh_forward_kinematics) {
  BvhMotion motion = parseBvh(kBvh);
  std::map<std::string, Vec3> rest = bvhForwardKinematics(motion, 0.1);
  LOCO_CHECK(rest["Hand"].distanceTo(Vec3(0, 1, 1)) < 1e-6);
  // Displaced root and Arm rotated 90 deg in Z: Hand's offset (0, 0, 10)
  // does not change, it goes with the root.
  std::map<std::string, Vec3> moved = bvhForwardKinematics(motion, 0.1, &motion.frames[1]);
  LOCO_CHECK(moved["Arm"].distanceTo(Vec3(0.1, 1.2, 0.3)) < 1e-6);
  LOCO_CHECK(moved["Hand"].distanceTo(Vec3(0.1, 1.2, 1.3)) < 1e-6);
  // `Xrotation Yrotation Zrotation` is Rx*Ry*Rz: Ry(90) takes (0, 0, 1) to
  // (1, 0, 0) and Rx(90) leaves it there (with the reverse order it would
  // end up at (0, -1, 0)).
  std::map<std::string, Vec3> ordered = bvhForwardKinematics(motion, 0.1, &motion.frames[2]);
  LOCO_CHECK(ordered["Hand"].distanceTo(Vec3(1, 1, 0)) < 1e-6);
}

// The real SFU take (recursos/mocap-sfu/0018_Walking001.bvh) is not
// versioned and is absent here, so this test is skipped in TS too
// (guarded by existsSync). See docs/deviations_tests.md.
