// Tests for StairPlanner (port of src/locomotion/StairPlanner.ts).
//
// Analytic ground (StaticGroundDetector): flat ground + one step. Checks
// upstairs landing planning and tread height. The full stairs.test.ts
// behaviour suite is ported in the integration stage.
#include <cmath>
#include <limits>

#include "loco/locomotion/locomotion_config.h"
#include "loco/locomotion/stair_planner.h"
#include "loco/math.h"
#include "loco/terrain/foot_placement.h"
#include "loco/terrain/static_ground_detector.h"
#include "test_harness.h"

using namespace loco;

namespace {

const LocomotionConfig& c = defaultLocomotionConfig();
constexpr double kFootLength = 0.25;
constexpr double kAnkleHeight = 0.09;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

// One step up (0.18 m) at z = 1, going +z.
double stepHeight(double /*x*/, double z) { return z < 1.0 ? 0 : 0.18; }
// A riser higher than maxStepUp (0.35) at z = 1: a wall.
double wallHeight(double /*x*/, double z) { return z < 1.0 ? 0 : 0.6; }
double flatHeight(double /*x*/, double /*z*/) { return 0; }

// Foot placement query: heel on ground at `heelY` under the landing ankle,
// toes at `toeY`, both flat.
FootGroundState groundState(double heelY, double toeY, double landingZ) {
  FootGroundState g;
  g.grounded = true;
  g.hit.point.set(0, heelY, landingZ);
  g.hit.normal.set(0, 1, 0);
  g.rayOrigin.set(0, kAnkleHeight, landingZ);
  g.toeGrounded = true;
  g.toeHit.point.set(0, toeY, landingZ + 0.25);
  g.toeHit.normal.set(0, 1, 0);
  return g;
}

}  // namespace

LOCO_TEST(stairs_getters) {
  StaticGroundDetector d(flatHeight);
  StairPlanner s(d, c, kFootLength);
  LOCO_CHECK_NEAR(s.edgeHeight(), 0.12 * kFootLength, 1e-12);
  LOCO_CHECK_NEAR(s.heelBack(), 0.3 * kFootLength, 1e-12);
  LOCO_CHECK_NEAR(s.toeFront(), 1.35 * kFootLength, 1e-12);
  // gapReach = gapWidth + 2*margin + toeFront + heelBack + GAP_STEP_SLACK
  //   = 0.525 + 0.05 + 0.3375 + 0.075 + 0.1.
  LOCO_CHECK_NEAR(s.gapReach(), 1.0875, 1e-12);
  LOCO_CHECK_NEAR(s.gapWaitSpeed(), 0.4 * c.walkSpeed, 1e-12);
  LOCO_CHECK_NEAR(s.jumpWidth(), 1.025, 1e-12);  // stopped: maxGapJump + tol
  s.setMotion(1, 5.0);  // fully running, 5 m/s
  LOCO_CHECK_NEAR(s.gapStretch, 1.35, 1e-12);
  LOCO_CHECK_NEAR(s.jumpWidth(), 1.525, 1e-12);  // maxGapJumpRun + tol
  // Foot measured on the mesh: the measured extent wins over the default.
  const FootExtent extent{0.4, 0.1};
  StairPlanner measured(d, c, kFootLength, &extent);
  LOCO_CHECK_NEAR(measured.heelBack(), 0.1, 1e-12);
  LOCO_CHECK_NEAR(measured.toeFront(), 0.4, 1e-12);
}

LOCO_TEST(stairs_flat_ground_noop) {
  StaticGroundDetector d(flatHeight);
  StairPlanner s(d, c, kFootLength);
  const Vec3 start(0, kAnkleHeight, -0.2);
  const Vec3 stance(0, kAnkleHeight, 0);
  const Vec3 landing(0, kAnkleHeight, 0.8);
  Vec3 out(9, 9, 9);
  const FootGroundState g = groundState(0, 0, 0.8);
  LOCO_CHECK(!s.planLanding(start, stance, 0, landing, g, kAnkleHeight, Vec3(0, 0, 1), nullptr, out));
  LOCO_CHECK(!s.active);
  LOCO_CHECK_NEAR(out.x, 9, 1e-12);  // untouched
  LOCO_CHECK_NEAR(s.groundHeight(Vec3(0, 0, 0.5), 0), 0, 1e-12);
  LOCO_CHECK_NEAR(s.slope(Vec3(0, 0, 0.5), Vec3(0, 0, 1)), 0, 1e-12);
  // No wall ahead on flat ground.
  LOCO_CHECK(s.wallAhead(Vec3(0, 0, 0), Vec3(0, 0, 1)) == kInf);
  LOCO_CHECK_NEAR(s.firmRun(0, 0, Vec3(0, 0, 1), 0, 2), 2, 1e-12);
  LOCO_CHECK(std::isnan(s.gapLine(0, 0, 0, 0.5, 0)));  // no gap to follow
  s.lookBeforeSetting(Vec3(0, 0, 0), 0, Vec3(0, 0, 1), 1);
  LOCO_CHECK(s.wallAhead(Vec3(0, 0, 0), Vec3(0, 0, 1)) == kInf);
}

LOCO_TEST(stairs_step_up_keeps_foot_on_lower_tread) {
  // Landing at z = 0.8, toes over the 0.18 step at z = 1: one tread per step,
  // so the foot stays whole on the lower tread, pulled back to where the toes
  // clear the riser (u = 0.8375 along the profile, z = 0.6375).
  StaticGroundDetector d(stepHeight);
  StairPlanner s(d, c, kFootLength);
  const Vec3 start(0, kAnkleHeight, -0.2);
  const Vec3 stance(0, kAnkleHeight, 0);
  const Vec3 landing(0, kAnkleHeight, 0.8);
  Vec3 out;
  const FootGroundState g = groundState(0, 0.18, 0.8);
  LOCO_CHECK(s.planLanding(start, stance, 0, landing, g, kAnkleHeight, Vec3(0, 0, 1), nullptr, out));
  LOCO_CHECK(s.active);
  LOCO_CHECK_NEAR(out.x, 0, 1e-12);
  LOCO_CHECK_NEAR(out.y, kAnkleHeight, 1e-9);  // still on the lower tread
  LOCO_CHECK_NEAR(out.z, 0.6375, 1e-3);
  // Whole foot on the tread: heel behind the ankle, toes short of the riser.
  LOCO_CHECK(out.z - s.heelBack() > 0);
  LOCO_CHECK(out.z + s.toeFront() < 1.0);
  // The root follows the line over the treads once blended in.
  LOCO_CHECK_NEAR(s.slope(Vec3(0, 0, 0.5), Vec3(0, 0, 1)), 0, 1e-12);  // blend 0
  s.update(0.15);
  LOCO_CHECK_NEAR(s.blend, 0.5, 1e-12);
  s.update(0.15);
  LOCO_CHECK_NEAR(s.blend, 1, 1e-12);
  LOCO_CHECK_NEAR(s.groundHeight(Vec3(0, 0, 0.5), 0), 0, 1e-9);  // flat tread
  const double high = s.groundHeight(Vec3(0, 0, 1.5), 0);
  LOCO_CHECK_NEAR(high, 0.18, 1e-9);  // on the step, following the line
  LOCO_CHECK(s.slope(Vec3(0, 0, 1.2), Vec3(0, 0, 1)) >= 0);
  // Drop fraction: the heel must pass the tread edge before dropping.
  LOCO_CHECK_NEAR(s.dropFraction(start, Vec3(0, kAnkleHeight, 1.5)), 1.3 / 1.7, 1e-3);
  s.reset();
  LOCO_CHECK(!s.active);
  LOCO_CHECK_NEAR(s.blend, 0, 1e-12);
}

LOCO_TEST(stairs_landing_on_upper_tread_unchanged) {
  // Landing at z = 1.5 is already whole on the upper tread: no change.
  StaticGroundDetector d(stepHeight);
  StairPlanner s(d, c, kFootLength);
  const Vec3 start(0, kAnkleHeight, -0.2);
  const Vec3 stance(0, kAnkleHeight, 0);
  const Vec3 landing(0, kAnkleHeight + 0.18, 1.5);
  Vec3 out(9, 9, 9);
  const FootGroundState g = groundState(0.18, 0.18, 1.5);
  LOCO_CHECK(!s.planLanding(start, stance, 0, landing, g, kAnkleHeight, Vec3(0, 0, 1), nullptr, out));
  LOCO_CHECK(s.active);  // the profile saw the edge
  LOCO_CHECK_NEAR(out.x, 9, 1e-12);  // untouched
  // Tread height: the upper tread is at 0.18.
  LOCO_CHECK_NEAR(s.groundHeight(Vec3(0, 0, 1.5), 0.18), 0.18, 1e-9);
}

LOCO_TEST(stairs_wall_riser_blocks) {
  // A 0.6 m riser is a wall: noted at the edge, braking distance from it.
  StaticGroundDetector d(wallHeight);
  StairPlanner s(d, c, kFootLength);
  s.noteLedge(Vec3(0, 0, 0.95), Vec3(0, 0, 1), 0);
  LOCO_CHECK_NEAR(s.wall.z, 1.0, 5e-3);
  // The normal is found again a foot-length to the side; near the sharp edge
  // the detector's central-difference normal tilts, so the bisection stops
  // ~1 cm short and the normal tilts by ~0.02 rad.
  LOCO_CHECK_NEAR(s.wallNormal.x, 0, 3e-2);
  LOCO_CHECK_NEAR(s.wallNormal.z, 1, 1e-2);
  LOCO_CHECK_NEAR(s.wallBeyond, 0.6, 1e-9);
  // 0.5 m before the edge, going at it: brakes 0.5 m out.
  LOCO_CHECK_NEAR(s.wallAhead(Vec3(0, 0, 0.5), Vec3(0, 0, 1)), 0.5, 1e-2);
  LOCO_CHECK_NEAR(s.wallAhead(Vec3(0, 0, 0.5), Vec3(0, 0, 1), 0.1), 0.4, 1e-2);
  // Past the edge, or going away from it: no wall.
  LOCO_CHECK(s.wallAhead(Vec3(0, 0, 1.5), Vec3(0, 0, 1)) == kInf);
  LOCO_CHECK(s.wallAhead(Vec3(0, 0, 0.5), Vec3(0, 0, -1)) == kInf);
  // Pushed back to clearance from the wall.
  Vec3 push;
  LOCO_CHECK_NEAR(s.wallPush(Vec3(0, 0, 0.85), 0.2, push), 0.05, 1e-2);
  LOCO_CHECK_NEAR(push.x, 0, 1e-2);  // same ~0.02 rad normal tilt as above
  LOCO_CHECK_NEAR(push.z, -0.05, 1e-2);
  // Firm ground runs out at the edge.
  LOCO_CHECK_NEAR(s.firmRun(0, 0, Vec3(0, 0, 1), 0, 2), 0.875, 1e-9);
  // Remembered across a reset? No: reset forgets the wall.
  s.reset();
  LOCO_CHECK(std::isnan(s.wall.x));
  LOCO_CHECK(s.wallAhead(Vec3(0, 0, 0.5), Vec3(0, 0, 1)) == kInf);
}
