// Tests for FootRoll, FootstepPlanner and FootPlacement.
// Ground detectors are minimal analytic implementations written here in the
// test file (a flat plane, slopes, a step, a bump, a deep floor, no ground);
// the library code is never modified for the tests.
#include <cmath>
#include <functional>
#include <memory>
#include <utility>

#include "loco/locomotion/foot_roll.h"
#include "loco/locomotion/foot_target.h"
#include "loco/locomotion/footstep_planner.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/foot_placement.h"
#include "loco/terrain/ground_detector.h"
#include "test_harness.h"

using namespace loco;

namespace {

void checkVecNear(const Vec3& actual, const Vec3& expected, double tol) {
  LOCO_CHECK_NEAR(actual.x, expected.x, tol);
  LOCO_CHECK_NEAR(actual.y, expected.y, tol);
  LOCO_CHECK_NEAR(actual.z, expected.z, tol);
}

// --- Ground detectors (test-only) ---------------------------------------

class FlatGround : public GroundDetector {
 public:
  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override {
    const double distance = origin.y;  // ground y = 0
    if (distance > maxDistance) return false;
    out.point.set(origin.x, 0, origin.z);
    out.normal.set(0, 1, 0);
    out.distance = distance;
    return true;
  }
};

class NoGround : public GroundDetector {
 public:
  bool castDown(const Vec3&, double, GroundHit&) override { return false; }
};

// Analytic heightfield with an analytic normal.
class HeightGround : public GroundDetector {
 public:
  HeightGround(std::function<double(double, double)> h, std::function<Vec3(double, double)> n)
      : h_(std::move(h)), n_(std::move(n)) {}
  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override {
    const double gy = h_(origin.x, origin.z);
    const double distance = origin.y - gy;
    if (distance > maxDistance) return false;
    out.point.set(origin.x, gy, origin.z);
    out.normal = n_(origin.x, origin.z);
    out.distance = distance;
    return true;
  }

 private:
  std::function<double(double, double)> h_;
  std::function<Vec3(double, double)> n_;
};

// Piecewise-flat ground: a step up at z >= 0.06 and (optionally) a bump at
// z <= -0.01; normal is up everywhere.
class StepGround : public GroundDetector {
 public:
  StepGround(double stepHeight, double bumpHeight) : step_(stepHeight), bump_(bumpHeight) {}
  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override {
    double gy = 0;
    if (origin.z >= 0.06) gy = step_;
    else if (origin.z <= -0.01) gy = bump_;
    const double distance = origin.y - gy;
    if (distance > maxDistance) return false;
    out.point.set(origin.x, gy, origin.z);
    out.normal.set(0, 1, 0);
    out.distance = distance;
    return true;
  }

 private:
  double step_, bump_;
};

// --- Synthetic rig -------------------------------------------------------
// Character root at the origin, hips at y=0.9, ankles at y=0.08, toes at
// y=0.02, z=+0.12 ahead of the ankle. All rotations identity.

LegBones addLeg(Node* hips, double x, bool withToe) {
  auto thigh = std::make_unique<Node>("UpLeg");
  thigh->position.set(x, 0, 0);
  auto shin = std::make_unique<Node>("Leg");
  shin->position.set(0, -0.45, 0);
  auto foot = std::make_unique<Node>("Foot");
  foot->position.set(0, -0.37, 0);
  LegBones leg;
  leg.thigh = thigh.get();
  leg.shin = shin.get();
  leg.foot = foot.get();
  if (withToe) {
    auto toeBone = std::make_unique<Node>("ToeBase");
    toeBone->position.set(0, -0.06, 0.12);
    leg.toe = toeBone.get();
    foot->add(std::move(toeBone));
  }
  shin->add(std::move(foot));
  thigh->add(std::move(shin));
  hips->add(std::move(thigh));
  return leg;
}

struct SimpleRig {
  std::unique_ptr<Node> root;
  Node* hips = nullptr;
  HumanRig rig;
};

SimpleRig buildSimpleRig(bool withToe = true) {
  SimpleRig s;
  s.root = std::make_unique<Node>("Root");
  auto hips = std::make_unique<Node>("Hips");
  hips->position.set(0, 0.9, 0);
  s.hips = hips.get();
  s.rig.left = addLeg(s.hips, -0.09, withToe);
  s.rig.right = addLeg(s.hips, 0.09, withToe);
  s.rig.hips = s.hips;
  s.rig.root = s.root.get();
  s.root->add(std::move(hips));
  s.root->updateWorldMatrix(true, true);
  return s;
}

struct PlannerFixture {
  SimpleRig rig;
  FlatGround ground;
  FootPlacement leftPl;
  FootPlacement rightPl;
  LocomotionConfig config;
  FootstepPlanner planner;
  PlannerFixture()
      : rig(buildSimpleRig()),
        leftPl(&ground, rig.root.get(), rig.rig.left),
        rightPl(&ground, rig.root.get(), rig.rig.right),
        planner(rig.rig, {&leftPl, &rightPl}, config, Vec3(0, 0, 1)) {}
};

}  // namespace

// --- FootRoll -------------------------------------------------------------

LOCO_TEST(foot_roll_calibration_with_toe) {
  SimpleRig sr = buildSimpleRig();
  FootRoll roll(sr.rig.left, sr.root.get());
  checkVecNear(roll.heelLocal, Vec3(0, -0.08, 0), 1e-12);
  checkVecNear(roll.toeLocal, Vec3(0, -0.08, 0.12), 1e-12);
  checkVecNear(roll.axisLocal, Vec3(1, 0, 0), 1e-12);
  checkVecNear(roll.ballLocal, Vec3(0, -0.06, 0.12), 1e-12);
}

LOCO_TEST(foot_roll_calibration_without_toe) {
  SimpleRig sr = buildSimpleRig(false);
  FootRoll roll(sr.rig.left, sr.root.get());
  checkVecNear(roll.heelLocal, Vec3(0, -0.08, 0), 1e-12);
  // No toe bone: the toe contact point is 15 cm ahead, in the foot's -Z.
  checkVecNear(roll.toeLocal, Vec3(0, -0.08, -0.15), 1e-12);
  checkVecNear(roll.axisLocal, Vec3(-1, 0, 0), 1e-12);
  checkVecNear(roll.ballLocal, roll.toeLocal, 0);
  roll.bendToe(0.2);  // no toe bone: no-op
  LOCO_CHECK(sr.rig.left.foot->quaternion == Quat());
}

LOCO_TEST(foot_roll_roll_about_heel_keeps_heel_fixed) {
  SimpleRig sr = buildSimpleRig();
  FootRoll roll(sr.rig.left, sr.root.get());
  Vec3 pos(-0.09, 0.08, 0);
  Quat rot;
  roll.roll(pos, rot, RollAbout::kHeel, 0.3);
  LOCO_CHECK_NEAR(pos.x, -0.09, 1e-12);
  LOCO_CHECK_NEAR(pos.y, 0.08 * std::cos(0.3), 1e-12);
  LOCO_CHECK_NEAR(pos.z, 0.08 * std::sin(0.3), 1e-12);
  LOCO_CHECK_NEAR(rot.angleTo(Quat()), 0.3, 1e-12);
  // The heel contact point stays fixed.
  Vec3 heel = pos + roll.heelLocal.clone().applyQuaternion(rot);
  LOCO_CHECK(heel.distanceTo(Vec3(-0.09, 0, 0)) < 1e-12);
  // Zero angle is a no-op.
  Vec3 pos2(-0.09, 0.08, 0);
  Quat rot2;
  roll.roll(pos2, rot2, RollAbout::kHeel, 0);
  LOCO_CHECK(pos2 == Vec3(-0.09, 0.08, 0));
  LOCO_CHECK(rot2 == Quat());
}

LOCO_TEST(foot_roll_roll_about_toe_and_bend_toe) {
  SimpleRig sr = buildSimpleRig();
  FootRoll roll(sr.rig.left, sr.root.get());
  Vec3 pos(-0.09, 0.08, 0);
  Quat rot;
  roll.roll(pos, rot, RollAbout::kToe, 0.25);
  // The ball (toe joint) stays fixed.
  Vec3 ball = pos + roll.ballLocal.clone().applyQuaternion(rot);
  LOCO_CHECK(ball.distanceTo(Vec3(-0.09, 0.02, 0.12)) < 1e-12);
  LOCO_CHECK_NEAR(rot.angleTo(Quat()), 0.25, 1e-12);
  // bendToe rotates the toe bone about the lateral axis, opposite to the roll.
  roll.bendToe(0.2);
  Quat expected;
  expected.setFromAxisAngle(Vec3(1, 0, 0), -0.2);
  LOCO_CHECK(sr.rig.left.toe->quaternion.angleTo(expected) < 1e-12);
}

// --- FootPlacement --------------------------------------------------------

LOCO_TEST(foot_placement_flat_ground) {
  SimpleRig sr = buildSimpleRig();
  FlatGround ground;
  FootPlacement pl(&ground, sr.root.get(), sr.rig.left);
  LOCO_CHECK_NEAR(pl.ankleHeight, 0.08, 1e-12);
  Vec3 rest;
  pl.restAnklePosition(rest);
  checkVecNear(rest, Vec3(-0.09, 0.08, 0), 1e-12);
  const FootGroundState& state = pl.update(Vec3(-0.09, 0.08, 0));
  LOCO_CHECK(state.grounded);
  LOCO_CHECK(state.toeGrounded);
  LOCO_CHECK(!state.usedToe);
  checkVecNear(state.rayOrigin, Vec3(-0.09, 0.58, 0), 1e-12);
  LOCO_CHECK_NEAR(state.rayEnd.y, -0.52, 1e-12);
  checkVecNear(state.hit.point, Vec3(-0.09, 0, 0), 1e-12);
  checkVecNear(state.hit.normal, Vec3(0, 1, 0), 1e-12);
  LOCO_CHECK_NEAR(state.hit.distance, 0.58, 1e-12);
  checkVecNear(state.ankleTarget, Vec3(-0.09, 0.08, 0), 1e-12);
  LOCO_CHECK(state.footRotation.angleTo(Quat()) < 1e-12);
}

LOCO_TEST(foot_placement_slope_tilts_foot) {
  SimpleRig sr = buildSimpleRig();
  HeightGround slope([](double x, double) { return 0.1 * x; },
                     [](double, double) { return Vec3(-0.1, 1, 0).normalize(); });
  FootPlacement pl(&slope, sr.root.get(), sr.rig.left);
  const FootGroundState& state = pl.update(Vec3(0.5, 0.08, 0));
  LOCO_CHECK(state.grounded);
  LOCO_CHECK(!state.usedToe);  // the toes stay on the same plane as the heel
  Vec3 n(-0.1, 1, 0);
  n.normalize();
  checkVecNear(state.hit.point, Vec3(0.5, 0.05, 0), 1e-12);
  checkVecNear(state.ankleTarget, state.hit.point + n * 0.08, 1e-12);
  // The foot's up ends up along the ground normal.
  Vec3 up = Vec3(0, 1, 0).applyQuaternion(state.footRotation);
  LOCO_CHECK(up.distanceTo(n) < 1e-12);
}

LOCO_TEST(foot_placement_toe_step_tilts_about_heel_toe_line) {
  SimpleRig sr = buildSimpleRig();
  StepGround step(0.05, 0.0);
  FootPlacement pl(&step, sr.root.get(), sr.rig.left);
  const FootGroundState& state = pl.update(Vec3(-0.09, 0.08, 0));
  LOCO_CHECK(state.grounded);
  LOCO_CHECK(state.toeGrounded);
  LOCO_CHECK(state.usedToe);
  LOCO_CHECK_NEAR(state.toeHit.point.y, 0.05, 1e-12);
  // Expected foot normal: mean of the heel/toe normals, made perpendicular to
  // the heel→toes line and normalized (same construction as the implementation).
  const double soleLen = std::sqrt(0.05 * 0.05 + 0.12 * 0.12);
  const double sy = 0.05 / soleLen;
  Vec3 n(0, 1 - sy * sy, -(0.12 / soleLen) * sy);
  n.normalize();
  // The tilted ankle moved off the heel's ray, so the ankle probe fires too:
  // the flat ground sticks out of the sole plane there and lifts the foot.
  const double dz = 0.08 * n.z;
  const double lift = 0.08 * n.z * n.z / n.y;
  Vec3 expectedAnkle = state.hit.point + n * 0.08;
  expectedAnkle.y += lift;
  LOCO_CHECK(lift > 0.01);
  checkVecNear(state.ankleTarget, expectedAnkle, 1e-9);
  LOCO_CHECK_NEAR(state.ankleTarget.z, dz, 1e-9);
  Vec3 up = Vec3(0, 1, 0).applyQuaternion(state.footRotation);
  LOCO_CHECK(up.distanceTo(n) < 1e-9);
}

LOCO_TEST(foot_placement_toe_lower_than_heel_stays_flat) {
  SimpleRig sr = buildSimpleRig();
  StepGround stepDown(-0.1, 0.0);
  FootPlacement pl(&stepDown, sr.root.get(), sr.rig.left);
  const FootGroundState& state = pl.update(Vec3(-0.09, 0.08, 0));
  LOCO_CHECK(state.grounded);
  LOCO_CHECK(state.toeGrounded);
  LOCO_CHECK(!state.usedToe);  // edge of a step: the toes stay in the air
  LOCO_CHECK_NEAR(state.ankleTarget.y, 0.08, 1e-12);
  LOCO_CHECK(state.footRotation.angleTo(Quat()) < 1e-12);
}

LOCO_TEST(foot_placement_no_ground_keeps_desired) {
  SimpleRig sr = buildSimpleRig();
  NoGround ground;
  FootPlacement pl(&ground, sr.root.get(), sr.rig.left);
  const Vec3 desired(-0.09, 0.5, 0.2);
  const FootGroundState& state = pl.update(desired);
  LOCO_CHECK(!state.grounded);
  LOCO_CHECK(!state.toeGrounded);
  checkVecNear(state.ankleTarget, desired, 0);
  LOCO_CHECK(state.footRotation.angleTo(Quat()) < 1e-12);
}

LOCO_TEST(foot_placement_yaw_offset_rotates_foot) {
  SimpleRig sr = buildSimpleRig();
  FlatGround ground;
  FootPlacement pl(&ground, sr.root.get(), sr.rig.left);
  const FootGroundState& state = pl.update(Vec3(-0.09, 0.08, 0), kPi / 2);
  checkVecNear(state.ankleTarget, Vec3(-0.09, 0.08, 0), 1e-12);
  Quat expected;
  expected.setFromAxisAngle(Vec3(0, 1, 0), kPi / 2);
  LOCO_CHECK(state.footRotation.angleTo(expected) < 1e-12);
}

LOCO_TEST(foot_placement_max_tilt_clamped) {
  SimpleRig sr = buildSimpleRig();
  HeightGround steep([](double x, double) { return x; },
                     [](double, double) { return Vec3(-1, 1, 0).normalize(); });
  FootPlacement pl(&steep, sr.root.get(), sr.rig.left);
  const FootGroundState& state = pl.update(Vec3(0.3, 0.08, 0));
  LOCO_CHECK(state.grounded);
  // A 45° slope is clamped to the 35° maximum tilt.
  Vec3 up = Vec3(0, 1, 0).applyQuaternion(state.footRotation);
  LOCO_CHECK_NEAR(up.angleTo(Vec3(0, 1, 0)), 35.0 * kPi / 180.0, 1e-9);
  LOCO_CHECK_NEAR(up.z, 0, 1e-9);
  LOCO_CHECK(up.x < 0);
}

LOCO_TEST(foot_placement_extra_depth_finds_low_ground) {
  SimpleRig sr = buildSimpleRig();
  HeightGround deep([](double, double) { return -2.0; },
                    [](double, double) { return Vec3(0, 1, 0); });
  FootPlacement pl(&deep, sr.root.get(), sr.rig.left);
  const Vec3 desired(-0.09, 0.08, 0);
  LOCO_CHECK(!pl.update(desired, 0, 0).grounded);
  const FootGroundState& state = pl.update(desired, 0, 2.5);
  LOCO_CHECK(state.grounded);
  LOCO_CHECK_NEAR(state.ankleTarget.y, -2.0 + 0.08, 1e-12);
}

LOCO_TEST(foot_placement_ankle_probe_lifts_on_bump) {
  SimpleRig sr = buildSimpleRig();
  // Step under the toes (0.05) plus a bump under where the tilted ankle lands (0.02).
  StepGround bump(0.05, 0.02);
  FootPlacement pl(&bump, sr.root.get(), sr.rig.left);
  const FootGroundState& state = pl.update(Vec3(-0.09, 0.08, 0));
  LOCO_CHECK(state.usedToe);
  const double soleLen = std::sqrt(0.05 * 0.05 + 0.12 * 0.12);
  const double sy = 0.05 / soleLen;
  Vec3 n(0, 1 - sy * sy, -(0.12 / soleLen) * sy);
  n.normalize();
  // Ankle above the heel, then lifted by how far the bump sticks out of the sole plane.
  const double dz = 0.08 * n.z;
  const double soleY = -(n.z * dz) / n.y;  // sole plane through the heel (y=0)
  const double lift = std::max(0.0, 0.02 - soleY);
  LOCO_CHECK_NEAR(state.ankleTarget.x, -0.09, 1e-9);
  LOCO_CHECK_NEAR(state.ankleTarget.y, 0.08 * n.y + lift, 1e-9);
  LOCO_CHECK_NEAR(state.ankleTarget.z, dz, 1e-9);
  LOCO_CHECK(lift > 0.02);  // the probe actually lifted the foot
}

LOCO_TEST(foot_placement_without_toe) {
  SimpleRig sr = buildSimpleRig(false);
  FlatGround ground;
  FootPlacement pl(&ground, sr.root.get(), sr.rig.left);
  const FootGroundState& state = pl.update(Vec3(-0.09, 0.08, 0));
  LOCO_CHECK(state.grounded);
  LOCO_CHECK(!state.toeGrounded);
  LOCO_CHECK(!state.usedToe);
  checkVecNear(state.ankleTarget, Vec3(-0.09, 0.08, 0), 1e-12);
}

// --- FootstepPlanner --------------------------------------------------------

LOCO_TEST(footstep_planner_home_position) {
  PlannerFixture f;
  Vec3 homeL, homeR;
  f.planner.homePosition(Side::kLeft, homeL);
  f.planner.homePosition(Side::kRight, homeR);
  // Hip width 0.18 m → neutral width 0.8 · 0.18 = 0.144 m; ankleBack 0.03 m.
  checkVecNear(homeL, Vec3(-0.072, 0.08, -0.03), 1e-9);
  checkVecNear(homeR, Vec3(0.072, 0.08, -0.03), 1e-9);
  LOCO_CHECK_NEAR(f.planner.standHeight(), 0, 0);
  LOCO_CHECK_NEAR(f.planner.naturalStepWidth(), 0.144, 1e-12);
}

LOCO_TEST(footstep_planner_plan_landing_flat) {
  PlannerFixture f;
  Vec3 pos;
  Quat rot;
  f.planner.planLanding(Side::kLeft, Vec3(0, 0, 0), Vec3(0, 0, 0), 0, pos, rot);
  checkVecNear(pos, Vec3(-0.072, 0.08, -0.03), 1e-9);
  LOCO_CHECK(rot.angleTo(Quat()) < 1e-12);
  LOCO_CHECK(f.planner.landingGrounded[sideIndex(Side::kLeft)]);
}

LOCO_TEST(footstep_planner_plan_landing_displacement_lead_yaw) {
  PlannerFixture f;
  Vec3 pos;
  Quat rot;
  f.planner.planLanding(Side::kLeft, Vec3(0.2, 0, 0.1), Vec3(0, 0, 1), 0.3, pos, rot);
  checkVecNear(pos, Vec3(0.128, 0.08, 0.37), 1e-9);
  LOCO_CHECK(rot.angleTo(Quat()) < 1e-12);
  // A 90° expected turn rotates the neutral position about the root, and the
  // foot yaw follows the turn by default.
  f.planner.planLanding(Side::kLeft, Vec3(0, 0, 0), Vec3(0, 0, 0), 0, pos, rot, kPi / 2);
  checkVecNear(pos, Vec3(-0.03, 0.08, 0.072), 1e-9);
  Quat expectedYaw;
  expectedYaw.setFromAxisAngle(Vec3(0, 1, 0), kPi / 2);
  LOCO_CHECK(rot.angleTo(expectedYaw) < 1e-12);
}

LOCO_TEST(footstep_planner_place_landing_deep) {
  SimpleRig sr = buildSimpleRig();
  HeightGround deep([](double, double) { return -2.0; },
                    [](double, double) { return Vec3(0, 1, 0); });
  FootPlacement leftPl(&deep, sr.root.get(), sr.rig.left);
  FootPlacement rightPl(&deep, sr.root.get(), sr.rig.right);
  LocomotionConfig config;
  FootstepPlanner planner(sr.rig, {&leftPl, &rightPl}, config, Vec3(0, 0, 1));
  Vec3 pos;
  Quat rot;
  const Vec3 desired(-0.072, 0.08, -0.03);
  planner.placeLanding(Side::kLeft, desired, 0, pos, rot);
  LOCO_CHECK(planner.landingGrounded[sideIndex(Side::kLeft)]);
  LOCO_CHECK_NEAR(pos.y, -2.0 + 0.08, 1e-9);
  // Without deepLanding the low ground is not found.
  planner.deepLanding = false;
  planner.placeLanding(Side::kLeft, desired, 0, pos, rot);
  LOCO_CHECK(!planner.landingGrounded[sideIndex(Side::kLeft)]);
  checkVecNear(pos, desired, 0);
}

LOCO_TEST(footstep_planner_place_landing_no_ground) {
  SimpleRig sr = buildSimpleRig();
  NoGround ground;
  FootPlacement leftPl(&ground, sr.root.get(), sr.rig.left);
  FootPlacement rightPl(&ground, sr.root.get(), sr.rig.right);
  LocomotionConfig config;
  FootstepPlanner planner(sr.rig, {&leftPl, &rightPl}, config, Vec3(0, 0, 1));
  Vec3 pos;
  Quat rot;
  const Vec3 desired(-0.072, 0.08, -0.03);
  planner.placeLanding(Side::kLeft, desired, 0, pos, rot);
  LOCO_CHECK(!planner.landingGrounded[sideIndex(Side::kLeft)]);
  checkVecNear(pos, desired, 0);
}

LOCO_TEST(footstep_planner_settle_and_home_error) {
  PlannerFixture f;
  Vec3 home;
  f.planner.homePosition(Side::kLeft, home);
  FootTarget foot = createFootTarget(Side::kLeft);
  foot.planted = home;
  foot.plantedRotation.identity();
  foot.position = home;
  LOCO_CHECK_NEAR(f.planner.homeError(foot), 0, 1e-12);
  Vec3 offset;
  SettleErrorResult se = f.planner.settleError(foot, offset);
  LOCO_CHECK_NEAR(se.distance, 0, 1e-9);
  LOCO_CHECK_NEAR(se.angle, 0, 1e-9);
  foot.position.x += 0.1;
  LOCO_CHECK_NEAR(f.planner.homeError(foot), 0.1, 1e-9);
  SettleErrorResult se2 = f.planner.settleError(foot, offset, [](Vec3& target, Quat&) { target.x += 0.05; });
  LOCO_CHECK_NEAR(se2.distance, 0.05, 1e-9);
}

LOCO_TEST(footstep_planner_width_override_and_shift) {
  PlannerFixture f;
  f.planner.widthOverride = 0.1;
  f.planner.syncStepWidth();
  Vec3 homeL, homeR;
  f.planner.homePosition(Side::kLeft, homeL);
  f.planner.homePosition(Side::kRight, homeR);
  LOCO_CHECK_NEAR(homeL.x, -0.05, 1e-9);
  LOCO_CHECK_NEAR(homeR.x, 0.05, 1e-9);
  f.planner.landingShift.set(0.05, 0, 0);
  Vec3 pos;
  Quat rot;
  f.planner.planLanding(Side::kLeft, Vec3(0, 0, 0), Vec3(0, 0, 0), 0, pos, rot);
  LOCO_CHECK_NEAR(pos.x, 0.0, 1e-9);
}

LOCO_TEST(footstep_planner_config_step_width) {
  SimpleRig sr = buildSimpleRig();
  FlatGround ground;
  FootPlacement leftPl(&ground, sr.root.get(), sr.rig.left);
  FootPlacement rightPl(&ground, sr.root.get(), sr.rig.right);
  LocomotionConfig config;
  config.stepWidth = 0.25;
  FootstepPlanner planner(sr.rig, {&leftPl, &rightPl}, config, Vec3(0, 0, 1));
  LOCO_CHECK_NEAR(planner.naturalStepWidth(), 0.25, 0);
  Vec3 homeL;
  planner.homePosition(Side::kLeft, homeL);
  LOCO_CHECK_NEAR(homeL.x, -0.125, 1e-9);
  LOCO_CHECK_NEAR(homeL.z, -0.03, 1e-9);
}
