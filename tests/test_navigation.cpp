// Port of the navigation paths: MoveToController (arrive ahead / behind /
// running / cancel / retarget), PathPlanner (straight line, round a collider
// and round a platform, unreachable target) and ProceduralHuman end to end
// (moveTo, followPath, moveTo round a collider).
// Uses the real test skeleton (tests/helpers/skeleton_loader.h + Mixamo
// mapping) and analytic ground (StaticGroundDetector for flat ground, a box
// ground for the platform tests).
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

#include "helpers/skeleton_loader.h"
#include "loco/config.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/navigation/move_to_controller.h"
#include "loco/navigation/path_planner.h"
#include "loco/procedural_human.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/presets/mixamo.h"
#include "loco/rig/rig_mapper.h"
#include "loco/terrain/colliders.h"
#include "loco/terrain/ground_detector.h"
#include "loco/terrain/static_ground_detector.h"
#include "test_harness.h"

using namespace loco;

namespace {

constexpr double kDt = 1.0 / 60.0;

// Ground with a flat base (y = 0) and one box platform: x in [3, 6.5],
// z in [-2, 4], top at y = 1.02 (higher than maxStepUp, deeper than
// maxStepDown). Normals are always up, as a raycast of the box top faces
// would give.
class BoxGround : public GroundDetector {
 public:
  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override {
    const double h = (origin.x >= 3 && origin.x <= 6.5 && origin.z >= -2 && origin.z <= 4) ? 1.02 : 0.0;
    const double dist = origin.y - h;
    if (dist > maxDistance) return false;
    out.point.set(origin.x, h, origin.z);
    out.normal.set(0, 1, 0);
    out.distance = dist;
    return true;
  }
};

// How far a point is inside the platform, in plan (> 0: inside).
double intoPlatform(const Vec3& p) { return std::min(std::min(p.x - 3, 6.5 - p.x), std::min(p.z + 2, 4 - p.z)); }

double horizontalDistance(const Vec3& a, const Vec3& b) {
  return std::hypot(a.x - b.x, a.z - b.z);
}

// A character on flat ground (y = 0), built from the real test skeleton.
// Keeps the model alive while the rig/character use it.
struct HumanFixture {
  std::unique_ptr<Node> model;
  StaticGroundDetector ground{[](double, double) { return 0.0; }};
  std::unique_ptr<ProceduralHuman> human;
  std::vector<std::string> problems;

  HumanFixture() {
    model = test::loadSkeleton();
    model->updateWorldMatrix(true, true);
    ProceduralHumanOptions opts;
    opts.model = model.get();
    opts.mapping = mixamoMapping;
    opts.ground = &ground;
    human = createProceduralHuman(opts, &problems);
  }

  // Steps until `done` or `seconds` elapse; returns the frames stepped.
  int stepUntil(double seconds, const std::function<bool()>& done) {
    int frames = 0;
    for (double t = 0; t < seconds; t += kDt) {
      human->update(kDt);
      ++frames;
      if (done()) break;
    }
    return frames;
  }
};

// Steps the character until it arrives (or the timeout) and checks the
// arrival: exactly one `arrive` event, close to the target, idle and still
// at the end, no moveTarget left.
void goTo(HumanFixture& f, const Vec3& target, double seconds, double tolerance = 0.1) {
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  int arrivals = 0;
  human.onArrive([&](const ArriveEvent&) { ++arrivals; });
  human.moveTo(target);
  f.stepUntil(seconds, [&]() { return !human.navigation.active; });
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(horizontalDistance(human.position(), target) < tolerance);
  LOCO_CHECK(human.moveTarget() == nullptr);
  // The gait settles to idle shortly after the arrival (up to ~2 s: the
  // feet take their closing steps); wait for it before asserting idle.
  f.stepUntil(2.0, [&]() { return human.gaitMode() == GaitMode::kIdle; });
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  // Stays put once idle.
  const Vec3 settled = human.position();
  f.stepUntil(1.0, []() { return false; });
  LOCO_CHECK_NEAR(human.position().x, settled.x, 0.05);
  LOCO_CHECK_NEAR(human.position().z, settled.z, 0.05);
  LOCO_CHECK_NEAR(human.speed(), 0.0, 0.05);
}

}  // namespace

LOCO_TEST(navigation_create) {
  HumanFixture f;
  LOCO_CHECK(f.problems.empty());
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  LOCO_CHECK(human.bodyScale > 0.5 && human.bodyScale < 1.5);
  LOCO_CHECK_FINITE(human.legLength);
  LOCO_CHECK(human.legLength > 0.5 && human.legLength < 1.2);
  LOCO_CHECK_NEAR(human.speed(), 0.0, 1e-9);
  LOCO_CHECK(human.moveTarget() == nullptr);
  LOCO_CHECK(!human.navigation.active);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  // Invalid options fail without a character.
  std::vector<std::string> problems;
  ProceduralHumanOptions bad;
  bad.model = f.model.get();
  bad.mapping = mixamoMapping;
  bad.ground = &f.ground;
  bad.preset = "no-such-style";
  LOCO_CHECK(createProceduralHuman(bad, &problems) == nullptr);
  LOCO_CHECK(!problems.empty());
  problems.clear();
  bad.preset.clear();
  bad.speedScale = "sideways";
  LOCO_CHECK(createProceduralHuman(bad, &problems) == nullptr);
  LOCO_CHECK(!problems.empty());
  problems.clear();
  bad.speedScale = "auto";
  bad.ground = nullptr;
  LOCO_CHECK(createProceduralHuman(bad, &problems) == nullptr);
  LOCO_CHECK(!problems.empty());
}

LOCO_TEST(navigation_set_config) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  const double scale = human.bodyScale;
  std::vector<std::string> problems;
  LOCO_CHECK(human.setConfig({{"walkSpeed", 1.0}}, &problems));
  LOCO_CHECK(problems.empty());
  // Speeds scale with bodyScale (geometric scaling, speedScale 'auto').
  LOCO_CHECK_NEAR(human.effectiveConfig.walkSpeed, 1.0 * scale, 1e-9);
  LOCO_CHECK_NEAR(human.config.walkSpeed, 1.0, 1e-9);
  LOCO_CHECK_NEAR(human.navigation.config.arriveRadius, human.effectiveConfig.arriveRadius, 1e-12);
  // Invalid changes apply nothing.
  LOCO_CHECK(!human.setConfig({{"walkSpeed", -3.0}}, &problems));
  LOCO_CHECK(!problems.empty());
  LOCO_CHECK_NEAR(human.config.walkSpeed, 1.0, 1e-9);
  // A preset resets the configuration to defaults + style.
  LOCO_CHECK(human.applyPreset("tired", {}, &problems));
  LOCO_CHECK_NEAR(human.config.walkSpeed, 0.8, 1e-9);
  LOCO_CHECK(!human.applyPreset("no-such-style", {}, &problems));
  LOCO_CHECK(!problems.empty());
  LOCO_CHECK_NEAR(human.config.walkSpeed, 0.8, 1e-9);
}

LOCO_TEST(navigation_move_to_ahead) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  const Vec3 start = f.human->position();
  const Vec3 forward = f.human->locomotion.body.state.forward;
  goTo(f, Vec3(start.x + forward.x * 4, 0, start.z + forward.z * 4), 8.0);
}

LOCO_TEST(navigation_move_to_behind) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  const Vec3 start = f.human->position();
  const Vec3 forward = f.human->locomotion.body.state.forward;
  // Behind: it pivots round and comes back.
  goTo(f, Vec3(start.x - forward.x * 3, 0, start.z - forward.z * 3), 10.0);
}

LOCO_TEST(navigation_move_to_side) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  const Vec3 start = f.human->position();
  const Vec3 forward = f.human->locomotion.body.state.forward;
  // To the side (left = +90° from forward, in plan).
  const Vec3 left(-forward.z, 0, forward.x);
  goTo(f, Vec3(start.x + left.x * 2, 0, start.z + left.z * 2), 7.0);
}

LOCO_TEST(navigation_move_to_run) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  const Vec3 start = human.position();
  const Vec3 forward = human.locomotion.body.state.forward;
  const Vec3 target(start.x + forward.x * 8, 0, start.z + forward.z * 8);
  int arrivals = 0;
  human.onArrive([&](const ArriveEvent&) { ++arrivals; });
  human.moveTo(target, MoveToOptions{true, true});
  LOCO_CHECK(human.navigation.run);
  f.stepUntil(8.0, [&]() { return !human.navigation.active; });
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(horizontalDistance(human.position(), target) < 0.1);
  f.stepUntil(2.0, [&]() { return human.gaitMode() == GaitMode::kIdle; });
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
}

LOCO_TEST(navigation_move_to_retarget_and_cancel) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  const Vec3 start = human.position();
  const Vec3 forward = human.locomotion.body.state.forward;
  int arrivals = 0;
  human.onArrive([&](const ArriveEvent&) { ++arrivals; });
  const Vec3 first(start.x + forward.x * 6, 0, start.z + forward.z * 6);
  const Vec3 second(start.x - forward.z * 3, 0, start.z + forward.x * 3);
  human.moveTo(first);
  f.stepUntil(2.5, []() { return false; });
  LOCO_CHECK(arrivals == 0);
  human.moveTo(second);
  f.stepUntil(6.0, [&]() { return !human.navigation.active; });
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(horizontalDistance(human.position(), second) < 0.1);

  // Manual control cancels the moveTo, without an arrival.
  const Vec3 third(start.x + forward.x * 5, 0, start.z + forward.z * 5);
  human.moveTo(third);
  f.stepUntil(1.0, []() { return false; });
  human.setTargetSpeed(0);  // manual control: cancels
  f.stepUntil(4.0, []() { return false; });
  LOCO_CHECK(human.moveTarget() == nullptr);
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
}

LOCO_TEST(navigation_follow_path) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  const Vec3 start = human.position();
  const Vec3 forward = human.locomotion.body.state.forward;
  const Vec3 left(-forward.z, 0, forward.x);
  const std::vector<Vec3> points = {
      Vec3(start.x + forward.x * 3, 0, start.z + forward.z * 3),
      Vec3(start.x + forward.x * 4 + left.x * 3, 0, start.z + forward.z * 4 + left.z * 3),
      Vec3(start.x + forward.x * 7 + left.x * 3, 0, start.z + forward.z * 7 + left.z * 3),
  };
  int arrivals = 0;
  human.onArrive([&](const ArriveEvent&) { ++arrivals; });
  human.followPath(points);
  // It follows the given points (movePath is the route, last point the
  // destination).
  std::optional<std::vector<Vec3>> route = human.movePath();
  LOCO_CHECK(route.has_value());
  LOCO_CHECK(route && route->size() == 3);
  double worst = 0;
  f.stepUntil(12.0, [&]() {
    // Close to the polyline: less than half a metre from it.
    const Vec3& p = human.position();
    double d = std::numeric_limits<double>::infinity();
    Vec3 a = start;
    for (const Vec3& b : points) {
      const Vec3 ab = b - a;
      const double ab2 = ab.x * ab.x + ab.z * ab.z;
      double t = ab2 > 0 ? ((p.x - a.x) * ab.x + (p.z - a.z) * ab.z) / ab2 : 0;
      t = std::min(std::max(t, 0.0), 1.0);
      const Vec3 closest(a.x + ab.x * t, 0, a.z + ab.z * t);
      d = std::min(d, horizontalDistance(p, closest));
      a = b;
    }
    worst = std::max(worst, d);
    return !human.navigation.active;
  });
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(horizontalDistance(human.position(), points[2]) < 0.1);
  LOCO_CHECK(worst < 0.5);
}

LOCO_TEST(navigation_planner_straight_line) {
  StaticGroundDetector ground([](double, double) { return 0.0; });
  PathPlanner planner(
      ground, []() -> const LocomotionConfig& { return defaultLocomotionConfig(); }, []() { return 0.3; });
  std::vector<Vec3> out;
  std::vector<bool> narrow;
  LOCO_CHECK(planner.plan(Vec3(0, 0, 0), Vec3(0, 0, -4), out, narrow));
  LOCO_CHECK(out.size() == 1);
  LOCO_CHECK(narrow.size() == 1 && !narrow[0]);
  LOCO_CHECK_NEAR(out[0].x, 0.0, 1e-9);
  LOCO_CHECK_NEAR(out[0].z, -4.0, 1e-9);
  LOCO_CHECK_NEAR(out[0].y, 0.0, 1e-9);
  LOCO_CHECK(planner.raycasts > 0);
}

LOCO_TEST(navigation_planner_around_cylinder) {
  StaticGroundDetector ground([](double, double) { return 0.0; });
  Colliders colliders(std::vector<Collider>{
      ColliderCylinder{Vec3(0, 0, -2), 0.5, std::nullopt},
  });
  PathPlanner planner(
      ground, []() -> const LocomotionConfig& { return defaultLocomotionConfig(); }, []() { return 0.3; },
      [&]() -> Colliders* { return &colliders; }, []() { return 1.8; });
  std::vector<Vec3> out;
  std::vector<bool> narrow;
  LOCO_CHECK(planner.plan(Vec3(0, 0, 0), Vec3(0, 0, -4), out, narrow));
  LOCO_CHECK(out.size() > 1);
  LOCO_CHECK(narrow.size() == out.size());
  // Every point stays out of the cylinder, and the last one is the target.
  for (const Vec3& p : out) {
    LOCO_CHECK(horizontalDistance(p, Vec3(0, 0, -2)) > 0.5);
    LOCO_CHECK_FINITE(p.x);
    LOCO_CHECK_FINITE(p.y);
    LOCO_CHECK_FINITE(p.z);
  }
  LOCO_CHECK(horizontalDistance(out.back(), Vec3(0, 0, -4)) < 0.2);
  LOCO_CHECK_NEAR(out.back().y, 0.0, 0.05);
}

LOCO_TEST(navigation_planner_around_platform) {
  BoxGround ground;
  PathPlanner planner(
      ground, []() -> const LocomotionConfig& { return defaultLocomotionConfig(); }, []() { return 0.3; });
  std::vector<Vec3> out;
  std::vector<bool> narrow;
  const Vec3 target(8.5, 0, 1);
  LOCO_CHECK(planner.plan(Vec3(1, 0, 1), target, out, narrow));
  LOCO_CHECK(out.size() > 2);
  LOCO_CHECK(narrow.size() == out.size());
  for (const Vec3& p : out) LOCO_CHECK(intoPlatform(p) <= 0.05);
  LOCO_CHECK(horizontalDistance(out.back(), target) < 0.2);
  LOCO_CHECK_NEAR(out.back().y, 0.0, 0.05);
}

LOCO_TEST(navigation_planner_unreachable_platform_top) {
  BoxGround ground;
  PathPlanner planner(
      ground, []() -> const LocomotionConfig& { return defaultLocomotionConfig(); }, []() { return 0.3; });
  std::vector<Vec3> out;
  std::vector<bool> narrow;
  const Vec3 target(4.5, 1.02, 0);
  // No stairs: it goes to the reachable point closest to it, on the ground.
  LOCO_CHECK(planner.plan(Vec3(0, 0, 0), target, out, narrow));
  LOCO_CHECK(!out.empty());
  LOCO_CHECK_NEAR(out.back().y, 0.0, 0.05);
  LOCO_CHECK(horizontalDistance(out.back(), target) > 1.0);
  LOCO_CHECK(intoPlatform(out.back()) <= 0.05);
}

LOCO_TEST(navigation_human_around_cylinder) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  const Vec3 start = human.position();
  const Vec3 forward = human.locomotion.body.state.forward;
  const Vec3 target(start.x + forward.x * 4, 0, start.z + forward.z * 4);
  // A cylinder on the straight line, two metres ahead: the route must go
  // round it.
  const std::vector<Collider> colliders{ColliderCylinder{
      Vec3(start.x + forward.x * 2, 0, start.z + forward.z * 2), 0.5, std::nullopt}};
  human.setColliders(&colliders);
  human.moveTo(target);
  std::optional<std::vector<Vec3>> route = human.movePath();
  LOCO_CHECK(route.has_value());
  LOCO_CHECK(route && route->size() > 1);
  int arrivals = 0;
  human.onArrive([&](const ArriveEvent&) { ++arrivals; });
  f.stepUntil(14.0, [&]() { return !human.navigation.active; });
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(horizontalDistance(human.position(), target) < 0.1);
  f.stepUntil(2.0, [&]() { return human.gaitMode() == GaitMode::kIdle; });
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
}

LOCO_TEST(navigation_shift_origin) {
  HumanFixture f;
  LOCO_CHECK(f.human != nullptr);
  if (!f.human) return;
  ProceduralHuman& human = *f.human;
  const Vec3 start = human.position();
  const Vec3 forward = human.locomotion.body.state.forward;
  const Vec3 target(start.x + forward.x * 4, 0, start.z + forward.z * 4);
  human.moveTo(target);
  LOCO_CHECK(human.moveTarget() != nullptr);
  const Vec3 offset(2, 0, -1);
  human.shiftOrigin(offset);
  LOCO_CHECK(human.moveTarget() != nullptr);
  LOCO_CHECK_NEAR(human.moveTarget()->x, target.x + offset.x, 1e-9);
  LOCO_CHECK_NEAR(human.moveTarget()->z, target.z + offset.z, 1e-9);
  LOCO_CHECK_NEAR(human.position().x, start.x + offset.x, 1e-9);
  LOCO_CHECK_NEAR(human.position().z, start.z + offset.z, 1e-9);
}
