// Port of the LocomotionController main paths: construction/reset, update
// driving the gait forward, speed/turn response, crouch, ground following.
// Uses the real test skeleton (tests/helpers/skeleton_loader.h + Mixamo
// mapping) and an analytic flat/sloped ground (StaticGroundDetector).
#include <array>
#include <cmath>
#include <memory>

#include "helpers/skeleton_loader.h"
#include "loco/config.h"
#include "loco/locomotion/locomotion_controller.h"
#include "loco/math.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/presets/mixamo.h"
#include "loco/rig/rig_mapper.h"
#include "loco/terrain/static_ground_detector.h"
#include "test_harness.h"

using namespace loco;

namespace {

constexpr double kDt = 1.0 / 60.0;
constexpr double kDeg = kPi / 180.0;
constexpr std::array<Side, 2> kTestSides{{Side::kLeft, Side::kRight}};

// A controller on flat ground (y = 0), built from the real test skeleton.
// Keeps the model alive while the rig/controller use it.
struct FlatFixture {
  std::unique_ptr<Node> model;
  HumanRig rig;
  Vec3 forward;
  StaticGroundDetector ground{[](double, double) { return 0.0; }};
  std::unique_ptr<LocomotionController> loco;

  FlatFixture() {
    model = test::loadSkeleton();
    model->updateWorldMatrix(true, true);
    RigMappingResult mapped = mapHumanRig(model.get(), mixamoMapping);
    LOCO_CHECK(mapped.rig.has_value());
    if (!mapped.rig) return;
    rig = *mapped.rig;
    estimateForward(rig, "toes", forward);
    loco = std::make_unique<LocomotionController>(rig, forward, ground);
  }

  void step(int frames) {
    for (int i = 0; i < frames; i++) loco->update(kDt);
  }
};

double hipsHeight(const HumanRig& rig) {
  Vec3 p;
  worldPosition(rig.hips, p);
  return p.y;
}

}  // namespace

LOCO_TEST(locomotion_construction) {
  FlatFixture f;
  LOCO_CHECK(f.loco != nullptr);
  if (!f.loco) return;
  LocomotionController& c = *f.loco;
  // Both feet start planted, with finite positions.
  for (Side side : kTestSides) {
    const FootTarget& foot = c.feet[sideIndex(side)];
    LOCO_CHECK(foot.phase == FootPhase::kPlanted);
    LOCO_CHECK_FINITE(foot.position.x);
    LOCO_CHECK_FINITE(foot.position.y);
    LOCO_CHECK_FINITE(foot.position.z);
    LOCO_CHECK_NEAR(foot.position.y, 0.0, 0.05);
  }
  LOCO_CHECK_NEAR(c.speed(), 0.0, 1e-9);
  LOCO_CHECK_NEAR(c.crouch, 0.0, 1e-9);
  LOCO_CHECK_FINITE(c.body.state.position.x);
  LOCO_CHECK_FINITE(c.body.state.position.y);
  LOCO_CHECK_FINITE(c.body.state.position.z);
  // Idle until the feet settle into their home position (they start ~4 cm
  // off it and take one step each to settle): stays put, stays finite.
  c.setTargetSpeed(0);
  const Vec3 start = c.body.state.position;
  f.step(240);
  LOCO_CHECK_NEAR(c.body.state.position.x, start.x, 0.05);
  LOCO_CHECK_NEAR(c.body.state.position.z, start.z, 0.05);
  LOCO_CHECK_NEAR(c.speed(), 0.0, 0.05);
  LOCO_CHECK(c.gait.mode == GaitMode::kIdle);
  // reset() returns to the same rest state.
  c.reset();
  for (Side side : kTestSides) LOCO_CHECK(c.feet[sideIndex(side)].phase == FootPhase::kPlanted);
  LOCO_CHECK_NEAR(c.speed(), 0.0, 1e-9);
}

LOCO_TEST(locomotion_walks_forward) {
  FlatFixture f;
  LOCO_CHECK(f.loco != nullptr);
  if (!f.loco) return;
  LocomotionController& c = *f.loco;
  const Vec3 start = c.body.state.position;
  const Vec3 forward = c.body.state.forward;
  c.setTargetSpeed(defaultConfig().walkSpeed);
  f.step(240);  // 4 s at 1/60
  const Vec3 moved = c.body.state.position - start;
  const double along = moved.dot(forward);
  // Walks forward at roughly the asked speed.
  LOCO_CHECK(along > 2.0);
  LOCO_CHECK_NEAR(c.speed(), defaultConfig().walkSpeed, 0.3);
  LOCO_CHECK(c.gait.mode == GaitMode::kWalk);
  // It actually stepped, and the feet stayed on the ground.
  const int steps = c.feet[sideIndex(Side::kLeft)].steps + c.feet[sideIndex(Side::kRight)].steps;
  LOCO_CHECK(steps >= 2);
  for (Side side : kTestSides) {
    LOCO_CHECK_FINITE(c.feet[sideIndex(side)].position.x);
    LOCO_CHECK_FINITE(c.feet[sideIndex(side)].position.y);
    LOCO_CHECK_FINITE(c.feet[sideIndex(side)].position.z);
  }
  LOCO_CHECK_NEAR(c.body.state.groundHeight, 0.0, 0.05);
  LOCO_CHECK_NEAR(c.body.state.position.y, start.y, 0.15);
}

LOCO_TEST(locomotion_speed_response) {
  FlatFixture f;
  LOCO_CHECK(f.loco != nullptr);
  if (!f.loco) return;
  LocomotionController& c = *f.loco;
  // Speeds up to a walk.
  c.setTargetSpeed(defaultConfig().walkSpeed);
  f.step(120);
  LOCO_CHECK(c.speed() > 0.8);
  // Runs faster when asked.
  c.setTargetSpeed(defaultConfig().jogSpeed);
  f.step(120);
  LOCO_CHECK(c.speed() > 2.0);
  // Brakes to a stop when asked.
  c.setTargetSpeed(0);
  f.step(180);
  LOCO_CHECK(c.speed() < 0.2);
  LOCO_CHECK(c.gait.mode == GaitMode::kIdle);
}

LOCO_TEST(locomotion_turn_response) {
  FlatFixture f;
  LOCO_CHECK(f.loco != nullptr);
  if (!f.loco) return;
  LocomotionController& c = *f.loco;
  c.setTargetSpeed(defaultConfig().walkSpeed);
  f.step(60);
  const double heading0 = c.body.state.heading;
  const Vec3 forward0 = c.body.state.forward;
  // Ask for a 90° turn to the left and keep walking.
  c.setTargetHeading(heading0 + 90 * kDeg);
  f.step(240);
  const double turned = std::abs(wrapAngle(c.body.state.heading - heading0));
  LOCO_CHECK(turned > 0.2);
  LOCO_CHECK(turned < kPi);
  // The facing actually rotated, and it is still moving.
  LOCO_CHECK(c.body.state.forward.dot(forward0) < 0.95);
  LOCO_CHECK(c.speed() > 0.5);
}

LOCO_TEST(locomotion_crouch) {
  FlatFixture f;
  LOCO_CHECK(f.loco != nullptr);
  if (!f.loco) return;
  LocomotionController& c = *f.loco;
  c.setTargetSpeed(0);
  f.step(240);  // let the feet settle first: the rest hips height is only
                // meaningful once standing still, not mid-settle-step
  const double hips0 = hipsHeight(f.rig);
  c.targetCrouch = 1;
  f.step(120);
  // Crouch ramps up and the hips drop.
  LOCO_CHECK(c.crouch > 0.8);
  LOCO_CHECK(hipsHeight(f.rig) < hips0 - 0.05);
  // Crouched, it walks slower than the asked walk speed.
  c.setTargetSpeed(defaultConfig().walkSpeed);
  f.step(120);
  LOCO_CHECK(c.speed() < 1.2);
  // Standing back up restores the hips (after braking and re-settling).
  c.targetCrouch = 0;
  c.setTargetSpeed(0);
  f.step(240);
  LOCO_CHECK(c.crouch < 0.2);
  LOCO_CHECK_NEAR(hipsHeight(f.rig), hips0, 0.05);
}

LOCO_TEST(locomotion_ground_following) {
  // A ramp rising along the walk direction: 0.15 m of height per metre
  // travelled, starting at the origin.
  std::unique_ptr<Node> model = test::loadSkeleton();
  model->updateWorldMatrix(true, true);
  RigMappingResult mapped = mapHumanRig(model.get(), mixamoMapping);
  LOCO_CHECK(mapped.rig.has_value());
  if (!mapped.rig) return;
  HumanRig rig = *mapped.rig;
  Vec3 forward;
  estimateForward(rig, "toes", forward);
  const Vec3 origin(0, 0, 0);
  StaticGroundDetector ground([&](double x, double z) {
    const double along = (x - origin.x) * forward.x + (z - origin.z) * forward.z;
    return 0.15 * std::max(along, 0.0);
  });
  LocomotionController c(rig, forward, ground);
  const double y0 = c.body.state.position.y;
  c.setTargetSpeed(defaultConfig().walkSpeed);
  for (int i = 0; i < 240; i++) c.update(kDt);
  // The ground under it rose, and the root rose with it.
  LOCO_CHECK(c.body.state.groundHeight > 0.2);
  LOCO_CHECK(c.body.state.position.y - y0 > 0.2);
  LOCO_CHECK_NEAR(c.body.state.position.y - y0, c.body.state.groundHeight, 0.2);
  LOCO_CHECK(c.speed() > 0.5);
}
