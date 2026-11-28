// TouchController: direct touch (reachable / unreachable), contact /
// slide / release phases, auto-scan, brace.
// Tests use a hand-built minimal skeleton plus analytic SurfaceDetectors
// (an infinite wall plane, a sphere column). Full behaviour tests (real
// skeleton, walking/running, touch.test.ts) belong to the integration stage.
#include <cmath>
#include <memory>
#include <vector>

#include "loco/body/touch_controller.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/surface_detector.h"
#include "test_harness.h"

using namespace loco;

namespace {

constexpr double kDt = 1.0 / 60.0;

int kWallId = 0;
int kSphereId = 0;

Node* addNode(Node* parent, const char* name, const Vec3& pos) {
  auto node = std::make_unique<Node>(name);
  node->position.copy(pos);
  return parent->add(std::move(node));
}

FingerBones makeFingers(Bone* hand, double mirror) {
  struct Spec {
    FingerName name;
    Vec3 base;
  };
  const Spec specs[] = {
      {FingerName::kIndex, Vec3(-0.045, -0.06, 0.015)},
      {FingerName::kMiddle, Vec3(-0.015, -0.07, 0.015)},
      {FingerName::kRing, Vec3(0.015, -0.068, 0.012)},
      {FingerName::kPinky, Vec3(0.042, -0.06, 0.008)},
  };
  FingerBones fb;
  for (const Spec& spec : specs) {
    std::vector<Bone*> chain;
    Node* node =
        addNode(hand, "phalanx", Vec3(spec.base.x * mirror, spec.base.y, spec.base.z));
    chain.push_back(node);
    fb.fingers[static_cast<int>(spec.name)] = chain;
  }
  return fb;
}

// Minimal fake skeleton at reasonable human proportions, facing +Z, arms
// hanging slightly off-vertical so no bone axis is parallel to UP.
// Side convention (as in the TS model: LeftShoulder at +X, RightShoulder at
// -X, and TouchController::outward = forward x UP x sign): the right arm is
// at -X, the left arm at +X.
struct FakeRig {
  std::unique_ptr<Node> rootHolder;
  Node* root = nullptr;
  Bone* handL = nullptr;
  Bone* handR = nullptr;
  HumanRig rig;
};

FakeRig buildFakeRig() {
  FakeRig fr;
  fr.rootHolder = std::make_unique<Node>("root");
  fr.root = fr.rootHolder.get();
  Bone* hips = addNode(fr.root, "hips", Vec3(0, 0.95, 0));
  Bone* spine = addNode(hips, "spine", Vec3(0, 0.13, 0));
  Bone* chest = addNode(spine, "chest", Vec3(0, 0.16, 0));
  Bone* shoulderL = addNode(chest, "shoulderL", Vec3(0.19, 0.13, 0));
  Bone* upperArmL = addNode(shoulderL, "upperArmL", Vec3(0.05, -0.04, 0));
  Bone* forearmL = addNode(upperArmL, "forearmL", Vec3(-0.03, -0.27, 0.02));
  fr.handL = addNode(forearmL, "handL", Vec3(-0.02, -0.25, -0.01));
  Bone* shoulderR = addNode(chest, "shoulderR", Vec3(-0.19, 0.13, 0));
  Bone* upperArmR = addNode(shoulderR, "upperArmR", Vec3(-0.05, -0.04, 0));
  Bone* forearmR = addNode(upperArmR, "forearmR", Vec3(0.03, -0.27, 0.02));
  fr.handR = addNode(forearmR, "handR", Vec3(0.02, -0.25, -0.01));
  ArmBones leftArm;
  leftArm.shoulder = shoulderL;
  leftArm.upperArm = upperArmL;
  leftArm.forearm = forearmL;
  leftArm.hand = fr.handL;
  leftArm.fingers = makeFingers(fr.handL, -1);
  ArmBones rightArm;
  rightArm.shoulder = shoulderR;
  rightArm.upperArm = upperArmR;
  rightArm.forearm = forearmR;
  rightArm.hand = fr.handR;
  rightArm.fingers = makeFingers(fr.handR, 1);
  fr.rig.root = fr.root;
  fr.rig.hips = hips;
  fr.rig.spine = spine;
  fr.rig.chest = chest;
  fr.rig.leftArm = leftArm;
  fr.rig.rightArm = rightArm;
  fr.root->updateWorldMatrix(true, true);
  return fr;
}

// Infinite wall plane through `point` with unit `normal` towards the
// character.
class PlaneDetector : public SurfaceDetector {
 public:
  PlaneDetector(Vec3 point, Vec3 normal, const void* object)
      : point_(point), normal_(normal), object_(object) {}

  bool cast(const Vec3& origin, const Vec3& direction, double maxDistance, SurfaceHit& out) override {
    double denom = direction.dot(normal_);
    if (std::abs(denom) < 1e-12) return false;
    Vec3 diff = point_ - origin;
    double t = diff.dot(normal_) / denom;
    if (t < 0 || t > maxDistance) return false;
    out.point.copy(origin).addScaledVector(direction, t);
    out.normal.copy(normal_);
    out.distance = t;
    out.object = object_;
    return true;
  }

 private:
  Vec3 point_;
  Vec3 normal_;
  const void* object_;
};

// Sphere (a column) centred at `center` with `radius`.
class SphereDetector : public SurfaceDetector {
 public:
  SphereDetector(Vec3 center, double radius, const void* object)
      : center_(center), radius_(radius), object_(object) {}

  bool cast(const Vec3& origin, const Vec3& direction, double maxDistance, SurfaceHit& out) override {
    Vec3 oc = origin - center_;
    double b = direction.dot(oc);
    double c = oc.lengthSq() - radius_ * radius_;
    double disc = b * b - c;
    if (disc < 0) return false;
    double t = -b - std::sqrt(disc);
    if (t < 0) t = -b + std::sqrt(disc);
    if (t < 0 || t > maxDistance) return false;
    out.point.copy(origin).addScaledVector(direction, t);
    out.normal.copy(out.point).sub(center_).divideScalar(radius_);
    out.distance = t;
    out.object = object_;
    return true;
  }

 private:
  Vec3 center_;
  double radius_;
  const void* object_;
};

TouchMotion standingMotion() {
  TouchMotion m;
  m.dt = kDt;
  m.forward = Vec3(0, 0, 1);
  m.velocity = Vec3(0, 0, 0);
  m.climb = 0;
  m.allowed = true;
  m.still = true;
  return m;
}

TouchMotion walkingMotion(double speed) {
  TouchMotion m;
  m.dt = kDt;
  m.forward = Vec3(0, 0, 1);
  m.velocity = Vec3(0, 0, speed);
  m.climb = 0;
  m.allowed = true;
  m.still = false;
  return m;
}

Vec3 wristPos(Bone* hand) {
  Vec3 v;
  hand->getWorldPosition(v);
  return v;
}

void checkFiniteVec(const Vec3& v) {
  LOCO_CHECK_FINITE(v.x);
  LOCO_CHECK_FINITE(v.y);
  LOCO_CHECK_FINITE(v.z);
}

// Steps update + apply `steps` times, accumulating touch events.
int step(TouchController& touch, const TouchMotion& motion, SurfaceDetector* detector, int steps) {
  int touches = 0;
  for (int i = 0; i < steps; i++) {
    touch.update(motion, detector);
    touches += static_cast<int>(touch.touched.size());
    touch.apply();
  }
  return touches;
}

}  // namespace

LOCO_TEST(touch_no_arms_returns_false) {
  HumanRig rig;
  // No arms: nothing to touch with, but no crash either.
  Node root("root");
  rig.root = &root;
  root.updateWorldMatrix(true, true);
  LocomotionConfig config;
  TouchController touch(rig, config);
  TouchMotion motion = standingMotion();
  LOCO_CHECK(!touch.touch(Vec3(-0.55, 1.17, 0), motion, nullptr));
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  LOCO_CHECK(touch.phase(Side::kLeft) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);
  touch.update(motion, nullptr);
  touch.apply();
}

LOCO_TEST(touch_unreachable_returns_false) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  PlaneDetector wall(Vec3(-0.55, 0, 0), Vec3(1, 0, 0), &kWallId);
  TouchMotion motion = standingMotion();
  TouchOptions options;
  options.normal = Vec3(1, 0, 0);
  options.side = Side::kRight;
  // Far beyond the arm's reach (arm ~0.52 m, max reach 0.82 * arm).
  LOCO_CHECK(!touch.touch(Vec3(-2.0, 1.17, 0), motion, &wall, options));
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  // Not allowed (running / jumping): no touch even within reach.
  motion.allowed = false;
  LOCO_CHECK(!touch.touch(Vec3(-0.55, 1.17, 0), motion, &wall, options));
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
}

LOCO_TEST(touch_reach_contact_standing) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  PlaneDetector wall(Vec3(-0.55, 0, 0), Vec3(1, 0, 0), &kWallId);
  TouchMotion motion = standingMotion();
  TouchOptions options;
  options.normal = Vec3(1, 0, 0);
  options.side = Side::kRight;
  LOCO_CHECK(touch.touch(Vec3(-0.55, 1.17, 0), motion, &wall, options));
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kReach);
  LOCO_CHECK(touch.phase(Side::kLeft) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);

  // Mid-reach (0.4 s of 0.75 s): weight ramps, hand moves to the wall.
  LOCO_CHECK(step(touch, motion, &wall, 24) == 0);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kReach);
  double w = touch.weight(Side::kRight);
  LOCO_CHECK(w > 0.05 && w < 0.95);
  Vec3 wrist = wristPos(fr.handR);
  checkFiniteVec(wrist);
  LOCO_CHECK(wrist.x < -0.30);

  // Reach completes: contact, weight 1, exactly one touch event.
  LOCO_CHECK(step(touch, motion, &wall, 30) == 1);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kContact);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 1, 1e-12);
  wrist = wristPos(fr.handR);
  checkFiniteVec(wrist);
  LOCO_CHECK(std::abs(wrist.x + 0.537) < 0.1);
  LOCO_CHECK(std::abs(wrist.y - 1.21) < 0.1);
}

LOCO_TEST(touch_release_after_hold_time_standing) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  PlaneDetector wall(Vec3(-0.55, 0, 0), Vec3(1, 0, 0), &kWallId);
  TouchMotion motion = standingMotion();
  TouchOptions options;
  options.normal = Vec3(1, 0, 0);
  options.side = Side::kRight;
  LOCO_CHECK(touch.touch(Vec3(-0.55, 1.17, 0), motion, &wall, options));
  LOCO_CHECK(step(touch, motion, &wall, 45) == 1);  // reach (0.75 s)
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kContact);
  // Standing, not held: lets go once the hold time (0.25 s) has passed.
  step(touch, motion, &wall, 18);  // 0.3 s, past the hold time
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kRelease);
  LOCO_CHECK(touch.weight(Side::kRight) < 1);
  // Return takes touchReleaseTime (0.65 s): back to the swing.
  step(touch, motion, &wall, 45);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);
}

LOCO_TEST(touch_hold_keeps_contact_then_release) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  PlaneDetector wall(Vec3(-0.55, 0, 0), Vec3(1, 0, 0), &kWallId);
  TouchMotion motion = standingMotion();
  TouchOptions options;
  options.normal = Vec3(1, 0, 0);
  options.side = Side::kRight;
  options.hold = true;
  LOCO_CHECK(touch.touch(Vec3(-0.55, 1.17, 0), motion, &wall, options));
  LOCO_CHECK(step(touch, motion, &wall, 45) == 1);
  // Held: still resting long after the hold time.
  step(touch, motion, &wall, 120);  // 2 s
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kContact);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 1, 1e-12);
  // Explicit release: release phase, then back to none.
  touch.release(Side::kRight);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kRelease);
  step(touch, motion, &wall, 45);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);
  // Releasing a hand at rest is a no-op.
  touch.release(Side::kLeft);
  LOCO_CHECK(touch.phase(Side::kLeft) == TouchPhase::kNone);
}

LOCO_TEST(touch_left_side_explicit) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  PlaneDetector wallL(Vec3(0.55, 0, 0), Vec3(-1, 0, 0), &kWallId);
  TouchMotion motion = standingMotion();
  TouchOptions options;
  options.normal = Vec3(-1, 0, 0);
  // No side given: sideOf picks the right hand (see deviations_touch.md),
  // which cannot reach across the body to the left wall.
  LOCO_CHECK(!touch.touch(Vec3(0.55, 1.17, 0), motion, &wallL, options));
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  // With the side given, the left hand reaches it.
  options.side = Side::kLeft;
  LOCO_CHECK(touch.touch(Vec3(0.55, 1.17, 0), motion, &wallL, options));
  LOCO_CHECK(touch.phase(Side::kLeft) == TouchPhase::kReach);
  LOCO_CHECK(step(touch, motion, &wallL, 45) == 1);
  LOCO_CHECK(touch.phase(Side::kLeft) == TouchPhase::kContact);
}

LOCO_TEST(touch_sphere_detector_estimate_normal) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  // Column: sphere of 15 cm radius, surface point nearest the shoulder.
  SphereDetector column(Vec3(-0.55, 1.17, 0), 0.15, &kSphereId);
  TouchMotion motion = standingMotion();
  // No normal given: estimated by casting from the shoulder at the point.
  LOCO_CHECK(touch.touch(Vec3(-0.40, 1.17, 0), motion, &column));
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kReach);
  LOCO_CHECK(step(touch, motion, &column, 45) == 1);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kContact);
  Vec3 wrist = wristPos(fr.handR);
  checkFiniteVec(wrist);
  LOCO_CHECK(wrist.x < -0.30 && wrist.x > -0.55);
}

LOCO_TEST(touch_auto_scan_wall_standing) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);  // autoTouch on (default)
  PlaneDetector wall(Vec3(-0.55, 0, 0), Vec3(1, 0, 0), &kWallId);
  TouchMotion motion = standingMotion();
  bool sawReach = false;
  bool sawContact = false;
  bool sawRelease = false;
  int touches = 0;
  for (int i = 0; i < 180; i++) {  // 3 s
    touch.update(motion, &wall);
    touches += static_cast<int>(touch.touched.size());
    touch.apply();
    TouchPhase phase = touch.phase(Side::kRight);
    if (phase == TouchPhase::kReach) sawReach = true;
    if (phase == TouchPhase::kContact) sawContact = true;
    if (phase == TouchPhase::kRelease) sawRelease = true;
  }
  LOCO_CHECK(sawReach);
  LOCO_CHECK(sawContact);
  LOCO_CHECK(sawRelease);
  // The wall stays in sight: touched once, not repeated.
  LOCO_CHECK(touches == 1);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);
}

LOCO_TEST(touch_walk_slide_wall) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);  // autoTouch on (default)
  PlaneDetector wall(Vec3(-0.55, 0, 0), Vec3(1, 0, 0), &kWallId);
  TouchMotion motion = walkingMotion(1.4);
  bool sawReach = false;
  bool sawContact = false;
  int touches = 0;
  double contactWristZ = 0;
  bool measured = false;
  for (int i = 0; i < 180; i++) {  // 3 s at 1.4 m/s, root moves with the body
    touch.update(motion, &wall);
    touches += static_cast<int>(touch.touched.size());
    touch.apply();
    TouchPhase phase = touch.phase(Side::kRight);
    if (phase == TouchPhase::kReach) sawReach = true;
    if (phase == TouchPhase::kContact) {
      sawContact = true;
      if (!measured) {
        contactWristZ = wristPos(fr.handR).z;
        measured = true;
      }
    }
    fr.root->position.z += 1.4 * kDt;
    fr.root->updateWorldMatrix(true, true);
  }
  LOCO_CHECK(sawReach);
  LOCO_CHECK(sawContact);
  LOCO_CHECK(touches >= 1);
  // Still resting after 3 s of walking: the hand slides along the wall.
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kContact);
  Vec3 wrist = wristPos(fr.handR);
  checkFiniteVec(wrist);
  LOCO_CHECK(std::abs(wrist.x + 0.537) < 0.12);
  LOCO_CHECK(wrist.z > contactWristZ + 0.3);
  // Stop: standing still, not held -> lets go, returns to the swing.
  TouchMotion stop = standingMotion();
  step(touch, stop, &wall, 120);  // 2 s
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);
}

LOCO_TEST(touch_brace) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  TouchMotion motion = standingMotion();
  touch.update(motion, nullptr);
  Vec3 point(-0.55, 1.17, 0);
  Vec3 normal(1, 0, 0);
  Vec3 fingers(0, 0, 1);
  touch.brace(Side::kRight, point, normal, fingers, 1.0);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kContact);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 1, 1e-12);
  touch.apply();
  Vec3 wrist = wristPos(fr.handR);
  checkFiniteVec(wrist);
  LOCO_CHECK(wrist.x < -0.45);
  // Weight 0 lets go: back to the swing.
  touch.brace(Side::kRight, point, normal, fingers, 0.0);
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);
}

LOCO_TEST(touch_reset_and_shift) {
  FakeRig fr = buildFakeRig();
  LocomotionConfig config;
  TouchController touch(fr.rig, config);
  touch.autoTouch = false;
  PlaneDetector wall(Vec3(-0.55, 0, 0), Vec3(1, 0, 0), &kWallId);
  TouchMotion motion = standingMotion();
  TouchOptions options;
  options.normal = Vec3(1, 0, 0);
  options.side = Side::kRight;
  LOCO_CHECK(touch.touch(Vec3(-0.55, 1.17, 0), motion, &wall, options));
  touch.reset();
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kNone);
  LOCO_CHECK_NEAR(touch.weight(Side::kRight), 0, 1e-12);
  LOCO_CHECK(touch.touched.empty());
  // Shifting the world origin does not break a later gesture.
  touch.shift(Vec3(1, 2, 3));
  touch.shift(Vec3(-1, -2, -3));
  LOCO_CHECK(touch.touch(Vec3(-0.55, 1.17, 0), motion, &wall, options));
  LOCO_CHECK(touch.phase(Side::kRight) == TouchPhase::kReach);
}

LOCO_TEST(touch_finger_curl_constant) {
  // The open-hand curl of the touch gesture, unified here from
  // ArmController (see touch_controller.h).
  LOCO_CHECK_NEAR(TOUCH_FINGER_CURL, 0.2, 1e-12);
}
