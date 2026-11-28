// Body controllers: BodyController, PelvisController, TorsoController,
// ArmController, TwistController, HandFingers.
// Tests use a hand-built minimal skeleton (a few Nodes at reasonable human
// proportions) plus the default config. Full behaviour tests (real skeleton,
// walking/running) belong to the integration stage.
#include <cmath>
#include <memory>
#include <vector>

#include "loco/body/arm_controller.h"
#include "loco/body/body_controller.h"
#include "loco/body/hand_fingers.h"
#include "loco/body/pelvis_controller.h"
#include "loco/body/torso_controller.h"
#include "loco/body/twist_controller.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/ground_detector.h"
#include "test_harness.h"

using namespace loco;

namespace {

constexpr double kDeg = kPi / 180.0;
constexpr double kDt = 1.0 / 60.0;

Node* addNode(Node* parent, const char* name, const Vec3& pos) {
  auto node = std::make_unique<Node>(name);
  node->position.copy(pos);
  return parent->add(std::move(node));
}

void checkVecFinite(const Vec3& v) {
  LOCO_CHECK_FINITE(v.x);
  LOCO_CHECK_FINITE(v.y);
  LOCO_CHECK_FINITE(v.z);
}

void checkQuatFinite(const Quat& q) {
  LOCO_CHECK_FINITE(q.x);
  LOCO_CHECK_FINITE(q.y);
  LOCO_CHECK_FINITE(q.z);
  LOCO_CHECK_FINITE(q.w);
}

void checkSubtreeFinite(Node* node) {
  checkQuatFinite(node->quaternion);
  checkVecFinite(node->position);
  for (auto& child : node->children) checkSubtreeFinite(child.get());
}

// Minimal fake skeleton at reasonable human proportions (heights in metres).
// Arms hang slightly off-vertical so no bone axis is parallel to UP.
struct FakeRig {
  std::unique_ptr<Node> rootHolder;
  Node* root = nullptr;
  Bone* hips = nullptr;
  Bone* thighL = nullptr;
  Bone* shinL = nullptr;
  Bone* footL = nullptr;
  Bone* thighR = nullptr;
  Bone* shinR = nullptr;
  Bone* footR = nullptr;
  Bone* spine = nullptr;
  Bone* chest = nullptr;
  Bone* neck = nullptr;
  Bone* head = nullptr;
  Bone* shoulderL = nullptr;
  Bone* upperArmL = nullptr;
  Bone* forearmL = nullptr;
  Bone* handL = nullptr;
  Bone* shoulderR = nullptr;
  Bone* upperArmR = nullptr;
  Bone* forearmR = nullptr;
  Bone* handR = nullptr;
  Bone* thighTwistL = nullptr;
  Bone* shinTwistL = nullptr;
  Bone* upperArmTwistL = nullptr;
  Bone* forearmTwistL = nullptr;
  FingerBones fingersL;
  FingerBones fingersR;
  HumanRig rig;
};

FingerBones makeFingers(Bone* hand, double mirror) {
  struct Spec {
    FingerName name;
    Vec3 base;
    Vec3 step;
  };
  const Spec specs[] = {
      {FingerName::kThumb, Vec3(0.04, -0.02, 0.02), Vec3(0.015, -0.02, 0.01)},
      {FingerName::kIndex, Vec3(-0.045, -0.06, 0.015), Vec3(0, -0.028, 0)},
      {FingerName::kMiddle, Vec3(-0.015, -0.07, 0.015), Vec3(0, -0.03, 0)},
      {FingerName::kRing, Vec3(0.015, -0.068, 0.012), Vec3(0, -0.029, 0)},
      {FingerName::kPinky, Vec3(0.042, -0.06, 0.008), Vec3(0, -0.024, 0)},
  };
  FingerBones fb;
  for (const Spec& spec : specs) {
    std::vector<Bone*> chain;
    Node* parent = hand;
    for (int i = 0; i < 3; i++) {
      const Vec3 offset(i == 0 ? spec.base.x * mirror : spec.step.x * mirror, i == 0 ? spec.base.y : spec.step.y,
                        i == 0 ? spec.base.z : spec.step.z);
      Node* node = addNode(parent, "phalanx", offset);
      chain.push_back(node);
      parent = node;
    }
    fb.fingers[static_cast<int>(spec.name)] = chain;
  }
  return fb;
}

Node* addTwistBone(Node* parent, const char* name, const Vec3& pos) {
  Node* twist = addNode(parent, name, pos);
  Quat q;
  q.setFromAxisAngle(Vec3(1, 2, 3).normalize(), 0.8);
  twist->quaternion.copy(q);
  return twist;
}

FakeRig buildFakeRig() {
  FakeRig fr;
  fr.rootHolder = std::make_unique<Node>("root");
  fr.root = fr.rootHolder.get();
  fr.hips = addNode(fr.root, "hips", Vec3(0, 0.95, 0));
  fr.thighL = addNode(fr.hips, "thighL", Vec3(-0.09, -0.03, 0));
  fr.shinL = addNode(fr.thighL, "shinL", Vec3(0, -0.42, 0));
  fr.footL = addNode(fr.shinL, "footL", Vec3(0, -0.42, 0));
  addNode(fr.footL, "toeL", Vec3(0, -0.03, 0.12));
  fr.thighR = addNode(fr.hips, "thighR", Vec3(0.09, -0.03, 0));
  fr.shinR = addNode(fr.thighR, "shinR", Vec3(0, -0.42, 0));
  fr.footR = addNode(fr.shinR, "footR", Vec3(0, -0.42, 0));
  addNode(fr.footR, "toeR", Vec3(0, -0.03, 0.12));
  fr.spine = addNode(fr.hips, "spine", Vec3(0, 0.13, 0));
  fr.chest = addNode(fr.spine, "chest", Vec3(0, 0.16, 0));
  fr.neck = addNode(fr.chest, "neck", Vec3(0, 0.17, 0));
  fr.head = addNode(fr.neck, "head", Vec3(0, 0.11, 0));
  fr.shoulderL = addNode(fr.chest, "shoulderL", Vec3(-0.19, 0.13, 0));
  fr.upperArmL = addNode(fr.shoulderL, "upperArmL", Vec3(-0.05, -0.04, 0));
  fr.forearmL = addNode(fr.upperArmL, "forearmL", Vec3(0.03, -0.27, 0.02));
  fr.handL = addNode(fr.forearmL, "handL", Vec3(0.02, -0.25, -0.01));
  fr.shoulderR = addNode(fr.chest, "shoulderR", Vec3(0.19, 0.13, 0));
  fr.upperArmR = addNode(fr.shoulderR, "upperArmR", Vec3(0.05, -0.04, 0));
  fr.forearmR = addNode(fr.upperArmR, "forearmR", Vec3(-0.03, -0.27, 0.02));
  fr.handR = addNode(fr.forearmR, "handR", Vec3(-0.02, -0.25, -0.01));
  fr.fingersL = makeFingers(fr.handL, 1);
  fr.fingersR = makeFingers(fr.handR, -1);
  // Twist bones on the left limbs only (arbitrary rest orientation, like the
  // TS twist test).
  fr.thighTwistL = addTwistBone(fr.thighL, "thighTwistL", Vec3(0, -0.2, 0));
  fr.shinTwistL = addTwistBone(fr.shinL, "shinTwistL", Vec3(0, -0.2, 0));
  fr.upperArmTwistL = addTwistBone(fr.upperArmL, "upperArmTwistL", Vec3(0, -0.13, 0));
  fr.forearmTwistL = addTwistBone(fr.forearmL, "forearmTwistL", Vec3(0, -0.12, 0));

  fr.rig.root = fr.root;
  fr.rig.hips = fr.hips;
  fr.rig.left = LegBones{fr.thighL, fr.shinL, fr.footL, nullptr, fr.thighTwistL, fr.shinTwistL};
  fr.rig.right = LegBones{fr.thighR, fr.shinR, fr.footR, nullptr, nullptr, nullptr};
  fr.rig.spine = fr.spine;
  fr.rig.chest = fr.chest;
  fr.rig.neck = fr.neck;
  fr.rig.head = fr.head;
  fr.rig.leftArm = ArmBones{fr.shoulderL, fr.upperArmL, fr.forearmL, fr.handL, fr.fingersL, fr.upperArmTwistL,
                            fr.forearmTwistL};
  fr.rig.rightArm = ArmBones{fr.shoulderR, fr.upperArmR, fr.forearmR, fr.handR, fr.fingersR, nullptr, nullptr};
  fr.root->updateWorldMatrix(true, true);
  return fr;
}

// Flat ground at y = 0.
class FlatGround : public GroundDetector {
 public:
  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override {
    const double d = origin.y;
    if (d > maxDistance) return false;
    out.point.set(origin.x, 0, origin.z);
    out.normal.set(0, 1, 0);
    out.distance = d;
    return true;
  }
};

// A 1 m step up at z = 2 (higher than maxStepUp): a ledge the body can't cross.
class StepGround : public GroundDetector {
 public:
  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override {
    const double h = origin.z < 2.0 ? 0.0 : 1.0;
    const double d = origin.y - h;
    if (d > maxDistance) return false;
    out.point.set(origin.x, h, origin.z);
    out.normal.set(0, 1, 0);
    out.distance = d;
    return true;
  }
};

// Angle (rad) that `bone` rotated relative to `restWorld` about the world
// `axis`, and what it rotated off-axis (port of the TS twist test helper).
struct RotationAbout {
  double twist;
  double swing;
};

RotationAbout rotationAbout(Bone* bone, const Quat& restWorld, const Vec3& axis) {
  Quat now;
  bone->getWorldQuaternion(now);
  Quat inverse = restWorld;
  inverse.invert();
  Quat delta = now;
  delta.multiply(inverse);
  const double twist = twistAngle(delta, axis);
  Quat un;
  un.setFromAxisAngle(axis, -twist);
  Quat d2 = delta;
  d2.multiply(un);
  const double swing = 2 * std::acos(std::min(1.0, std::abs(d2.w)));
  return {twist, swing};
}

Vec3 segmentAxis(Bone* segment, Bone* child) {
  Vec3 a, b;
  segment->getWorldPosition(a);
  child->getWorldPosition(b);
  return b.sub(a).normalize();
}

}  // namespace

LOCO_TEST(body_wrap_angle) {
  LOCO_CHECK_NEAR(wrapAngle(0), 0, 1e-12);
  LOCO_CHECK_NEAR(wrapAngle(2 * kPi), 0, 1e-12);
  LOCO_CHECK_NEAR(wrapAngle(4.0), 4.0 - 2 * kPi, 1e-12);
  LOCO_CHECK_NEAR(wrapAngle(-4.0), -4.0 + 2 * kPi, 1e-12);
  LOCO_CHECK_NEAR(wrapAngle(3 * kPi), -kPi, 1e-12);
  LOCO_CHECK_NEAR(wrapAngle(kPi), -kPi, 1e-12);
  LOCO_CHECK_NEAR(wrapAngle(-kPi), -kPi, 1e-12);
  LOCO_CHECK_NEAR(wrapAngle(0.5), 0.5, 1e-12);
}

LOCO_TEST(body_walk_on_flat_ground) {
  FakeRig fr = buildFakeRig();
  FlatGround ground;
  const LocomotionConfig& config = defaultLocomotionConfig();
  BodyController body(fr.root, Vec3(0, 0, 1), ground, config);
  body.targetSpeed = 1.0;
  const std::array<Vec3, 2> contacts{{Vec3(-0.09, 0, 0.1), Vec3(0.09, 0, -0.1)}};
  const std::array<double, 2> weights{{0.5, 0.5}};
  for (int i = 0; i < 120; i++) {
    body.update(kDt);
    body.updateWeightShift(kDt, contacts, weights);
  }
  const BodyState& s = body.state;
  checkVecFinite(s.position);
  checkVecFinite(s.velocity);
  checkVecFinite(s.forward);
  checkVecFinite(s.travel);
  checkVecFinite(s.shift);
  LOCO_CHECK(s.grounded);
  LOCO_CHECK_NEAR(s.groundHeight, 0, 1e-9);
  LOCO_CHECK_NEAR(s.position.y, 0, 1e-9);
  LOCO_CHECK(s.speed > 0.1);
  LOCO_CHECK(s.speed <= 1.0 + 1e-9);
  LOCO_CHECK(s.position.z > 0.5);  // moved forward (+Z)
  LOCO_CHECK_NEAR(s.forward.z, 1, 1e-9);
  LOCO_CHECK(std::abs(s.shift.x) < 0.1);
  checkSubtreeFinite(fr.root);
}

LOCO_TEST(body_jump_and_land) {
  FakeRig fr = buildFakeRig();
  FlatGround ground;
  const LocomotionConfig& config = defaultLocomotionConfig();
  BodyController body(fr.root, Vec3(0, 0, 1), ground, config);
  LOCO_CHECK_NEAR(body.timeToLand(), 0, 0);
  body.jump(3.0);
  LOCO_CHECK(body.state.airborne);
  LOCO_CHECK(body.timeToLand() > 0.3);
  LOCO_CHECK(body.timeToLand() < 1.0);
  double landingSpeed = 0;
  bool landed = false;
  for (int i = 0; i < 180; i++) {
    body.update(kDt);
    checkVecFinite(body.state.position);
    if (!body.state.airborne) {
      landed = true;
      landingSpeed = body.state.landingSpeed;
      break;
    }
  }
  LOCO_CHECK(landed);
  LOCO_CHECK(landingSpeed > 1.0);
  LOCO_CHECK_NEAR(body.state.position.y, 0, 1e-9);
  LOCO_CHECK(body.state.grounded);
  LOCO_CHECK_NEAR(body.state.verticalVelocity, 0, 0);
}

LOCO_TEST(body_turn_and_predict) {
  FakeRig fr = buildFakeRig();
  FlatGround ground;
  const LocomotionConfig& config = defaultLocomotionConfig();
  BodyController body(fr.root, Vec3(0, 0, 1), ground, config);
  body.targetHeading = 1.0;
  LOCO_CHECK(body.isTurning());
  LOCO_CHECK(body.turnRemaining() > 0.5);
  for (int i = 0; i < 600; i++) body.update(kDt);
  LOCO_CHECK_NEAR(body.state.heading, 1.0, 0.05);
  LOCO_CHECK(!body.isTurning());
  body.targetSpeed = 1.0;
  for (int i = 0; i < 60; i++) body.update(kDt);
  Vec3 displacement, velocity;
  const double turn = body.predict(1.0, displacement, velocity);
  checkVecFinite(displacement);
  checkVecFinite(velocity);
  LOCO_CHECK_FINITE(turn);
  LOCO_CHECK(displacement.length() > 0.3);
  LOCO_CHECK_NEAR(velocity.length(), body.state.speed, 0.05);
  LOCO_CHECK(body.stoppingDistance() > 0);
  LOCO_CHECK_FINITE(body.stoppingDistance());
  // Reverse travel: heading +PI, travel negated (it was facing heading 1.0,
  // so travel is the negated forward, not -Z).
  const Vec3 forwardBefore = body.state.forward.clone();
  body.reverseTravel();
  LOCO_CHECK_NEAR(body.state.travel.x, -forwardBefore.x, 1e-9);
  LOCO_CHECK_NEAR(body.state.travel.z, -forwardBefore.z, 1e-9);
}

LOCO_TEST(body_reset) {
  FakeRig fr = buildFakeRig();
  FlatGround ground;
  const LocomotionConfig& config = defaultLocomotionConfig();
  BodyController body(fr.root, Vec3(0, 0, 1), ground, config);
  body.targetSpeed = 1.0;
  body.targetHeading = 0.5;
  for (int i = 0; i < 60; i++) body.update(kDt);
  LOCO_CHECK(body.state.speed > 0);
  body.reset();
  LOCO_CHECK_NEAR(body.state.speed, 0, 0);
  LOCO_CHECK_NEAR(body.state.heading, 0, 1e-9);
  LOCO_CHECK_NEAR(body.state.position.y, 0, 1e-9);
  checkVecFinite(body.state.position);
}

LOCO_TEST(body_stops_at_ledge) {
  FakeRig fr = buildFakeRig();
  StepGround ground;
  const LocomotionConfig& config = defaultLocomotionConfig();
  BodyController body(fr.root, Vec3(0, 0, 1), ground, config);
  body.targetSpeed = 1.0;
  for (int i = 0; i < 600; i++) body.update(kDt);
  LOCO_CHECK(body.state.position.z > 1.9);  // got close to the step
  LOCO_CHECK(body.state.position.z < 2.0);  // but never crossed it
  LOCO_CHECK_NEAR(body.state.speed, 0, 0);
  LOCO_CHECK(body.ledge.length() > 0.9);  // stopped heading +Z
  LOCO_CHECK_NEAR(body.state.position.y, 0, 1e-9);
}

LOCO_TEST(pelvis_update_finite_bounded) {
  FakeRig fr = buildFakeRig();
  const LocomotionConfig& config = defaultLocomotionConfig();
  PelvisController pelvis(fr.rig, config);
  const std::array<Vec3, 2> ankles{{Vec3(-0.09, 0, 0.15), Vec3(0.09, 0, -0.15)}};
  PelvisMotion motion;
  motion.forward.set(0, 0, 1);
  motion.supportWeights = {{0.5, 0.5}};
  motion.speed = 1.0;
  motion.dt = kDt;
  for (int i = 0; i < 60; i++) {
    // Documented precondition: hips at rest, matrices up to date.
    pelvis.reset();
    fr.root->updateWorldMatrix(true, true);
    pelvis.update(ankles, nullptr, &motion);
  }
  checkQuatFinite(fr.hips->quaternion);
  checkVecFinite(fr.hips->position);
  LOCO_CHECK(pelvis.offset < 0.01);
  LOCO_CHECK(pelvis.offset > -0.3);
  LOCO_CHECK(std::abs(pelvis.angles.yaw) < 10 * kDeg);
  LOCO_CHECK(std::abs(pelvis.angles.roll) < 10 * kDeg);
  LOCO_CHECK(std::abs(pelvis.angles.pitch) < 10 * kDeg);
  Vec3 hipPos;
  fr.hips->getWorldPosition(hipPos);
  LOCO_CHECK_NEAR(hipPos.y, 0.95 + pelvis.offset, 1e-6);
  checkSubtreeFinite(fr.root);
  // Without motion: still finite, hips stay at rest height.
  pelvis.reset();
  fr.root->updateWorldMatrix(true, true);
  pelvis.update(ankles);
  LOCO_CHECK_FINITE(pelvis.offset);
  LOCO_CHECK(pelvis.offset <= 0.01);
  LOCO_CHECK(pelvis.offset > -0.3);
}

LOCO_TEST(torso_update_finite_bounded) {
  FakeRig fr = buildFakeRig();
  const LocomotionConfig& config = defaultLocomotionConfig();
  PelvisController pelvis(fr.rig, config);
  TorsoController torso(fr.rig, config);
  const std::array<Vec3, 2> ankles{{Vec3(-0.09, 0, 0.15), Vec3(0.09, 0, -0.15)}};
  PelvisMotion pm;
  pm.forward.set(0, 0, 1);
  pm.supportWeights = {{0.5, 0.5}};
  pm.speed = 1.0;
  pm.dt = kDt;
  TorsoMotion motion;
  motion.forward.set(0, 0, 1);
  motion.acceleration = 0.5;
  motion.speed = 1.0;
  motion.dt = kDt;
  for (int i = 0; i < 60; i++) {
    pelvis.reset();
    fr.root->updateWorldMatrix(true, true);
    pelvis.update(ankles, nullptr, &pm);
    motion.pelvis.yaw = pelvis.angles.yaw;
    motion.pelvis.roll = pelvis.angles.roll;
    motion.pelvis.pitch = pelvis.angles.pitch;
    motion.pelvis.tilt = pelvis.angles.tilt;
    torso.update(motion);
  }
  for (Bone* bone : {fr.spine, fr.chest, fr.head}) {
    checkQuatFinite(bone->quaternion);
    LOCO_CHECK(bone->quaternion.angleTo(Quat()) < 0.6);  // < ~34 deg from rest
  }
  LOCO_CHECK_FINITE(torso.lean);
  LOCO_CHECK_FINITE(torso.turnLean);
  LOCO_CHECK_FINITE(torso.turnLead);
  LOCO_CHECK_FINITE(torso.shoulderLineTilt);
  LOCO_CHECK(std::abs(torso.lean) < 0.3);
  checkSubtreeFinite(fr.root);
}

LOCO_TEST(arm_update_finite_bounded) {
  FakeRig fr = buildFakeRig();
  const LocomotionConfig& config = defaultLocomotionConfig();
  ArmController arm(fr.rig, config);
  ArmMotion motion;
  motion.forward.set(0, 0, 1);
  motion.feetAhead = 0.3;
  motion.dt = kDt;
  for (int i = 0; i < 60; i++) arm.update(motion);
  checkSubtreeFinite(fr.root);
  LOCO_CHECK_FINITE(arm.swing);
  LOCO_CHECK_FINITE(arm.swingTarget);
  LOCO_CHECK(std::abs(arm.swing) < 0.5);
  LOCO_CHECK(std::abs(arm.swingTarget) < 0.5);
  for (Bone* bone : {fr.upperArmL, fr.upperArmR, fr.forearmL, fr.forearmR, fr.handL, fr.handR}) {
    LOCO_CHECK(bone->quaternion.angleTo(Quat()) < 1.2);  // bounded rotation
  }
}

LOCO_TEST(arm_finger_curl_varies) {
  FakeRig fr = buildFakeRig();
  const LocomotionConfig& config = defaultLocomotionConfig();
  ArmController arm(fr.rig, config);
  ArmMotion motion;
  motion.forward.set(0, 0, 1);
  motion.feetAhead = 0;
  // No dt: the arms snap to the requested pose (deterministic).
  ArmPose open = ArmPose::fromConfig(config);
  open.fingerCurl = 0;
  motion.pose = open;
  arm.update(motion);
  const Quat openQuat = fr.fingersL.fingers[static_cast<int>(FingerName::kIndex)][0]->quaternion.clone();
  arm.reset();
  ArmPose closed = ArmPose::fromConfig(config);
  closed.fingerCurl = 2;
  motion.pose = closed;
  arm.update(motion);
  const Quat closedQuat = fr.fingersL.fingers[static_cast<int>(FingerName::kIndex)][0]->quaternion.clone();
  LOCO_CHECK(openQuat.angleTo(closedQuat) > 0.05);
}

LOCO_TEST(hand_fingers_curl) {
  FakeRig fr = buildFakeRig();
  HandFingers fingers(fr.handL, fr.fingersL, -1);
  LOCO_CHECK(fingers.active());
  Bone* middle1 = fr.fingersL.fingers[static_cast<int>(FingerName::kMiddle)][0];
  const Quat rest = middle1->quaternion.clone();
  fingers.pose(0);
  LOCO_CHECK_NEAR(middle1->quaternion.angleTo(rest), 0, 1e-9);
  fingers.pose(1);
  const Quat relaxed = middle1->quaternion.clone();
  LOCO_CHECK(relaxed.angleTo(rest) > 0.1);  // fingers bend with curl
  fingers.pose(2);
  LOCO_CHECK(middle1->quaternion.angleTo(relaxed) > 0.05);  // more curl, more bend
  fingers.resetPose();
  LOCO_CHECK_NEAR(middle1->quaternion.angleTo(rest), 0, 1e-9);
  checkSubtreeFinite(fr.handL);
}

LOCO_TEST(twist_forearm_gets_half_hand_twist) {
  FakeRig fr = buildFakeRig();
  TwistController twist(fr.rig);
  LOCO_CHECK(twist.count() == 4);
  Bone* forearm = fr.forearmL;
  Bone* hand = fr.handL;
  Bone* twistBone = fr.forearmTwistL;
  const Vec3 axis = segmentAxis(forearm, hand);
  Quat rest;
  twistBone->getWorldQuaternion(rest);
  const Quat restLocal = twistBone->quaternion.clone();
  // 80 deg pronation about the forearm axis + 30 deg wrist flexion.
  Quat parentQ;
  forearm->getWorldQuaternion(parentQ);
  Quat parentInverse = parentQ;
  parentInverse.invert();
  Vec3 axisLocal = axis;
  axisLocal.applyQuaternion(parentInverse);
  Vec3 bendAxis;
  bendAxis.crossVectors(axis, Vec3(0, 1, 0)).normalize();
  bendAxis.applyQuaternion(parentInverse);
  Quat q1;
  q1.setFromAxisAngle(axisLocal, 80 * kDeg);
  hand->quaternion.premultiply(q1);
  Quat q2;
  q2.setFromAxisAngle(bendAxis, 30 * kDeg);
  hand->quaternion.premultiply(q2);
  twist.update();
  fr.root->updateWorldMatrix(true, true);

  const RotationAbout r = rotationAbout(twistBone, rest, axis);
  LOCO_CHECK_NEAR(r.twist, TWIST_SHARE * 80 * kDeg, 0.5 * kDeg);
  LOCO_CHECK(r.swing < 0.5 * kDeg);

  twist.reset();
  LOCO_CHECK(twistBone->quaternion.angleTo(restLocal) < 1e-6);
}

LOCO_TEST(twist_proximal_undoes_half_own_twist) {
  FakeRig fr = buildFakeRig();
  TwistController twist(fr.rig);
  struct Case {
    Bone* segment;
    Bone* child;
    Bone* bone;
  };
  const Case cases[] = {
      {fr.thighL, fr.shinL, fr.thighTwistL},
      {fr.upperArmL, fr.forearmL, fr.upperArmTwistL},
  };
  for (const Case& c : cases) {
    const Vec3 axis = segmentAxis(c.segment, c.child);
    Quat restSegment;
    c.segment->getWorldQuaternion(restSegment);
    Quat rest;
    c.bone->getWorldQuaternion(rest);
    Quat parentInverse;
    c.segment->parent->getWorldQuaternion(parentInverse);
    parentInverse.invert();
    Vec3 axisLocal = axis;
    axisLocal.applyQuaternion(parentInverse);
    Quat rot;
    rot.setFromAxisAngle(axisLocal, 50 * kDeg);
    c.segment->quaternion.premultiply(rot);
    twist.update();
    fr.root->updateWorldMatrix(true, true);

    const RotationAbout rs = rotationAbout(c.segment, restSegment, axis);
    LOCO_CHECK_NEAR(rs.twist, 50 * kDeg, 1e-6);
    const RotationAbout r = rotationAbout(c.bone, rest, axis);
    LOCO_CHECK_NEAR(r.twist, (1 - TWIST_SHARE) * 50 * kDeg, 0.5 * kDeg);
    LOCO_CHECK(r.swing < 0.5 * kDeg);
  }
}

LOCO_TEST(twist_pure_flexion_moves_no_twist_bone) {
  FakeRig fr = buildFakeRig();
  TwistController twist(fr.rig);
  Bone* bone = fr.thighTwistL;
  const Quat restLocal = bone->quaternion.clone();
  const Vec3 axis = segmentAxis(fr.thighL, fr.shinL);
  // Hip flexion: the thigh axis moves forward without rotating about itself.
  Vec3 target = axis;
  target.add(Vec3(0, 0, 0.8)).normalize();
  Quat parentInverse;
  fr.thighL->parent->getWorldQuaternion(parentInverse);
  parentInverse.invert();
  Vec3 axisLocal = axis;
  axisLocal.applyQuaternion(parentInverse);
  Vec3 targetLocal = target;
  targetLocal.applyQuaternion(parentInverse);
  Quat rot;
  rot.setFromUnitVectors(axisLocal, targetLocal);
  fr.thighL->quaternion.premultiply(rot);
  twist.update();
  LOCO_CHECK(bone->quaternion.angleTo(restLocal) < 1e-6);
}

LOCO_TEST(twist_count_and_reset) {
  FakeRig fr = buildFakeRig();
  TwistController twist(fr.rig);
  LOCO_CHECK(twist.count() == 4);  // left leg + left arm only in this rig
  const Quat restLocal = fr.shinTwistL->quaternion.clone();
  Quat rot;
  rot.setFromAxisAngle(Vec3(0, 1, 0), 1.0);
  fr.footL->quaternion.premultiply(rot);
  twist.update();
  LOCO_CHECK(fr.shinTwistL->quaternion.angleTo(restLocal) > 0.01);
  twist.reset();
  LOCO_CHECK_NEAR(fr.shinTwistL->quaternion.angleTo(restLocal), 0, 1e-9);
}
