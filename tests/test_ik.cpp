// Port of tests/ik.test.ts, plus direct TwoBoneIK checks on a synthetic chain.
// The C++ port has no mapHumanRig yet, so the skeleton rig is built here from
// tests/data/skeleton_data.h (same rest pose as the TS test model).
#include <cmath>
#include <memory>
#include <vector>

#include "data/skeleton_data.h"
#include "loco/ik/leg_ik.h"
#include "loco/ik/two_bone_ik.h"
#include "loco/rig/human_rig.h"
#include "test_harness.h"

using namespace loco;
using namespace loco::test_data;

namespace {

struct SkeletonRig {
  std::unique_ptr<Node> scene;
  std::vector<Node*> nodes;
  HumanRig rig;
};

Node* findNode(const std::vector<Node*>& nodes, const char* name) {
  for (Node* n : nodes) {
    if (n->name == name) return n;
  }
  return nullptr;
}

SkeletonRig buildSkeletonRig() {
  SkeletonRig out;
  out.scene = std::make_unique<Node>("Scene");
  out.nodes.resize(kSkeletonNodeCount, nullptr);
  std::vector<std::unique_ptr<Node>> holders(kSkeletonNodeCount);
  for (int i = 0; i < kSkeletonNodeCount; ++i) {
    const SkeletonNode& d = kSkeletonNodes[i];
    auto node = std::make_unique<Node>(d.name);
    node->position.set(d.px, d.py, d.pz);
    node->quaternion.set(d.qx, d.qy, d.qz, d.qw);
    node->scale.set(d.sx, d.sy, d.sz);
    node->isBone = d.isBone;
    out.nodes[i] = node.get();
    holders[i] = std::move(node);
  }
  for (int i = 0; i < kSkeletonNodeCount; ++i) {
    Node* parent = kSkeletonNodes[i].parent >= 0 ? out.nodes[kSkeletonNodes[i].parent] : out.scene.get();
    parent->add(std::move(holders[i]));
  }
  // ik.test.ts setup: drop the rounding of bone scales in some exported rigs
  // (Mixamo via Blender: thighs at 0.999993), which alone skews the foot.
  auto fixScale = [](Node* n) {
    if (std::abs(n->scale.x - 1) < 1e-4 && std::abs(n->scale.y - 1) < 1e-4 && std::abs(n->scale.z - 1) < 1e-4)
      n->scale.set(1, 1, 1);
  };
  fixScale(out.scene.get());
  for (Node* n : out.nodes) fixScale(n);
  out.scene->updateWorldMatrix(true, true);

  out.rig.root = out.scene.get();
  out.rig.hips = findNode(out.nodes, "mixamorigHips");
  out.rig.left.thigh = findNode(out.nodes, "mixamorigLeftUpLeg");
  out.rig.left.shin = findNode(out.nodes, "mixamorigLeftLeg");
  out.rig.left.foot = findNode(out.nodes, "mixamorigLeftFoot");
  out.rig.left.toe = findNode(out.nodes, "mixamorigLeftToeBase");
  out.rig.right.thigh = findNode(out.nodes, "mixamorigRightUpLeg");
  out.rig.right.shin = findNode(out.nodes, "mixamorigRightLeg");
  out.rig.right.foot = findNode(out.nodes, "mixamorigRightFoot");
  out.rig.right.toe = findNode(out.nodes, "mixamorigRightToeBase");
  return out;
}

struct LegSetup {
  SkeletonRig model;
  Vec3 forward;
  Vec3 hip, ankle;
  double reach = 0;
};

LegSetup setupLeg() {
  LegSetup s;
  s.model = buildSkeletonRig();
  estimateForward(s.model.rig, "toes", s.forward);
  s.model.rig.left.thigh->getWorldPosition(s.hip);
  s.model.rig.left.foot->getWorldPosition(s.ankle);
  Vec3 knee;
  s.model.rig.left.shin->getWorldPosition(knee);
  s.reach = s.hip.distanceTo(knee) + knee.distanceTo(s.ankle);
  return s;
}

// Straight-down chain: hip (0,0,0), knee (0,-0.4,0), ankle (0,-0.8,0).
struct SimpleChain {
  std::unique_ptr<Node> root;
  Node* middle = nullptr;
  Node* end = nullptr;
};

SimpleChain makeChain() {
  SimpleChain chain;
  chain.root = std::make_unique<Node>("thigh");
  chain.root->position.set(0, 0, 0);
  auto middle = std::make_unique<Node>("shin");
  middle->position.set(0, -0.4, 0);
  chain.middle = middle.get();
  auto end = std::make_unique<Node>("foot");
  end->position.set(0, -0.4, 0);
  chain.end = end.get();
  chain.middle->add(std::move(end));
  chain.root->add(std::move(middle));
  chain.root->updateWorldMatrix(true, true);
  return chain;
}

TwoBoneIKInput chainInput(SimpleChain& chain, const Vec3& target, const Vec3& pole) {
  TwoBoneIKInput input;
  input.rootBone = chain.root.get();
  input.middleBone = chain.middle;
  input.endBone = chain.end;
  input.target = target;
  input.poleTarget = pole;
  return input;
}

}  // namespace

// --- Port of tests/ik.test.ts -------------------------------------------

LOCO_TEST(ik_reaches_targets_and_bends_knee_forward) {
  LegSetup s = setupLeg();
  LegIK ik(s.model.rig.left, s.forward);
  const Vec3 targets[3] = {
      s.ankle + Vec3(0, 0.25, 0),
      s.ankle + s.forward * 0.3 + Vec3(0, 0.15, 0),
      s.ankle + s.forward * (-0.25) + Vec3(0.05, 0.3, 0),
  };
  for (const Vec3& target : targets) {
    Vec3 pole = s.hip + s.forward * 1.0;
    TwoBoneIKResult result = ik.solve(target, pole);
    LOCO_CHECK(result.reachable);
    LOCO_CHECK(result.error < 1e-6);
    Vec3 foot;
    s.model.rig.left.foot->getWorldPosition(foot);
    LOCO_CHECK(foot.distanceTo(target) < 1e-6);
    // The knee ends up ahead of the hip → ankle line.
    Vec3 knee;
    s.model.rig.left.shin->getWorldPosition(knee);
    Vec3 line = target - s.hip;
    line.normalize();
    Vec3 offset = knee - s.hip;
    offset.addScaledVector(line, -offset.dot(line));
    LOCO_CHECK(offset.dot(s.forward) > 0);
  }
}

LOCO_TEST(ik_out_of_reach_stretches_leg) {
  LegSetup s = setupLeg();
  LegIK ik(s.model.rig.left, s.forward);
  Vec3 target = s.hip + Vec3(0, -(s.reach + 0.2), 0.1);
  TwoBoneIKResult result = ik.solve(target, s.hip + Vec3(0, 0, -1));
  LOCO_CHECK(!result.reachable);
  Vec3 foot;
  s.model.rig.left.foot->getWorldPosition(foot);
  // The solver stops at 99.99% of the reach (the knee is never quite straight: avoids the singularity).
  LOCO_CHECK_NEAR(foot.distanceTo(s.hip), s.reach * (1 - 1e-4), 1e-6);
  LOCO_CHECK_NEAR(result.error, foot.distanceTo(target), 1e-9);
  // The foot ends up on the hip → target line.
  Vec3 dir = target - s.hip;
  dir.normalize();
  Vec3 footDir = foot - s.hip;
  footDir.normalize();
  LOCO_CHECK(footDir.angleTo(dir) < 1e-6);
}

LOCO_TEST(ik_preserves_requested_foot_rotation) {
  LegSetup s = setupLeg();
  LegIK ik(s.model.rig.left, s.forward);
  Quat footQ;
  s.model.rig.left.foot->getWorldQuaternion(footQ);
  Quat wanted;
  wanted.setFromAxisAngle(Vec3(1, 0, 0), 0.3);
  wanted.multiply(footQ);
  ik.solve(s.ankle + Vec3(0, 0.2, 0), s.hip + s.forward * 1.0, wanted);
  Quat got;
  s.model.rig.left.foot->getWorldQuaternion(got);
  // < 0.006°: exact except for the rounding of the scales of some exported rigs.
  LOCO_CHECK(got.angleTo(wanted) < 1e-4);
}

// --- Direct TwoBoneIK checks on a synthetic chain -----------------------

LOCO_TEST(two_bone_ik_direct_known_target) {
  SimpleChain chain = makeChain();
  TwoBoneIK solver;
  const Vec3 target(0.3, -0.6, 0);
  TwoBoneIKResult result = solver.solve(chainInput(chain, target, Vec3(0, 0, -1)));
  LOCO_CHECK(result.reachable);
  LOCO_CHECK(result.error < 1e-9);
  Vec3 ankle, knee;
  chain.end->getWorldPosition(ankle);
  chain.middle->getWorldPosition(knee);
  LOCO_CHECK(ankle.distanceTo(target) < 1e-9);
  // Analytic knee from the law of cosines: hip + dir·(lenAB·cosA) + poleDir·(lenAB·sinA).
  const double d = std::sqrt(0.3 * 0.3 + 0.6 * 0.6);
  const double cosA = d / 0.8;
  const double sinA = std::sqrt(1 - cosA * cosA);
  Vec3 dir = target.clone().normalize();
  const Vec3 expectedKnee = dir * (0.4 * cosA) + Vec3(0, 0, -1) * (0.4 * sinA);
  LOCO_CHECK(knee.distanceTo(expectedKnee) < 1e-9);
  LOCO_CHECK(knee.z < 0);  // the knee bends towards the pole
  // The end orientation is preserved by default: still identity.
  Quat q;
  chain.end->getWorldQuaternion(q);
  LOCO_CHECK(q.angleTo(Quat()) < 1e-12);
}

LOCO_TEST(two_bone_ik_target_at_hip) {
  SimpleChain chain = makeChain();
  TwoBoneIK solver;
  TwoBoneIKResult result = solver.solve(chainInput(chain, Vec3(0, 0, 0), Vec3(0, 0, -1)));
  LOCO_CHECK(result.reachable);  // equal leg lengths: min reach is 0
  // The chain stops at minReach + maxReach·1e-4 from the hip (never fully folded).
  LOCO_CHECK_NEAR(result.error, 0.8 * 1e-4, 1e-9);
  Vec3 ankle;
  chain.end->getWorldPosition(ankle);
  LOCO_CHECK_NEAR(ankle.distanceTo(Vec3(0, 0, 0)), 0.8 * 1e-4, 1e-9);
}

LOCO_TEST(two_bone_ik_unreachable_target) {
  SimpleChain chain = makeChain();
  TwoBoneIK solver;
  const Vec3 target(0, -2, 0);
  TwoBoneIKResult result = solver.solve(chainInput(chain, target, Vec3(0, 0, -1)));
  LOCO_CHECK(!result.reachable);
  Vec3 ankle;
  chain.end->getWorldPosition(ankle);
  LOCO_CHECK_NEAR(ankle.distanceTo(Vec3(0, 0, 0)), 0.8 * (1 - 1e-4), 1e-9);
  LOCO_CHECK_NEAR(result.error, 2.0 - 0.8 * (1 - 1e-4), 1e-9);
}

LOCO_TEST(two_bone_ik_hinge_axis_and_no_preserve) {
  SimpleChain chain = makeChain();
  TwoBoneIK solver;
  const Vec3 target(0.3, -0.6, 0);
  TwoBoneIKInput input = chainInput(chain, target, Vec3(0, 0, -1));
  input.hingeAxis = Vec3(1, 0, 0);
  input.preserveEndRotation = false;
  TwoBoneIKResult result = solver.solve(input);
  LOCO_CHECK(result.reachable);
  LOCO_CHECK(result.error < 1e-9);
  Vec3 ankle, knee;
  chain.end->getWorldPosition(ankle);
  chain.middle->getWorldPosition(knee);
  LOCO_CHECK(ankle.distanceTo(target) < 1e-9);
  const double d = std::sqrt(0.3 * 0.3 + 0.6 * 0.6);
  const double cosA = d / 0.8;
  const double sinA = std::sqrt(1 - cosA * cosA);
  Vec3 dir = target.clone().normalize();
  const Vec3 expectedKnee = dir * (0.4 * cosA) + Vec3(0, 0, -1) * (0.4 * sinA);
  LOCO_CHECK(knee.distanceTo(expectedKnee) < 1e-9);
  // Without preserveEndRotation the foot takes the orientation the chain gives it.
  Quat q;
  chain.end->getWorldQuaternion(q);
  LOCO_CHECK(q.angleTo(Quat()) > 1e-3);
}
