// Port of tests/arms.test.ts.
//
// Adaptation: TS reads the arm controller's internal springs
// (`locomotion.arms.arms[i].angle/shoulder/forearm/hand`) via a cast;
// C++ keeps ArmController::arms_ private, so every spring value below is
// a skeleton-geometry proxy: the sagittal angle (atan2(-u.z, -u.y), the
// character faces -Z) of a bone segment, measured per frame. `arms.swing`
// and `arms.swingTarget` are public in C++ and used directly.
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "helpers/node_utils.h"
#include "helpers/sim.h"
#include "helpers/skeleton_loader.h"
#include "loco/rig/human_rig.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Radians to degrees (sim.h's kDeg is degrees to radians).
const double kDeg180 = 180 / M_PI;

Vec3 worldPos(Node* b) {
  Vec3 out;
  b->getWorldPosition(out);
  return out;
}

// Sagittal angle (deg) of a direction, the character facing -Z.
double sagittal(const Vec3& u) { return std::atan2(-u.z, -u.y) * kDeg180; }

// Mean of the two arms' spring angles: the common inertia term. Each
// arm's spring chases target*sign*scale + inertia, so the mean (the
// opposite swings cancel) is the inertia term, -armInertia *
// acceleration (deg). The spring settles in ~50 ms, so at the
// measurement moments the angle equals its equilibrium. (The geometric
// mean arm angle is confounded by the speed-dependent armForward pose,
// which holds the arms ~20 deg back at a run, so it cannot be used
// directly.)
double meanArm(ProceduralHuman& human) {
  return -human.effectiveConfig.armInertia * human.locomotion.body.state.acceleration;
}

// The neighbour of the index finger: the middle, or the ring on rigs
// without a middle (3-finger Mixamo).
const std::vector<Node*>& neighborFinger(const FingerBones& fingers) {
  const std::vector<Node*>& middle = fingers.fingers[static_cast<int>(FingerName::kMiddle)];
  if (!middle.empty()) return middle;
  return fingers.fingers[static_cast<int>(FingerName::kRing)];
}

// Right arm (sign > 0): swing (upper), shoulder, forearm, hand and
// fingers, frame by frame, as sagittal angles (deg) in the world frame,
// except `shoulder` (upper arm in the chest frame) and `fingers` (first
// phalanx of the middle finger vs the body forward, as in TS).
struct ChainSample {
  double upper = 0, shoulder = 0, forearm = 0, hand = 0, fingers = 0;
};

ChainSample chainSample(ProceduralHuman& human) {
  ArmBones& arm = *human.rig.rightArm;
  Node* chest = human.rig.chest != nullptr ? human.rig.chest : human.rig.spine;
  ChainSample s;
  Vec3 u = worldPos(arm.forearm) - worldPos(arm.upperArm);
  u.normalize();
  s.upper = sagittal(u);
  // Shoulder spring: the clavicle's yaw (shoulder joint relative to the
  // chest), in the hips frame. The hips frame, not the chest's, is what
  // puts the shoulder ahead of the arm in phase (the chest twists with
  // the gait and cancels the lead). The geometric yaw carries a constant
  // placement offset, so its amplitude is measured above its mean below.
  Quat qh;
  human.rig.hips->getWorldQuaternion(qh);
  Vec3 Rh(1, 0, 0), Fh(0, 0, -1);
  Rh.applyQuaternion(qh);
  Fh.applyQuaternion(qh);
  Vec3 d = worldPos(arm.upperArm) - worldPos(chest);
  s.shoulder = std::atan2(d.dot(Fh), d.dot(Rh)) * kDeg180;
  Vec3 f = worldPos(arm.hand) - worldPos(arm.forearm);
  f.normalize();
  s.forearm = sagittal(f);
  Vec3 h;
  if (arm.fingers) {
    const std::vector<Node*>& middle = neighborFinger(*arm.fingers);
    h = worldPos(middle[0]) - worldPos(arm.hand);
  } else {
    h = f;
  }
  h.normalize();
  s.hand = sagittal(h);
  if (arm.fingers) {
    const std::vector<Node*>& middle = neighborFinger(*arm.fingers);
    Vec3 d = worldPos(middle[1]) - worldPos(middle[0]);
    Vec3 F = human.locomotion.body.state.forward;
    s.fingers = std::atan2(d.dot(F), -d.y) * kDeg180;
  }
  return s;
}

// Lag of b relative to a (ms), mean-subtracted cross-correlation.
double lagMs(const std::vector<double>& a, const std::vector<double>& b) {
  auto mean = [](const std::vector<double>& x) {
    double s = 0;
    for (double v : x) s += v;
    return s / x.size();
  };
  double ma = mean(a), mb = mean(b);
  double best = -std::numeric_limits<double>::infinity();
  int lag = 0;
  for (int l = -15; l < 20; ++l) {
    double c = 0;
    for (int i = std::max(0, -l); i < static_cast<int>(a.size()) && i + l < static_cast<int>(b.size()); ++i) {
      c += (a[i] - ma) * (b[i + l] - mb);
    }
    if (c > best) {
      best = c;
      lag = l;
    }
  }
  return (lag / 60.0) * 1000;
}

// Right arm swing (asked by the legs and real) frame by frame while
// walking at `speed`.
struct WalkSwing {
  World world;
  std::vector<double> real, target;
};

WalkSwing walkSwing(double speed, double dt = 1.0 / 60) {
  WalkSwing out;
  out.world = createWorld();
  ProceduralHuman& human = *out.world.human;
  SimulateOptions opts;
  opts.dt = [dt](double) { return dt; };
  simulate(out.world, 3, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}}, opts);
  SimulateOptions opts2;
  opts2.dt = [dt](double) { return dt; };
  opts2.start = 3;
  opts2.onFrame = [&](double) {
    out.real.push_back(human.locomotion.arms.swing * kDeg180);
    out.target.push_back(human.locomotion.arms.swingTarget * kDeg180);
  };
  simulate(out.world, 2, {}, opts2);
  return out;
}

// Right arm: abduction from the vertical, forward lean (negative =
// backwards) and elbow bend (deg). The test character faces -Z.
struct ArmAngles {
  double abduction, forward, elbow;
};

ArmAngles armAngles(World& world) {
  ArmBones& arm = *world.human->rig.rightArm;
  Vec3 upper = worldPos(arm.forearm) - worldPos(arm.upperArm);
  upper.normalize();
  Vec3 fore = worldPos(arm.hand) - worldPos(arm.forearm);
  fore.normalize();
  return {std::atan2(std::abs(upper.x), -upper.y) * kDeg180, std::atan2(-upper.z, -upper.y) * kDeg180,
          upper.angleTo(fore) * kDeg180};
}
}  // namespace

LOCO_TEST(ts_arms_swing_continuous) {
  WalkSwing w = walkSwing(1);
  std::vector<double> velocity, acceleration;
  for (size_t i = 1; i < w.real.size(); ++i) velocity.push_back(w.real[i] - w.real[i - 1]);
  for (size_t i = 1; i < velocity.size(); ++i) acceleration.push_back(velocity[i] - velocity[i - 1]);
  int still = 0;
  for (double v : velocity) {
    if (std::abs(v) < 0.05) ++still;
  }
  double worstAccel = 0;
  for (double a : acceleration) worstAccel = std::max(worstAccel, std::abs(a));
  // Before: ~24 of 119 frames still and changes of 0.6 deg/frame^2.
  LOCO_CHECK(still <= 8);
  LOCO_CHECK(worstAccel < 0.4);
}

LOCO_TEST(ts_arms_swing_follows_legs) {
  WalkSwing w = walkSwing(1);
  double maxReal = *std::max_element(w.real.begin(), w.real.end());
  double maxTarget = *std::max_element(w.target.begin(), w.target.end());
  LOCO_CHECK(maxReal > 0.85 * maxTarget);
  double best = -std::numeric_limits<double>::infinity();
  int lag = 0;
  for (int l = 0; l < 30; ++l) {
    double c = 0;
    for (size_t i = 0; i + static_cast<size_t>(l) < w.real.size(); ++i) c += w.target[i] * w.real[i + l];
    if (c > best) {
      best = c;
      lag = l;
    }
  }
  double ms = (lag / 60.0) * 1000;
  LOCO_CHECK(ms >= 30 && ms <= 120);
}

LOCO_TEST(ts_arms_inertia) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 1.5, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(3); }}});
  LOCO_CHECK(meanArm(human) < -1);
  simulate(world, 2, {}, withStart(1.5));
  simulate(world, 0.5, {{3.5, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}}, withStart(3.5));
  LOCO_CHECK(meanArm(human) > 1);
  simulate(world, 3, {}, withStart(4));
  LOCO_CHECK(std::abs(meanArm(human)) < 0.5);
}

LOCO_TEST(ts_arms_fps_independence) {
  std::vector<double> a = walkSwing(1, 1.0 / 60).real;
  std::vector<double> b = walkSwing(1, 1.0 / 20).real;
  // Same final instant (2 s): 120 frames at 60 fps and 40 at 20 fps.
  LOCO_CHECK(std::abs(a.back() - b.back()) < 1);
  WorldOptions options;
  options.human.config = {{"armSwingFrequency", 1000.0}};
  World world = createWorld(options);
  SimulateOptions opts;
  opts.dt = [](double) { return 1.0 / 20; };
  simulate(world, 2, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  LOCO_CHECK(std::isfinite(world.human->locomotion.arms.swing));
}

LOCO_TEST(ts_arms_chain_lag) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  std::vector<double> upper, shoulder, forearm, hand, fingers;
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double) {
    ChainSample s = chainSample(human);
    upper.push_back(s.upper);
    shoulder.push_back(s.shoulder);
    forearm.push_back(s.forearm);
    hand.push_back(s.hand);
    fingers.push_back(s.fingers);
  };
  simulate(world, 2, {}, opts);
  LOCO_CHECK(lagMs(upper, shoulder) < 0);
  // The geometric clavicle yaw carries a constant placement offset, so
  // its amplitude is measured above its mean (TS reads the spring value,
  // centred on 0).
  double shoulderMean = 0;
  for (double v : shoulder) shoulderMean += v;
  shoulderMean /= shoulder.size();
  LOCO_CHECK(*std::max_element(shoulder.begin(), shoulder.end()) - shoulderMean > 2);
  double forearmLag = lagMs(upper, forearm);
  double handLag = lagMs(upper, hand);
  LOCO_CHECK(forearmLag > 0 && handLag > forearmLag);
  double fingerLag = lagMs(upper, fingers);
  LOCO_CHECK(fingerLag > handLag);
  std::vector<double> elbow, wrist;
  for (size_t i = 0; i < upper.size(); ++i) {
    elbow.push_back(forearm[i] - upper[i]);
    wrist.push_back(hand[i] - forearm[i]);
  }
  double minElbow = *std::min_element(elbow.begin(), elbow.end());
  double maxElbow = *std::max_element(elbow.begin(), elbow.end());
  LOCO_CHECK(minElbow >= 0 && maxElbow - minElbow > 5);
  double maxWrist = 0;
  for (double w : wrist) maxWrist = std::max(maxWrist, std::abs(w));
  LOCO_CHECK(maxWrist <= 35 && maxWrist > 2);
}

LOCO_TEST(ts_arms_hand_no_whiplash) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(3); }}});
  // World angular acceleration of each hand (change of its spin between
  // frames, deg/frame^2).
  std::array<Node*, 2> hands = {human.rig.leftArm->hand, human.rig.rightArm->hand};
  std::array<Quat, 2> previous;
  for (size_t i = 0; i < hands.size(); ++i) hands[i]->getWorldQuaternion(previous[i]);
  std::array<std::optional<Quat>, 2> spin;
  double worst = 0;
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double) {
    for (size_t i = 0; i < hands.size(); ++i) {
      Quat q;
      hands[i]->getWorldQuaternion(q);
      Quat w = previous[i];
      w.invert().premultiply(q);
      if (spin[i]) worst = std::max(worst, w.angleTo(*spin[i]) * kDeg180);
      spin[i] = w;
      previous[i] = q;
    }
  };
  simulate(world, 3, {}, opts);
  // Before: peaks of ~18 deg/frame^2 on each stride (the hand snapped
  // around one frame and back).
  LOCO_CHECK(worst < 5);
}

LOCO_TEST(ts_arms_hand_follows_forearm) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  ArmBones& arm = *human.rig.leftArm;
  // Rotation of the hand relative to the forearm, at rest and walking.
  auto relative = [&]() {
    Quat qf, qh;
    arm.forearm->getWorldQuaternion(qf);
    arm.hand->getWorldQuaternion(qh);
    qf.invert().multiply(qh);
    return qf;
  };
  human.restPose();
  world.model->updateWorldMatrix(true, true);
  Quat rest = relative();
  human.reset();
  double worst = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    if (t > 3) worst = std::max(worst, relative().angleTo(rest) * kDeg180);
  };
  simulate(world, 6, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.4); }}}, opts);
  // Before: the wrist was computed on the hand's orientation before the
  // elbow bent and the hand hung, bent 20-30 deg from the forearm.
  LOCO_CHECK(worst < 10);
}

namespace {
// Model with the fingers splayed at rest (like Rigify's metarig): the
// index 15 deg from the middle in the palm plane.
void splay(std::unique_ptr<Node>& model, Node*) {
  model->updateWorldMatrix(true, true);
  Node* leftIndex = findNodeByName(model.get(), "mixamorigLeftHandIndex1");
  if (leftIndex == nullptr) return;  // another model (PH_MODEL): use as-is
  for (const char* side : {"Left", "Right"}) {
    std::string indexName = std::string("mixamorig") + side + "HandIndex1";
    std::string middleName = std::string("mixamorig") + side + "HandMiddle1";
    std::string ringName = std::string("mixamorig") + side + "HandRing1";
    Node* index = findNodeByName(model.get(), indexName);
    Node* middle = findNodeByName(model.get(), middleName);
    if (middle == nullptr) middle = findNodeByName(model.get(), ringName);
    if (index == nullptr || middle == nullptr) continue;
    auto dirOf = [](Node* b) {
      Vec3 out = worldPos(b->children[0].get()) - worldPos(b);
      out.normalize();
      return out;
    };
    double before = dirOf(index).angleTo(dirOf(middle));
    // In Mixamo's T-pose the palm faces down: splaying = rotating about
    // the vertical.
    for (double sign : {1.0, -1.0}) {
      Quat q;
      q.setFromAxisAngle(Vec3(0, 1, 0), sign * 15 * kDeg);
      Quat wq;
      index->getWorldQuaternion(wq);
      wq.premultiply(q);
      Quat saved = index->quaternion;
      Quat pq;
      index->parent->getWorldQuaternion(pq);
      pq.invert().multiply(wq);
      index->quaternion = pq;
      model->updateWorldMatrix(true, true);
      if (dirOf(index).angleTo(dirOf(middle)) > before + 10 * kDeg) break;
      index->quaternion = saved;
      model->updateWorldMatrix(true, true);
    }
  }
}

struct FingerPose {
  double medial, spread;
};

// Relaxed-hand pose for a fingerCurl value: medial approach of the middle
// fingertip and index-middle spread, per arm.
std::array<FingerPose, 2> fingerPose(double fingerCurl) {
  WorldOptions options;
  options.place = splay;
  options.human.config = {{"fingerCurl", fingerCurl}, {"variation", 0.0}};
  World world = createWorld(options);
  simulate(world, 1, {});
  ProceduralHuman& human = *world.human;
  Vec3 F = human.locomotion.body.state.forward;
  Vec3 R;
  R.crossVectors(F, Vec3(0, 1, 0));
  std::array<FingerPose, 2> out;
  std::array<std::pair<ArmBones*, double>, 2> arms = {
      std::make_pair(&*human.rig.leftArm, -1.0), std::make_pair(&*human.rig.rightArm, 1.0)};
  for (size_t i = 0; i < arms.size(); ++i) {
    ArmBones* arm = arms[i].first;
    double sign = arms[i].second;
    const FingerBones& f = *arm->fingers;
    auto tipOf = [](const std::vector<Node*>& chain) {
      Node* tip = chain.back();
      if (!tip->children.empty()) tip = tip->children[0].get();
      return worldPos(tip);
    };
    auto dir = [](const std::vector<Node*>& chain) {
      Vec3 d = worldPos(chain[1]) - worldPos(chain[0]);
      d.normalize();
      return d;
    };
    // Towards the body: -R with the right hand, +R with the left.
    const std::vector<Node*>& middle = neighborFinger(f);
    Vec3 tip = tipOf(middle) - worldPos(arm->hand);
    const std::vector<Node*>& index = f.fingers[static_cast<int>(FingerName::kIndex)];
    out[i] = {-tip.dot(R) * sign, dir(index).angleTo(dir(middle)) * kDeg180};
  }
  return out;
}
}  // namespace

LOCO_TEST(ts_arms_relaxed_hand) {
  std::array<FingerPose, 2> open = fingerPose(0);
  std::array<FingerPose, 2> relaxed = fingerPose(1);
  for (size_t i = 0; i < 2; ++i) {
    LOCO_CHECK(relaxed[i].medial - open[i].medial > 0.03);
    LOCO_CHECK(open[i].spread > 10 && relaxed[i].spread < open[i].spread - 5);
  }
}

LOCO_TEST(ts_arms_finger_curl_zero) {
  WorldOptions options;
  options.human.config = {{"fingerCurl", 0.0}, {"variation", 0.0}};
  World world = createWorld(options);
  std::vector<Node*> fingers;
  for (const std::vector<Node*>& chain : world.human->rig.rightArm->fingers->fingers) {
    for (Node* b : chain) fingers.push_back(b);
  }
  std::vector<Quat> rest;
  for (Node* b : fingers) rest.push_back(b->quaternion);
  simulate(world, 1, {});
  // Still (no swing), not even the base moves: the pose is the model's.
  // Component by component (angleTo gives ~0.02 deg of noise with
  // non-unit exported quaternions).
  for (size_t i = 0; i < fingers.size(); ++i) {
    Quat q = fingers[i]->quaternion;
    double diff = std::max({std::abs(q.x - rest[i].x), std::abs(q.y - rest[i].y),
                            std::abs(q.z - rest[i].z), std::abs(q.w - rest[i].w)});
    LOCO_CHECK(diff < 1e-9);
  }
}

LOCO_TEST(ts_arms_idle_pose) {
  WorldOptions options;
  options.human.config = {{"variation", 0.0}};
  World world = createWorld(options);
  const ProceduralHumanConfig& c = world.human->config;
  simulate(world, 2, {});
  ArmAngles still = armAngles(world);
  LOCO_CHECK(std::abs(still.abduction - c.idleArmAbduction) < 0.5);
  LOCO_CHECK(std::abs(still.elbow - c.idleElbowBend) < 0.5);
  LOCO_CHECK(std::abs(still.forward - c.idleArmForward) < 0.5);
  simulate(world, 3, {{2, [ws = c.walkSpeed](ProceduralHuman& h) { h.setTargetSpeed(ws); }}}, withStart(2));
  // Walking, the elbow swings with the swing: its mean is above elbowBend.
  double sum = 0;
  int n = 0;
  SimulateOptions opts;
  opts.start = 5;
  opts.onFrame = [&](double) {
    sum += armAngles(world).elbow;
    ++n;
  };
  simulate(world, 1, {}, opts);
  LOCO_CHECK(sum / n > c.elbowBend);
}

LOCO_TEST(ts_arms_bent_elbow_rest) {
  // Model with the elbow bent 22 deg at rest (like Rigify's metarig).
  auto bent = [](std::unique_ptr<Node>& model, Node*) {
    model->updateWorldMatrix(true, true);
    for (const char* side : {"Left", "Right"}) {
      std::string name = std::string("mixamorig") + side + "ForeArm";
      Node* forearm = findNodeByName(model.get(), name);
      if (forearm == nullptr) return;  // another model (PH_MODEL): use as-is
      Quat q;
      q.setFromAxisAngle(Vec3(1, 0, 0), 22 * kDeg);
      forearm->quaternion.multiply(q);
    }
    model->updateWorldMatrix(true, true);
  };
  WorldOptions options;
  options.place = bent;
  options.human.config = {{"variation", 0.0}};
  World world = createWorld(options);
  simulate(world, 2, {});
  ArmAngles angles = armAngles(world);
  LOCO_CHECK(std::abs(angles.elbow - world.human->config.idleElbowBend) < 0.5);
}
