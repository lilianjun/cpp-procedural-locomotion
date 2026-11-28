// Port of tests/trunk.test.ts.
//
// Adaptation: TS reads the torso controller's internal springs
// (`locomotion.torso.springs.spineYaw/spineRoll/spinePitch/chestYaw`)
// via a cast. C++ keeps TorsoController::springs_ private except for
// `chestYaw()` (added for this test — the chest-follows-pelvis lag test
// needs the real spring: the shoulder-line geometry proxy peaks at lag 0
// in both TS and C++, while the spring peaks at lag 3); the remaining
// spring values below are skeleton-geometry proxies: the spine pitch is
// the trunk's sagittal angle (neck−hips), the spine roll is the trunk's
// lateral tilt. `loco.pelvis.angles` is public and used directly.
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double kDeg180 = 180 / M_PI;

Vec3 worldPos(Node* b) {
  Vec3 out;
  b->getWorldPosition(out);
  return out;
}

// Pelvis yaw (deg), as in TS (negated).
double pelvisYaw(ProceduralHuman& human) {
  return -human.locomotion.pelvis.angles.yaw * kDeg180;
}

// Chest twist (deg): the chestYaw spring value, as in TS.
double chestTwist(ProceduralHuman& human) {
  return human.locomotion.torso.chestYaw() * kDeg180;
}

// Trunk pitch (deg): the neck-hips direction's sagittal angle.
// Proxy for the spinePitch spring (its oscillation; the mean lean is
// the trunk's forward lean, not the spring's oscillation).
double trunkPitch(ProceduralHuman& human) {
  Vec3 F = human.locomotion.body.state.forward;
  Vec3 up = worldPos(human.rig.neck) - worldPos(human.rig.hips);
  return std::atan2(up.dot(F), up.y) * kDeg180;
}

// Trunk lateral tilt (deg): the neck-spine direction vs the body's
// right axis. Proxy for the spineRoll spring.
double trunkTilt(ProceduralHuman& human) {
  Vec3 F = human.locomotion.body.state.forward;
  Vec3 R;
  R.crossVectors(F, Vec3(0, 1, 0));
  Vec3 up = worldPos(human.rig.neck) - worldPos(human.rig.spine);
  up.normalize();
  return std::asin(up.dot(R)) * kDeg180;
}

// Pelvis yaw, chest twist, trunk pitch and trunk tilt, frame by frame
// walking at `speed`.
struct TrunkRecord {
  std::vector<double> pelvis, chest, pitch, roll;
};

TrunkRecord record(double speed, ConfigPatch config = {}) {
  WorldOptions options;
  options.human.config = config;
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  simulate(world, 3, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}});
  TrunkRecord out;
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double) {
    out.pelvis.push_back(pelvisYaw(human));
    out.chest.push_back(chestTwist(human));
    out.pitch.push_back(trunkPitch(human));
    out.roll.push_back(trunkTilt(human));
  };
  simulate(world, 3, {}, opts);
  return out;
}

double rangeOf(const std::vector<double>& a) {
  return *std::max_element(a.begin(), a.end()) - *std::min_element(a.begin(), a.end());
}

double maxJerk(const std::vector<double>& a) {
  std::vector<double> v;
  for (size_t i = 1; i < a.size(); ++i) v.push_back(a[i] - a[i - 1]);
  double worst = 0;
  for (size_t i = 1; i < v.size(); ++i) worst = std::max(worst, std::abs(v[i] - v[i - 1]));
  return worst;
}

// Centred moving average (window of `n` samples).
std::vector<double> smooth(const std::vector<double>& values, int n) {
  int half = n / 2;
  std::vector<double> out;
  for (size_t i = 0; i < values.size(); ++i) {
    size_t from = i < static_cast<size_t>(half) ? 0 : i - half;
    size_t to = std::min(values.size(), i + half + 1);
    double s = 0;
    for (size_t j = from; j < to; ++j) s += values[j];
    out.push_back(s / (to - from));
  }
  return out;
}

// RMS of what oscillates with the steps (without the 1 s moving
// average, at 60 frames per second).
double oscillation(const std::vector<double>& v) {
  std::vector<double> s = smooth(v, 60);
  double sum = 0;
  for (size_t i = 0; i < v.size(); ++i) sum += (v[i] - s[i]) * (v[i] - s[i]);
  return std::sqrt(sum / v.size());
}

double meanOf(const std::vector<double>& v) {
  double s = 0;
  for (double x : v) s += x;
  return s / v.size();
}

// Lateral head travel (cm) and lateral trunk tilt (deg), end to end.
struct LateralSway {
  double head, tilt;
};

LateralSway lateralSway(double speed) {
  WorldOptions options;
  options.human.config = {{"variation", 0.0}};
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  simulate(world, 3, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}});
  std::vector<double> lateral, tilt;
  SimulateOptions opts;
  opts.start = 3;
  opts.onFrame = [&](double) {
    Vec3 F = human.locomotion.body.state.forward;
    Vec3 R;
    R.crossVectors(F, Vec3(0, 1, 0));
    Vec3 head = worldPos(human.rig.head) - human.position();
    lateral.push_back(head.dot(R) * 100);
    tilt.push_back(trunkTilt(human));
  };
  simulate(world, 2, {}, opts);
  return {rangeOf(lateral), rangeOf(tilt)};
}

// Walking at 1 m/s, on flat ground or up a 17 x 28 cm staircase
// (towards -Z): mean trunk lean (pelvis -> base of the neck) and head
// lean forward, and how much the head nod and roll and the shoulder
// line tilt oscillate with the steps (deg), from 3 to 8 s.
struct Posture {
  double trunk, head, nod, nodSpeed, sway, shoulders;
};

Posture posture(bool stairs) {
  WorldOptions options;
  options.human.config = {{"variation", 0.0}};
  options.buildTerrain = [stairs](Terrain& g) {
    if (!stairs) return;
    for (int k = 1; k <= 24; ++k) {
      g.addBox(Vec3(0, 0.085 * k, -2 - 0.28 * (k - 0.5)), Vec3(1.6, 0.17 * k, 0.28));
    }
  };
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  Quat hq;
  human.rig.head->getWorldQuaternion(hq);
  hq.invert();
  Vec3 restUp(0, 1, 0);
  restUp.applyQuaternion(hq);
  std::vector<double> trunk, pitch, roll, shoulders;
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    if (t < 3) return;
    Vec3 F = human.locomotion.body.state.forward;
    Vec3 R;
    R.crossVectors(F, Vec3(0, 1, 0));
    Vec3 up = worldPos(human.rig.neck) - worldPos(human.rig.hips);
    trunk.push_back(std::atan2(up.dot(F), up.y) * kDeg180);
    Quat q;
    human.rig.head->getWorldQuaternion(q);
    Vec3 head = restUp;
    head.applyQuaternion(q);
    pitch.push_back(std::atan2(head.dot(F), head.y) * kDeg180);
    roll.push_back(std::atan2(head.dot(R), head.y) * kDeg180);
    Vec3 line = worldPos(human.rig.leftArm->upperArm) - worldPos(human.rig.rightArm->upperArm);
    shoulders.push_back(std::asin(line.y / line.length()) * kDeg180);
  };
  simulate(world, 8, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  // Nod speed (deg/s, RMS).
  double speed = 0;
  for (size_t i = 1; i < pitch.size(); ++i) {
    double d = (pitch[i] - pitch[i - 1]) * 60;
    speed += d * d;
  }
  speed = std::sqrt(speed / (pitch.size() - 1));
  return {meanOf(trunk), meanOf(pitch), oscillation(pitch), speed, oscillation(roll), oscillation(shoulders)};
}
}  // namespace

LOCO_TEST(ts_trunk_chest_follows_pelvis) {
  TrunkRecord r = record(1);
  double best = -std::numeric_limits<double>::infinity();
  int lag = 0;
  for (int l = 0; l < 20; ++l) {
    double c = 0;
    for (size_t i = 0; i + static_cast<size_t>(l) < r.pelvis.size(); ++i) c += r.pelvis[i] * r.chest[i + l];
    if (c > best) {
      best = c;
      lag = l;
    }
  }
  double ms = (lag / 60.0) * 1000;
  LOCO_CHECK(ms >= 20 && ms <= 120);
}

LOCO_TEST(ts_trunk_smooth_sway) {
  TrunkRecord walk = record(1);
  LOCO_CHECK(rangeOf(walk.pitch) > 1 && rangeOf(walk.pitch) < 5);
  LOCO_CHECK(maxJerk(walk.pitch) < 0.8);
}

LOCO_TEST(ts_trunk_airborne_no_lean_back) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  double restPitch = trunkPitch(human);
  double back = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    if (human.airborne()) back = std::max(back, restPitch - trunkPitch(human));
  };
  simulate(world, 3, {{0.5, [](ProceduralHuman& h) { h.jump(); }}}, opts);
  LOCO_CHECK(back < 4);
}

LOCO_TEST(ts_trunk_head_lateral_sway) {
  // A walking person: the head moves about 3-5 cm side to side (in the
  // CMU walking takes, 4.8-5.3 cm with legs like the character's).
  LateralSway walk = lateralSway(1);
  LOCO_CHECK(walk.head < 6);
  LOCO_CHECK(walk.tilt < 4);
  LateralSway run = lateralSway(3);
  LOCO_CHECK(run.head < 4);
  LOCO_CHECK(run.tilt < 5);
}

LOCO_TEST(ts_trunk_posture_nod) {
  Posture flat = posture(false);
  Posture up = posture(true);
  LOCO_CHECK(flat.nod > 0.3 && flat.nod < 1.5);
  LOCO_CHECK(flat.nodSpeed < 12 && up.nodSpeed < 12);
  LOCO_CHECK(flat.sway > 0.5 && flat.sway < 2);
  LOCO_CHECK(flat.shoulders > 0.6 && flat.shoulders < 1.6);
  LOCO_CHECK(up.nod > 0.3 && up.nod < 1.2);
  double trunk = up.trunk - flat.trunk;
  double head = up.head - flat.head;
  LOCO_CHECK(trunk > 5.5 && trunk < 9);
  LOCO_CHECK(head > -1 && head < 4);
}

LOCO_TEST(ts_trunk_gaze_stairs) {
  for (bool down : {false, true}) {
    WorldOptions options;
    options.human.config = {{"variation", 0.0}};
    options.buildTerrain = [down](Terrain& g) {
      for (int k = 1; k <= 8; ++k) {
        double h = down ? 0.17 * (9 - k) : 0.17 * k;
        g.addBox(Vec3(0, h / 2, -3 - 0.28 * (k - 0.5)), Vec3(1.6, h, 0.28));
      }
      g.addBox(Vec3(0, 0.68, down ? -1.5 : -3 - 2.24 - 1.5), Vec3(1.6, 1.36, 3));
    };
    options.place = [down](std::unique_ptr<Node>& model, Node*) {
      if (down) model->position.set(0, 1.36, -0.5);
    };
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    Quat hq;
    human.rig.head->getWorldQuaternion(hq);
    hq.invert();
    Vec3 restUp(0, 1, 0);
    restUp.applyQuaternion(hq);
    double far = 0, before = 0;
    std::vector<double> flight;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      Vec3 F = human.locomotion.body.state.forward;
      Quat q;
      human.rig.head->getWorldQuaternion(q);
      Vec3 head = restUp;
      head.applyQuaternion(q);
      double pitch = std::atan2(head.dot(F), head.y) * kDeg180;
      double d = -human.position().z - 3;  // from the first step
      if (d > -2.5 && d < -1.6) far = std::max(far, pitch);
      if (d > -0.4 && d < 0) before = std::max(before, pitch);
      if (d > 0.7 && d < 1.7) flight.push_back(pitch);
    };
    simulate(world, 9, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
    double mean = flight.empty() ? 0 : meanOf(flight);
    LOCO_CHECK(far < 4);
    LOCO_CHECK(before > 8);
    if (down) {
      LOCO_CHECK(mean > 5 && mean < 13);
    } else {
      LOCO_CHECK(mean < 4);
    }
  }
}
