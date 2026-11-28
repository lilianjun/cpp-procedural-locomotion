// Port of tests/slopes.test.ts.
//
// Adaptation: the TS ramps are ExtrudeGeometry wedges (a triangle
// (0,0)-(0,HEIGHT)-(run,0) extruded 1.4 m, rotated -90 deg about Y, so
// the ramp spans x in [-0.7, 0.7] and descends from the plateau at
// z = TOP_Z toward +Z). C++ has no meshes, so each ramp is a height
// function over its footprint (the Terrain's analytic heightfield);
// the plateau is an added box. The TS diagonal/narrow tests measure
// foot clearance and hip height with a separate RaycastGroundDetector
// over the terrain meshes; here the Terrain itself (its castDown) is
// the detector.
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

const double kDeg = M_PI / 180;
const double kDeg180 = 180 / M_PI;
const double HEIGHT = 1.2;
const double TOP_Z = -3;

Vec3 worldPos(Node* b) {
  Vec3 out;
  b->getWorldPosition(out);
  return out;
}

// Knee flexion (deg) from the thigh/shin/foot world positions.
double kneeAngle(ProceduralHuman& human, Side side) {
  LegBones& leg = human.rig.leg(side);
  Vec3 thigh = worldPos(leg.thigh), knee = worldPos(leg.shin), ankle = worldPos(leg.foot);
  Vec3 a = knee - thigh, b = ankle - knee;
  return a.angleTo(b) * kDeg180;
}

// A ramp of `deg` degrees: the sloped surface as a height function
// over x in [x0 - 0.7, x0 + 0.7], z in [z0, z0 + run], descending from
// HEIGHT at z0 toward +Z.
void addRamp(Terrain& g, double x0, double z0, double deg) {
  double run = HEIGHT / std::tan(deg * kDeg);
  double slope = std::tan(deg * kDeg);
  g.addHeightFn([x0, z0, run, slope](double x, double z) {
    if (std::abs(x - x0) > 0.7 || z < z0 || z > z0 + run) return std::numeric_limits<double>::quiet_NaN();
    return HEIGHT - (z - z0) * slope;
  });
}

// Plateau of 1.2 m (z from -6 to -3) with a ramp of `deg` degrees up
// to it toward +Z; the model starts at (0, 0, 5).
World rampWorld(double deg, ConfigPatch config = {}) {
  WorldOptions options;
  options.human.config = config;
  options.buildTerrain = [deg](Terrain& g) {
    g.addBox(Vec3(0, HEIGHT / 2, TOP_Z - 1.5), Vec3(3, HEIGHT, 3));
    addRamp(g, 0, TOP_Z, deg);
  };
  options.place = [](std::unique_ptr<Node>& model, Node*) { model->position.set(0, 0, 5); };
  World world = createWorld(options);
  world.human->reset();
  return world;
}

// Climbs to the plateau and back with moveTo: mean speed and max knee
// (of the swinging leg) on the ramp.
struct UpDown {
  double upSpeed, upKnee, downSpeed, downKnee;
  bool top, back;
};

UpDown upAndDown(double deg) {
  World world = rampWorld(deg);
  ProceduralHuman& human = *world.human;
  double run = HEIGHT / std::tan(deg * kDeg);
  struct Stats {
    double speed = 0, knee = 0;
    int n = 0;
  };
  Stats up, down;
  bool nowDown = false, top = false;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    double z = human.position().z;
    if (!(z > TOP_Z + 0.3 && z < TOP_Z + run - 0.3)) return;
    Stats& s = nowDown ? down : up;
    s.speed += human.speed();
    ++s.n;
    for (Side side : kSides) {
      if (human.footPhase(side) != FootPhase::kSwing) continue;
      s.knee = std::max(s.knee, kneeAngle(human, side));
    }
  };
  simulate(world, 32,
           {{0.2, [](ProceduralHuman& h) { h.moveTo(Vec3(0, HEIGHT, -5)); }},
            {14,
             [&](ProceduralHuman& h) {
               top = h.position().y > HEIGHT - 0.05;
               nowDown = true;
               h.moveTo(Vec3(0, 0, 5));
             }}},
           opts);
  auto done = [](const Stats& s) {
    return std::pair<double, double>{s.speed / std::max(s.n, 1), s.knee};
  };
  auto u = done(up), d = done(down);
  return {u.first, u.second, d.first, d.second, top,
          human.position().distanceTo(Vec3(0, 0, 5)) < 0.3};
}
}  // namespace

LOCO_TEST(ts_slopes_ramp_20) {
  // Before, it went up and down a 30 deg rock face at flat-ground
  // speed and stride: 40-70 cm per step, knees to the chest (up to
  // 150 deg).
  UpDown r = upAndDown(20);
  LOCO_CHECK(r.top && r.back);
  LOCO_CHECK(r.upSpeed > 0.5 && r.upSpeed < 1);
  LOCO_CHECK(r.upKnee < 130);
  LOCO_CHECK(r.downSpeed > 0.5 && r.downSpeed < 1);
  LOCO_CHECK(r.downKnee < 130);
}

LOCO_TEST(ts_slopes_ramp_30) {
  UpDown r = upAndDown(30);
  LOCO_CHECK(r.top && r.back);
  LOCO_CHECK(r.upSpeed > 0.35 && r.upSpeed < 0.7);
  LOCO_CHECK(r.upKnee < 130);
  LOCO_CHECK(r.downSpeed > 0.35 && r.downSpeed < 0.7);
  LOCO_CHECK(r.downKnee < 130);
}

LOCO_TEST(ts_slopes_ramp_40_not_climbed) {
  World route = rampWorld(40);
  simulate(route, 12, {{0.2, [](ProceduralHuman& h) { h.moveTo(Vec3(0, HEIGHT, -5)); }}});
  LOCO_CHECK(route.human->position().y < 0.2);
  World straight = rampWorld(40);
  double highest = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) { highest = std::max(highest, straight.human->position().y); };
  simulate(straight, 8, {{0.2, [](ProceduralHuman& h) { h.setTargetSpeed(1.4); }}}, opts);
  LOCO_CHECK(highest < 0.15);
  LOCO_CHECK(straight.human->speed() < 0.05);
  LOCO_CHECK(straight.human->position().z > TOP_Z + 1.43 - 0.1);
}

LOCO_TEST(ts_slopes_ramp_40_max_slope_90) {
  World world = rampWorld(40, {{"maxSlope", 90.0}});
  // Slow (see SLOPE_STEP_RISE): about 0.25 m/s.
  simulate(world, 24, {{0.2, [](ProceduralHuman& h) { h.moveTo(Vec3(0, HEIGHT, -5)); }}});
  LOCO_CHECK(world.human->position().y > HEIGHT - 0.05);
}

LOCO_TEST(ts_slopes_diagonal_descent) {
  WorldOptions options;
  options.buildTerrain = [](Terrain& g) {
    g.addBox(Vec3(-15, HEIGHT / 2, -3.75), Vec3(8, HEIGHT, 2.5));
    addRamp(g, -13.4, -2.5, 30);
  };
  options.place = [](std::unique_ptr<Node>& model, Node*) { model->position.set(-16, HEIGHT, -4.5); };
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  human.reset();
  double floating = 0, knee = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    for (Side side : kSides) {
      FootTarget& foot = human.locomotion.feet[sideIndex(side)];
      if (foot.phase == FootPhase::kPlanted) {
        Vec3 from = foot.planted;
        from.y += 1;
        GroundHit hit = createGroundHit();
        if (world.terrain->castDown(from, 4, hit)) {
          floating = std::max(floating, foot.planted.y -
                                             human.locomotion.planner.placement(side).ankleHeight -
                                             hit.point.y);
        }
      }
      knee = std::max(knee, kneeAngle(human, side));
    }
  };
  simulate(world, 14, {{0.2, [](ProceduralHuman& h) { h.moveTo(Vec3(-13.4, 0, 1)); }}}, opts);
  LOCO_CHECK(human.position().distanceTo(Vec3(-13.4, 0, 1)) < 0.2);
  LOCO_CHECK(floating < 0.05);
  LOCO_CHECK(knee < 130);
}

LOCO_TEST(ts_slopes_narrow_ramps) {
  const double FRONT = -2.5;
  WorldOptions options;
  options.buildTerrain = [&FRONT](Terrain& g) {
    g.addBox(Vec3(-14.65, HEIGHT / 2, FRONT - 1.25), Vec3(8.7, HEIGHT, 2.5));
    for (auto [x, deg] : {std::pair<double, double>{-11, 20}, {-13.4, 30}, {-15.8, 40}, {-18.2, 50}}) {
      addRamp(g, x, FRONT, deg);
    }
  };
  options.place = [](std::unique_ptr<Node>& model, Node*) { model->position.set(-18, HEIGHT, -3.7); };
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  human.reset();
  Vec3 start(-18, HEIGHT, -3.7);
  Vec3 target(-11, 0, 2);
  auto hipsOverGround = [&]() {
    Vec3 hips = worldPos(human.rig.hips);
    GroundHit hit = createGroundHit();
    return world.terrain->castDown(hips, 4, hit) ? hips.y - hit.point.y
                                                 : std::numeric_limits<double>::quiet_NaN();
  };
  double standing = hipsOverGround();
  std::vector<Vec3> route;
  double knee = 0, hips = std::numeric_limits<double>::infinity(), stopped = 0, stride = 0;
  bool moving = false;
  std::array<Vec3, 2> planted = {Vec3(std::numeric_limits<double>::quiet_NaN(), 0, 0),
                                 Vec3(std::numeric_limits<double>::quiet_NaN(), 0, 0)};
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    for (Side side : kSides) {
      knee = std::max(knee, kneeAngle(human, side));
      // Descending strides: from one foot support to the next, lower.
      FootTarget& foot = human.locomotion.feet[sideIndex(side)];
      if (foot.phase != FootPhase::kPlanted) continue;
      Vec3& before = planted[sideIndex(side)];
      if (!std::isnan(before.x) && foot.planted.y < before.y - 0.05) {
        stride = std::max(stride, std::hypot(foot.planted.x - before.x, foot.planted.z - before.z));
      }
      before.copy(foot.planted);
    }
    hips = std::min(hips, hipsOverGround());
    // Stopped far from the target, after setting off.
    moving = moving || human.speed() > 0.5;
    if (moving && human.position().distanceTo(target) > 0.5 && human.speed() < 0.1) stopped += 1.0 / 60;
  };
  simulate(world, 18,
           {{0.2,
             [&](ProceduralHuman& h) {
               h.moveTo(target);
               auto p = h.movePath();
               route = p.has_value() ? *p : std::vector<Vec3>{};
             }}},
           opts);
  // Where the route crosses the front of the plateau: through the 30
  // deg ramp (x from -14.1 to -12.7), away from its sides.
  LOCO_CHECK(!route.empty());
  Vec3 from = start;
  for (const Vec3& q : route) {
    if ((from.z - FRONT) * (q.z - FRONT) < 0) {
      double x = from.x + ((q.x - from.x) * (FRONT - from.z)) / (q.z - from.z);
      LOCO_CHECK(x > -14.1 + 0.3 && x < -12.7 - 0.3);
    }
    from = q;
  }
  LOCO_CHECK(human.position().distanceTo(target) < 0.2);
  LOCO_CHECK(stopped < 0.3);
  // Head-on, down the 30 deg ramp, up to 1 m.
  LOCO_CHECK(stride < 1.05);
  LOCO_CHECK(knee < 130);
  LOCO_CHECK(hips > 0.75 * standing);
}
