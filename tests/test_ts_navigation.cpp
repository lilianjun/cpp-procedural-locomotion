// Port of tests/navigation.test.ts.
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "loco/rig/human_rig.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Goes to `target` and checks: arrives close, no overshoot, one arrival,
// idle soon after.
struct GoToResult {
  Recorder summary;
  double arrival = 0;
  double headingTravel = 0;
};

GoToResult goTo(const Vec3& target, bool run, double seconds, TerrainKind terrain, double tolerance) {
  WorldOptions options;
  options.terrain = terrain;
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  Vec3 start = human.position();
  std::vector<double> arrivals;
  double t = 0;
  auto unsub = human.onArrive([&](const ArriveEvent&) { arrivals.push_back(t); });
  double overshoot = 0;
  double headingTravel = 0;
  double lastHeading = human.heading();
  Vec3 dir = target - start;
  dir.y = 0;
  double length = dir.length();
  dir.normalize();
  SimulateOptions opts;
  opts.onFrame = [&](double time) {
    t = time;
    Vec3 d = human.position() - start;
    d.y = 0;
    overshoot = std::max(overshoot, d.dot(dir) - length);
    headingTravel += std::abs(human.heading() - lastHeading);
    lastHeading = human.heading();
  };
  Recorder r = simulate(world, seconds,
                         {{0, [target, run](ProceduralHuman& h) {
                            MoveToOptions mo;
                            mo.run = run;
                            h.moveTo(target, mo);
                          }}},
                         opts);
  double error = horizontalDistance(human.position(), target);
  LOCO_CHECK(arrivals.size() == 1);
  LOCO_CHECK(error < tolerance);
  LOCO_CHECK(overshoot < 0.02);
  LOCO_CHECK(human.moveTarget() == nullptr);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  if (!arrivals.empty() && !r.idleTimes.empty()) LOCO_CHECK(r.idleTimes.back() - arrivals[0] < 2);
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(r.alternates());
  (void)unsub;
  return {r, arrivals.empty() ? -1 : arrivals[0], headingTravel};
}
}  // namespace

LOCO_TEST(ts_navigation_ahead) { goTo(Vec3(0, 0, -4), false, 8, TerrainKind::kFlat, 0.1); }
LOCO_TEST(ts_navigation_behind) { goTo(Vec3(0, 0, 3), false, 10, TerrainKind::kFlat, 0.1); }
LOCO_TEST(ts_navigation_side) { goTo(Vec3(-2, 0, 0), false, 7, TerrainKind::kFlat, 0.1); }
LOCO_TEST(ts_navigation_running) { goTo(Vec3(0, 0, -8), true, 8, TerrainKind::kFlat, 0.1); }
LOCO_TEST(ts_navigation_diagonal_run) { goTo(Vec3(5, 0, -5), true, 8, TerrainKind::kFlat, 0.1); }
LOCO_TEST(ts_navigation_bumpy) { goTo(Vec3(0.2, 0, -6), false, 10, TerrainKind::kBumpy, 0.1); }

LOCO_TEST(ts_navigation_close_side) {
  GoToResult r = goTo(Vec3(0.3, 0, -0.2), false, 6, TerrainKind::kFlat, 0.15);
  LOCO_CHECK(r.headingTravel < 120 * kDeg);
}

LOCO_TEST(ts_navigation_arrival_no_shuffles) {
  // Before: after the closing step it took another 6-15 cm step to square
  // the feet, and when it stopped the pelvis snapped back to the centre and
  // the elbow straightened in one frame (arms at 60-540 deg/s).
  for (const Vec3& target : {Vec3(3, 0, -3), Vec3(0, 0, -5), Vec3(-3, 0, 2), Vec3(2, 0, 1)}) {
    World world = createWorld();
    ProceduralHuman& human = *world.human;
    std::array<Node*, 4> arm = {human.rig.leftArm->upperArm, human.rig.leftArm->forearm, human.rig.leftArm->hand,
                                human.rig.rightArm->forearm};
    std::array<Quat, 4> previous;
    for (size_t i = 0; i < arm.size(); ++i) arm[i]->getWorldQuaternion(previous[i]);
    double stopped = std::numeric_limits<double>::infinity();
    double armSpeed = 0;
    // Steps once stopped: the closing step (joining the feet) counts; a
    // short one just to square them, not.
    std::array<std::optional<Vec3>, 2> last;
    std::vector<double> shuffles;
    auto unsub = human.onFootstep([&](const FootstepEvent& e) {
      int s = sideIndex(e.side);
      if (last[s] && human.speed() < 0.01) {
        double length = horizontalDistance(*last[s], e.position);
        if (length < 0.17 * human.legLength) shuffles.push_back(length);
      }
      last[s] = e.position;
    });
    double dt = 1.0 / 60;
    SimulateOptions opts;
    opts.dt = [dt](double) { return dt; };
    opts.onFrame = [&](double time) {
      if (stopped == std::numeric_limits<double>::infinity() && human.moveTarget() == nullptr &&
          human.speed() < 0.01) {
        stopped = time;
      }
      for (size_t i = 0; i < arm.size(); ++i) {
        Quat q;
        arm[i]->getWorldQuaternion(q);
        if (time > stopped) armSpeed = std::max(armSpeed, q.angleTo(previous[i]) / dt * 180 / M_PI);
        previous[i] = q;
      }
    };
    simulate(world, 8, {{0, [target](ProceduralHuman& h) { h.moveTo(target); }}}, opts);
    LOCO_CHECK(shuffles.empty());
    LOCO_CHECK(armSpeed < 120);
    LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
    (void)unsub;
  }
}

LOCO_TEST(ts_navigation_retarget_and_cancel) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  int arrivals = 0;
  auto unsub = human.onArrive([&](const ArriveEvent&) { arrivals++; });
  simulate(world, 2.5, {{0, [](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, -6)); }}});
  simulate(world, 6, {{2.5, [](ProceduralHuman& h) { h.moveTo(Vec3(3, 0, -2)); }}}, withStart(2.5));
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(horizontalDistance(human.position(), Vec3(3, 0, -2)) < 0.1);

  simulate(world, 1, {{8.5, [](ProceduralHuman& h) { h.moveTo(Vec3(-5, 0, -2)); }}}, withStart(8.5));
  human.setTargetSpeed(0);  // manual control: cancels
  simulate(world, 4, {}, withStart(9.5));  // with natural variation it may take one more step
  LOCO_CHECK(human.moveTarget() == nullptr);
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  (void)unsub;
}

namespace {
// A platform of 1.02 m (taller than maxStepUp, deeper than maxStepDown),
// x 3 to 6.5 and z -2 to 4, with a 17 x 28 cm staircase on the +X face
// (z 1.9-3.3), as in the Lab.
const double kPlatform = 1.02;

void platform(Terrain& g, bool stairs) {
  g.addBox(Vec3(4.75, kPlatform / 2, 1), Vec3(3.5, kPlatform, 6));
  if (stairs) {
    for (int k = 1; k < 6; ++k) {
      g.addBox(Vec3(6.5 + 0.28 * (5 - k + 0.5), 0.17 * k / 2, 2.6), Vec3(0.28, 0.17 * k, 1.4));
    }
  }
}

// How far a point goes into the platform, in plan (> 0: inside; without
// the staircase).
double intoPlatform(const Vec3& p) {
  return std::min(std::min(p.x - 3, 6.5 - p.x), std::min(p.z + 2, 4 - p.z));
}

struct PlatformRun {
  World world;
  ProceduralHuman* human = nullptr;
  int arrivals = 0;
  std::optional<std::vector<Vec3>> route;
  double slowest = std::numeric_limits<double>::infinity();
  double closest = std::numeric_limits<double>::infinity();
  double worstFoot = 0;
};

PlatformRun platformRun(const Vec3& from, const Vec3& target, bool stairs) {
  WorldOptions options;
  options.buildTerrain = [stairs](Terrain& g) { platform(g, stairs); };
  options.place = [from](std::unique_ptr<Node>& model, Node*) { model->position = from; };
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  PlatformRun out;
  out.human = &human;
  auto unsub = human.onArrive([&](const ArriveEvent&) { out.arrivals++; });
  std::optional<std::vector<Vec3>> route;
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    Vec3 p = human.position();
    // On the route, still far from the destination (and past the start):
    // it does not stop.
    if (t > 1.5 && human.moveTarget() != nullptr &&
        horizontalDistance(p, *human.moveTarget()) > 1.2) {
      out.slowest = std::min(out.slowest, human.speed());
    }
    // Below, far from the platform (it does not touch it to go around).
    if (p.y < 0.1) out.closest = std::min(out.closest, -intoPlatform(p));
    for (Side side : kSides) {
      const FootTarget& foot = human.locomotion.feet[sideIndex(side)];
      if (foot.phase == FootPhase::kSwing) continue;
      double ground = foot.planted.y - human.locomotion.planner.placement(side).ankleHeight;
      if (intoPlatform(foot.planted) > 0.02) {
        out.worstFoot = std::max(out.worstFoot, std::abs(ground - kPlatform));
      } else if (foot.planted.x < 6.5 || foot.planted.z < 1.9 || foot.planted.z > 3.3) {
        out.worstFoot = std::max(out.worstFoot, std::abs(ground));
      }
    }
  };
  simulate(world, 25, {{0, [target, &route](ProceduralHuman& h) {
                         h.moveTo(target);
                         route = h.movePath();
                       }}},
           opts);
  out.route = route;
  out.world = std::move(world);
  (void)unsub;
  return out;
}
}  // namespace

LOCO_TEST(ts_navigation_around_platform) {
  Vec3 target(8.5, 0, 1);
  PlatformRun r = platformRun(Vec3(1, 0, 1), target, true);
  LOCO_CHECK(r.route && r.route->size() > 2);
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(horizontalDistance(r.human->position(), target) < 0.1);
  // Without stopping: on the bends it eases off a bit, like a person.
  LOCO_CHECK(r.slowest > 0.7);
  // Without getting so close that it brakes against it (what the feet
  // need, about 21 cm).
  LOCO_CHECK(r.closest > 0.22);
  LOCO_CHECK(r.worstFoot < 0.03);
}

LOCO_TEST(ts_navigation_up_stairs) {
  Vec3 target(4.5, kPlatform, 0);
  PlatformRun r = platformRun(Vec3(1, 0, 1), target, true);
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(horizontalDistance(r.human->position(), target) < 0.1);
  LOCO_CHECK(std::abs(r.human->position().y - kPlatform) < 0.01);
  LOCO_CHECK(r.worstFoot < 0.03);
}

LOCO_TEST(ts_navigation_down_stairs) {
  Vec3 target(1, 0, -1);
  PlatformRun r = platformRun(Vec3(4.5, kPlatform, 0), target, true);
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(horizontalDistance(r.human->position(), target) < 0.1);
  LOCO_CHECK(std::abs(r.human->position().y) < 0.01);
  LOCO_CHECK(r.worstFoot < 0.03);
}

LOCO_TEST(ts_navigation_unreachable_top) {
  Vec3 target(4.5, kPlatform, 0);
  PlatformRun r = platformRun(Vec3(0, 0, 0), target, false);
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(std::abs(r.human->position().y) < 0.01);
  double gap = -intoPlatform(r.human->position());
  LOCO_CHECK(gap > 0.15 && gap < 0.6);
}

LOCO_TEST(ts_navigation_straight_line) {
  WorldOptions options;
  options.buildTerrain = [](Terrain& g) { platform(g, true); };
  World world = createWorld(options);
  world.human->moveTo(Vec3(-2, 0, -6));
  LOCO_CHECK(!world.human->movePath().has_value());
  MoveToOptions mo;
  mo.avoid = false;
  world.human->moveTo(Vec3(8.5, 0, 1), mo);
  LOCO_CHECK(!world.human->movePath().has_value());
}

LOCO_TEST(ts_navigation_follow_path) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  int arrivals = 0;
  auto unsub = human.onArrive([&](const ArriveEvent&) { arrivals++; });
  std::vector<Vec3> points = {Vec3(0, 0, -3), Vec3(3, 0, -4), Vec3(3, 0, -7)};
  double worst = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    // Close to the path: less than half a metre from the polyline.
    Vec3 p = human.position();
    double d = std::numeric_limits<double>::infinity();
    Vec3 a;
    for (const Vec3& b : points) {
      Vec3 ab = b - a;
      ab.y = 0;
      Vec3 ap = p - a;
      ap.y = 0;
      double t = std::min(std::max(ap.dot(ab) / ab.lengthSq(), 0.0), 1.0);
      Vec3 closest = a + ab * t;
      d = std::min(d, horizontalDistance(p, closest));
      a = b;
    }
    worst = std::max(worst, d);
  };
  simulate(world, 12, {{0, [points](ProceduralHuman& h) { h.followPath(points); }}}, opts);
  LOCO_CHECK(arrivals == 1);
  LOCO_CHECK(horizontalDistance(human.position(), points[2]) < 0.1);
  LOCO_CHECK(worst < 0.5);
  (void)unsub;
}
