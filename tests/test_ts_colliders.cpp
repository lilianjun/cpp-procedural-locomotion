// Port of tests/colliders.test.ts.
//
// Adaptation: the TS tests pass THREE meshes (an invisible cylinder, a
// rotated wall box, a lintel, a Group of railings) as colliders; C++
// has no meshes, so every mesh collider is replaced by the analytic
// primitive the C++ Colliders class supports (see
// docs/deviations_terrain.md): a cylinder for the trunk, yaw boxes
// for the wall and the lintel. The sloped handrails are approximated
// by segments of small yaw boxes along the slope (the C++ box has a
// yaw only, no pitch); the footprint is the same as the rail's, so the
// corridor between the railings stays the same width.
#include <cmath>
#include <optional>
#include <vector>

#include "helpers/sim.h"
#include "loco/terrain/colliders.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double kDeg = M_PI / 180;

// A 15 cm radius trunk 4 m ahead (the character faces -Z).
Collider trunk() {
  return ColliderCylinder{Vec3(0, 0, -4), 0.15, std::nullopt};
}

// A `length` m x 2 m x 20 cm wall 4 m ahead, turned `degrees` about the
// vertical.
Collider wall(double degrees, double length = 3) {
  return ColliderBox{Vec3(0, 1, -4), Vec3(length / 2, 1, 0.1), degrees * kDeg};
}

// Simulates with `colliders` and measures the closest the root gets to
// them and the slowest it goes on a route.
struct RunResult {
  Vec3 position;
  double speed;
  double closest, slowest;
  int arrivals = 0;
  std::optional<std::vector<Vec3>> route;
};

RunResult run(const std::vector<Collider>& colliders, double seconds,
              const std::function<void(ProceduralHuman&)>& start) {
  WorldOptions options;
  options.human.colliders = &colliders;
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  Colliders check(colliders);
  RunResult out{human.position(), human.speed(), std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity(), 0, std::nullopt};
  human.onArrive([&](const ArriveEvent&) { ++out.arrivals; });
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    Vec3 p = human.position();
    out.closest = std::min(out.closest, check.distance(p.x, p.z, 0.35, 1.8));
    const Vec3* target = human.moveTarget();
    if (t > 1.5 && target && horizontalDistance(p, *target) > 1.2) {
      out.slowest = std::min(out.slowest, human.speed());
    }
  };
  simulate(world, seconds, {{0, [&](ProceduralHuman& h) {
                               start(h);
                               out.route = h.movePath();
                             }}},
           opts);
  out.position = human.position();
  out.speed = human.speed();
  return out;
}

// A sloped handrail from (x, y0, -z0) to (x, y1, -z1), `height` above
// the step line and `thickness` thick, as segments of small yaw boxes
// along the slope.
void addSlopedRail(std::vector<Collider>& out, double x, double z0, double y0, double z1, double y1,
                   double height, double thickness) {
  double length = std::hypot(z1 - z0, y1 - y0);
  int n = std::max(1, static_cast<int>(std::ceil(length / 0.2)));
  double pitch = std::atan2(y1 - y0, z1 - z0);
  for (int i = 0; i < n; ++i) {
    double a = static_cast<double>(i) / n, b = static_cast<double>(i + 1) / n;
    double zA = z0 + (z1 - z0) * a, zB = z0 + (z1 - z0) * b;
    double yA = y0 + (y1 - y0) * a + height, yB = y0 + (y1 - y0) * b + height;
    out.push_back(ColliderBox{Vec3(x, (yA + yB) / 2, -(zA + zB) / 2),
                              Vec3(0.025, thickness / (2 * std::cos(pitch)) + std::abs(yB - yA) / 2,
                                   std::abs(zB - zA) / 2),
                              0});
  }
}
}  // namespace

LOCO_TEST(ts_colliders_trunk_cylinder) {
  Vec3 target(0, 0, -8);
  RunResult r = run({trunk()}, 12, [&](ProceduralHuman& h) { h.moveTo(target); });
  LOCO_CHECK(r.route.has_value() && r.route->size() > 1);
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(horizontalDistance(r.position, target) < 0.1);
  // With the body outside (bodyRadius, 24 cm) and some slack; the
  // diorama went round it by hand at ~0.45 m.
  LOCO_CHECK(r.closest > 0.3);
  LOCO_CHECK(r.slowest > 1.2);
}

LOCO_TEST(ts_colliders_trunk_mesh) {
  // The same trunk as an invisible mesh: the same analytic cylinder in
  // C++ (see the file header).
  Vec3 target(0, 0, -8);
  RunResult r = run({ColliderCylinder{Vec3(0, 0, -4), 0.15, 2.0}}, 12,
                    [&](ProceduralHuman& h) { h.moveTo(target); });
  LOCO_CHECK(r.route.has_value() && r.route->size() > 1);
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(horizontalDistance(r.position, target) < 0.1);
  LOCO_CHECK(r.closest > 0.3);
  LOCO_CHECK(r.slowest > 1.2);
}

LOCO_TEST(ts_colliders_rotated_wall) {
  Vec3 target(0.3, 0, -8);
  RunResult r = run({wall(30)}, 14, [&](ProceduralHuman& h) { h.moveTo(target); });
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(horizontalDistance(r.position, target) < 0.1);
  LOCO_CHECK(r.closest > 0.3);
}

LOCO_TEST(ts_colliders_lintel) {
  // What is above the head (a lintel) does not block: it goes in a
  // straight line.
  Collider lintel = ColliderBox{Vec3(0, 2.25, -4), Vec3(1.5, 0.15, 0.15), 0};
  RunResult r = run({lintel}, 9, [&](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, -8)); });
  LOCO_CHECK(!r.route.has_value());
  LOCO_CHECK(r.arrivals == 1);
}

LOCO_TEST(ts_colliders_target_inside_trunk) {
  RunResult r = run({trunk()}, 8, [&](ProceduralHuman& h) { h.moveTo(Vec3(0, 0, -4)); });
  LOCO_CHECK(r.arrivals == 1);
  LOCO_CHECK(r.closest > 0.2 && r.closest < 0.6);
}

LOCO_TEST(ts_colliders_manual_wall_head_on) {
  RunResult r = run({wall(0)}, 8, [&](ProceduralHuman& h) { h.setTargetSpeed(1.2); });
  LOCO_CHECK(r.closest > 0.18);
  LOCO_CHECK(r.speed < 0.05);
  LOCO_CHECK(r.position.z > -4);
}

LOCO_TEST(ts_colliders_manual_wall_diagonal) {
  RunResult r = run({wall(0, 20)}, 6, [&](ProceduralHuman& h) {
    h.setTargetHeading(M_PI / 4);
    h.setTargetSpeed(1.2);
  });
  LOCO_CHECK(r.closest > 0.18);
  LOCO_CHECK(r.position.z > -4);
  // Facing 45 deg to one side, the wall deflects it: it advances along
  // it (in x) more than it let it in z.
  LOCO_CHECK(std::abs(r.position.x) > 2);
}

LOCO_TEST(ts_colliders_stairs_with_railings) {
  const double rise = 0.17, runLen = 0.28, start = 2;
  const double top = rise * 8;
  const double landing = start + runLen * 7;
  // Railings at x = +/-0.4 m (sloped handrails and posts): between
  // them 37 cm on each side of the centre is left, plenty for the body
  // (24 cm).
  std::vector<Collider> colliders;
  auto railing = [&](double x, double z0, double y0, double z1, double y1, double height) {
    for (double y : {height, height / 2}) {
      double thickness = y == height ? 0.05 : 0.025;
      addSlopedRail(colliders, x, z0, y0, z1, y1, y, thickness);
    }
    int posts = static_cast<int>(std::ceil(z1 - z0));
    for (int i = 0; i <= posts; ++i) {
      double z = z0 + (z1 - z0) * i / posts;
      double bottom = y0 + (y1 - y0) * i / posts - rise;
      double h = height + rise;
      colliders.push_back(ColliderBox{Vec3(x, bottom + h / 2, -z), Vec3(0.02, h / 2, 0.02), 0});
    }
  };
  for (double side : {-1.0, 1.0}) {
    railing(side * 0.4, start, rise, landing, top, 0.85);
    railing(side * 0.4, landing, top, landing + 4, top, 0.95);
    colliders.push_back(ColliderBox{Vec3(side * 0.45, 0.55, -(start - 0.15)), Vec3(0.09, 0.55, 0.09), 0});
  }

  struct Case {
    Vec3 from;
    const char* kind;  // landing | step | side
  };
  for (Case c : {Case{Vec3(0, 0, 0), "landing"}, Case{Vec3(-2.5, 0, -1), "landing"},
                 Case{Vec3(-2, 0, -6), "landing"}, Case{Vec3(0, 0, 0), "step"},
                 Case{Vec3(0, 0, 0), "side"}}) {
    WorldOptions options;
    options.buildTerrain = [&](Terrain& g) {
      for (int i = 0; i < 7; ++i) {
        g.addBox(Vec3(0, rise * (i + 1) / 2, -(start + runLen * (i + 0.5))),
                 Vec3(0.9, rise * (i + 1), runLen));
      }
      g.addBox(Vec3(0, top / 2, -(landing + 2)), Vec3(0.9, top, 4));
    };
    options.place = [&](std::unique_ptr<Node>& model, Node*) { model->position.copy(c.from); };
    options.human.colliders = &colliders;
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    Colliders check(colliders);
    // On step 5 (at 0.85 m), 2 cm from the railing; on its side face,
    // at half height; or on the landing.
    Vec3 target = std::string(c.kind) == "step"    ? Vec3(0.36, rise * 5, -(start + runLen * 4.5))
                  : std::string(c.kind) == "side" ? Vec3(0.45, rise * 2.5, -(start + runLen * 4.5))
                                                   : Vec3(0, top, -(landing + 2));
    int arrivals = 0;
    double closest = std::numeric_limits<double>::infinity();
    human.onArrive([&](const ArriveEvent&) { ++arrivals; });
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      Vec3 p = human.position();
      closest = std::min(closest, check.distance(p.x, p.z, p.y + 0.35, p.y + 1.8));
    };
    simulate(world, 16, {{0, [&](ProceduralHuman& h) { h.moveTo(target); }}}, opts);
    LOCO_CHECK(arrivals == 1);
    if (std::string(c.kind) != "landing") {
      // On the staircase, on that step (with the root over the line of
      // the steps, +/-1 step).
      LOCO_CHECK(std::abs(human.position().y - rise * 5) < rise);
      LOCO_CHECK(std::abs(human.position().x) < 0.3);
    } else {
      LOCO_CHECK(horizontalDistance(human.position(), target) < 0.1 &&
                 std::abs(human.position().y - top) < 0.01);
    }
    LOCO_CHECK(closest > 0.2);
  }
}

LOCO_TEST(ts_colliders_null_goes_straight) {
  std::vector<Collider> colliders = {trunk()};
  WorldOptions options;
  options.human.colliders = &colliders;
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  human.moveTo(Vec3(0, 0, -8));
  LOCO_CHECK(human.movePath().has_value());
  human.setColliders(nullptr);
  human.moveTo(Vec3(0, 0, -8));
  LOCO_CHECK(!human.movePath().has_value());
}
