// Port of the NavigationDebug tests of tests/debug.test.ts (TS:
// "three-procedural-locomotion/debug").
//
// C++ adaptations (see docs/deviations_tests.md):
// - The "exporta las ayudas" test (typeof debug[name] === 'function') has no
//   C++ meaning: the six helpers are classes, and tests/test_debug.cpp
//   already constructs and exercises all of them; linking the test binary
//   proves they exist. It is not re-ported here.
// - TS reads nav.group.children (a THREE ring mesh + a line) and the line
//   buffer's drawRange.count; C++ NavigationDebug exposes the same data as
//   draw.rings[0]/draw.lines (segments, not points: points = lines + 1).
//   The "same buffer across frames" check has no C++ counterpart: DebugDraw
//   rebuilds its vectors on every update().
// - TS builds NavigationDebug from the human; C++ takes a
//   NavigationDebugSource of references, so the test keeps live locals and
//   refreshes them from the human before each nav.update().
#include <cmath>
#include <optional>
#include <vector>

#include "helpers/sim.h"
#include "loco/debug/navigation_debug.h"
#include "loco/math.h"
#include "loco/procedural_human.h"
#include "loco/terrain/colliders.h"
#include "test_harness.h"

using namespace loco;
using namespace loco::test;

namespace {

// Live state for a NavigationDebugSource, refreshed from the human.
struct NavLive {
  bool active = false;
  std::optional<Vec3> target;
  std::vector<Vec3> path;
  std::size_t pathIndex = 0;
  Vec3 position;
  double groundHeight = 0;

  void refresh(ProceduralHuman& human) {
    const Vec3* t = human.moveTarget();
    active = t != nullptr;
    target = t ? std::optional<Vec3>(*t) : std::nullopt;
    auto mp = human.movePath();
    path = mp ? *mp : std::vector<Vec3>{};
    pathIndex = 0;
    position = human.position();
    groundHeight = human.locomotion.body.state.groundHeight;
  }
  NavigationDebugSource source() {
    return NavigationDebugSource{active, target, path, pathIndex, position, groundHeight};
  }
};

}  // namespace

LOCO_TEST(ts_debug_navigation_planned_route) {
  std::vector<Collider> colliders;
  colliders.push_back(ColliderCylinder{Vec3(0, 0, -4), 0.15, std::nullopt});
  WorldOptions opts;
  opts.human.colliders = &colliders;
  World world = createWorld(opts);
  ProceduralHuman& human = *world.human;
  NavLive live;
  live.refresh(human);
  NavigationDebugSource source = live.source();
  NavigationDebug nav(source);
  LOCO_CHECK(!nav.draw.rings[0].visible);
  LOCO_CHECK(nav.draw.lines.empty());
  const Vec3 target(0, 0, -8);
  human.moveTo(target);
  LOCO_CHECK(human.movePath().has_value());
  SimulateOptions simOpts;
  simOpts.onFrame = [&](double) {
    live.refresh(human);
    nav.update();
  };
  simulate(world, 1, {}, simOpts);
  LOCO_CHECK(nav.draw.rings[0].visible);
  LOCO_CHECK(!nav.draw.lines.empty());
  LOCO_CHECK(nav.draw.rings[0].p.distanceTo(Vec3(target.x, target.y + 0.01, target.z)) < 1e-9);
  // From the feet (2 cm above the ground under the body) and along what is
  // left of the route, to the destination.
  auto route = human.movePath();
  LOCO_CHECK(route.has_value());
  LOCO_CHECK(nav.draw.lines.size() == route->size());  // points = route + 1
  LOCO_CHECK(std::abs(nav.draw.lines[0].a.x - human.position().x) < 1e-6 &&
             std::abs(nav.draw.lines[0].a.z - human.position().z) < 1e-6);
  LOCO_CHECK(std::abs(nav.draw.lines[0].a.y - (human.locomotion.body.state.groundHeight + 0.02)) < 1e-6);
  LOCO_CHECK(nav.draw.lines.back().b.distanceTo(Vec3(target.x, target.y + 0.02, target.z)) < 1e-5);
  // On arrival, both disappear.
  SimulateOptions simOpts2 = withStart(1);
  simOpts2.onFrame = [&](double) {
    live.refresh(human);
    nav.update();
  };
  simulate(world, 12, {}, simOpts2);
  LOCO_CHECK(human.moveTarget() == nullptr);
  LOCO_CHECK(!nav.draw.rings[0].visible);
  LOCO_CHECK(nav.draw.lines.empty());
  nav.dispose();
}

LOCO_TEST(ts_debug_navigation_straight_line) {
  for (bool straightLine : {false, true}) {
    World world = createWorld();
    ProceduralHuman& human = *world.human;
    NavLive live;
    live.refresh(human);
    NavigationDebugSource source = live.source();
    NavigationDebug nav(source, {0xff0000, straightLine, 256});
    human.moveTo(Vec3(0.5, 0, -5));
    LOCO_CHECK(!human.movePath().has_value());
    SimulateOptions simOpts;
    simOpts.onFrame = [&](double) {
      live.refresh(human);
      nav.update();
    };
    simulate(world, 0.5, {}, simOpts);
    LOCO_CHECK(nav.draw.rings[0].visible);
    LOCO_CHECK(nav.color() == 0xff0000);
    LOCO_CHECK(nav.draw.lines.empty() == !straightLine);
    if (straightLine) {
      LOCO_CHECK(nav.draw.lines.size() == 1);
      LOCO_CHECK(std::abs(nav.draw.lines[0].b.x - 0.5) < 1e-9 &&
                 std::abs(nav.draw.lines[0].b.z + 5) < 1e-9);
    }
    nav.visible = false;
    nav.update();
    LOCO_CHECK(!nav.draw.visible);
  }
}
