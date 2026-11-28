// Port of tests/narrow.test.ts.
//
// Adaptations:
// - The TS railing/wall surfaces are THREE meshes passed as
//   `human.touchables = [mesh]`; C++ uses a CompositeSurfaceDetector
//   (analytic boxes) via `setTouchables`.
// - The fringe-strip test reads `human.pathPlanner` internals
//   (`x0`/`z0`/`size`, `isNarrow`, `narrowMiddle`), which are private
//   in C++; it is ported as the observable behaviour instead (the
//   route never goes near the world origin, the human arrives).
// - `loco.feet[side]` is `loco.feet[sideIndex(side)]` in C++.
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "helpers/node_utils.h"
#include "helpers/sim.h"
#include "helpers/surface.h"
#include "helpers/terrains.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Arms out while balancing: the hand, more than ARM_OUT from the
// body to the side (m); walking normally (or with the other hand
// resting), less than ARM_IN.
const double ARM_OUT = 0.48;
const double ARM_IN = 0.36;
const double BEAM_HEIGHT = 0.4;
const double BEAM_WIDTH = 0.2;

// The character (facing -Z) standing at z = 0 on what `build` builds,
// at `height`.
World worldOn(const std::function<void(Terrain&)>& build, double height = BEAM_HEIGHT,
              const WorldOptions& options = WorldOptions()) {
  WorldOptions wo = options;
  wo.buildTerrain = build;
  World world = createWorld(wo);
  world.model->position.set(0, height, 0);
  world.model->updateWorldMatrix(true, true);
  world.human->reset();
  return world;
}

// A 20 cm beam along -Z, centred at x = `x`, from z = 1 to z = -9.
std::function<void(Terrain&)> beam(double x = 0) {
  return [x](Terrain& g) { g.addBox(Vec3(x, BEAM_HEIGHT / 2, -4), Vec3(BEAM_WIDTH, BEAM_HEIGHT, 10)); };
}

void addBoxAt(Terrain& g, double w, double h, double d, double x, double z) {
  g.addBox(Vec3(x, h / 2, z), Vec3(w, h, d));
}

Vec3 ankle(World& world, Side side) {
  Vec3 out;
  world.human->rig.leg(side).foot->getWorldPosition(out);
  return out;
}

// Platform, 25 cm wall and pedestal at 1.02 m; the character (scale
// `scale`) standing in the middle of the wall.
World onWall(double scale) {
  WorldOptions options;
  options.modelScale = scale;
  options.buildTerrain = [](Terrain& g) {
    addBoxAt(g, 3.5, 1.02, 6, 4.75, 1);
    addBoxAt(g, 0.25, 1.02, 3.6, 4.75, -3.8);
    addBoxAt(g, 1.4, 1.02, 1.4, 4.75, -6.3);
  };
  World world = createWorld(options);
  world.model->position.set(4.75, 1.02, -3.2);
  world.model->updateWorldMatrix(true, true);
  world.human->reset();
  return world;
}

// Platform + wall + pedestal at 1.02 m (the wall world, height 0).
World wallWorld() {
  return worldOn([](Terrain& g) {
    addBoxAt(g, 3.5, 1.02, 6, 4.75, 1);
    addBoxAt(g, 0.25, 1.02, 3.6, 4.75, -3.8);
    addBoxAt(g, 1.4, 1.02, 1.4, 4.75, -6.3);
  }, 0);
}
}  // namespace

LOCO_TEST(ts_narrow_beam_balance) {
  World world = worldOn(beam());
  ProceduralHuman& human = *world.human;
  LocomotionController& loco = human.locomotion;
  double minBalance = 1, maxSpeed = 0, maxOff = 0, maxWidth = 0;
  double minApart = std::numeric_limits<double>::infinity();
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    if (t < 1.5) return;
    minBalance = std::min(minBalance, human.balance());
    maxSpeed = std::max(maxSpeed, human.speed());
    // Starting from still, the first steps are still at standing width.
    if (t < 3) return;
    Vec3 l = ankle(world, Side::kLeft), rr = ankle(world, Side::kRight);
    for (Side side : kSides) {
      if (human.footPhase(side) == FootPhase::kSwing) continue;
      maxOff = std::max(maxOff, std::abs(loco.feet[sideIndex(side)].planted.x));
    }
    if (human.footPhase(Side::kLeft) != FootPhase::kSwing && human.footPhase(Side::kRight) != FootPhase::kSwing) {
      maxWidth = std::max(maxWidth, std::abs(loco.feet[0].planted.x - loco.feet[1].planted.x));
    }
    // Passing one ankle by the other, they do not cross.
    if (std::abs(l.z - rr.z) < 0.05) minApart = std::min(minApart, std::hypot(l.x - rr.x, l.y - rr.y));
  };
  Recorder& r = simulate(world, 7, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.4); }}}, opts);
  LOCO_CHECK(minBalance > 0.99);
  LOCO_CHECK(maxSpeed <= human.effectiveConfig.narrowMaxSpeed + 1e-6);
  LOCO_CHECK(maxOff < 0.03);
  LOCO_CHECK(maxWidth < human.effectiveConfig.narrowStepWidth + 0.02);
  LOCO_CHECK(minApart > 0.06);
  LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001 && r.alternates());
  LOCO_CHECK(r.finiteOK);
}

LOCO_TEST(ts_narrow_arms_out) {
  // Beam from z = 1 to -3, then wide floor at the same height.
  World world = worldOn([](Terrain& g) {
    addBoxAt(g, BEAM_WIDTH, BEAM_HEIGHT, 4, 0, -1);
    addBoxAt(g, 3, BEAM_HEIGHT, 6, 0, -6);
  });
  ProceduralHuman& human = *world.human;
  const ArmBones& arm = *human.rig.leftArm;
  // How far the hand separates from the body to the side (m; it walks
  // along Z).
  auto handOut = [&]() {
    Vec3 p;
    arm.hand->getWorldPosition(p);
    return std::abs(p.x - human.position().x);
  };
  double onBeam = std::numeric_limits<double>::infinity(), leftBeam = -std::numeric_limits<double>::infinity();
  double afterBalance = 1;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    double z = human.position().z;
    if (z < -1.5 && z > -2.5) onBeam = std::min(onBeam, handOut());
    if (z < -4.5) {
      afterBalance = std::min(afterBalance, 1 - human.balance());
      leftBeam = std::max(leftBeam, handOut());
    }
  };
  simulate(world, 8, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  LOCO_CHECK(human.position().z < -5);
  LOCO_CHECK(onBeam > ARM_OUT);
  LOCO_CHECK(afterBalance > 0.99);
  LOCO_CHECK(leftBeam < ARM_IN);
}

LOCO_TEST(ts_narrow_beam_end) {
  World world = worldOn([](Terrain& g) {
    addBoxAt(g, BEAM_WIDTH, BEAM_HEIGHT, 4, 0, -1);
    addBoxAt(g, 3, BEAM_HEIGHT, 6, 0, -6);
  });
  ProceduralHuman& human = *world.human;
  double minBalance = 1;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    double z = human.position().z;
    if (z < -1 && z > -3 + 0.15) minBalance = std::min(minBalance, human.balance());
  };
  simulate(world, 6, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  LOCO_CHECK(minBalance > 0.99);
}

LOCO_TEST(ts_narrow_railing_wall) {
  for (bool wall : {false, true}) {
    World world = worldOn(beam());
    ProceduralHuman& human = *world.human;
    // To the right of the beam, from z = -3: a railing 1 m above it or
    // a wall.
    CompositeSurfaceDetector surfaces;
    if (wall) {
      surfaces.addBox(Vec3(0.55, 1.25, -6), Vec3(0.2, 2.5, 6));
    } else {
      surfaces.addBox(Vec3(0.45, 1.4, -6), Vec3(0.08, 0.06, 6));
    }
    human.setTouchables(&surfaces);
    std::vector<Side> touches;
    human.onTouch([&](const TouchEvent& e) { touches.push_back(e.side); });
    const ArmBones& left = *human.rig.leftArm;
    // How far the left hand separates from the body to the side (m):
    // before touching (open) and with the right one fully resting
    // (almost as when walking).
    auto leftHand = [&]() {
      Vec3 p;
      left.hand->getWorldPosition(p);
      return std::abs(p.x - human.position().x);
    };
    double before = std::numeric_limits<double>::infinity(), touching = -std::numeric_limits<double>::infinity();
    double minBalance = 1, maxOff = 0;
    SimulateOptions opts;
    opts.onFrame = [&](double t) {
      if (t < 1.5) return;
      minBalance = std::min(minBalance, human.balance());
      maxOff = std::max(maxOff, std::abs(human.position().x));
      double weight = human.locomotion.touch.weight(Side::kRight);
      if (weight == 0 && human.position().z > -1.5) before = std::min(before, leftHand());
      if (weight > 0.99) touching = std::max(touching, leftHand());
    };
    Recorder& r = simulate(world, 9, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(0.8); }}}, opts);
    // Only the right hand touches.
    LOCO_CHECK(!touches.empty());
    for (Side s : touches) LOCO_CHECK(s == Side::kRight);
    LOCO_CHECK(minBalance > 0.99);
    LOCO_CHECK(before > ARM_OUT);
    LOCO_CHECK(touching < ARM_IN);
    LOCO_CHECK(maxOff < 0.02);
    LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001 && r.finiteOK);
  }
}

LOCO_TEST(ts_narrow_off_center) {
  World world = worldOn(beam(0.06));
  ProceduralHuman& human = *world.human;
  Recorder& r = simulate(world, 6,
                          {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                           {4, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}});
  LOCO_CHECK(std::abs(human.position().x - 0.06) < 0.01);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(human.balance() > 0.99);
  Vec3 l = ankle(world, Side::kLeft), rr = ankle(world, Side::kRight);
  LOCO_CHECK(std::abs(l.x - rr.x) > 0.08);
  for (Vec3 p : {l, rr}) LOCO_CHECK(std::abs(p.x - 0.06) < 0.07);
  LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001);
}

LOCO_TEST(ts_narrow_low_beam_turn) {
  const double low = 0.3;
  World world = worldOn([low](Terrain& g) { addBoxAt(g, BEAM_WIDTH, low, 10, 0, -4); }, low);
  ProceduralHuman& human = *world.human;
  double lowest = std::numeric_limits<double>::infinity();
  SimulateOptions opts;
  opts.onFrame = [&](double) { lowest = std::min(lowest, human.position().y); };
  simulate(world, 10,
           {{0, [](ProceduralHuman& h) { h.setTargetHeading(M_PI); }},
            {3, [](ProceduralHuman& h) { h.setTargetHeading(0); }},
            {6, [](ProceduralHuman& h) { h.setTargetSpeed(0.6); }}},
           opts);
  LOCO_CHECK(human.position().z < -1.5);
  LOCO_CHECK(lowest > low - 0.01);
}

LOCO_TEST(ts_narrow_flat_edge_off) {
  double max = 0;
  // Flat floor.
  World flat = createWorld();
  SimulateOptions flatOpts;
  flatOpts.onFrame = [&](double) { max = std::max(max, flat.human->balance()); };
  simulate(flat, 4, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.4); }}}, flatOpts);
  LOCO_CHECK(max == 0);
  // By the edge of a 2 m platform (the outside foot ~15 cm from the
  // edge).
  World edge = worldOn([](Terrain& g) { addBoxAt(g, 2, BEAM_HEIGHT, 12, -0.85, -4); });
  SimulateOptions edgeOpts;
  edgeOpts.onFrame = [&](double) { max = std::max(max, edge.human->balance()); };
  simulate(edge, 4, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1.4); }}}, edgeOpts);
  LOCO_CHECK(max == 0);
  // Beam with narrowWidth 0.
  WorldOptions offOptions;
  offOptions.human.config = {{"narrowWidth", 0.0}};
  World off = worldOn(beam(), BEAM_HEIGHT, offOptions);
  SimulateOptions offOpts;
  offOpts.onFrame = [&](double) { max = std::max(max, off.human->balance()); };
  simulate(off, 3, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, offOpts);
  LOCO_CHECK(max == 0);
}

LOCO_TEST(ts_narrow_moveto_onto_wall) {
  for (auto [x, z, scale] : {std::tuple<double, double, double>{4.4, -0.6, 0.896},
                             {3.4, -1.7, 1},
                             {6, -1.6, 1}}) {
    WorldOptions scaleOptions;
    scaleOptions.modelScale = scale;
    World world = worldOn([](Terrain& g) {
      addBoxAt(g, 3.5, 1.02, 6, 4.75, 1);
      addBoxAt(g, 0.25, 1.02, 3.6, 4.75, -3.8);
      addBoxAt(g, 1.4, 1.02, 1.4, 4.75, -6.3);
    }, 0, scaleOptions);
    ProceduralHuman& human = *world.human;
    world.model->position.set(x, 1.02, z);
    world.model->updateWorldMatrix(true, true);
    human.reset();
    Vec3 pedestal(4.75, 1.02, -6.3);
    human.moveTo(pedestal);
    // Stops since it moves away from the starting point (not the
    // starting turn).
    Vec3 start = human.position();
    bool away = false;
    double stopped = 0, longest = 0;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      away = away || human.position().distanceTo(start) > 0.5;
      bool arriving = human.position().distanceTo(pedestal) < 0.5;
      stopped = away && !arriving && human.moveTarget() && human.speed() < 0.05 ? stopped + 1.0 / 60 : 0;
      longest = std::max(longest, stopped);
    };
    simulate(world, 16, {}, opts);
    LOCO_CHECK(human.position().distanceTo(pedestal) < 0.15);
    LOCO_CHECK(longest < 0.2);
  }
}

LOCO_TEST(ts_narrow_wall_turn_in_place) {
  for (double scale : {0.896, 1.0}) {
    World world = onWall(scale);
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    double highest = 0, minBalance = 1;
    bool fell = false;
    std::array<FootPhase, 2> prev = {loco.feet[0].phase, loco.feet[1].phase};
    SimulateOptions opts;
    opts.onFrame = [&](double t) {
      Vec3 p = human.position();
      if (p.y < 0.9) fell = true;
      if (p.z < -2.3 && p.z > -5.3 && t > 1) minBalance = std::min(minBalance, human.balance());
      for (Side side : kSides) {
        const FootTarget& f = loco.feet[sideIndex(side)];
        if (prev[sideIndex(side)] != FootPhase::kSwing && f.phase == FootPhase::kSwing && p.z < -2.3) {
          highest = std::max(highest, f.swing.height);
        }
      }
      prev = {loco.feet[0].phase, loco.feet[1].phase};
    };
    simulate(world, 8,
             {{0, [](ProceduralHuman& h) { h.setTargetHeading(M_PI); }},
              {3, [](ProceduralHuman& h) { h.setTargetSpeed(0.6); }}},
             opts);
    LOCO_CHECK(!fell);
    LOCO_CHECK(highest < 0.1);
    LOCO_CHECK(minBalance > 0.9);
    LOCO_CHECK(human.position().z > -1);
  }
}

LOCO_TEST(ts_narrow_wall_sideways_heading) {
  for (double scale : {0.896, 1.0}) {
    for (double degrees : {30.0, 90.0}) {
      World world = onWall(scale);
      ProceduralHuman& human = *world.human;
      LocomotionController& loco = human.locomotion;
      bool fell = false;
      int late = 0;
      double highest = 0;
      std::array<FootPhase, 2> prev = {loco.feet[0].phase, loco.feet[1].phase};
      SimulateOptions opts;
      opts.onFrame = [&](double t) {
        if (human.position().y < 0.9) fell = true;
        for (Side side : kSides) {
          const FootTarget& f = loco.feet[sideIndex(side)];
          if (prev[sideIndex(side)] != FootPhase::kSwing && f.phase == FootPhase::kSwing) {
            highest = std::max(highest, f.swing.height);
            if (t > 6) ++late;
          }
        }
        prev = {loco.feet[0].phase, loco.feet[1].phase};
      };
      simulate(world, 9,
               {{0, [](ProceduralHuman& h) { h.setTargetSpeed(0.6); }},
                {1.5, [degrees](ProceduralHuman& h) { h.setTargetHeading(degrees * kDeg); }}},
               opts);
      LOCO_CHECK(!fell);
      LOCO_CHECK(late == 0);
      LOCO_CHECK(highest < 0.1);
      for (Side side : kSides) LOCO_CHECK(loco.feet[sideIndex(side)].planted.y > 0.9);
    }
  }
}

LOCO_TEST(ts_narrow_wall_turn_while_walking) {
  for (double scale : {0.896, 1.0}) {
    for (auto [a, b] : {std::pair<double, double>{-90, 0}, {90, 180}, {30, -30}}) {
      World world = onWall(scale);
      ProceduralHuman& human = *world.human;
      LocomotionController& loco = human.locomotion;
      bool fell = false;
      double farthest = 0;
      std::vector<std::string> off;
      std::array<FootPhase, 2> prev = {loco.feet[0].phase, loco.feet[1].phase};
      SimulateOptions opts;
      opts.onFrame = [&](double t) {
        Vec3 p = human.position();
        if (p.y < 0.9) fell = true;
        // On the wall (without its ends, by the platform and the
        // pedestal).
        if (p.z < -2.1 && p.z > -5.5) farthest = std::max(farthest, std::abs(p.x - 4.75));
        for (Side side : kSides) {
          const FootTarget& f = loco.feet[sideIndex(side)];
          if (prev[sideIndex(side)] == FootPhase::kSwing && f.phase != FootPhase::kSwing) {
            Vec3 q = f.planted;
            if (q.z < -2.05 && q.z > -5.55 && std::abs(q.x - 4.75) > 0.125) {
              off.push_back(std::to_string(t));
            }
          }
        }
        prev = {loco.feet[0].phase, loco.feet[1].phase};
      };
      simulate(world, 11,
               {{0, [](ProceduralHuman& h) { h.setTargetSpeed(0.6); }},
                {1.5, [a](ProceduralHuman& h) { h.setTargetHeading(a * kDeg); }},
                {5, [b](ProceduralHuman& h) { h.setTargetHeading(b * kDeg); }},
                {9, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}},
               opts);
      LOCO_CHECK(!fell);
      LOCO_CHECK(off.empty());
      LOCO_CHECK(farthest < 0.095);
    }
  }
}

LOCO_TEST(ts_narrow_wall_click_ahead) {
  for (double scale : {0.896, 1.0}) {
    for (auto [heading, z] : {std::pair<double, double>{0, -6.3}, {M_PI, 0}}) {
      World world = onWall(scale);
      ProceduralHuman& human = *world.human;
      double dir = z - human.position().z > 0 ? 1 : -1;
      double z0 = 0, h0 = 0, back = 0, turn = 0;
      SimulateOptions opts;
      opts.onFrame = [&](double t) {
        if (t < 4) return;
        back = std::max(back, (human.position().z - z0) * -dir);
        double d = std::abs(human.locomotion.body.state.heading - h0);
        d = std::fmod(d, 2 * M_PI);
        turn = std::max(turn, std::min(d, 2 * M_PI - d));
      };
      // First, facing that way (a half turn on the wall takes ~3 s).
      simulate(world, 12,
               {{0, [heading](ProceduralHuman& h) { h.setTargetHeading(heading); }},
                {4, [&z0, &h0, z](ProceduralHuman& h) {
                   h.moveTo(Vec3(4.75, 1.02, z));
                   z0 = h.position().z;
                   h0 = h.locomotion.body.state.heading;
                 }}},
               opts);
      LOCO_CHECK(back < 0.03);
      LOCO_CHECK(turn < M_PI / 6);
      LOCO_CHECK(std::abs(human.position().z - z) < 0.2 && human.position().y > 1);
    }
  }
}

LOCO_TEST(ts_narrow_route_via_wall) {
  // A 1.02 m platform with stairs on its +X face; from its -Z edge a
  // 25 cm wall goes to a pedestal.
  World world = worldOn([](Terrain& g) {
    addBoxAt(g, 3.5, 1.02, 6, 4.75, 1);
    for (int k = 1; k < 6; k++) addBoxAt(g, 0.28, 0.17 * k, 1.4, 6.5 + 0.28 * (5.5 - k), 2.6);
    addBoxAt(g, 0.25, 1.02, 3.6, 4.75, -3.8);
    addBoxAt(g, 1.4, 1.02, 1.4, 4.75, -6.3);
  }, 0);
  ProceduralHuman& human = *world.human;
  world.model->position.set(5.6, 0, -3);
  world.model->updateWorldMatrix(true, true);
  human.reset();
  Vec3 pedestal(4.75, 1.02, -6.3);
  human.moveTo(pedestal);
  double maxOff = 0, balanced = 0;
  auto track = [&]() {
    Vec3 p = human.position();
    if (p.y > 0.9 && p.z < -2.2 && p.z > -5.4) {
      maxOff = std::max(maxOff, std::abs(p.x - 4.75));
      balanced = std::max(balanced, human.balance());
    }
  };
  SimulateOptions thereOpts;
  thereOpts.onFrame = [&](double) { track(); };
  // (simulate keeps its recorder in a thread-local holder, so the
  // reference dies at the next simulate call: copy the values out.)
  Recorder& there = simulate(world, 30, {}, thereOpts);
  double thereSlip = there.slip, thereIK = there.stanceIK;
  bool thereFinite = there.finiteOK;
  LOCO_CHECK(human.position().distanceTo(pedestal) < 0.15);
  LOCO_CHECK(balanced > 0.99);
  // Back to the platform: the only way is the wall.
  Vec3 back(4.75, 1.02, 0);
  human.moveTo(back);
  SimulateOptions backOpts = withStart(30);
  backOpts.onFrame = [&](double) { track(); };
  Recorder& again = simulate(world, 15, {}, backOpts);
  LOCO_CHECK(human.position().distanceTo(back) < 0.15);
  LOCO_CHECK(maxOff < 0.06);
  LOCO_CHECK(thereSlip < 1e-6 && thereIK < 0.001 && thereFinite);
  LOCO_CHECK(again.slip < 1e-6 && again.stanceIK < 0.001 && again.finiteOK);
}

LOCO_TEST(ts_narrow_route_avoids_narrow) {
  // A high (1 m) 25 cm beam between two 5 m platforms, also joined by
  // a 1.2 m bridge 2 m from it.
  World world = worldOn([](Terrain& g) {
    addBoxAt(g, 5, 1, 2, -1, 1);
    addBoxAt(g, 5, 1, 2, -1, -5);
    addBoxAt(g, 0.25, 1, 4, 0, -2);
    addBoxAt(g, 1.2, 1, 4, -2.2, -2);
  }, 1);
  ProceduralHuman& human = *world.human;
  human.moveTo(Vec3(0, 1, -5.5));
  std::optional<std::vector<Vec3>> path = human.movePath();
  std::vector<Vec3> points = path.has_value() ? *path : std::vector<Vec3>{};
  bool onBeam = false;
  for (Vec3 p : points) {
    if (std::abs(p.x) < 0.3 && p.z < -0.5 && p.z > -3.5) onBeam = true;
  }
  LOCO_CHECK(points.size() > 1 && !onBeam);
}

// A low beam (30 cm, it can be stepped onto from the floor) behind
// and to the right of the character, from z = 1 to 7.
std::function<void(Terrain&)> lowBeam() {
  return [](Terrain& g) { addBoxAt(g, BEAM_WIDTH, 0.3, 6, 2, 4); };
}

LOCO_TEST(ts_narrow_low_beam_clicks) {
  for (auto [sx, sz, scale] : {std::tuple<double, double, double>{0, 0, 1},
                               {0, 4, 1},
                               {3.5, 4, 1},
                               {0.5, 2.5, 1},
                               {0, 0, 0.896},
                               {-1.5, 4, 0.896}}) {
    for (double z : {2.0, 4.0, 5.5}) {
      WorldOptions options;
      options.modelScale = scale;
      options.buildTerrain = lowBeam();
      World world = createWorld(options);
      ProceduralHuman& human = *world.human;
      world.model->position.set(sx, 0, sz);
      world.model->updateWorldMatrix(true, true);
      human.reset();
      LocomotionController& loco = human.locomotion;
      Vec3 target(2, 0.3, z);
      human.moveTo(target);
      bool both = false;
      int backDown = 0, farSide = 0;
      bool roundEnd = false;
      double side = sx - 2 > 0 ? 1 : -1;
      SimulateOptions opts;
      opts.onFrame = [&](double) {
        std::array<bool, 2> up;
        for (Side s : kSides) {
          up[sideIndex(s)] = human.footPhase(s) != FootPhase::kSwing && loco.feet[sideIndex(s)].planted.y > 0.2;
        }
        if (up[0] && up[1]) both = true;
        for (Side s : kSides) {
          if (both && human.footPhase(s) != FootPhase::kSwing && loco.feet[sideIndex(s)].planted.y < 0.2) ++backDown;
        }
        // By the beam, beyond its ends: it went around it.
        Vec3 p = human.position();
        if (std::abs(p.x - 2) < 0.4 && (p.z < 1 || p.z > 7)) roundEnd = true;
        for (Side s : kSides) {
          Vec3 f = loco.feet[sideIndex(s)].planted;
          if (human.footPhase(s) != FootPhase::kSwing && (f.x - 2) * side < -0.1 && f.y < 0.2) ++farSide;
        }
      };
      Recorder& r = simulate(world, 16, {}, opts);
      LOCO_CHECK(human.moveTarget() == nullptr);
      LOCO_CHECK(human.position().distanceTo(target) < 0.1);
      LOCO_CHECK(!roundEnd);
      LOCO_CHECK(farSide == 0);
      LOCO_CHECK(backDown == 0);
      for (Side s : kSides) {
        Vec3 p = loco.feet[sideIndex(s)].planted;
        LOCO_CHECK(p.y > 0.2 && std::abs(p.x - 2) < 0.07);
      }
      LOCO_CHECK(std::abs(loco.body.state.forward.z) > 0.99);
      LOCO_CHECK(human.balance() > 0.99);
      LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001 && r.finiteOK);
    }
  }
}

LOCO_TEST(ts_narrow_low_beam_cross) {
  for (Vec3 target : {Vec3(4, 0, 4), Vec3(4, 0, 6)}) {
    WorldOptions lowOptions;
    lowOptions.buildTerrain = lowBeam();
    World world = createWorld(lowOptions);
    ProceduralHuman& human = *world.human;
    human.moveTo(target);
    // Where it crosses the beam line (x = 2): between its ends
    // (z 1 to 7), not around it.
    double crossed = std::numeric_limits<double>::quiet_NaN();
    double previousX = human.position().x;
    double stopped = 0, longest = 0;
    SimulateOptions opts;
    opts.onFrame = [&](double t) {
      Vec3 p = human.position();
      if (previousX < 2 && p.x >= 2) crossed = p.z;
      previousX = p.x;
      stopped = t > 1.5 && human.moveTarget() && human.speed() < 0.05 && p.distanceTo(target) > 0.5 ? stopped + 1.0 / 60
                                                                                                       : 0;
      longest = std::max(longest, stopped);
    };
    Recorder& r = simulate(world, 14, {}, opts);
    LOCO_CHECK(crossed > 1.2 && crossed < 6.8);
    LOCO_CHECK(human.position().distanceTo(target) < 0.15);
    LOCO_CHECK(longest < 0.3);
    LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001 && r.finiteOK);
  }
}

// A beam on the edge of a platform: 20 x 25 cm on a 30 cm platform
// (x -6.5 to -4, z -2 to -6), flush with its +X edge. From the
// platform you step onto it in one step; from outside there are
// 55 cm (you neither climb nor descend), and its ends reach the
// floor: you only climb onto it from the platform, from the side.
std::function<void(Terrain&)> edgeBeam() {
  return [](Terrain& g) {
    addBoxAt(g, 2.5, 0.3, 4, -5.25, -4);
    g.addBox(Vec3(-4.1, 0.3 + 0.125, -4), Vec3(0.2, 0.25, 4));
  };
}

LOCO_TEST(ts_narrow_edge_beam) {
  for (auto [sx, sy, sz, z] : {std::tuple<double, double, double, double>{0, 0, 0, -4},
                               {0, 0, 0, -2.5},
                               {-5.5, 0.3, -4, -4.5}}) {
    WorldOptions options;
    options.buildTerrain = edgeBeam();
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    world.model->position.set(sx, sy, sz);
    world.model->updateWorldMatrix(true, true);
    human.reset();
    LocomotionController& loco = human.locomotion;
    Vec3 target(-4.1, 0.55, z);
    human.moveTo(target);
    int outside = 0;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      // A foot on the outside floor, by the beam, with the body up.
      for (Side s : kSides) {
        Vec3 f = loco.feet[sideIndex(s)].planted;
        if (human.footPhase(s) != FootPhase::kSwing && human.position().y > 0.4 && f.y < 0.2 && f.x > -4 &&
            f.x < -3.6) {
          ++outside;
        }
      }
    };
    Recorder& r = simulate(world, 20, {}, opts);
    LOCO_CHECK(human.moveTarget() == nullptr);
    LOCO_CHECK(std::hypot(human.position().x - target.x, human.position().z - target.z) < 0.1);
    LOCO_CHECK(outside == 0);
    for (Side s : kSides) {
      Vec3 p = loco.feet[sideIndex(s)].planted;
      LOCO_CHECK(p.y > 0.5 && std::abs(p.x + 4.1) < 0.07);
    }
    LOCO_CHECK(std::abs(loco.body.state.forward.z) > 0.99);
    LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001 && r.finiteOK);
  }
}

LOCO_TEST(ts_narrow_climb_onto_beam) {
  // The beam starts at z = -1, ahead of the character (facing -Z).
  WorldOptions climbOptions;
  climbOptions.buildTerrain = [](Terrain& g) { addBoxAt(g, BEAM_WIDTH, 0.3, 6, 0, -4); };
  World world = createWorld(climbOptions);
  ProceduralHuman& human = *world.human;
  LocomotionController& loco = human.locomotion;
  double maxOff = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    // Past the second step on the beam (the first already in balance,
    // ahead).
    if (human.position().z > -1.8) return;
    for (Side s : kSides) {
      if (human.footPhase(s) != FootPhase::kSwing) {
        maxOff = std::max(maxOff, std::abs(loco.feet[sideIndex(s)].planted.x));
      }
    }
  };
  simulate(world, 6, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  LOCO_CHECK(human.position().z < -3);
  LOCO_CHECK(maxOff < 0.04);
}

LOCO_TEST(ts_narrow_exit_routes) {
  // How far from the wall axis (x = 4.75) the route goes while on it
  // (z -2 to -5.6).
  auto offAxis = [](Vec3 from, const std::vector<Vec3>& route) {
    double worst = 0;
    Vec3 a = from;
    for (Vec3 b : route) {
      for (int n = 0; n <= 40; n++) {
        double x = a.x + (b.x - a.x) * n / 40;
        double z = a.z + (b.z - a.z) * n / 40;
        if (z < -2.05 && z > -5.55) worst = std::max(worst, std::abs(x - 4.75));
      }
      a = b;
    }
    return worst;
  };
  for (auto [fx, fy, fz, tx, ty, tz] : {std::tuple<double, double, double, double, double, double>{6.2, 1.02, 1, 5.3, 1.02, -6.3},
                                        {6.2, 1.02, 1, 4.2, 1.02, -5.8},
                                        {4.75, 1.02, -5, 6.3, 1.02, -1.2},
                                        {4.75, 1.02, -5, 3.2, 1.02, -1.4}}) {
    World world = wallWorld();
    ProceduralHuman& human = *world.human;
    world.model->position.set(fx, fy, fz);
    world.model->updateWorldMatrix(true, true);
    human.reset();
    Vec3 start = human.position();
    Vec3 target(tx, ty, tz);
    human.moveTo(target);
    std::optional<std::vector<Vec3>> path = human.movePath();
    double off = offAxis(start, path.has_value() ? *path : std::vector<Vec3>{});
    LOCO_CHECK(off < 0.03);
    simulate(world, 16, {});
    LOCO_CHECK(human.position().distanceTo(target) < 0.15);
    LOCO_CHECK(human.position().y > 1);
  }
}

LOCO_TEST(ts_narrow_platform_corner) {
  for (auto [x, z] : {std::pair<double, double>{3.5, -2.3}, {6, -2.3}, {3.3, 4.4}, {6.2, 4.4}}) {
    WorldOptions options;
    options.modelScale = 0.907;
    World world = worldOn([](Terrain& g) { addBoxAt(g, 3.5, 1.02, 6, 4.75, 1); }, 0, options);
    ProceduralHuman& human = *world.human;
    world.model->position.set(4.75, 1.02, 1);
    world.model->updateWorldMatrix(true, true);
    human.reset();
    double most = 0;
    // To a point in the air beyond the corner: it goes in a straight
    // line and stops at the edge.
    SimulateOptions opts;
    opts.onFrame = [&](double) { most = std::max(most, human.balance()); };
    simulate(world, 10, {{0, [x, z](ProceduralHuman& h) { h.moveTo(Vec3(x, 1.02, z)); }}}, opts);
    Vec3 p = human.position();
    // Stopped by the corner (near an edge in X and another in Z).
    double nearX = std::min(std::abs(p.x - 3), std::abs(p.x - 6.5));
    double nearZ = std::min(std::abs(p.z + 2), std::abs(p.z - 4));
    LOCO_CHECK(nearX < 0.6 && nearZ < 0.6);
    LOCO_CHECK(p.y > 1);
    LOCO_CHECK(most < 0.01);
  }
}

LOCO_TEST(ts_narrow_fringe_strip) {
  // A strip by a crack (one side does not drop): without its middle
  // the point asked for, not the origin. The planner internals
  // (`x0`/`z0`/`size`, `isNarrow`, `narrowMiddle`) are private in
  // C++, so the observable behaviour is tested: the route never goes
  // near the world origin (the old bug made the entry/exit point fall
  // next to it, and the character went there and back: half-turns),
  // and the character arrives.
  World world = worldOn([](Terrain& g) {
    addBoxAt(g, 20.9, 1.02, 6, 9.45, 0);
    addBoxAt(g, 0.25, 1.02, 6, 20.125, 0);
  }, 0);
  ProceduralHuman& human = *world.human;
  world.model->position.set(18, 1.02, -2);
  world.model->updateWorldMatrix(true, true);
  human.reset();
  Vec3 target(20.12, 1.02, 2);
  human.moveTo(target);
  std::optional<std::vector<Vec3>> path = human.movePath();
  std::vector<Vec3> points = path.has_value() ? *path : std::vector<Vec3>{};
  for (Vec3 p : points) {
    LOCO_CHECK(std::hypot(p.x, p.z) > 1);
  }
  simulate(world, 16, {});
  LOCO_CHECK(human.position().distanceTo(target) < 0.15);
}
