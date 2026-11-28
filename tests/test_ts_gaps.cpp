// Port of tests/gaps.test.ts.
//
// Adaptation: the TS gaps/trenches/cracks are THREE Box/Extrude
// meshes (one pitched, one rotated group, two rounded slabs); C++
// has no meshes, so they are Terrain boxes (addBox, with yaw/pitch),
// a rotated group's boxes with their centres rotated by the same yaw,
// and height functions for the rounded slabs (profile
// y = height * (1 - t^2) on the lips). The TS cross() helper reads
// the legs' IK error from `locomotion.legs[side].result.error`
// (private in C++); `locomotion.ikError(side)` is used instead.
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "helpers/node_utils.h"
#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double H = 1;  // platform height (more than a step down: the gap is a drop)

Vec3 worldPos(Node* b) {
  Vec3 out;
  b->getWorldPosition(out);
  return out;
}

void addBoxAt(Terrain& g, double w, double h, double d, double x, double y, double z) {
  g.addBox(Vec3(x, y + h / 2, z), Vec3(w, h, d));
}

// Two platforms at 1 m separated by a gap of `width` m (from z = 0 to
// z = -width), the character on the first, at z = `start`, facing the
// gap (-Z).
World gapWorld(double width, double start = 1.6, ConfigPatch config = {}) {
  WorldOptions options;
  options.human.config = config;
  options.buildTerrain = [width](Terrain& g) {
    addBoxAt(g, 6, H, 12, 0, 0, 6);
    addBoxAt(g, 6, H, 6, 0, 0, -width - 3);
  };
  options.place = [start](std::unique_ptr<Node>& model, Node*) { model->position.set(0, H, start); };
  World world = createWorld(options);
  world.human->reset();
  return world;
}

struct Crossing {
  double lowest = std::numeric_limits<double>::infinity();  // lowest the root was (m)
  int inGap = 0;                                             // planted feet below the platforms (in the gap)
  double longest = 0;                                        // widest ankle separation at a landing (m)
  double hips = std::numeric_limits<double>::infinity();     // lowest hips over the platform near the gap (x leg length)
  double ik = 0;                                             // worst IK miss (m)
};

// Simulates `seconds` s giving `order` at the start, and measures
// the crossing of the gap of `width` m.
Crossing cross(World& world, double width, double seconds, const std::function<void(ProceduralHuman&)>& order) {
  ProceduralHuman& human = *world.human;
  std::array<bool, 2> inAir = {false, false};
  Crossing r;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    const BodyState& s = human.locomotion.body.state;
    r.lowest = std::min(r.lowest, s.position.y);
    if (s.position.z < 1.5 && s.position.z > -width - 1.5) {
      r.hips = std::min(r.hips, (worldPos(human.rig.hips).y - H) / human.legLength);
    }
    for (Side side : kSides) {
      r.ik = std::max(r.ik, human.locomotion.ikError(side));
      bool air = human.footPhase(side) == FootPhase::kSwing;
      if (inAir[sideIndex(side)] && !air) {
        Vec3 a = worldPos(human.rig.leg(side).foot);
        Vec3 b = worldPos(human.rig.leg(otherSide(side)).foot);
        r.longest = std::max(r.longest, a.distanceTo(b));
        if (a.y < H - 0.02) ++r.inGap;
      }
      inAir[sideIndex(side)] = air;
    }
  };
  simulate(world, seconds, {{0, order}}, opts);
  return r;
}

std::string sideLabel(Side side) { return side == Side::kLeft ? "left" : "right"; }
}  // namespace

LOCO_TEST(ts_gaps_step_across) {
  for (auto [width, speed, start] : {std::tuple<double, double, double>{0.3, 1.4, 1.6},
                                     {0.45, 1.4, 1.6},
                                     {0.45, 1.4, 10},
                                     {0.45, 0.6, 1.6},
                                     {0.3, 5, 10}}) {
    World world = gapWorld(width, start);
    Crossing r = cross(world, width, start > 5 ? 9 + 10 / speed : 8, [speed](ProceduralHuman& h) {
      h.setTargetHeading(0);
      h.setTargetSpeed(speed);
    });
    ProceduralHuman& human = *world.human;
    LOCO_CHECK(human.position().z < -width - 0.5 && human.position().y > H - 0.01);
    LOCO_CHECK(r.lowest > H - 0.01);
    LOCO_CHECK(r.inGap == 0);
    // Walking, a 0.7 m step; crossing, at most a little more than it
    // gives when setting off (0.8 m).
    LOCO_CHECK(r.longest < (speed > 3 ? 1 : 0.9));
    // Walking, the hips at ~0.92 leg lengths off the platform: the
    // long step lowers them, but little.
    LOCO_CHECK(r.hips > 0.75);
    LOCO_CHECK(r.ik < 0.01);
  }
}

LOCO_TEST(ts_gaps_stop_at_edge) {
  for (auto [width, config] : {std::pair<double, ConfigPatch>{1.2, {}},
                               {0.3, {{"maxGapStep", 0.0}, {"maxGapJump", 0.0}}},
                               {0.8, {{"maxGapJump", 0.0}}}}) {
    World world = gapWorld(width, 1.6, config);
    Crossing r = cross(world, width, 6, [](ProceduralHuman& h) {
      h.setTargetHeading(0);
      h.setTargetSpeed(1.4);
    });
    ProceduralHuman& human = *world.human;
    LOCO_CHECK(human.position().z > 0.05 && human.speed() < 0.05);
    LOCO_CHECK(r.lowest > H - 0.01 && r.inGap == 0);
  }
}

LOCO_TEST(ts_gaps_moveto_across) {
  for (auto [tx, tz] : {std::pair<double, double>{0, -3}, {1.5, -2}, {2, -1}}) {
    World world = gapWorld(0.45);
    ProceduralHuman& human = *world.human;
    bool arrived = false;
    human.onArrive([&](const ArriveEvent&) { arrived = true; });
    Vec3 goal(tx, H, tz);
    Crossing r = cross(world, 0.45, 10, [goal](ProceduralHuman& h) { h.moveTo(goal); });
    LOCO_CHECK(arrived && human.position().distanceTo(goal) < 0.3);
    LOCO_CHECK(r.lowest > H - 0.01 && r.inGap == 0);
    LOCO_CHECK(r.longest < 1.1);
    LOCO_CHECK(r.hips > 0.75);
  }
}

LOCO_TEST(ts_gaps_jump_across) {
  for (auto [width, speed, start] : {std::tuple<double, double, double>{0.65, 1.4, 10},
                                     {1.0, 1.4, 10},
                                     {0.9, 3, 10},
                                     {1.0, 5, 10}}) {
    World world = gapWorld(width, start);
    ProceduralHuman& human = *world.human;
    int liftoffs = 0;
    // On landing, how far the front foot is ahead of the other (one
    // foot to the other, not both together).
    double split = 0;
    human.onLiftoff([&](const LiftoffEvent&) { ++liftoffs; });
    human.onLand([&](const LandEvent&) {
      Vec3 f = human.locomotion.body.state.forward;
      Vec3 d = worldPos(human.rig.right.foot) - worldPos(human.rig.left.foot);
      split = std::abs(d.x * f.x + d.z * f.z);
    });
    Crossing r = cross(world, width, start > 5 ? 9 + 10 / speed : 8, [speed](ProceduralHuman& h) {
      h.setTargetHeading(0);
      h.setTargetSpeed(speed);
    });
    LOCO_CHECK(liftoffs == 1);
    LOCO_CHECK(split > 0.3);
    LOCO_CHECK(human.position().z < -width - 0.5 && human.position().y > H - 0.01);
    LOCO_CHECK(r.lowest > H - 0.01);
    LOCO_CHECK(r.inGap == 0);
    LOCO_CHECK(r.ik < 0.03);
    LOCO_CHECK(r.hips > 0.7);
  }
}

LOCO_TEST(ts_gaps_jump_from_standstill) {
  World world = gapWorld(0.9, 3);
  ProceduralHuman& human = *world.human;
  double split = std::numeric_limits<double>::infinity();
  human.onLand([&](const LandEvent&) {
    Vec3 f = human.locomotion.body.state.forward;
    Vec3 d = worldPos(human.rig.right.foot) - worldPos(human.rig.left.foot);
    split = std::abs(d.x * f.x + d.z * f.z);
  });
  Crossing r = cross(world, 0.9, 16, [](ProceduralHuman& h) {
    h.setTargetHeading(0);
    h.setTargetSpeed(0.3);
  });
  LOCO_CHECK(human.position().z < -1.4 && human.position().y > H - 0.01);
  LOCO_CHECK(split < 0.1);
  LOCO_CHECK(r.lowest > H - 0.01 && r.inGap == 0);
  LOCO_CHECK(r.ik < 0.03);
}

LOCO_TEST(ts_gaps_moveto_jump_across) {
  World world = gapWorld(0.9);
  ProceduralHuman& human = *world.human;
  bool arrived = false;
  human.onArrive([&](const ArriveEvent&) { arrived = true; });
  Vec3 goal(1.5, H, -2.5);
  Crossing r = cross(world, 0.9, 12, [goal](ProceduralHuman& h) { h.moveTo(goal); });
  LOCO_CHECK(arrived && human.position().distanceTo(goal) < 0.3);
  LOCO_CHECK(r.lowest > H - 0.01 && r.inGap == 0);
}

LOCO_TEST(ts_gaps_moveto_too_wide) {
  World world = gapWorld(1.2);
  ProceduralHuman& human = *world.human;
  Crossing r = cross(world, 1.2, 8, [](ProceduralHuman& h) { h.moveTo(Vec3(0, H, -3)); });
  LOCO_CHECK(human.position().z > 0 && r.lowest > H - 0.01);
  LOCO_CHECK(human.position().z < 0.6);
}

LOCO_TEST(ts_gaps_run_jump) {
  for (double speed : {3.0, 5.0}) {
    World world = gapWorld(1.3, 10);
    ProceduralHuman& human = *world.human;
    std::string takeoff, landing;
    human.onLiftoff([&](const LiftoffEvent&) {
      if (!takeoff.empty()) return;
      for (Side s : kSides) {
        if (human.footPhase(s) != FootPhase::kSwing) takeoff = sideLabel(s);
      }
    });
    human.onLand([&](const LandEvent&) {
      if (!landing.empty()) return;
      for (Side s : kSides) {
        if (human.footPhase(s) != FootPhase::kSwing) landing = sideLabel(s);
      }
    });
    Crossing r = cross(world, 1.3, 9, [speed](ProceduralHuman& h) {
      h.setTargetHeading(0);
      h.setTargetSpeed(speed);
    });
    LOCO_CHECK(world.human->position().z < -1.3 - 0.5);
    LOCO_CHECK(r.lowest > H - 0.01 && r.inGap == 0);
    // At 5 m/s the flight is short (< AIR_STEP_FLIGHT): no step in
    // the air.
    if (speed < 4) LOCO_CHECK(!takeoff.empty() && takeoff == landing);
  }
}

LOCO_TEST(ts_gaps_walk_stops_at_wide_gap) {
  World world = gapWorld(1.3, 10);
  Crossing r = cross(world, 1.3, 12, [](ProceduralHuman& h) {
    h.setTargetHeading(0);
    h.setTargetSpeed(1.4);
  });
  LOCO_CHECK(world.human->position().z > 0 && r.lowest > H - 0.01);
}

LOCO_TEST(ts_gaps_walk_jump_one_foot_to_other) {
  World world = gapWorld(0.8, 10);
  ProceduralHuman& human = *world.human;
  std::string takeoff, landing;
  human.onLiftoff([&](const LiftoffEvent&) {
    if (!takeoff.empty()) return;
    for (Side s : kSides) {
      if (human.footPhase(s) != FootPhase::kSwing) takeoff = sideLabel(s);
    }
  });
  human.onLand([&](const LandEvent&) {
    if (!landing.empty()) return;
    for (Side s : kSides) {
      if (human.footPhase(s) != FootPhase::kSwing) landing = sideLabel(s);
    }
  });
  cross(world, 0.8, 10, [](ProceduralHuman& h) {
    h.setTargetHeading(0);
    h.setTargetSpeed(1.4);
  });
  LOCO_CHECK(!takeoff.empty() && !landing.empty() && takeoff != landing);
}

LOCO_TEST(ts_gaps_moveto_run_jump) {
  Vec3 goal(0, H, -3.5);
  World running = gapWorld(1.3, 10);
  bool arrived = false;
  running.human->onArrive([&](const ArriveEvent&) { arrived = true; });
  Crossing r = cross(running, 1.3, 12, [goal](ProceduralHuman& h) {
    MoveToOptions mo;
    mo.run = true;
    h.moveTo(goal, mo);
  });
  LOCO_CHECK(arrived && running.human->position().distanceTo(goal) < 0.3);
  LOCO_CHECK(r.lowest > H - 0.01 && r.inGap == 0);
  World walking = gapWorld(1.3, 10);
  cross(walking, 1.3, 14, [goal](ProceduralHuman& h) { h.moveTo(goal); });
  LOCO_CHECK(walking.human->position().z > 0);
}

LOCO_TEST(ts_gaps_max_gap_jump_run_equals_jump) {
  World world = gapWorld(1.3, 10, {{"maxGapJumpRun", 1.0}});
  Crossing r = cross(world, 1.3, 9, [](ProceduralHuman& h) {
    h.setTargetHeading(0);
    h.setTargetSpeed(3);
  });
  LOCO_CHECK(world.human->position().z > 0 && r.lowest > H - 0.01);
}

LOCO_TEST(ts_gaps_trenches) {
  for (auto [width, depth, speed] : {std::tuple<double, double, double>{0.25, 0.15, 0.6},
                                     {0.35, 0.25, 1.4},
                                     {0.45, 0.15, 1.4},
                                     {0.45, 0.3, 0.6},
                                     {0.15, 0.3, 1.4}}) {
    WorldOptions options;
    options.buildTerrain = [width, depth](Terrain& g) {
      addBoxAt(g, 6, H, 12, 0, 0, 6);
      addBoxAt(g, 6, H, 6, 0, 0, -width - 3);
      addBoxAt(g, 6, H - depth, width, 0, 0, -width / 2);
    };
    options.place = [](std::unique_ptr<Node>& model, Node*) { model->position.set(0, H, 1.6); };
    World world = createWorld(options);
    world.human->reset();
    Crossing r = cross(world, width, 8, [speed](ProceduralHuman& h) {
      h.setTargetHeading(0);
      h.setTargetSpeed(speed);
    });
    ProceduralHuman& human = *world.human;
    LOCO_CHECK(human.position().z < -width - 0.5);
    LOCO_CHECK(r.inGap == 0);
    LOCO_CHECK(r.lowest > H - 0.04);
  }
}

LOCO_TEST(ts_gaps_ramp_face_crack) {
  for (auto [speed, back, depth] : {std::tuple<double, bool, bool>{1.4, false, false},
                                    {1.4, true, false},
                                    {0.6, false, false},
                                    {0.6, true, false},
                                    {1.4, false, true},
                                    {1.4, true, true},
                                    {0.6, true, true}}) {
    WorldOptions options;
    options.buildTerrain = [depth](Terrain& g) {
      addBoxAt(g, 6, H, 12, 0, 0, 6);
      addBoxAt(g, 6, H, 6, 0, 0, -0.45 - 3);
      if (depth) {
        addBoxAt(g, 6, H - 0.35, 0.33, 0, 0, -0.165);
        addBoxAt(g, 6, H - 0.6, 0.12, 0, 0, -0.39);
      } else {
        addBoxAt(g, 6, H - 0.4, 0.45, 0, 0, -0.225);
      }
      double theta = std::atan2(0.35, 0.37);
      double len = std::hypot(0.35, 0.37);
      // A box 6 x 0.3 x len, pitched about X by -theta (as the THREE
      // mesh's rotation.x).
      g.addBox(Vec3(0, H - 0.175 - 0.15 * std::cos(theta), -0.185 + 0.15 * std::sin(theta)),
               Vec3(6, 0.3, len), 0, -theta);
    };
    options.human.config = {{"walkSpeed", speed}};
    double from = back ? -2 : 1.6, to = back ? 1.6 : -2;
    options.place = [from, back](std::unique_ptr<Node>& model, Node*) {
      model->position.set(0, H, from);
      if (!back) setRotationY(model.get(), M_PI);
    };
    World world = createWorld(options);
    world.human->reset();
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    int inCrack = 0;
    double lowest = std::numeric_limits<double>::infinity();
    std::array<bool, 2> was = {false, false};
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      lowest = std::min(lowest, human.position().y);
      for (Side side : kSides) {
        bool air = human.footPhase(side) == FootPhase::kSwing;
        if (was[sideIndex(side)] && !air &&
            loco.feet[sideIndex(side)].planted.y - loco.planner.placement(side).ankleHeight < H - 0.12) {
          ++inCrack;
        }
        was[sideIndex(side)] = air;
      }
    };
    simulate(world, 9, {{0, [to](ProceduralHuman& h) { h.moveTo(Vec3(0, H, to)); }}}, opts);
    LOCO_CHECK(std::abs(human.position().z - to) < 0.3);
    LOCO_CHECK(inCrack == 0);
    LOCO_CHECK(lowest > H - 0.18);
  }
}

LOCO_TEST(ts_gaps_diagonal_trench) {
  for (double angle : {30.0, 60.0}) {
    double a = angle * kDeg;
    WorldOptions options;
    options.buildTerrain = [a](Terrain& g) {
      // A group rotated Y by `a`: the box centres rotate with it.
      auto rot = [a](double x, double z) {
        return Vec3(x * std::cos(a) + z * std::sin(a), 0, -x * std::sin(a) + z * std::cos(a));
      };
      auto yawBox = [&](double w, double h, double d, double x, double y, double z) {
        Vec3 c = rot(x, z);
        g.addBox(Vec3(c.x, y + h / 2, c.z), Vec3(w, h, d), a);
      };
      yawBox(8, H, 6, 0, 0, 3);
      yawBox(8, H, 6, 0, 0, -0.35 - 3);
      yawBox(8, H - 0.6, 0.35, 0, 0, -0.175);
    };
    // Along the trench normal (-z rotated), 2.4 m on this side (it
    // starts facing -z: before reaching it, it already turns toward
    // it) to 1.2 m on the other.
    double nx = -std::sin(a), nz = -std::cos(a);
    Vec3 from(-nx * 2.4, H, -nz * 2.4);
    Vec3 to(nx * 1.55, H, nz * 1.55);
    options.place = [from](std::unique_ptr<Node>& model, Node*) { model->position.copy(from); };
    World world = createWorld(options);
    world.human->reset();
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    std::optional<std::vector<Vec3>> route;
    int inTrench = 0;
    double arrived = std::numeric_limits<double>::quiet_NaN();
    std::array<bool, 2> was = {false, false};
    SimulateOptions opts;
    opts.onFrame = [&](double t) {
      for (Side side : kSides) {
        bool air = human.footPhase(side) == FootPhase::kSwing;
        if (was[sideIndex(side)] && !air &&
            loco.feet[sideIndex(side)].planted.y - loco.planner.placement(side).ankleHeight < H - 0.1) {
          ++inTrench;
        }
        was[sideIndex(side)] = air;
      }
      Vec3 p = human.position();
      if (std::isnan(arrived) && std::hypot(p.x - to.x, p.z - to.z) < 0.2) arrived = t;
    };
    simulate(world, 8,
             {{0, [&route, to](ProceduralHuman& h) {
                 h.moveTo(to);
                 route = h.movePath();
               }}},
             opts);
    // In a straight line: no route (movePath null) or a single point,
    // the target.
    std::vector<Vec3> points = route.has_value() ? *route : std::vector<Vec3>{};
    LOCO_CHECK(points.size() <= 1);
    LOCO_CHECK(arrived < 5);
    LOCO_CHECK(inTrench == 0);
  }
}

LOCO_TEST(ts_gaps_rounded_rock_crack) {
  const double ROCK = 0.6;
  // A rock slab `height` high across X (6 m), from z = `z0` to `z1`
  // at the base: flat on top and, toward a crack, a rounded lip of
  // `back` / `front` m (toward -Z / +Z; 0: vertical face) that
  // steepens to almost vertical (y = height * (1 - s^2)), like the
  // edge of a rock: what is on top is walked on (less steep than
  // maxSlope), the face is not.
  auto slabHeight = [](double z, double z0, double z1, double height, double back, double front) {
    if (z < z0 || z > z1) return std::numeric_limits<double>::quiet_NaN();
    if (back > 0 && z < z0 + back) {
      double t = (z0 + back - z) / back;
      return height * (1 - t * t);
    }
    if (front > 0 && z > z1 - front) {
      double t = (z - (z1 - front)) / front;
      return height * (1 - t * t);
    }
    return height;
  };
  for (auto [lip, bottom] : {std::pair<double, double>{0.12, 0.04},
                             {0.2, 0.06},
                             {0.3, 0.12}}) {
    for (bool back : {false, true}) {
      WorldOptions options;
      options.buildTerrain = [&](Terrain& g) {
        g.addHeightFn([&](double x, double z) {
          (void)x;
          return slabHeight(z, -4, 0, ROCK, 0, lip);
        });
        g.addHeightFn([&](double x, double z) {
          (void)x;
          return slabHeight(z, bottom, 4, ROCK, lip, 0);
        });
      };
      double from = back ? 2 : -2, to = back ? -2 : 2;
      options.place = [from, back, ROCK](std::unique_ptr<Node>& model, Node*) {
        model->position.set(0, ROCK, from);
        if (back) setRotationY(model.get(), M_PI);
      };
      World world = createWorld(options);
      world.human->reset();
      ProceduralHuman& human = *world.human;
      LocomotionController& loco = human.locomotion;
      int inCrack = 0;
      double lowest = std::numeric_limits<double>::infinity();
      std::array<bool, 2> was = {false, false};
      SimulateOptions opts;
      opts.onFrame = [&](double) {
        if (!human.airborne()) lowest = std::min(lowest, human.position().y);
        for (Side side : kSides) {
          bool air = human.footPhase(side) == FootPhase::kSwing;
          if (was[sideIndex(side)] && !air &&
              loco.feet[sideIndex(side)].planted.y - loco.planner.placement(side).ankleHeight < ROCK - 0.05) {
            ++inCrack;
          }
          was[sideIndex(side)] = air;
        }
      };
      simulate(world, 8, {{0, [to, ROCK](ProceduralHuman& h) { h.moveTo(Vec3(0, ROCK, to)); }}}, opts);
      LOCO_CHECK(std::abs(human.position().z - to) < 0.3);
      LOCO_CHECK(inCrack == 0);
      LOCO_CHECK(lowest > ROCK - 0.12);
    }
  }
}
