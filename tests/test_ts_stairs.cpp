// Port of tests/stairs.test.ts.
//
// Adaptation: the TS stairs are THREE Box/Cylinder meshes added to
// the terrain; C++ has no meshes, so they are Terrain boxes
// (addBox) and cylinder sectors (addCylinderSector). The TS climb()
// helper measures the feet against a separate RaycastGroundDetector
// over the terrain meshes; here the Terrain itself (its castDown,
// which is the mesh detector for boxes and the analytic heightfield
// for the spiral sectors) is the detector. The long-foot test (a
// SkinnedMesh foot measured by measureFeet) is NOT portable: C++
// measureFeet returns nullopt without meshes (see
// docs/deviations_rig.md §3); it is skipped and recorded in
// docs/deviations_tests.md.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <set>
#include <tuple>
#include <vector>

#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double kDeg = M_PI / 180;
const int START = 2;
const int COUNT = 8;

Vec3 worldPos(Node* b) {
  Vec3 out;
  b->getWorldPosition(out);
  return out;
}

// mulberry32, identical to the TS helpers.
struct Mulberry32 {
  uint32_t a;
  double next() {
    a = a + 0x6d2b79f5u;
    uint32_t t = (a ^ (a >> 15)) * (1u | a);
    t = (t + (t ^ (t >> 7)) * (61u | t)) ^ t;
    return ((t ^ (t >> 14))) / 4294967296.0;
  }
};

// Solid block `height` m high, from z = `zNear` to z = `zFar`
// (zFar < zNear).
void addBlock(Terrain& g, double height, double zNear, double zFar) {
  g.addBox(Vec3(0, height / 2, (zNear + zFar) / 2), Vec3(1.6, height, zNear - zFar));
}

// 4 cm thick slab with its top face at `height` m, from z = `zNear`
// to z = `zFar`.
void addSlab(Terrain& g, double height, double zNear, double zFar) {
  g.addBox(Vec3(0, height - 0.02, (zNear + zFar) / 2), Vec3(1.6, 0.04, zNear - zFar));
}

struct StairsOptions {
  bool down = false;
  std::optional<double> gap;  // open risers: this horizontal gap between treads
  bool overVoid = false;      // no ground within reach under the stairs
};

// Straight flight of stairs toward -Z with COUNT risers of `rise`
// and treads of `run` (m), solid blocks or open risers. Up: starts on
// the ground and ends on an 8 m landing. Down: the character starts
// on a landing and goes down to the ground. Returns the height it
// ends at.
double addStairs(Terrain& g, double rise, double run, const StairsOptions& o = {}) {
  auto tread = [&](double height, double zNear, double zFar) {
    if (!o.gap.has_value()) {
      addBlock(g, height, zNear, zFar);
    } else {
      addSlab(g, height, zNear - *o.gap / 2, zFar + *o.gap / 2);
    }
  };
  if (o.down) {
    addBlock(g, rise * COUNT, 3, -START);
    for (int i = 1; i < COUNT; ++i) tread(rise * (COUNT - i), -START - run * (i - 1), -START - run * i);
  } else {
    for (int i = 0; i < COUNT - 1; ++i) tread(rise * (i + 1), -START - run * i, -START - run * (i + 1));
    addBlock(g, rise * COUNT, -START - run * (COUNT - 1), -START - run * (COUNT - 1) - 8);
  }
  if (o.overVoid) {
    g.setBaseHeight(-5);
    if (o.down) {
      addSlab(g, 0, -START - run * (COUNT - 1), -START - run * (COUNT - 1) - 8);
    } else {
      addSlab(g, 0, 5, -START);
    }
  }
  return o.down ? 0 : rise * COUNT;
}

// Heel (behind the ankle; with `underAnkle`, under the ankle) and toe
// tip of a foot, at sole height (world).
struct Sole {
  Vec3 heel, tip;
};

Sole sole(World& world, Side side, bool underAnkle = false) {
  ProceduralHuman& human = *world.human;
  LocomotionController& loco = human.locomotion;
  Vec3 ankle = worldPos(human.rig.leg(side).foot);
  Vec3 toe = worldPos(human.rig.leg(side).toe);
  Vec3 dir = toe - ankle;
  dir.y = 0;
  dir.normalize();
  double y = loco.feet[sideIndex(side)].position.y - loco.planner.placement(side).ankleHeight;
  Vec3 heel = ankle + dir * (underAnkle ? 0 : -loco.stairs.heelBack());
  heel.y = y;
  Vec3 tip = ankle + dir * loco.stairs.toeFront();
  tip.y = y;
  return {heel, tip};
}

// The foot is flat: what separates it from its planted pose is only
// a turn about the vertical (the pivot).
bool flat(const FootTarget& foot) {
  Quat relative = foot.rotation;
  Quat inv = foot.plantedRotation;
  inv.invert();
  relative.multiply(inv);
  Vec3 up(0, 1, 0);
  up.applyQuaternion(relative);
  return up.angleTo(Vec3(0, 1, 0)) < 1e-3;
}

struct StairRun {
  double worstStance = 0;  // worst gap between a flat planted sole (heel and tip) and the ground under it (m)
  double worstSwing = 0;   // worst penetration of the toe joint or ankle into the stairs while airborne (m, >= 0)
  std::vector<int> landings;  // step (0 = the ground) of each landing, in order
  double slip = 0, stanceIK = 0;
  bool alternates = true;
};

// Walks at 1 m/s for `seconds` s (straight, or steered by `steer`
// every frame) and measures the feet against the stairs of riser
// `rise`. With `underAnkle`, the heel is measured under the ankle
// (open risers, on a short tread it sticks out over the gap, like a
// person's).
StairRun climb(World& world, double rise, double seconds, bool underAnkle = false,
               std::function<void(ProceduralHuman&)> steer = nullptr) {
  ProceduralHuman& human = *world.human;
  LocomotionController& loco = human.locomotion;
  auto ground = [&](const Vec3& p) {
    Vec3 from = p;
    from.y += 2;
    GroundHit hit = createGroundHit();
    return world.terrain->castDown(from, 5, hit) ? hit.point.y : -std::numeric_limits<double>::infinity();
  };
  StairRun result;
  std::array<FootPhase, 2> previous = {loco.feet[0].phase, loco.feet[1].phase};
  if (steer) steer(human);
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    if (steer) steer(human);
    for (Side side : kSides) {
      FootTarget& foot = loco.feet[sideIndex(side)];
      if (foot.phase == FootPhase::kPlanted) {
        // With the foot already flat (when stopping, it flattens
        // gradually from the raised heel).
        Sole s = sole(world, side, underAnkle);
        if (flat(foot)) {
          result.worstStance = std::max({result.worstStance, std::abs(s.heel.y - ground(s.heel)),
                                         std::abs(s.tip.y - ground(s.tip))});
        }
        if (previous[sideIndex(side)] != FootPhase::kPlanted) {
          result.landings.push_back(static_cast<int>(std::round(ground(foot.position) / rise)));
        }
      } else if (foot.phase == FootPhase::kSwing) {
        for (Node* bone : {human.rig.leg(side).toe, human.rig.leg(side).foot}) {
          Vec3 p = worldPos(bone);
          result.worstSwing = std::max(result.worstSwing, ground(p) - p.y);
        }
      }
      previous[sideIndex(side)] = foot.phase;
    }
  };
  Recorder& r = simulate(world, seconds, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  result.slip = r.slip;
  result.stanceIK = r.stanceIK;
  result.alternates = r.alternates();
  return result;
}

struct SpiralOptions {
  double outer, walkRadius, stepDeg, rise;
  int count;
  bool down = false, right = false;
};

// Curved or spiral staircase, of solid wedges: the centre, to one
// side of the character (who faces -Z), at `walkRadius`; the first
// step, 45 deg beyond. Up ends on a 30 deg landing; down starts on
// one. Returns the height it ends at.
double addSpiral(Terrain& g, const SpiralOptions& o) {
  double side = o.right ? -1 : 1;
  auto wedge = [&](double height, double a0, double a1) {
    double thetaStart = side > 0 ? 90 + a0 : 270 - a1;
    g.addCylinderSector(
        CylinderSector{Vec3(-side * o.walkRadius, 0, 0), o.outer, thetaStart, a1 - a0, height});
  };
  double start = 45;
  double top = o.rise * o.count;
  if (o.down) {
    wedge(top, -8, start);
    for (int i = 1; i < o.count; ++i) {
      wedge(o.rise * (o.count - i), start + o.stepDeg * (i - 1), start + o.stepDeg * i);
    }
  } else {
    for (int i = 0; i < o.count - 1; ++i) {
      wedge(o.rise * (i + 1), start + o.stepDeg * i, start + o.stepDeg * (i + 1));
    }
    wedge(top, start + o.stepDeg * (o.count - 1), start + o.stepDeg * (o.count - 1) + 30);
  }
  return o.down ? 0 : top;
}

// Takes the character around the `walkRadius` circle, as whoever
// controls it would, and stops it 15 deg after the last step.
std::function<void(ProceduralHuman&)> steerAround(const SpiralOptions& o) {
  double side = o.right ? -1 : 1;
  double cx = -side * o.walkRadius;
  double stop = (45 + o.stepDeg * (o.count - 1) + 15) * kDeg;
  auto state = std::make_shared<std::pair<double, double>>(0, 0);  // turned, last
  return [side, cx, stop, o, state](ProceduralHuman& human) {
    Vec3 p = human.position();
    double angle = std::atan2(-p.z, side * (p.x - cx));
    double& turned = state->first;
    double& last = state->second;
    turned += std::atan2(std::sin(angle - last), std::cos(angle - last));
    last = angle;
    human.setTargetHeading(side * (turned + 1.5 * (std::hypot(p.x - cx, p.z) - o.walkRadius)));
    if (turned > stop) human.setTargetSpeed(0);
  };
}

void checkStairRun(const StairRun& r, World& world, double end, int count, double endTol) {
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(r.alternates);
  LOCO_CHECK(r.worstStance < 0.01);
  LOCO_CHECK(r.worstSwing < 0.005);
  // One at a time: no foot lands more than one step beyond the
  // previous one, and it steps on all of them.
  for (size_t i = 1; i < r.landings.size(); ++i) {
    LOCO_CHECK(std::abs(r.landings[i] - r.landings[i - 1]) <= 1);
  }
  std::set<int> steps;
  for (int s : r.landings) {
    if (s > 0 && s < count) steps.insert(s);
  }
  LOCO_CHECK((int)steps.size() == count - 1);
  LOCO_CHECK(std::abs(world.human->position().y - end) < endTol);
}
}  // namespace

LOCO_TEST(ts_stairs_straight) {
  // Riser x tread (m): low and long, standard, steep, and almost as
  // high as maxStepUp/maxStepDown.
  for (bool down : {false, true}) {
    for (auto [rise, run] : {std::pair<double, double>{0.1, 0.4},
                             {0.17, 0.28},
                             {0.22, 0.25},
                             {0.3, 0.3}}) {
      double end = 0;
      WorldOptions options;
      options.buildTerrain = [&](Terrain& g) { StairsOptions o; o.down = down; end = addStairs(g, rise, run, o); };
      // Going down, it starts up top (from the ground, the landing is
      // out of the root probe).
      options.place = [down, rise](std::unique_ptr<Node>& model, Node*) {
        model->position.y = down ? rise * COUNT : 0;
      };
      World world = createWorld(options);
      StairRun r = climb(world, rise, 12);
      checkStairRun(r, world, end, COUNT, 0.02);
    }
  }
}

LOCO_TEST(ts_stairs_open_risers) {
  // Open risers: with the ground below and over the void (no ground
  // within reach under the stairs).
  for (bool down : {false, true}) {
    for (bool overVoid : {false, true}) {
      double rise = 0.17;
      double end = 0;
      WorldOptions options;
      options.buildTerrain = [&](Terrain& g) {
        StairsOptions o; o.down = down; o.gap = 0.04; o.overVoid = overVoid; end = addStairs(g, rise, 0.28, o);
      };
      options.place = [down, rise](std::unique_ptr<Node>& model, Node*) {
        model->position.y = down ? rise * COUNT : 0;
      };
      World world = createWorld(options);
      StairRun r = climb(world, rise, 12, true);
      LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001 && r.alternates);
      LOCO_CHECK(r.worstStance < 0.01);
      LOCO_CHECK(r.worstSwing < 0.005);
      LOCO_CHECK(world.human->locomotion.body.state.grounded);
      std::set<int> steps;
      for (int s : r.landings) {
        if (s > 0 && s < COUNT) steps.insert(s);
      }
      LOCO_CHECK((int)steps.size() == COUNT - 1);
      LOCO_CHECK(std::abs(world.human->position().y - end) < 0.02);
    }
  }
}

LOCO_TEST(ts_stairs_spiral) {
  for (SpiralOptions spiral :
       {SpiralOptions{1.4, 0.85, 22.5, 0.18, 12},
        SpiralOptions{1.4, 0.85, 22.5, 0.18, 12, false, true},
        SpiralOptions{5, 3.5, 6, 0.17, 10}}) {
    for (bool down : {false, true}) {
      SpiralOptions o = spiral;
      o.down = down;
      double end = 0;
      WorldOptions options;
      options.buildTerrain = [&](Terrain& g) { end = addSpiral(g, o); };
      options.place = [&](std::unique_ptr<Node>& model, Node*) {
        model->position.y = down ? o.rise * o.count : 0;
      };
      World world = createWorld(options);
      StairRun r = climb(world, o.rise, 11, false, steerAround(o));
      checkStairRun(r, world, end, o.count, 0.05);
    }
  }
}

LOCO_TEST(ts_stairs_riser_is_wall) {
  double rise = defaultConfig().maxStepUp + 0.05;
  WorldOptions options;
  options.buildTerrain = [&](Terrain& g) { addStairs(g, rise, 0.3); };
  World world = createWorld(options);
  StairRun r = climb(world, rise, 8);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(world.human->position().y < 0.01);
  LOCO_CHECK(r.worstStance < 0.01);
  LOCO_CHECK(r.worstSwing < 0.005);
  for (Side side : kSides) {
    Sole s = sole(world, side);
    LOCO_CHECK(s.tip.z > -START);
  }
}

LOCO_TEST(ts_stairs_ledge_routes) {
  // Click-to-move next to a 1 m drop (the diorama): several moveTos
  // against the edge, diagonally and along it. Before, the root
  // crossed the edge (the wall was seen late, or turning the profile
  // took it for steps) and the character went up or down the metre.
  struct Route {
    const char* name;
    std::vector<std::tuple<double, double, double>> clicks;  // t, x, z
  };
  std::vector<Route> routes = {
      {"clicks against the edge",
       {{0, 0, -2}, {3, 0.3, -3}, {4, -0.3, -2}, {5, 0.2, -2.3}, {6.5, 0.5, -4}}},
      {"diagonally, to one side and the other", {{0, 2, -4}, {3, -2, -4}, {5, 1, -3}}},
      {"along the edge and then toward it", {{0, 0, -1.6}, {2.5, 2.5, -1.8}, {5, -2.5, -1.7}, {8, 0, -3}}},
  };
  for (bool down : {false, true}) {
    for (const Route& route : routes) {
      double level = down ? 1 : 0;
      WorldOptions options;
      options.buildTerrain = [down](Terrain& g) {
        g.addBox(Vec3(0, 0.5, down ? -START + 4 : -START - 4), Vec3(6, 1, 8));
      };
      options.place = [level](std::unique_ptr<Node>& model, Node*) { model->position.y = level; };
      World world = createWorld(options);
      ProceduralHuman& human = *world.human;
      LocomotionController& loco = human.locomotion;
      double worstRoot = 0, worstFoot = 0, closest = std::numeric_limits<double>::infinity();
      double worstBrake = 0, speed = 0;
      auto target = [](double x, double z) { return Vec3(x, z < -START ? 1 : 0, z); };
      std::vector<Step> script;
      for (auto [t, x, z] : route.clicks) {
        script.push_back({t, [target, x, z](ProceduralHuman& h) {
                            MoveToOptions mo; mo.avoid = false; h.moveTo(target(x, z), mo);
                          }});
      }
      SimulateOptions opts;
      opts.onFrame = [&](double) {
        worstRoot = std::max(worstRoot, std::abs(human.position().y - level));
        closest = std::min(closest, human.position().z + START);
        worstBrake = std::max(worstBrake, speed - human.speed());
        speed = human.speed();
        for (Side side : kSides) {
          FootTarget& foot = loco.feet[sideIndex(side)];
          if (foot.phase == FootPhase::kSwing) continue;
          worstFoot = std::max(worstFoot, std::abs(foot.planted.y -
                                                   loco.planner.placement(side).ankleHeight - level));
          closest = std::min(closest, worldPos(human.rig.leg(side).toe).z + START);
        }
      };
      simulate(world, 10, script, opts);
      LOCO_CHECK(worstRoot < 0.01);
      LOCO_CHECK(worstFoot < 0.01);
      LOCO_CHECK(closest > 0);
      // Braking normally, less than 0.07 m/s per frame (deceleration
      // 2.5 m/s^2, up to x1.6 when pivoting).
      LOCO_CHECK(worstBrake < 0.1);
    }
  }
}

LOCO_TEST(ts_stairs_corner_routes) {
  // Next to the corner of the same block (x = 3): standing before the
  // edge, it is sent past the corner or along the edge. Before, the
  // wall was taken for longer than it is (and its normal came out
  // crooked): it did not start.
  struct Route {
    const char* name;
    std::vector<std::tuple<double, double, double>> clicks;
    bool arrives;
  };
  std::vector<Route> routes = {
      {"past the corner", {{0, 2.7, -1.7}, {4, 5, -3}}, true},
      {"along the edge, past the corner", {{0, 2.7, -1.7}, {4, 5, -1.6}}, true},
      {"toward the block, near the corner", {{0, 2.6, -1.6}, {4, 3.6, -5}}, false},
  };
  for (const Route& route : routes) {
    WorldOptions options;
    options.buildTerrain = [](Terrain& g) {
      g.addBox(Vec3(0, 0.5, -START - 4), Vec3(6, 1, 8));
    };
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    // How far inside the block (> 0: inside) a point is.
    auto inside = [](const Vec3& p) { return std::min(3 - p.x, -START - p.z); };
    double worstY = 0, deepest = -std::numeric_limits<double>::infinity();
    double worstBrake = 0, speed = 0;
    std::vector<Step> script;
    for (auto [t, x, z] : route.clicks) {
      script.push_back({t, [x, z](ProceduralHuman& h) {
                          MoveToOptions mo; mo.avoid = false; h.moveTo(Vec3(x, 0, z), mo);
                        }});
    }
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      worstY = std::max(worstY, std::abs(human.position().y));
      deepest = std::max(deepest, inside(human.position()));
      worstBrake = std::max(worstBrake, speed - human.speed());
      speed = human.speed();
      for (Side side : kSides) {
        if (loco.feet[sideIndex(side)].phase == FootPhase::kSwing) continue;
        worstY = std::max(worstY, std::abs(loco.feet[sideIndex(side)].planted.y -
                                           loco.planner.placement(side).ankleHeight));
        deepest = std::max(deepest, inside(worldPos(human.rig.leg(side).toe)));
      }
    };
    simulate(world, 12, script, opts);
    auto [lt, lx, lz] = route.clicks.back();
    double left = std::hypot(human.position().x - lx, human.position().z - lz);
    if (route.arrives) {
      LOCO_CHECK(left < 0.3);
    } else {
      LOCO_CHECK(left > 1);
    }
    LOCO_CHECK(worstY < 0.01);
    LOCO_CHECK(deepest < 0);
    LOCO_CHECK(worstBrake < 0.1);
  }
}

LOCO_TEST(ts_stairs_tall_blocks) {
  // Blocks taller than groundProbeHeight (1.5 m) over the ground next
  // to them: the ray looking for the ground starts inside them.
  // Before it did not see them and the character went inside (on the
  // 1.7 m platform of the Laboratory spiral). Now they are a wall: it
  // stops in front without going in, or goes round it with moveTo, or
  // climbs its stairs.
  for (auto [height, avoid] : {std::pair<double, bool>{1.7, false},
                               {3.0, false},
                               {3.0, true}}) {
    WorldOptions options;
    options.buildTerrain = [height](Terrain& g) {
      g.addBox(Vec3(0, height / 2, -START - 1.5), Vec3(3, height, 3));
    };
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    LocomotionController& loco = human.locomotion;
    auto inside = [](const Vec3& p) {
      return std::min({1.5 - std::abs(p.x), -START - p.z, p.z + START + 3});
    };
    double deepest = -std::numeric_limits<double>::infinity(), worstY = 0;
    Vec3 target(0, 0, -START - 4.5);
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      worstY = std::max(worstY, std::abs(human.position().y));
      deepest = std::max(deepest, inside(human.position()));
      for (Side side : kSides) {
        if (loco.feet[sideIndex(side)].phase == FootPhase::kSwing) continue;
        worstY = std::max(worstY, std::abs(loco.feet[sideIndex(side)].planted.y -
                                           loco.planner.placement(side).ankleHeight));
        deepest = std::max(deepest, inside(worldPos(human.rig.leg(side).toe)));
      }
    };
    simulate(world, 14, {{0, [target, avoid](ProceduralHuman& h) { MoveToOptions mo; mo.avoid = avoid; h.moveTo(target, mo); }}}, opts);
    LOCO_CHECK(deepest < 0);
    LOCO_CHECK(worstY < 0.01);
    double left = human.position().distanceTo(target);
    if (avoid) {
      LOCO_CHECK(left < 0.3);
    } else {
      LOCO_CHECK(human.speed() < 0.05 && human.position().z > -START);
    }
  }
}

LOCO_TEST(ts_stairs_deck_with_stairs) {
  // A 1.7 m deck with stairs: moveTo up from the ground, from the
  // side without stairs, climbs them.
  const double top = 1.7;
  WorldOptions options;
  options.buildTerrain = [top](Terrain& g) {
    g.addBox(Vec3(0, top / 2, -4.5), Vec3(3, top, 3));
    for (int k = 1; k < 10; ++k) {
      g.addBox(Vec3(1.5 + 0.28 * (10 - k - 0.5), 0.085 * k, -4.5), Vec3(0.28, 0.17 * k, 1.2));
    }
  };
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  bool inside = false, arrived = false;
  human.onArrive([&](const ArriveEvent&) { arrived = true; });
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    Vec3 p = human.position();
    // Inside its footprint and well below its top face (climbing the
    // last step, the root rises smoothed).
    if (std::abs(p.x) < 1.3 && p.z < -3.2 && p.z > -5.8 && p.y < top - 0.3) inside = true;
  };
  simulate(world, 20, {{0, [top](ProceduralHuman& h) { h.moveTo(Vec3(0, top, -4.5)); }}}, opts);
  LOCO_CHECK(!inside);
  LOCO_CHECK(arrived && std::abs(human.position().y - top) < 0.01);
}

LOCO_TEST(ts_stairs_platform_random_clicks) {
  // The Laboratory platform: 1.02 m, from x 3 to 6.5 and z -2 to 4,
  // with stairs on its +X face (z 1.9-3.3). Random routes (repeatable)
  // from above and below, with clicks at both levels, some double.
  const double top = 1.02;
  auto onTop = [](double x, double z) { return x > 3 && x < 6.5 && z > -2 && z < 4; };
  auto heightAt = [top](double x, double z) {
    if (x > 3 && x < 6.5 && z > -2 && z < 4) return top;
    if (x >= 6.5 && x < 6.5 + 5 * 0.28 && z > 1.9 && z < 3.3) return 0.17 * (5 - std::floor((x - 6.5) / 0.28));
    return 0.0;
  };
  for (bool avoid : {false, true}) {
    std::vector<std::string> problems;
    for (int i = 0; i < 24; ++i) {
      Mulberry32 rng{static_cast<uint32_t>(100 + i)};
      Vec3 start = i % 2 == 0 ? Vec3(3.3 + rng.next() * 2.9, top, -1.7 + rng.next() * 5.4)
                              : Vec3(1.5 + rng.next() * 1.2, 0, -1 + rng.next() * 4);
      std::vector<std::tuple<double, double, double>> clicks;
      double end = 0;
      for (int k = 0; k < 4; ++k) {
        double x = 1 + rng.next() * 7, z = -4 + rng.next() * 9;
        clicks.emplace_back(end, x, z);
        if (rng.next() < 0.6) clicks.emplace_back(end + 0.15 + rng.next() * 0.2, x, z);
        end += 1 + rng.next() * 2.5;
      }
      WorldOptions options;
      options.buildTerrain = [top](Terrain& g) {
        g.addBox(Vec3(4.75, top / 2, 1), Vec3(3.5, top, 6));
        for (int k = 1; k < 6; ++k) {
          g.addBox(Vec3(6.5 + 0.28 * (5 - k + 0.5), 0.085 * k, 2.6), Vec3(0.28, 0.17 * k, 1.4));
        }
      };
      options.place = [start](std::unique_ptr<Node>& model, Node*) { model->position.copy(start); };
      World world = createWorld(options);
      ProceduralHuman& human = *world.human;
      LocomotionController& loco = human.locomotion;
      bool wasTop = onTop(start.x, start.z);
      std::string crossed;
      double worstFoot = 0, worstOffset = 0;
      std::vector<Step> script;
      for (auto [t, x, z] : clicks) {
        script.push_back({t, [x, z, avoid](ProceduralHuman& h) {
                            MoveToOptions mo; mo.avoid = avoid; h.moveTo(Vec3(x, 0, z), mo);
                          }});
      }
      SimulateOptions opts;
      opts.onFrame = [&](double t) {
        Vec3 p = human.position();
        bool isTop = onTop(p.x, p.z);
        if (isTop != wasTop && crossed.empty() && !(p.x > 6.3 && p.z > 1.9 && p.z < 3.3)) {
          crossed = "t " + std::to_string(t);
        }
        wasTop = isTop;
        for (Side side : kSides) {
          FootTarget& foot = loco.feet[sideIndex(side)];
          if (foot.phase == FootPhase::kSwing) continue;
          double ground = foot.planted.y - loco.planner.placement(side).ankleHeight;
          worstFoot = std::max(worstFoot, std::abs(ground - heightAt(foot.planted.x, foot.planted.z)));
        }
        if (human.gaitMode() == GaitMode::kIdle) {
          Vec3 l = loco.feet[0].planted, r = loco.feet[1].planted;
          worstOffset = std::max(worstOffset, std::hypot(p.x - (l.x + r.x) / 2, p.z - (l.z + r.z) / 2));
        }
      };
      simulate(world, end + 3, script, opts);
      if (!crossed.empty()) problems.push_back(std::to_string(i) + ": crossed an edge (" + crossed + ")");
      if (worstFoot > 0.03) problems.push_back(std::to_string(i) + ": a planted foot off the ground under it");
      if (worstOffset > 0.12) problems.push_back(std::to_string(i) + ": standing, the root off between the feet");
    }
    LOCO_CHECK(problems.empty());
  }
}

LOCO_TEST(ts_stairs_drop_too_deep) {
  double drop = defaultConfig().maxStepDown + 0.05;
  WorldOptions options;
  options.buildTerrain = [drop](Terrain& g) { addBlock(g, drop, 3, -START); };
  World world = createWorld(options);
  StairRun r = climb(world, drop, 8);
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
  LOCO_CHECK(std::abs(world.human->position().y - drop) < 0.01);
  LOCO_CHECK(r.worstStance < 0.01);
  for (Side side : kSides) {
    Sole s = sole(world, side);
    LOCO_CHECK(s.tip.z > -START);
  }
}

LOCO_TEST(ts_stairs_pedestal_edge) {
  // Before, the last steps before stopping at the edge rose 31-35 cm
  // (maxExtraStepHeight): without changing level, the sample just
  // before planting asked for slack over the same ground it planted
  // on, with the arc almost at 0.
  for (double scale : {0.896, 1.0}) {
    WorldOptions options;
    options.modelScale = scale;
    options.buildTerrain = [](Terrain& g) {
      g.addBox(Vec3(4.75, 0.51, -6.3), Vec3(1.4, 1.02, 1.4));
    };
    options.place = [](std::unique_ptr<Node>& model, Node*) { model->position.set(4.7, 1.02, -5.8); };
    World world = createWorld(options);
    ProceduralHuman& human = *world.human;
    human.reset();
    LocomotionController& loco = human.locomotion;
    double highest = 0;
    int steps = 0;
    std::array<FootPhase, 2> prev = {loco.feet[0].phase, loco.feet[1].phase};
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      for (Side side : kSides) {
        FootTarget& f = loco.feet[sideIndex(side)];
        if (prev[sideIndex(side)] != FootPhase::kSwing && f.phase == FootPhase::kSwing) {
          highest = std::max(highest, f.swing.height);
          ++steps;
        }
      }
      prev = {loco.feet[0].phase, loco.feet[1].phase};
    };
    simulate(world, 5, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(0.6); }}}, opts);
    LOCO_CHECK(steps >= 2);
    LOCO_CHECK(highest < 0.1);
    LOCO_CHECK(human.position().y > 1);
    LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
  }
}
