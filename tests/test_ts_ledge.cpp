// Port of tests/ledge.test.ts.
//
// The wall/ledge geometry is Terrain boxes (the TS boxes are THREE
// meshes; the C++ mesh ground is built from the same boxes). The
// irregular-wall `wallAt` scan uses Terrain::castDown (the mesh
// detector), the C++ counterpart of the TS RaycastGroundDetector scan.
// `locomotion.ledgeHipBack` / `ledgeLean` exist in C++ too
// (locomotion_controller.h) but are only used by the TS trace helper,
// not by any assertion.
#include <algorithm>
#include <cmath>
#include <functional>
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

const double HEIGHT = 2;  // the ledge is 2 m above the ground
// The ledge runs along -Z, from x = WALL_X - width (the edge) to
// x = WALL_X (the wall, on the right).
const double WALL_X = 0.2;
const double LEDGE_WIDTH = 0.35;

struct LedgeOptions {
  double width = LEDGE_WIDTH;          // ledge width (m)
  double wall = 2.5;                   // wall height above the ledge (m)
  bool noDrop = false;                 // no drop on the other side: a wide floor at ledge height (a corridor by a wall)
  bool stairs = false;                 // a staircase from each platform down to the ground (outside: +Z the first, -Z the second)
  std::function<void(Terrain&)> extra;  // add things to the terrain (bumps in the wall...)
  double turn = 0;                     // the character's turn at creation (rad, as the heading: + to the left; 0 = facing -Z)
};

// Platform (z 1.5 to -1), ledge (z -1 to -7) and another platform
// (z -7 to -10), 2 m above the ground, with a wall on its right
// (x > WALL_X). The character, facing -Z, stands at (x, z).
World ledgeWorld(double x = 0, double z = 0, const LedgeOptions& options = LedgeOptions()) {
  WorldOptions wo;
  wo.buildTerrain = [options](Terrain& g) {
    g.addBox(Vec3(WALL_X - 0.85, HEIGHT / 2, 0.25), Vec3(1.7, HEIGHT, 2.5));
    if (options.noDrop) {
      g.addBox(Vec3(WALL_X - 0.85, HEIGHT / 2, -4), Vec3(1.7, HEIGHT, 6));
    } else {
      g.addBox(Vec3(WALL_X - options.width / 2, HEIGHT / 2, -4), Vec3(options.width, HEIGHT, 6));
    }
    g.addBox(Vec3(WALL_X - 0.85, HEIGHT / 2, -8.5), Vec3(1.7, HEIGHT, 3));
    g.addBox(Vec3(WALL_X + 0.5, (HEIGHT + options.wall) / 2, -4.25), Vec3(1, HEIGHT + options.wall, 11.5));
    if (options.stairs) {
      const int steps = 12;
      for (int k = 1; k < steps; k++) {
        double out = 0.28 * (steps - k - 0.5);
        g.addBox(Vec3(-0.6, (HEIGHT * k) / steps / 2, 1.5 + out), Vec3(1, (HEIGHT * k) / steps, 0.28));
        g.addBox(Vec3(-0.6, (HEIGHT * k) / steps / 2, -10 - out), Vec3(1, (HEIGHT * k) / steps, 0.28));
      }
    }
    if (options.extra) options.extra(g);
  };
  wo.place = [options](std::unique_ptr<Node>& model, Node*) { rotateY(model.get(), options.turn); };
  World world = createWorld(wo);
  world.model->position.set(x, HEIGHT, z);
  world.model->updateWorldMatrix(true, true);
  world.human->reset();
  return world;
}

Vec3 ankle(World& world, Side side) {
  Vec3 out;
  world.human->rig.leg(side).foot->getWorldPosition(out);
  return out;
}

Vec3 hipsPos(World& world) {
  Vec3 out;
  world.human->rig.hips->getWorldPosition(out);
  return out;
}

// Which way the body faces (world yaw, rad, from +Z).
double facingYaw(World& world) {
  Vec3 f = world.human->locomotion.body.state.forward;
  return std::atan2(f.x, f.z);
}

double angleTo(double a, double b) { return std::abs(std::atan2(std::sin(a - b), std::cos(a - b))); }

// Back to the wall (which is at +X): facing -X.
const double AWAY_FROM_WALL = -M_PI / 2;
}  // namespace

LOCO_TEST(ts_ledge_along_35cm) {
  World world = ledgeWorld();
  ProceduralHuman& human = *world.human;
  LocomotionController& loco = human.locomotion;
  double minLedge = 1, maxSpeed = 0, maxTurn = 0;
  double minHips = std::numeric_limits<double>::infinity(), maxHips = -std::numeric_limits<double>::infinity();
  double minApart = std::numeric_limits<double>::infinity(), maxApart = 0;
  double minFoot = std::numeric_limits<double>::infinity(), maxFoot = -std::numeric_limits<double>::infinity();
  double afterLedge = 0, afterTurn = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    double z = human.position().z;
    if (z < -2 && z > -6) {
      minLedge = std::min(minLedge, human.ledge());
      maxSpeed = std::max(maxSpeed, human.speed());
      maxTurn = std::max(maxTurn, angleTo(facingYaw(world), AWAY_FROM_WALL));
      double x = hipsPos(world).x;
      minHips = std::min(minHips, WALL_X - x);
      maxHips = std::max(maxHips, WALL_X - x);
      // The front foot (the right one, toward -Z) is always ahead:
      // the other comes up to it without crossing it.
      double apart = ankle(world, Side::kLeft).z - ankle(world, Side::kRight).z;
      minApart = std::min(minApart, apart);
      if (human.footPhase(Side::kLeft) != FootPhase::kSwing && human.footPhase(Side::kRight) != FootPhase::kSwing) {
        maxApart = std::max(maxApart, apart);
      }
      for (Side side : kSides) {
        if (human.footPhase(side) == FootPhase::kSwing) continue;
        minFoot = std::min(minFoot, WALL_X - loco.feet[sideIndex(side)].planted.x);
        maxFoot = std::max(maxFoot, WALL_X - loco.feet[sideIndex(side)].planted.x);
      }
    }
    if (z < -8.5) {
      afterLedge = std::max(afterLedge, human.ledge());
      afterTurn = std::max(afterTurn, angleTo(facingYaw(world), M_PI));
    }
  };
  Recorder& r = simulate(world, 23, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  LOCO_CHECK(minLedge > 0.99);
  LOCO_CHECK(maxSpeed <= human.effectiveConfig.ledgeMaxSpeed + 1e-6);
  LOCO_CHECK(maxTurn < 1 * kDeg);
  // The hips, at what the buttocks stick out from the wall (14% of
  // their height without a mesh: ~13 cm).
  LOCO_CHECK(minHips > 0.11 && maxHips < 0.15);
  LOCO_CHECK(minApart > 0.1);
  LOCO_CHECK(maxApart > 0.3 && maxApart < 0.5);
  // Ankle: the heel does not touch the wall and the toe does not pass
  // the edge.
  LOCO_CHECK(minFoot > 0.08 && maxFoot < LEDGE_WIDTH - 0.17);
  LOCO_CHECK(r.slip < 1e-6 && r.stanceIK < 0.001 && r.alternates());
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(human.position().z < -9);
  LOCO_CHECK(afterLedge == 0 && afterTurn < 3 * kDeg);
}

LOCO_TEST(ts_ledge_palms_on_wall) {
  World world = ledgeWorld();
  ProceduralHuman& human = *world.human;
  int frames = 0;
  double worst = 0, minWeight = 1, fingersUp = -std::numeric_limits<double>::infinity();
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    // Settled: on entering it brakes and, once slow, turns its back;
    // the back (and with it the hands) is still approaching the wall.
    if (human.ledge() < 0.999 || ++frames < 120) return;
    for (Side side : kSides) {
      const ArmBones& arm = side == Side::kLeft ? *human.rig.leftArm : *human.rig.rightArm;
      Vec3 wrist, knuckle;
      arm.hand->getWorldPosition(wrist);
      Node* knuckleBone = arm.hand;
      if (arm.fingers.has_value() && !arm.fingers->fingers[(int)FingerName::kMiddle].empty()) {
        knuckleBone = arm.fingers->fingers[(int)FingerName::kMiddle][0];
      }
      knuckleBone->getWorldPosition(knuckle);
      // Wrist and knuckles, at most 3 cm from the wall (the thickness
      // of the hand): the palm, flat on it.
      worst = std::max({worst, WALL_X - wrist.x, WALL_X - knuckle.x});
      minWeight = std::min(minWeight, human.locomotion.touch.weight(side));
      fingersUp = std::max(fingersUp, knuckle.y - wrist.y);
    }
  };
  simulate(world, 9, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  LOCO_CHECK(frames > 180);
  LOCO_CHECK(minWeight > 0.999);
  LOCO_CHECK(worst < 0.03);
  LOCO_CHECK(fingersUp < 0);
}

LOCO_TEST(ts_ledge_irregular_wall) {
  // Bumps of 4 to 8 cm in the wall, at different heights, 40 cm long.
  std::vector<std::tuple<double, double, double, double>> bumps = {
      {0.7, 0.4, 0.06, -2.4}, {1.2, 0.5, 0.08, -3.3}, {0.3, 1.5, 0.04, -4.2}, {0.9, 0.3, 0.05, -5.0}};
  LedgeOptions options;
  options.extra = [bumps](Terrain& g) {
    for (auto [y, h, d, z] : bumps) {
      g.addBox(Vec3(WALL_X - d / 2 + 0.005, HEIGHT + y + h / 2, z), Vec3(d + 0.01, h, 0.4));
    }
  };
  World world = ledgeWorld(0, 0, options);
  ProceduralHuman& human = *world.human;
  // What sticks out most of the wall between `bottom` and `top`
  // (above the ledge) at `z` (m, world x).
  auto wallAt = [&](double z, double bottom, double top) {
    GroundHit hit;
    for (double x = WALL_X - 0.1; x <= WALL_X; x += 0.002) {
      if (world.terrain->castDown(Vec3(x, HEIGHT + top, z), top - bottom, hit) && hit.point.y >= HEIGHT + bottom) {
        return x;
      }
    }
    return WALL_X;
  };
  double maxTurn = 0;
  double minGap = std::numeric_limits<double>::infinity(), sumGap = 0;
  int count = 0, settled = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    double z = human.position().z;
    if (z > -2 || z < -6) return;
    maxTurn = std::max(maxTurn, angleTo(facingYaw(world), AWAY_FROM_WALL));
    // Settled, a second on the ledge: on entering it brakes and, once
    // slow, turns its back, and the back is still approaching the wall.
    if (human.ledge() < 0.999 || ++settled < 60) return;
    // The hips, at what the buttocks stick out from what sticks out
    // most of the wall at their height, across the width of the back.
    Vec3 h = hipsPos(world);
    double wall = -std::numeric_limits<double>::infinity();
    for (double dz = -0.14; dz <= 0.141; dz += 0.02) wall = std::max(wall, wallAt(h.z + dz, 0.7, 1.0));
    double gap = wall - h.x;
    minGap = std::min(minGap, gap);
    sumGap += gap;
    ++count;
  };
  simulate(world, 21, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
  LOCO_CHECK(maxTurn < 1 * kDeg);
  // It does not go into the wall and, on average, touches it (leaving
  // a bump it comes back to it in a fraction of a second).
  double meanGap = sumGap / count;
  LOCO_CHECK(minGap > 0.09 && meanGap < 0.15);
  LOCO_CHECK(human.position().z < -7);
}

LOCO_TEST(ts_ledge_reverse_heading) {
  World world = ledgeWorld();
  ProceduralHuman& human = *world.human;
  double maxTurn = 0, stillZ = 0, stoppedZ = 0, moved = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double t) {
    if (t > 4) maxTurn = std::max(maxTurn, angleTo(facingYaw(world), AWAY_FROM_WALL));
    if (t > 14.1) moved = std::max(moved, std::abs(human.position().z - stoppedZ));
  };
  simulate(world, 16,
           {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
            {8, [](ProceduralHuman& h) { h.setTargetHeading(M_PI); }},
            {13, [&stillZ](ProceduralHuman& h) {
               stillZ = h.position().z;
               h.setTargetHeading(-M_PI / 2);
             }},
            {14, [&stoppedZ](ProceduralHuman& h) { stoppedZ = h.position().z; }}},
           opts);
  LOCO_CHECK(maxTurn < 1 * kDeg);
  // At t = 8 it was around z = -3.4; coming back 5 s at 0.35 m/s
  // (with the braking), toward z ≈ -2.
  LOCO_CHECK(stillZ > -2.6 && stillZ < -1.5);
  // Ordered toward the wall, it brakes (what it takes to stop from
  // 0.35 m/s) and moves no more.
  LOCO_CHECK(std::abs(stoppedZ - stillZ) < 0.1 && moved < 0.005);
  LOCO_CHECK(human.ledge() > 0.99);
}

LOCO_TEST(ts_ledge_moveto_onto_ledge) {
  for (auto [x, z] : {std::pair<double, double>{WALL_X - 1, 0.6},
                      {WALL_X - 0.6, 0.2},
                      {WALL_X - 0.3, 0.8}}) {
    // It came in diagonally toward the wall, or far from it, and at
    // walking speed: the foot on the void side fell beyond the edge
    // and, brought back to the ledge, crossed the other; turning, the
    // body stuck to the wall and a foot went into it.
    World world = ledgeWorld(x, z);
    ProceduralHuman& human = *world.human;
    double inWall = -std::numeric_limits<double>::infinity(), crossed = 0;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      for (Side side : kSides) {
        const LegBones& leg = human.rig.leg(side);
        for (Node* bone : {leg.foot, leg.toe ? leg.toe : leg.foot}) {
          Vec3 p;
          bone->getWorldPosition(p);
          inWall = std::max(inWall, p.x - WALL_X);
        }
      }
      Vec3 f = human.locomotion.body.state.forward;
      Vec3 right = f.cross(Vec3(0, 1, 0));
      Vec3 d = ankle(world, Side::kRight) - ankle(world, Side::kLeft);
      crossed = std::max(crossed, -d.dot(right));
    };
    simulate(world, 16, {{0, [](ProceduralHuman& h) { h.moveTo(Vec3(WALL_X - 0.17, HEIGHT, -4)); }}}, opts);
    // The ankle and toe joints, at most 1 cm beyond the wall plane.
    LOCO_CHECK(inWall < 0.01);
    LOCO_CHECK(crossed < 0.1);
    LOCO_CHECK(human.position().z < -3.8);
  }
}

LOCO_TEST(ts_ledge_diagonal_target_at_end) {
  // At the end of the ledge, the target was more than 70° from it
  // (toward "the void", but the platform is already there) and it
  // stayed still forever.
  World world = ledgeWorld();
  ProceduralHuman& human = *world.human;
  simulate(world, 26, {{0, [](ProceduralHuman& h) { h.moveTo(Vec3(WALL_X - 0.17, HEIGHT, -6.75)); }}});
  LOCO_CHECK(human.position().z < -6.4);
  Vec3 target(WALL_X - 0.9, HEIGHT, -7.35);
  bool arrived = false;
  human.onArrive([&](const ArriveEvent&) { arrived = true; });
  SimulateOptions opts = withStart(26);
  simulate(world, 8, {{0, [target](ProceduralHuman& h) { h.moveTo(target); }}}, opts);
  LOCO_CHECK(arrived);
  LOCO_CHECK(human.ledge() < 0.01);
}

LOCO_TEST(ts_ledge_sidesteps_without_turning) {
  // Facing -X (back to the wall): heading +90° = toward +Z.
  LedgeOptions options;
  options.turn = M_PI / 2;
  World world = ledgeWorld(0.05, -4, options);
  ProceduralHuman& human = *world.human;
  double maxTurn = 0;
  SimulateOptions opts;
  opts.onFrame = [&](double) {
    maxTurn = std::max(maxTurn, angleTo(facingYaw(world), AWAY_FROM_WALL));
  };
  simulate(world, 6,
           {{2, [](ProceduralHuman& h) {
               h.setTargetHeading(M_PI / 2);
               h.setTargetSpeed(0.3);
             }}},
           opts);
  LOCO_CHECK(human.ledge() > 0.99);
  LOCO_CHECK(maxTurn < 3 * kDeg);
  LOCO_CHECK(human.position().z > -3.2);
}

LOCO_TEST(ts_ledge_moveto_other_platform) {
  for (bool stairs : {false, true}) {
    LedgeOptions options;
    options.stairs = stairs;
    World world = ledgeWorld(-0.6, 0.5, options);
    ProceduralHuman& human = *world.human;
    Vec3 target(-0.5, HEIGHT, -8.5);
    double maxLedge = 0;
    bool arrived = false;
    human.onArrive([&](const ArriveEvent&) { arrived = true; });
    // Leaving the ledge, what separates the feet each time one lands
    // (regression: a 1-1.2 m step).
    std::array<bool, 2> inAir = {false, false};
    double exitStep = 0;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      maxLedge = std::max(maxLedge, human.ledge());
      for (Side side : kSides) {
        bool air = human.footPhase(side) == FootPhase::kSwing;
        if (inAir[sideIndex(side)] && !air && maxLedge > 0.99 && human.ledge() < 1) {
          exitStep = std::max(exitStep, ankle(world, Side::kLeft).distanceTo(ankle(world, Side::kRight)));
        }
        inAir[sideIndex(side)] = air;
      }
    };
    simulate(world, 30, {{0, [target](ProceduralHuman& h) { h.moveTo(target); }}}, opts);
    LOCO_CHECK(maxLedge > 0.99);
    LOCO_CHECK(exitStep < 0.8);
    LOCO_CHECK(arrived);
    LOCO_CHECK(human.position().distanceTo(target) < 0.3);
  }
}

LOCO_TEST(ts_ledge_no_ledge_variants) {
  struct Variant {
    std::string name;
    LedgeOptions options;
    bool zeroWidthConfig = false;
  };
  std::vector<Variant> variants;
  variants.push_back({"ledgeWidth 0", LedgeOptions(), true});
  LedgeOptions noDrop;
  noDrop.noDrop = true;
  variants.push_back({"corridor by a wall, no drop", noDrop});
  LedgeOptions parapet;
  parapet.wall = 0.6;
  variants.push_back({"low wall (a 60 cm parapet)", parapet});
  LedgeOptions wide;
  wide.width = 0.6;
  variants.push_back({"a ledge wider than ledgeWidth", wide});
  for (const Variant& v : variants) {
    World world = ledgeWorld(0, 0, v.options);
    ProceduralHuman& human = *world.human;
    if (v.zeroWidthConfig) human.setConfig({{"ledgeWidth", 0.0}});
    double maxLedge = 0, maxTurn = 0;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      maxLedge = std::max(maxLedge, human.ledge());
      maxTurn = std::max(maxTurn, angleTo(facingYaw(world), M_PI));
    };
    simulate(world, 8, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}}, opts);
    LOCO_CHECK(maxLedge == 0);
    LOCO_CHECK(maxTurn < 5 * kDeg);
    LOCO_CHECK(human.position().z < -5);
  }
}
