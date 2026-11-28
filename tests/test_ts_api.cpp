// Port of tests/api.test.ts.
#include <cmath>
#include <vector>

#include "helpers/node_utils.h"
#include "helpers/sim.h"
#include "helpers/terrains.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

std::vector<Step> kRoute = {
    {0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
    {2, [](ProceduralHuman& h) { h.setTargetHeading(70 * kDeg); }},
    {4, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
    {5.5, [](ProceduralHuman& h) { h.jump(); }},
    {7.5, [](ProceduralHuman& h) { h.setTargetCrouch(1); }},
    {9, [](ProceduralHuman& h) { h.setTargetCrouch(0); h.moveTo(Vec3(-3, 0, -6)); }},
};

// Reference body points, in world coordinates.
std::vector<Vec3> bodyPoints(World& world) {
  HumanRig& r = world.human->rig;
  std::vector<Vec3> out;
  for (Node* o : {r.root, r.hips, r.left.foot, r.right.toe, r.head}) {
    Vec3 p;
    o->getWorldPosition(p);
    out.push_back(p);
  }
  return out;
}

int countLiftoffs(const Recorder& r, char side) {
  int n = 0;
  for (char c : r.liftoffs) {
    if (c == side) n++;
  }
  return n;
}
}  // namespace

LOCO_TEST(ts_api_footstep_events) {
  World world = createWorld();
  int stepsLeft = 0, stepsRight = 0;
  auto unsub = world.human->onFootstep([&](const FootstepEvent& e) {
    if (e.side == Side::kLeft) stepsLeft++;
    else stepsRight++;
  });
  Recorder r = simulate(world, 6, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                                    {4, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}});
  LOCO_CHECK(stepsLeft == countLiftoffs(r, 'L'));
  LOCO_CHECK(stepsRight == countLiftoffs(r, 'R'));
  (void)unsub;
}

LOCO_TEST(ts_api_unsubscribe) {
  World world = createWorld();
  int n = 0;
  std::function<void()> off = world.human->onFootstep([&](const FootstepEvent&) { n++; });
  simulate(world, 1.5, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  int before = n;
  off();
  simulate(world, 1.5, {}, withStart(1.5));
  LOCO_CHECK(before > 0);
  LOCO_CHECK(n == before);
}

LOCO_TEST(ts_api_two_humans_independent) {
  WorldOptions aOptions;
  aOptions.human.config.emplace_back("runSpeed", 4.0);
  World a = createWorld(aOptions);
  World b = createWorld();
  a.human->setConfig({{"walkSpeed", 0.6}});
  simulate(a, 4, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(4); }}});
  simulate(b, 4, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(4); }}});
  LOCO_CHECK(b.human->config.walkSpeed == 1.4);
  LOCO_CHECK(b.human->config.runSpeed == 5);
  LOCO_CHECK(std::abs(a.human->speed() - 4) < 1e-6);
  LOCO_CHECK(std::abs(b.human->speed() - 4) < 1e-6);
}

LOCO_TEST(ts_api_parent_group) {
  WorldOptions freeOpts;
  freeOpts.place = [](std::unique_ptr<Node>& m, Node* s) {
    m->position.set(1.5, 0, 2);
    setRotationY(m.get(), 30 * kDeg);
    m->scale.set(1.3, 1.3, 1.3);
    s->add(std::move(m));
  };
  World freeWorld = createWorld(freeOpts);
  auto group = std::make_unique<Node>();
  Node* groupRaw = group.get();
  WorldOptions nestedOpts;
  nestedOpts.place = [groupRaw, &group](std::unique_ptr<Node>& m, Node* s) {
    groupRaw->position.set(1.5, 0, 2);
    setRotationY(groupRaw, 30 * kDeg);
    groupRaw->scale.set(1.3, 1.3, 1.3);
    s->add(std::move(group));
    groupRaw->add(std::move(m));
  };
  World nestedWorld = createWorld(nestedOpts);
  double max = 0;
  for (int i = 0; i < 16 * 60; ++i) {
    double t = i / 60.0;
    for (const Step& step : kRoute) {
      if (std::abs(step.t - t) < 1e-9) {
        step.action(*freeWorld.human);
        step.action(*nestedWorld.human);
      }
    }
    freeWorld.human->update(1.0 / 60);
    nestedWorld.human->update(1.0 / 60);
    std::vector<Vec3> pa = bodyPoints(freeWorld);
    std::vector<Vec3> pb = bodyPoints(nestedWorld);
    for (size_t k = 0; k < pa.size(); ++k) max = std::max(max, pa[k].distanceTo(pb[k]));
  }
  LOCO_CHECK(max < 1e-9);
  LOCO_CHECK(std::abs(nestedWorld.human->bodyScale - 1.3) < 1e-6 * 1.3);  // relative: the .glb stores float32
}

LOCO_TEST(ts_api_frame_rate_independence) {
  // LCG (TS: seed 7, shared across modes). 64-bit: the product overflows int.
  long long seed = 7;
  auto random = [&]() { return (seed = (seed * 16807) % 2147483647) / 2147483647.0; };
  struct Mode {
    const char* name;
    std::function<double(double)> dt;
  };
  std::vector<Mode> modes = {
      {"60fps", [](double) { return 1.0 / 60; }},
      {"20fps", [](double) { return 1.0 / 20; }},
      {"irregular", [&](double) { return 1.0 / 144 + random() * (1.0 / 15 - 1.0 / 144); }},
      {"paron", [](double t) { return (t > 3 && t < 3.02) ? 1 : 1.0 / 60; }},
  };
  std::vector<Vec3> finals;
  for (const Mode& mode : modes) {
    WorldOptions options;
    options.terrain = TerrainKind::kBumpy;
    World world = createWorld(options);
    int arrived = -1;
    auto unsub = world.human->onArrive([&](const ArriveEvent&) { arrived = 1; });
    SimulateOptions opts;
    opts.dt = mode.dt;
    Recorder r = simulate(world, 18,
                           {{0, [](ProceduralHuman& h) { h.moveTo(Vec3(0.3, 0, -6.5), MoveToOptions{true, true}); }},
                            {2.2, [](ProceduralHuman& h) { h.jump(); }},
                            {4.5, [](ProceduralHuman& h) { h.moveTo(Vec3(-0.4, 0, -1)); }}},
                           opts);
    LOCO_CHECK(r.finiteOK);
    LOCO_CHECK(r.slip < 1e-6);
    LOCO_CHECK(r.stanceIK < 0.001);
    LOCO_CHECK(arrived == 1);
    finals.push_back(world.human->position());
    (void)unsub;
  }
  for (size_t i = 0; i < finals.size(); ++i) {
    LOCO_CHECK(horizontalDistance(finals[i], finals[0]) < 0.05);
  }
}

LOCO_TEST(ts_api_teleport_reset) {
  WorldOptions options;
  options.terrain = TerrainKind::kSlopeSide;
  World world = createWorld(options);
  simulate(world, 2, {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }}});
  world.model->position.set(2, 5, -3);
  world.human->reset();
  LOCO_CHECK(horizontalDistance(world.human->position(), Vec3(2, 0, -3)) < 1e-9);
  LOCO_CHECK(world.human->position().y < 1);  // did go down to the ground
  LOCO_CHECK(world.human->gaitMode() == GaitMode::kIdle);
  Recorder r = simulate(world, 1, {}, withStart(2));
  LOCO_CHECK(r.liftoffs.empty());
  LOCO_CHECK(r.stanceIK < 0.001);
}
