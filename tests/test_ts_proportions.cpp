// Port of tests/proportions.test.ts.
#include <algorithm>
#include <cmath>
#include <vector>

#include "helpers/proportions.h"
#include "helpers/sim.h"
#include "helpers/skeleton_loader.h"
#include "loco/rig/presets/mixamo.h"
#include "loco/rig/rig_mapper.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

// Hip jerks (m/frame^2). Walking, the test model's on this route (which
// includes starting up and turning) is ~6.3. Running (including the
// transition from walking), ~18 in all variants (before smoothing the
// liftoff and the landing, 21-31 depending on the variant). The limits
// are set so it does not get worse.
const double kWalkJerk = 0.007;
const double kRunJerk = 0.025;

// Knee flexion (degrees).
double kneeBend(ProceduralHuman& human, Side side) {
  Vec3 hip, knee, ankle;
  human.rig.leg(side).thigh->getWorldPosition(hip);
  human.rig.leg(side).shin->getWorldPosition(knee);
  human.rig.leg(side).foot->getWorldPosition(ankle);
  return 180 - (hip - knee).angleTo(ankle - knee) * 180 / M_PI;
}

struct Measures {
  double thigh, shin, torso, hips, arm, foot, ankleY;
};

Proportions single(std::optional<double> Proportions::*field, double v) {
  Proportions p;
  p.*field = v;
  return p;
}

Measures measure(const Proportions& p) {
  std::unique_ptr<Node> model = loadSkeleton();
  reshape(model.get(), p);
  model->updateWorldMatrix(true, true);
  RigMappingResult mapped = mapHumanRig(model.get(), mixamoMapping);
  HumanRig& rig = *mapped.rig;
  auto pos = [](Node* o) {
    Vec3 v;
    o->getWorldPosition(v);
    return v;
  };
  const LegBones& L = rig.left;
  const ArmBones& arm = *rig.leftArm;
  return {pos(L.thigh).distanceTo(pos(L.shin)), pos(L.shin).distanceTo(pos(L.foot)),
          pos(rig.hips).distanceTo(pos(rig.neck)), pos(rig.left.thigh).distanceTo(pos(rig.right.thigh)),
          pos(arm.upperArm).distanceTo(pos(arm.hand)),
          std::hypot(pos(L.toe).x - pos(L.foot).x, pos(L.toe).z - pos(L.foot).z),
          (pos(L.foot).y + pos(rig.right.foot).y) / 2};
}
}  // namespace

LOCO_TEST(ts_proportions_generator) {
  Measures base = measure(Proportions{});
  auto ratio = [&](const Proportions& p, double Measures::*key) { return measure(p).*key / base.*key; };
  auto near = [&](double a, double b) { LOCO_CHECK(std::abs(a - b) < 0.02); };
  near(ratio(single(&Proportions::legs, 1.2), &Measures::thigh), 1.2);
  near(ratio(single(&Proportions::legs, 1.2), &Measures::shin), 1.2);
  near(ratio(single(&Proportions::thigh, 0.87), &Measures::thigh), 0.87);
  near(ratio(single(&Proportions::thigh, 0.87), &Measures::shin), 1);
  // The torso measured goes from the hips to the neck: it includes the
  // (fixed) stretch up to the first vertebra.
  LOCO_CHECK(ratio(single(&Proportions::torso, 1.25), &Measures::torso) > 1.2);
  near(ratio(single(&Proportions::hips, 1.5), &Measures::hips), 1.5);
  // From the shoulder to the wrist, in a straight line (elbow almost
  // straight at rest).
  LOCO_CHECK(std::abs(ratio(single(&Proportions::arms, 1.2), &Measures::arm) - 1.2) < 0.03);
  near(ratio(single(&Proportions::feet, 1.25), &Measures::foot), 1.25);
  for (const ProportionVariant& v : kProportionVariants) {
    double dy = measure(v.proportions).ankleY - base.ankleY;
    LOCO_CHECK(std::abs(dy) < 1e-6);
  }
}

LOCO_TEST(ts_proportions_route) {
  for (const ProportionVariant& v : kProportionVariants) {
    WorldOptions options;
    options.prepare = [p = v.proportions](Node* m) { reshape(m, p); };
    World world = createWorld(options);
    ProceduralHuman& h = *world.human;
    // Standing, the knee keeps `standKneeBend`, or the flexion of the rest
    // pose if the model has it more bent (it never straightens beyond its
    // rest).
    double rest = (kneeBend(h, Side::kLeft) + kneeBend(h, Side::kRight)) / 2;
    simulate(world, 2, {});
    double standing = (kneeBend(h, Side::kLeft) + kneeBend(h, Side::kRight)) / 2;
    double expectedKnee = std::max(h.config.standKneeBend, rest);

    Recorder walk = simulate(world, 6, {{2, [](ProceduralHuman& x) { x.setTargetSpeed(1); }}}, withStart(2));
    Recorder walkSteady = simulate(world, 3, {}, withStart(8));
    Recorder turn = simulate(world, 4, {{11, [](ProceduralHuman& x) { x.setTargetHeading(90 * kDeg); }}}, withStart(11));
    Recorder run = simulate(world, 5, {{15, [](ProceduralHuman& x) { x.setTargetSpeed(3); }}}, withStart(15));
    Recorder runSteady = simulate(world, 3, {}, withStart(20));
    Recorder crouch = simulate(world, 5, {{23, [](ProceduralHuman& x) { x.setTargetSpeed(0.6); x.setTargetCrouch(1); }}}, withStart(23));
    Recorder stop = simulate(world, 4, {{28, [](ProceduralHuman& x) { x.setTargetCrouch(0); x.setTargetSpeed(0); }}}, withStart(28));
    Recorder jump = simulate(world, 3, {{32, [](ProceduralHuman& x) { x.jump(); }}}, withStart(32));
    bool arrived = false;
    auto unsub = h.onArrive([&](const ArriveEvent&) { arrived = true; });
    Recorder move = simulate(world, 12,
                              {{35, [](ProceduralHuman& x) { x.moveTo(Vec3(x.position().x - 3, 0, x.position().z + 4)); }}},
                              withStart(35));
    const Recorder* all[] = {&walk, &walkSteady, &turn, &run, &runSteady, &crouch, &stop, &jump, &move};

    for (const Recorder* r : all) {
      LOCO_CHECK(r->finiteOK);
      LOCO_CHECK(r->alternates());
    }
    double maxSlip = 0, maxIK = 0, minToe = std::numeric_limits<double>::infinity();
    for (const Recorder* r : all) {
      maxSlip = std::max(maxSlip, r->slip);
      maxIK = std::max(maxIK, r->stanceIK);
      minToe = std::min(minToe, r->toeClearance);
    }
    LOCO_CHECK(maxSlip < 1e-6);
    LOCO_CHECK(maxIK < 0.001);
    LOCO_CHECK(minToe > -0.005);
    LOCO_CHECK(std::abs(standing - expectedKnee) < 2);
    LOCO_CHECK(walkSteady.hipDrop > -0.1);
    LOCO_CHECK(runSteady.hipDrop > -0.2);
    double walkJerk = std::max({walk.hipJerk, walkSteady.hipJerk, turn.hipJerk});
    LOCO_CHECK(walkJerk < kWalkJerk);
    double runJerk = std::max(run.hipJerk, runSteady.hipJerk);
    LOCO_CHECK(runJerk < kRunJerk);
    LOCO_CHECK(arrived && h.gaitMode() == GaitMode::kIdle);
    (void)unsub;
  }
}
