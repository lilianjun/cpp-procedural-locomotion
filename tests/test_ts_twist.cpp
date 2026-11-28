// Port of tests/twist.test.ts.
//
// Three of the five TS tests (forearm gets half the hand twist,
// proximal undoes half its own twist, pure flexion moves no twist
// bone) are already covered by tests/test_body.cpp
// (twist_forearm_gets_half_hand_twist,
// twist_proximal_undoes_half_own_twist,
// twist_pure_flexion_moves_no_twist_bone); this file ports the two
// remaining ones (walking with twists, twist mapping warnings).
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "helpers/node_utils.h"
#include "helpers/sim.h"
#include "helpers/skeleton_loader.h"
#include "loco/rig/presets/mixamo.h"
#include "loco/rig/rig_mapper.h"
#include "test_harness.h"

namespace {
using namespace loco;
using namespace loco::test;

const double kDeg = M_PI / 180;

// Adds a twist bone as a child of `segmentName`, halfway along the
// segment and with an arbitrary rest orientation. The controller must
// not assume the twist is aligned with the segment.
void addTwist(Node* model, const std::string& segmentName, const std::string& childName,
              const std::string& name, double at) {
  Node* segment = findNodeByName(model, segmentName);
  Node* child = findNodeByName(model, childName);
  auto twist = std::make_unique<Node>(name);
  twist->isBone = true;  // the mapper only indexes bones
  twist->position.copy(child->position).multiplyScalar(at);
  // Euler (0.3, -0.7, 1.1), XYZ order: q = qx * qy * qz.
  Quat qx, qy, qz;
  qx.setFromAxisAngle(Vec3(1, 0, 0), 0.3);
  qy.setFromAxisAngle(Vec3(0, 1, 0), -0.7);
  qz.setFromAxisAngle(Vec3(0, 0, 1), 1.1);
  qx.multiply(qy).multiply(qz);
  twist->quaternion.copy(qx);
  segment->add(std::move(twist));
}

// The test Mixamo model with twist bones on the left arm and leg.
void withTwists(Node* model) {
  addTwist(model, "mixamorigLeftArm", "mixamorigLeftForeArm", "upperArmTwistL", 0);
  addTwist(model, "mixamorigLeftForeArm", "mixamorigLeftHand", "forearmTwistL", 0.5);
  addTwist(model, "mixamorigLeftUpLeg", "mixamorigLeftLeg", "thighTwistL", 0);
  addTwist(model, "mixamorigLeftLeg", "mixamorigLeftFoot", "shinTwistL", 0.5);
  model->updateWorldMatrix(true, true);
}

HumanRigMapping twistMapping() {
  HumanRigMapping m = mixamoMapping;
  m.left.thighTwist = "thighTwistL";
  m.left.shinTwist = "shinTwistL";
  m.leftArm->upperArmTwist = "upperArmTwistL";
  m.leftArm->forearmTwist = "forearmTwistL";
  return m;
}

}  // namespace

LOCO_TEST(ts_twist_walking_changes_nothing_else) {
  struct Run {
    std::vector<Vec3> positions;
    double maxTwist = 0;
  };
  auto run = [](bool twists) {
    WorldOptions options;
    if (twists) {
      options.prepare = withTwists;
      options.mapping = twistMapping();
    }
    World world = createWorld(options);
    Run out;
    SimulateOptions opts;
    opts.onFrame = [&](double) {
      if (!twists) return;
      Node* t = world.human->rig.left.shinTwist;
      out.maxTwist = std::max(out.maxTwist, t->quaternion.angleTo(Quat()));
    };
    simulate(world, 3, {{0, [](ProceduralHuman& h) {
                           h.setTargetSpeed(1.2);
                           h.setTargetHeading(1.5);
                         }}},
             opts);
    HumanRig& rig = world.human->rig;
    std::vector<Node*> bones = {rig.left.foot, rig.right.foot, rig.leftArm->hand, rig.head};
    for (Node* b : bones) {
      Vec3 p;
      b->getWorldPosition(p);
      out.positions.push_back(p);
    }
    return out;
  };
  Run plain = run(false);
  Run twisted = run(true);
  for (size_t i = 0; i < plain.positions.size(); ++i) {
    LOCO_CHECK(plain.positions[i].distanceTo(twisted.positions[i]) < 1e-9);
  }
  LOCO_CHECK(std::isfinite(twisted.maxTwist));
}

LOCO_TEST(ts_twist_mapping_warnings) {
  auto model = loadSkeleton();
  RigMappingResult r = mapHumanRig(model.get(), twistMapping());
  // No twist bones in the model: no twist warning, and no twist rig.
  int twistWarnings = 0;
  for (const std::string& w : r.warnings) {
    std::string lower = w;
    for (char& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (lower.find("twist bone") != std::string::npos) ++twistWarnings;
  }
  LOCO_CHECK(twistWarnings == 0);
  LOCO_CHECK(r.rig.has_value());
  LOCO_CHECK(r.rig.value().left.thighTwist == nullptr);

  auto model2 = loadSkeleton();
  addTwist(model2.get(), "mixamorigLeftUpLeg", "mixamorigLeftLeg", "thighTwistL", 0);
  addTwist(model2.get(), "mixamorigLeftFoot", "mixamorigLeftToeBase", "shinTwistL", 0.5);  // wrong parent
  HumanRigMapping m = mixamoMapping;
  m.left = twistMapping().left;
  RigMappingResult mapped = mapHumanRig(model2.get(), m);
  LOCO_CHECK(mapped.rig.has_value());
  LOCO_CHECK(mapped.rig.value().left.thighTwist != nullptr);
  LOCO_CHECK(mapped.rig.value().left.shinTwist == nullptr);
  bool found = false;
  for (const std::string& w : mapped.warnings) {
    if (w.find("shinTwistL") != std::string::npos && w.find("direct child") != std::string::npos) found = true;
  }
  LOCO_CHECK(found);
}
