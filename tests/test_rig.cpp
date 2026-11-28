// Port of tests/rig.test.ts and the checkModel assertions of
// tests/checkModel.test.ts from three-procedural-locomotion (MIT).
//
// The GLTFLoader comparison in rig.test.ts has no C++ counterpart (there is
// no .glb loader here); it is replaced by a loader-structure test that pins
// the generated skeleton data (node/bone counts, names, the Armature 0.01
// scale). The `createProceduralHuman` forward tests of checkModel.test.ts
// are ported at the `checkModel` level directly, since ProceduralHuman is
// not part of this worker's scope.
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "helpers/skeleton_loader.h"
#include "loco/config.h"
#include "loco/math.h"
#include "loco/rig/check_model.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/inspect_skeleton.h"
#include "loco/rig/measure_back.h"
#include "loco/rig/measure_feet.h"
#include "loco/rig/presets/mixamo.h"
#include "loco/rig/presets/rigify.h"
#include "loco/rig/rig_mapper.h"
#include "test_harness.h"

using namespace loco;

namespace {

constexpr double kDeg = kPi / 180.0;

bool contains(const std::string& s, const std::string& text) { return s.find(text) != std::string::npos; }

bool anyWarning(const std::vector<std::string>& warnings, const std::string& text) {
  for (const std::string& w : warnings) {
    if (contains(w, text)) return true;
  }
  return false;
}

// Every warning contains `text` (and there is at least one).
bool onlyWarnings(const std::vector<std::string>& warnings, const std::string& text) {
  if (warnings.empty()) return false;
  for (const std::string& w : warnings) {
    if (!contains(w, text)) return false;
  }
  return true;
}

std::string join(const std::vector<std::string>& v, const std::string& sep) {
  std::string out;
  for (size_t i = 0; i < v.size(); i++) {
    if (i > 0) out += sep;
    out += v[i];
  }
  return out;
}

// Maps the freshly loaded skeleton with the Mixamo mapping; the caller
// keeps the model alive while using the rig.
RigMappingResult mapModel(Node* model) { return mapHumanRig(model, mixamoMapping); }

// checkModel warnings for the test model after `change` (see
// checkModel.test.ts `warningsAfter`).
std::vector<std::string> warningsAfter(const std::function<void(Node*)>& change = nullptr) {
  auto model = test::loadSkeleton();
  if (change) change(model.get());
  model->updateWorldMatrix(true, true);
  RigMappingResult r = mapModel(model.get());
  if (!r.rig.has_value()) return {"mapping failed: " + join(r.errors, " | ")};
  return checkModel(r.rig.value());
}

// --- Port of tests/helpers/proportions.ts `reshape` (test helper only). ---
// Changes the proportions of the skeleton (factors over the test model's,
// 1 = unchanged) and then raises/lowers the hips so the ankles stay at the
// height they had: the feet stay on the ground, at the root's height.
struct Proportions {
  std::optional<double> legs = std::nullopt;   // Thigh and shin at once.
  std::optional<double> thigh = std::nullopt;  // Thigh (hip → knee).
  std::optional<double> shin = std::nullopt;   // Shin (knee → ankle).
  std::optional<double> torso = std::nullopt;  // Torso: hips to neck.
  std::optional<double> hips = std::nullopt;   // Lateral separation of the hip joints.
  std::optional<double> arms = std::nullopt;   // Arm and forearm.
  std::optional<double> feet = std::nullopt;   // Foot length in plan (ankle → toes), height unchanged.
};

void reshape(Node* model, const Proportions& p) {
  model->updateWorldMatrix(true, true);
  RigMappingResult res = mapModel(model);
  HumanRig& rig = res.rig.value();
  const auto averageAnkleY = [&]() {
    Vec3 v;
    rig.left.foot->getWorldPosition(v);
    const double l = v.y;
    rig.right.foot->getWorldPosition(v);
    return (l + v.y) / 2;
  };
  const double ankleHeight = averageAnkleY();

  const double thigh = (p.legs.value_or(1)) * (p.thigh.value_or(1));
  const double shin = (p.legs.value_or(1)) * (p.shin.value_or(1));
  for (Side side : {Side::kLeft, Side::kRight}) {
    rig.leg(side).shin->position.multiplyScalar(thigh);
    rig.leg(side).foot->position.multiplyScalar(shin);
  }

  if (p.torso.has_value()) {
    // Each bone between the hips and the neck (including ones the mapping
    // doesn't name).
    Node* bone = rig.neck != nullptr ? rig.neck : (rig.chest != nullptr ? rig.chest : rig.spine);
    while (bone != nullptr && bone != rig.hips) {
      bone->position.multiplyScalar(p.torso.value());
      bone = bone->parent;
    }
  }

  if (p.hips.has_value()) {
    // Only the lateral component of each thigh's position (in hips space).
    Vec3 lateral;
    lateral.subVectors(rig.right.thigh->position, rig.left.thigh->position);
    lateral.normalize();
    for (Side side : {Side::kLeft, Side::kRight}) {
      Vec3& position = rig.leg(side).thigh->position;
      position.addScaledVector(lateral, position.dot(lateral) * (p.hips.value() - 1));
    }
  }

  if (p.arms.has_value()) {
    for (const std::optional<ArmBones>* arm : {&rig.leftArm, &rig.rightArm}) {
      if (!arm->has_value()) continue;
      arm->value().forearm->position.multiplyScalar(p.arms.value());
      arm->value().hand->position.multiplyScalar(p.arms.value());
    }
  }

  model->updateWorldMatrix(true, true);
  if (p.feet.has_value()) {
    for (Side side : {Side::kLeft, Side::kRight}) {
      const LegBones& leg = rig.leg(side);
      if (leg.toe == nullptr) continue;
      Vec3 ankle, toePos;
      leg.foot->getWorldPosition(ankle);
      leg.toe->getWorldPosition(toePos);
      Vec3 offset;
      offset.subVectors(toePos, ankle);
      Vec3 target = ankle;
      target.add(Vec3(offset.x * p.feet.value(), offset.y, offset.z * p.feet.value()));
      leg.toe->position.copy(leg.foot->worldToLocal(target));
    }
    model->updateWorldMatrix(true, true);
  }

  // The ankles, at the height they had: the hips rise or fall by what the
  // leg changed.
  Vec3 target;
  rig.hips->getWorldPosition(target);
  target.y += ankleHeight - averageAnkleY();
  rig.hips->position.copy(rig.hips->parent->worldToLocal(target));
  model->updateWorldMatrix(true, true);
}

}  // namespace

// --- rig.test.ts: skeleton and mapping ---

LOCO_TEST(rig_loader_structure) {
  auto model = test::loadSkeleton();
  // 69 data nodes under the root (the TS Group).
  LOCO_CHECK_NEAR(test::countNodes(model.get()), 70, 0);
  // 69 nodes minus Armature and the 3 GEO mesh nodes = 65 bones.
  LOCO_CHECK_NEAR(test::countBones(model.get()), 65, 0);
  Node* armature = test::findNodeByName(model.get(), "Armature");
  LOCO_CHECK(armature != nullptr);
  // The .glb is authored in centimeters: the Armature carries the 0.01 scale.
  LOCO_CHECK_NEAR(armature->scale.x, 0.01, 1e-9);
  LOCO_CHECK_NEAR(armature->scale.y, 0.01, 1e-9);
  LOCO_CHECK_NEAR(armature->scale.z, 0.01, 1e-9);
  Node* hips = test::findNodeByName(model.get(), "mixamorigHips");
  LOCO_CHECK(hips != nullptr);
  LOCO_CHECK(hips->parent == armature);
  LOCO_CHECK(test::findNodeByName(model.get(), "noExiste") == nullptr);
}

LOCO_TEST(rig_mixamo_mapping_no_warnings) {
  auto model = test::loadSkeleton();
  RigMappingResult r = mapModel(model.get());
  LOCO_CHECK(r.errors.empty());
  LOCO_CHECK(r.rig.has_value());
  // Mixamo may rig with fewer fingers (e.g. 3: thumb, index and ring):
  // that only warns.
  std::vector<std::string> rest;
  for (const std::string& w : r.warnings) {
    if (!contains(w, "finger")) rest.push_back(w);
  }
  LOCO_CHECK(rest.empty());
  const HumanRig& rig = r.rig.value();
  LOCO_CHECK(rig.hips != nullptr);
  LOCO_CHECK(rig.spine != nullptr);
  LOCO_CHECK(rig.chest != nullptr);
  LOCO_CHECK(rig.neck != nullptr);
  LOCO_CHECK(rig.head != nullptr);
  LOCO_CHECK(rig.leftArm.has_value());
  LOCO_CHECK(rig.rightArm.has_value());
  LOCO_CHECK(rig.left.toe != nullptr);
  LOCO_CHECK(rig.right.toe != nullptr);
}

LOCO_TEST(rig_forward_is_plus_z) {
  auto model = test::loadSkeleton();
  RigMappingResult r = mapModel(model.get());
  LOCO_CHECK(r.rig.has_value());
  Vec3 forward;
  estimateForward(r.rig.value(), "toes", forward);
  LOCO_CHECK(forward.z > 0.99);
}

LOCO_TEST(rig_missing_required_bone_errors) {
  auto model = test::loadSkeleton();
  HumanRigMapping broken = mixamoMapping;
  broken.left.shin = "noExiste";
  RigMappingResult r = mapHumanRig(model.get(), broken);
  LOCO_CHECK(!r.rig.has_value());
  LOCO_CHECK(!r.errors.empty());
  LOCO_CHECK(contains(join(r.errors, "\n"), "noExiste"));
}

LOCO_TEST(rig_broken_leg_chain_errors) {
  auto model = test::loadSkeleton();
  Node* shin = test::findNodeByName(model.get(), "mixamorigLeftLeg");
  LOCO_CHECK(shin != nullptr);
  Node* thigh = shin->parent;
  // Insert a holder between thigh and shin (as the TS test does with a
  // plain Object3D), so the shin is no longer a direct child of the thigh.
  Node* holder = thigh->add(std::make_unique<Node>());
  std::unique_ptr<Node> shinOwned;
  for (auto it = thigh->children.begin(); it != thigh->children.end(); ++it) {
    if (it->get() == shin) {
      shinOwned = std::move(*it);
      thigh->children.erase(it);
      break;
    }
  }
  LOCO_CHECK(shinOwned != nullptr);
  holder->add(std::move(shinOwned));
  LOCO_CHECK(shin->parent == holder);
  RigMappingResult r = mapModel(model.get());
  LOCO_CHECK(!r.rig.has_value());
  LOCO_CHECK(!r.errors.empty());
  LOCO_CHECK(anyWarning(r.errors, "is not a direct child"));
}

LOCO_TEST(rig_leg_length_scales_with_model) {
  auto fullModel = test::loadSkeleton();
  RigMappingResult full = mapModel(fullModel.get());
  LOCO_CHECK(full.rig.has_value());
  const double fullLength = measureLegLength(full.rig.value());
  // TS oracle (`node oracle_leg.mjs` in the TS repo, same model and
  // mapping): 0.7972733694957478. The raw test model is NOT
  // REFERENCE_LEG_LENGTH (0.8789660528788095): that constant is the leg
  // length of the *reference character* (a 1.83 m human, config.ts), and
  // the TS suite scales the model up to it in `normalizeModel`
  // (tests/helpers/sim.ts). The Armature 0.01 scale is in effect — the
  // world positions match the TS oracle exactly (e.g. hips y 0.82526949).
  LOCO_CHECK_NEAR(fullLength, 0.7972733694957478, 1e-9);

  auto model = test::loadSkeleton();
  model->scale.set(0.5, 0.5, 0.5);
  RigMappingResult r = mapModel(model.get());
  LOCO_CHECK(r.rig.has_value());
  LOCO_CHECK(std::abs(measureLegLength(r.rig.value()) - fullLength * 0.5) < 1e-12);
}

LOCO_TEST(rig_optional_fingers) {
  HumanRigMapping mapping = mixamoMapping;
  const std::vector<std::string>& ring = mapping.rightArm->fingers.value()[(int)FingerName::kRing];
  mapping.rightArm->fingers.value()[(int)FingerName::kIndex] = {"noExiste", "tampoco", "nada"};
  mapping.rightArm->fingers.value()[(int)FingerName::kRing] = {ring[0], ring[1], "noExiste"};
  auto model = test::loadSkeleton();
  RigMappingResult r = mapHumanRig(model.get(), mapping);
  LOCO_CHECK(r.errors.empty());
  LOCO_CHECK(r.rig.has_value());
  const HumanRig& rig = r.rig.value();
  LOCO_CHECK(rig.rightArm.has_value());
  LOCO_CHECK(rig.rightArm->fingers.has_value());
  const FingerBones& fingers = rig.rightArm->fingers.value();
  LOCO_CHECK(fingers.fingers[(int)FingerName::kIndex].empty());
  LOCO_CHECK_NEAR(fingers.fingers[(int)FingerName::kRing].size(), 2, 0);
  LOCO_CHECK(anyWarning(r.warnings, "finger index"));
}

// --- inspectSkeleton / measureBack / measureFeet (no meshes in this port) ---

LOCO_TEST(rig_inspect_skeleton) {
  auto model = test::loadSkeleton();
  SkeletonReport report = inspectSkeleton(model.get());
  LOCO_CHECK_NEAR(report.bones.size(), 65, 0);
  LOCO_CHECK(report.skinnedMeshes.empty());
  LOCO_CHECK(report.bones[0].name == "mixamorigHips");
  LOCO_CHECK_NEAR(report.bones[0].depth, 0, 0);
  LOCO_CHECK(!report.bones[0].parentName.has_value());  // parent is the Armature, not a bone
  bool foundLeg = false;
  for (const BoneInfo& b : report.bones) {
    if (b.name == "mixamorigLeftUpLeg") {
      LOCO_CHECK_NEAR(b.depth, 1, 0);
      LOCO_CHECK(b.parentName.has_value());
      LOCO_CHECK(b.parentName.value() == "mixamorigHips");
      foundLeg = true;
    }
  }
  LOCO_CHECK(foundLeg);
  LOCO_CHECK(contains(report.tree, "mixamorigHips"));
  LOCO_CHECK(contains(report.tree, "  mixamorigLeftUpLeg"));
}

LOCO_TEST(rig_measure_back_bands) {
  auto model = test::loadSkeleton();
  RigMappingResult r = mapModel(model.get());
  LOCO_CHECK(r.rig.has_value());
  BackBands bands = backBands(r.rig.value());
  // Hips band straddles the hips height; chest band sits above it.
  Vec3 v;
  const double hipsY = r.rig.value().hips->getWorldPosition(v).y;
  LOCO_CHECK_NEAR(bands.hips[0], hipsY * 0.8, 1e-12);
  LOCO_CHECK_NEAR(bands.hips[1], hipsY * 1.1, 1e-12);
  LOCO_CHECK(bands.chest[0] > bands.hips[1]);
  LOCO_CHECK(bands.chest[1] > bands.chest[0]);
  // No meshes: no back to measure.
  Vec3 forward;
  estimateForward(r.rig.value(), "toes", forward);
  LOCO_CHECK(!measureBack(r.rig.value(), forward).has_value());
}

LOCO_TEST(rig_measure_feet_no_meshes) {
  auto model = test::loadSkeleton();
  RigMappingResult r = mapModel(model.get());
  LOCO_CHECK(r.rig.has_value());
  Vec3 forward;
  estimateForward(r.rig.value(), "toes", forward);
  std::array<std::optional<FootExtent>, 2> feet = measureFeet(r.rig.value(), forward);
  LOCO_CHECK(!feet[0].has_value());
  LOCO_CHECK(!feet[1].has_value());
}

LOCO_TEST(rig_presets) {
  LOCO_CHECK(mixamoMapping.hips == "mixamorigHips");
  LOCO_CHECK(mixamoMapping.left.thigh == "mixamorigLeftUpLeg");
  LOCO_CHECK(mixamoMapping.rightArm->fingers.value()[(int)FingerName::kPinky].size() == 3);
  LOCO_CHECK(rigifyMapping.hips == "spine");
  LOCO_CHECK(rigifyMapping.left.thigh == "thigh.L");
  LOCO_CHECK(rigifyMapping.left.thighTwist.has_value());
  LOCO_CHECK(rigifyMapping.left.thighTwist.value() == "thigh_twist.L");
  LOCO_CHECK(rigifyMapping.rightArm->fingers.value()[(int)FingerName::kIndex][0] == "f_index.01.R");
}

// --- checkModel.test.ts ---

LOCO_TEST(checkmodel_test_model_no_warnings) {
  LOCO_CHECK(warningsAfter().empty());
}

LOCO_TEST(checkmodel_proportion_variants_no_warnings) {
  const std::vector<std::pair<std::string, Proportions>> variants = {
      {"piernas largas", Proportions{1.2, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
      {"piernas cortas", Proportions{0.8, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
      {"muslo largo, tibia corta", Proportions{std::nullopt, 1.15, 0.87, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
      {"muslo corto, tibia larga", Proportions{std::nullopt, 0.87, 1.15, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
      {"torso largo", Proportions{std::nullopt, std::nullopt, std::nullopt, 1.25, std::nullopt, std::nullopt, std::nullopt}},
      {"torso corto", Proportions{std::nullopt, std::nullopt, std::nullopt, 0.8, std::nullopt, std::nullopt, std::nullopt}},
      {"caderas anchas", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, 1.5, std::nullopt, std::nullopt}},
      {"caderas estrechas", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, 0.6, std::nullopt, std::nullopt}},
      {"brazos largos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 1.2, std::nullopt}},
      {"brazos cortos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 0.8, std::nullopt}},
      {"pies largos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 1.25}},
      {"pies cortos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 0.8}},
      {"piernas cortas, torso largo, caderas anchas",
       Proportions{0.85, std::nullopt, std::nullopt, 1.15, 1.3, std::nullopt, std::nullopt}},
      {"piernas largas, torso corto, caderas estrechas",
       Proportions{1.15, std::nullopt, std::nullopt, 0.85, 0.75, std::nullopt, std::nullopt}},
  };
  for (const auto& [name, p] : variants) {
    std::vector<std::string> w = warningsAfter([&](Node* m) { reshape(m, p); });
    LOCO_CHECK(w.empty());
    (void)name;
  }
}

LOCO_TEST(checkmodel_centimeters) {
  std::vector<std::string> w = warningsAfter([](Node* m) { m->scale.set(100, 100, 100); });
  LOCO_CHECK(onlyWarnings(w, "in meters"));
}

LOCO_TEST(checkmodel_bent_knee) {
  std::vector<std::string> w = warningsAfter([](Node* m) {
    RigMappingResult r = mapModel(m);
    Quat q;
    q.setFromAxisAngle(Vec3(1, 0, 0), 40 * kDeg);
    r.rig.value().left.shin->quaternion.multiply(q);
  });
  LOCO_CHECK(anyWarning(w, "Left knee bent"));
}

LOCO_TEST(checkmodel_z_up) {
  std::vector<std::string> w = warningsAfter([](Node* m) {
    Quat q;
    q.setFromAxisAngle(Vec3(1, 0, 0), -90 * kDeg);
    m->quaternion.multiply(q);
  });
  LOCO_CHECK(anyWarning(w, "Y axis up"));
}

LOCO_TEST(checkmodel_origin_not_at_ground) {
  std::vector<std::string> w = warningsAfter([](Node* m) {
    RigMappingResult r = mapModel(m);
    Vec3 v;
    const double hipsHeight = r.rig.value().hips->getWorldPosition(v).y;
    for (auto& child : m->children) child->position.y -= hipsHeight;
  });
  LOCO_CHECK(onlyWarnings(w, "origin"));
}

LOCO_TEST(checkmodel_feet_not_flat) {
  std::vector<std::string> w = warningsAfter([](Node* m) {
    RigMappingResult r = mapModel(m);
    Node* toe = r.rig.value().right.toe;
    Vec3 target;
    toe->getWorldPosition(target);
    target.y += 0.15;
    toe->position.copy(toe->parent->worldToLocal(target));
  });
  LOCO_CHECK(onlyWarnings(w, "right foot"));
}

LOCO_TEST(checkmodel_legs_different_lengths) {
  std::vector<std::string> w = warningsAfter([](Node* m) {
    RigMappingResult r = mapModel(m);
    r.rig.value().left.foot->position.multiplyScalar(1.3);
  });
  LOCO_CHECK(anyWarning(w, "different lengths"));
}

LOCO_TEST(checkmodel_thigh_much_longer_than_shin) {
  LOCO_CHECK(onlyWarnings(warningsAfter([](Node* m) {
                              reshape(m, Proportions{std::nullopt, 1.6, 0.75, std::nullopt, std::nullopt,
                                                     std::nullopt, std::nullopt});
                            }),
                           "Thigh / shin"));
}

LOCO_TEST(checkmodel_hips_too_wide) {
  LOCO_CHECK(onlyWarnings(warningsAfter([](Node* m) {
                              reshape(m, Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, 2.2,
                                                     std::nullopt, std::nullopt});
                            }),
                           "Hips"));
}

LOCO_TEST(checkmodel_feet_too_long) {
  LOCO_CHECK(onlyWarnings(warningsAfter([](Node* m) {
                             reshape(m, Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt,
                                                    std::nullopt, std::nullopt, 2.2});
                           }),
                           "Feet"));
}

LOCO_TEST(checkmodel_forward_without_toes) {
  HumanRigMapping noToes = mixamoMapping;
  noToes.left.toe = std::nullopt;
  noToes.right.toe = std::nullopt;

  auto model = test::loadSkeleton();
  RigMappingResult r = mapHumanRig(model.get(), noToes);
  LOCO_CHECK(r.errors.empty());
  LOCO_CHECK(r.rig.has_value());
  std::vector<std::string> w = checkModel(r.rig.value());
  LOCO_CHECK(anyWarning(w, "pass `forward`"));

  // With a forward passed, that warning goes away.
  auto model2 = test::loadSkeleton();
  RigMappingResult r2 = mapHumanRig(model2.get(), mixamoMapping);
  Vec3 ankle, toePos;
  r2.rig.value().left.foot->getWorldPosition(ankle);
  r2.rig.value().left.toe->getWorldPosition(toePos);
  Vec3 forward;
  forward.subVectors(toePos, ankle);
  forward.setY(0);
  forward.normalize();
  std::vector<std::string> w2 = checkModel(r.rig.value(), forward);
  LOCO_CHECK(!anyWarning(w2, "forward"));
}

LOCO_TEST(checkmodel_forward_contradicting_feet) {
  auto model = test::loadSkeleton();
  RigMappingResult r = mapModel(model.get());
  LOCO_CHECK(r.rig.has_value());
  Vec3 ankle, toePos;
  r.rig.value().left.foot->getWorldPosition(ankle);
  r.rig.value().left.toe->getWorldPosition(toePos);
  Vec3 forward;
  forward.subVectors(toePos, ankle);
  forward.setY(0);
  forward.normalize();
  LOCO_CHECK(!anyWarning(checkModel(r.rig.value(), forward), "forward"));
  Vec3 backwards = forward;
  backwards.negate();
  LOCO_CHECK(anyWarning(checkModel(r.rig.value(), backwards), "`forward` is at"));
}
