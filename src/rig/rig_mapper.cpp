// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/RigMapper.ts.
#include "loco/rig/rig_mapper.h"

#include <functional>
#include <map>
#include <string>
#include <utility>

namespace loco {

namespace {

// TS `FINGER_NAMES`: 'thumb' | 'index' | 'middle' | 'ring' | 'pinky'.
const char* fingerName(FingerName name) {
  switch (name) {
    case FingerName::kThumb: return "thumb";
    case FingerName::kIndex: return "index";
    case FingerName::kMiddle: return "middle";
    case FingerName::kRing: return "ring";
    case FingerName::kPinky: return "pinky";
  }
  return "";
}

// Recursively visits `node` and its children, like THREE.Object3D.traverse.
void traverse(Node* node, const std::function<void(Node*)>& visit) {
  visit(node);
  for (auto& child : node->children) traverse(child.get(), visit);
}

bool isDescendantOf(Node* obj, Node* ancestor) {
  for (Node* p = obj->parent; p; p = p->parent) {
    if (p == ancestor) return true;
  }
  return false;
}

}  // namespace

RigMappingResult mapHumanRig(Node* root, const HumanRigMapping& mapping) {
  std::vector<std::string> errors;
  std::vector<std::string> warnings;

  // Name → bone index.
  std::map<std::string, Bone*> bonesByName;
  traverse(root, [&](Node* obj) {
    if (!obj->isBone) return;
    if (bonesByName.count(obj->name) != 0) {
      warnings.push_back("Duplicate bone name: \"" + obj->name + "\"");
    } else {
      bonesByName[obj->name] = obj;
    }
  });

  const auto find = [&](const std::string& name) -> Bone* {
    auto it = bonesByName.find(name);
    return it == bonesByName.end() ? nullptr : it->second;
  };

  const auto required = [&](const std::string& label, const std::string& name) -> Bone* {
    Bone* bone = find(name);
    if (bone == nullptr) errors.push_back("Missing required bone " + label + " (\"" + name + "\")");
    return bone;
  };

  const auto optional = [&](const std::string& label, const std::optional<std::string>& name) -> Bone* {
    if (!name.has_value()) return nullptr;
    Bone* bone = find(name.value());
    if (bone == nullptr) warnings.push_back("Optional bone " + label + " (\"" + name.value() + "\") not found");
    return bone;
  };

  // Twist bones: optional and cosmetic. If the mapping names them but the
  // model has none (e.g. the Rigify preset with a metarig without twist),
  // warn only once.
  std::vector<std::string> twistMissing;
  int twistFound = 0;
  const auto twist = [&](const std::string& label, const std::optional<std::string>& name, Bone* segment) -> Bone* {
    if (!name.has_value()) return nullptr;
    Bone* bone = find(name.value());
    if (bone == nullptr) {
      twistMissing.push_back(label + " (\"" + name.value() + "\")");
      return nullptr;
    }
    twistFound++;
    if (bone->parent != segment) {
      warnings.push_back(label + ": \"" + bone->name + "\" is not a direct child of \"" + segment->name + "\", ignored");
      return nullptr;
    }
    return bone;
  };

  // Each finger is optional: if a phalanx is missing or the chain is not
  // direct, that finger is ignored.
  const auto mapFingers = [&](const std::string& side, const std::optional<FingerMapping>& m) -> std::optional<FingerBones> {
    if (!m.has_value()) return std::nullopt;
    FingerBones fingers;
    for (FingerName name : kFingerNames) {
      const std::vector<std::string>& names = m.value()[(int)name];
      if (names.empty()) continue;
      // The phalanges found from the base are used, without warning: many
      // rigs don't export the last one as a bone because it has no weights
      // (e.g. some Mixamo ones).
      std::vector<Bone*> chain;
      for (const std::string& n : names) {
        Bone* bone = find(n);
        if (bone == nullptr) break;
        chain.push_back(bone);
      }
      if (chain.empty()) {
        warnings.push_back(side + ": base of finger " + fingerName(name) + " (\"" + names[0] + "\") not found, ignored");
        continue;
      }
      bool direct = true;
      for (size_t i = 1; i < chain.size(); i++) {
        if (chain[i]->parent != chain[i - 1]) direct = false;
      }
      if (!direct) {
        warnings.push_back(side + ": the phalanges of finger " + fingerName(name) + " do not form a direct chain, ignored");
        continue;
      }
      fingers.fingers[(int)name] = chain;
    }
    bool any = false;
    for (const auto& f : fingers.fingers) {
      if (!f.empty()) any = true;
    }
    return any ? std::optional<FingerBones>(fingers) : std::nullopt;
  };

  const auto mapLeg = [&](const std::string& side, const LegMapping& m) -> std::optional<LegBones> {
    Bone* thigh = required(side + ".thigh", m.thigh);
    Bone* shin = required(side + ".shin", m.shin);
    Bone* foot = required(side + ".foot", m.foot);
    Bone* toe = optional(side + ".toe", m.toe);
    if (thigh == nullptr || shin == nullptr || foot == nullptr) return std::nullopt;

    // Two-bone IK needs a direct chain thigh → shin → foot.
    if (shin->parent != thigh) errors.push_back(side + ": \"" + shin->name + "\" is not a direct child of \"" + thigh->name + "\"");
    if (foot->parent != shin) errors.push_back(side + ": \"" + foot->name + "\" is not a direct child of \"" + shin->name + "\"");
    if (toe != nullptr && toe->parent != foot) {
      warnings.push_back(side + ": \"" + toe->name + "\" is not a direct child of \"" + foot->name + "\"");
    }

    LegBones leg;
    leg.thigh = thigh;
    leg.shin = shin;
    leg.foot = foot;
    leg.toe = toe;
    leg.thighTwist = twist(side + ".thighTwist", m.thighTwist, thigh);
    leg.shinTwist = twist(side + ".shinTwist", m.shinTwist, shin);
    return leg;
  };

  const auto mapArm = [&](const std::string& side, const std::optional<ArmMapping>& m) -> std::optional<ArmBones> {
    if (!m.has_value()) return std::nullopt;
    Bone* upperArm = optional(side + ".upperArm", m->upperArm);
    Bone* forearm = optional(side + ".forearm", m->forearm);
    Bone* hand = optional(side + ".hand", m->hand);
    Bone* shoulder = optional(side + ".shoulder", m->shoulder);
    if (upperArm == nullptr || forearm == nullptr || hand == nullptr) {
      warnings.push_back(side + ": incomplete arm, ignored");
      return std::nullopt;
    }
    ArmBones arm;
    arm.shoulder = shoulder;
    arm.upperArm = upperArm;
    arm.forearm = forearm;
    arm.hand = hand;
    arm.fingers = mapFingers(side, m->fingers);
    arm.upperArmTwist = twist(side + ".upperArmTwist", m->upperArmTwist, upperArm);
    arm.forearmTwist = twist(side + ".forearmTwist", m->forearmTwist, forearm);
    return arm;
  };

  Bone* hips = required("hips", mapping.hips);
  std::optional<LegBones> left = mapLeg("left", mapping.left);
  std::optional<LegBones> right = mapLeg("right", mapping.right);

  if (!errors.empty() || hips == nullptr || !left.has_value() || !right.has_value()) {
    return RigMappingResult{std::nullopt, warnings, errors};
  }

  for (const LegBones* leg : {&left.value(), &right.value()}) {
    if (!isDescendantOf(leg->thigh, hips)) {
      warnings.push_back("\"" + leg->thigh->name + "\" does not hang from the hips \"" + hips->name + "\"");
    }
  }

  HumanRig rig;
  rig.root = root;
  rig.hips = hips;
  rig.left = left.value();
  rig.right = right.value();
  rig.spine = optional("spine", mapping.spine);
  rig.chest = optional("chest", mapping.chest);
  rig.neck = optional("neck", mapping.neck);
  rig.head = optional("head", mapping.head);
  rig.leftArm = mapArm("leftArm", mapping.leftArm);
  rig.rightArm = mapArm("rightArm", mapping.rightArm);

  // With none, nothing to warn about: they are optional (a Rigify metarig
  // doesn't have them; before, all of them got a warning). With some yes
  // and others no, the mapping probably doesn't match the model.
  if (!twistMissing.empty() && twistFound > 0) {
    for (const std::string& missing : twistMissing) {
      warnings.push_back("Twist bone " + missing + " not found");
    }
  }

  // Coherence check: if the feet point backwards relative to the
  // left→right axis, left/right are probably swapped in the mapping.
  if (left.value().toe != nullptr && right.value().toe != nullptr) {
    root->updateWorldMatrix(true, true);
    Vec3 byToes, byLateral;
    estimateForward(rig, "toes", byToes);
    estimateForward(rig, "lateral", byLateral);
    if (byToes.dot(byLateral) < 0) {
      warnings.push_back("The feet point the opposite way from what is expected: are left/right swapped in the mapping?");
    }
  }

  return RigMappingResult{rig, warnings, errors};
}

}  // namespace loco
