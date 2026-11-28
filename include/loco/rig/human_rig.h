// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/HumanRig.ts.
//
// TS `Bone` (THREE.Bone) is `loco::Node` here (rig/node.h): the rest of the
// system works with this structure and never with specific bone names.
// TS `Side` ('left' | 'right') is the enum below; `rig.left` / `rig.right`
// stay as struct fields, with `leg(side)` for indexed access.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "loco/math.h"
#include "loco/rig/node.h"

namespace loco {

using Bone = Node;

enum class Side { kLeft, kRight };

inline Side otherSide(Side side) { return side == Side::kLeft ? Side::kRight : Side::kLeft; }
inline int sideIndex(Side side) { return side == Side::kLeft ? 0 : 1; }
inline const char* sideName(Side side) { return side == Side::kLeft ? "left" : "right"; }

struct LegBones {
  Bone* thigh = nullptr;
  Bone* shin = nullptr;
  Bone* foot = nullptr;
  Bone* toe = nullptr;        // optional
  Bone* thighTwist = nullptr;  // optional, child of thigh, outside the chain
  Bone* shinTwist = nullptr;   // optional, child of shin, outside the chain
};

enum class FingerName { kThumb, kIndex, kMiddle, kRing, kPinky };
inline constexpr std::array<FingerName, 5> kFingerNames = {FingerName::kThumb, FingerName::kIndex, FingerName::kMiddle,
                                                           FingerName::kRing, FingerName::kPinky};

struct FingerBones {
  // Phalanges of each finger, base to tip (each one a child of the previous).
  // Indexed by (int)FingerName; empty = finger absent.
  std::array<std::vector<Bone*>, 5> fingers;
};

struct ArmBones {
  Bone* shoulder = nullptr;  // optional
  Bone* upperArm = nullptr;
  Bone* forearm = nullptr;
  Bone* hand = nullptr;
  std::optional<FingerBones> fingers;  // optional
  Bone* upperArmTwist = nullptr;       // optional, child of upperArm
  Bone* forearmTwist = nullptr;        // optional, child of forearm
};

struct HumanRig {
  Node* root = nullptr;
  Bone* hips = nullptr;
  LegBones left;
  LegBones right;
  Bone* spine = nullptr;  // optional
  Bone* chest = nullptr;  // optional
  Bone* neck = nullptr;   // optional
  Bone* head = nullptr;   // optional
  std::optional<ArmBones> leftArm;
  std::optional<ArmBones> rightArm;

  LegBones& leg(Side side) { return side == Side::kLeft ? left : right; }
  const LegBones& leg(Side side) const { return side == Side::kLeft ? left : right; }
};

struct LegMapping {
  std::string thigh;
  std::string shin;
  std::string foot;
  std::optional<std::string> toe;
  std::optional<std::string> thighTwist;
  std::optional<std::string> shinTwist;
};

using FingerMapping = std::array<std::vector<std::string>, 5>;

struct ArmMapping {
  std::optional<std::string> shoulder;
  std::string upperArm;
  std::string forearm;
  std::string hand;
  std::optional<FingerMapping> fingers;
  std::optional<std::string> upperArmTwist;
  std::optional<std::string> forearmTwist;
};

struct HumanRigMapping {
  std::string hips;
  LegMapping left;
  LegMapping right;
  std::optional<std::string> spine;
  std::optional<std::string> chest;
  std::optional<std::string> neck;
  std::optional<std::string> head;
  std::optional<ArmMapping> leftArm;
  std::optional<ArmMapping> rightArm;
};

// Estimates the character's "forward" direction in world space (horizontal).
//   "toes":    average of (toes - ankle) of both feet.
//   "lateral": UP x (right hip - left hip).
Vec3 estimateForward(const HumanRig& rig, const std::string& source, Vec3& out);

// Average leg length (hip -> knee -> ankle, m, in world space) in the current
// pose. Used to scale parameters to the character's size.
double measureLegLength(const HumanRig& rig);

}  // namespace loco
