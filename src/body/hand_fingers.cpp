// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/body/HandFingers.ts.
#include "loco/body/hand_fingers.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "loco/core/pose.h"

namespace loco {
namespace {

// Relaxed hand (degrees per phalanx, from the base to the tip, with
// `fingerCurl` = 1): how a hand hangs while walking. The middle phalanx is
// the most bent, and each finger a little more than the previous one, from
// the index to the little finger. Indexed by (int)FingerName.
constexpr std::array<std::array<double, 3>, 5> kRelaxedFlex = {{
    {{0, 12, 18}},   // thumb
    {{15, 25, 15}},  // index
    {{18, 30, 18}},  // middle
    {{22, 34, 20}},  // ring
    {{26, 38, 22}},  // pinky
}};
// Fraction of the gap between fingers (relative to the middle finger) that
// closes: the fingers come together.
constexpr double kCloseSpread = 0.6;
// Fraction of the angle between the thumb and the index finger by which the
// thumb moves towards it.
constexpr double kThumbAdduction = 0.3;
// Closing the hand beyond relaxed (curl > 1, a fist), the thumb keeps moving
// towards the index finger, this fraction of kThumbAdduction per unit of
// curl, until it lies over it (kThumbFist of the angle).
constexpr double kThumbFistRate = 0.8;
constexpr double kThumbFist = 0.85;
constexpr double kDeg = kPi / 180.0;

Vec3 bonePosition(Bone* bone) {
  Vec3 out;
  bone->getWorldPosition(out);
  return out;
}

}  // namespace

HandFingers::HandFingers(Bone* hand, const FingerBones& bones, double sign) : hand_(hand) {
  hand->updateWorldMatrix(true, true);
  const Vec3 handPos = bonePosition(hand);

  // Palm: direction of the fingers (wrist -> base of the middle, or of the
  // fingers there are) and lateral axis (index -> little finger). Its normal
  // towards the palm depends on the hand (mirror symmetry).
  const std::array<FingerName, 4> kPalmFingers = {FingerName::kIndex, FingerName::kMiddle, FingerName::kRing,
                                                   FingerName::kPinky};
  std::vector<Vec3> bases;
  for (FingerName name : kPalmFingers) {
    const std::vector<Bone*>& chain = bones.fingers[static_cast<int>(name)];
    if (!chain.empty()) bases.push_back(bonePosition(chain[0]));
  }
  if (bases.size() < 2) return;  // without at least two fingers, no palm to find
  const std::vector<Bone*>& middleChain = bones.fingers[static_cast<int>(FingerName::kMiddle)];
  Vec3 along;
  if (!middleChain.empty()) {
    along.copy(bonePosition(middleChain[0])).sub(handPos);
  } else {
    along.set(0, 0, 0);
    for (const Vec3& base : bases) along.add(base);
    along.divideScalar(static_cast<double>(bases.size())).sub(handPos);
  }
  along.normalize();
  Vec3 lateral = bases[0].clone().sub(bases[bases.size() - 1]);  // from the first (index) to the last (pinky)
  Vec3 palm;
  if (sign > 0) {
    palm.crossVectors(lateral, along);
  } else {
    palm.crossVectors(along, lateral);
  }
  palm.normalize();
  Vec3 middleDir;
  if (!middleChain.empty()) {
    direction(middleChain, 0, middleDir);
  } else {
    middleDir.copy(along);
  }

  for (FingerName name : kFingerNames) {
    const std::vector<Bone*>& chain = bones.fingers[static_cast<int>(name)];
    if (chain.empty()) continue;
    std::vector<Phalanx> phalanges;
    for (int i = 0; i < static_cast<int>(chain.size()); i++) {
      Bone* bone = chain[static_cast<size_t>(i)];
      Quat inverse;
      bone->getWorldQuaternion(inverse);
      inverse.invert();
      Vec3 d;
      direction(chain, i, d);
      Vec3 axis;
      axis.crossVectors(d, palm);
      if (axis.lengthSq() < 1e-10) axis.crossVectors(d, lateral);
      axis.normalize().applyQuaternion(inverse);
      phalanges.push_back({bone, bone->quaternion.clone(), axis});
    }

    // Base rotation: bring the finger to the middle (about the palm normal)
    // or, the thumb, closer to the index finger.
    Bone* first = chain[0];
    Quat inverse;
    first->getWorldQuaternion(inverse);
    inverse.invert();
    Vec3 d0;
    direction(chain, 0, d0);
    Quat base;
    if (name == FingerName::kThumb) {
      const std::vector<Bone*>& indexChain = bones.fingers[static_cast<int>(FingerName::kIndex)];
      if (!indexChain.empty()) {
        Vec3 toward = bonePosition(indexChain[std::min<size_t>(1, indexChain.size() - 1)]);
        toward.sub(bonePosition(first)).normalize();
        Vec3 axis;
        axis.crossVectors(d0, toward);
        if (axis.lengthSq() > 1e-10) {
          base.setFromAxisAngle(axis.normalize().applyQuaternion(inverse), d0.angleTo(toward) * kThumbAdduction);
        }
      }
    } else if (name != FingerName::kMiddle) {
      // Angle (signed, about the normal) from the middle finger to this one,
      // in the plane of the palm.
      Vec3 cross;
      cross.crossVectors(middleDir, d0);
      const double spread = std::atan2(cross.dot(palm), middleDir.dot(d0));
      Vec3 palmLocal = palm;
      palmLocal.applyQuaternion(inverse);
      base.setFromAxisAngle(palmLocal, -spread * kCloseSpread);
    }
    fingers_.push_back({name, std::move(phalanges), base});
  }
}

void HandFingers::resetPose() {
  for (const Finger& f : fingers_) {
    for (const Phalanx& p : f.phalanges) p.bone->quaternion.copy(p.rest);
  }
}

void HandFingers::pose(double curl) {
  const double together = std::min(curl, 1.0);
  // In a fist, the thumb keeps closing until it lies over the index finger
  // (slerp beyond 1: it keeps the same rotation).
  const double thumb =
      std::min(together + std::max(curl - 1.0, 0.0) * kThumbFistRate, kThumbFist / kThumbAdduction);
  for (const Finger& f : fingers_) {
    const std::array<double, 3>& flex = kRelaxedFlex[static_cast<int>(f.name)];
    for (int i = 0; i < static_cast<int>(f.phalanges.size()); i++) {
      const Phalanx& p = f.phalanges[static_cast<size_t>(i)];
      p.bone->quaternion.copy(p.rest);
      if (i == 0) {
        p.bone->quaternion.multiply(q_.identity().slerp(f.base, f.name == FingerName::kThumb ? thumb : together));
      }
      const double angle = flex[std::min(i, 2)] * kDeg * curl;
      if (angle != 0) p.bone->quaternion.multiply(q_.setFromAxisAngle(p.flexAxis, angle));
    }
  }
}

void HandFingers::sway(const Vec3& axis, double angle) {
  if (angle == 0) return;
  q_.setFromAxisAngle(axis, angle);
  for (const Finger& f : fingers_) {
    Bone* bone = f.phalanges[0].bone;
    updateDown(hand_, bone);
    worldQuaternion(bone, qWorld_).premultiply(q_);
    // To local space: q_local = q_parent^-1 * q_world.
    if (bone->parent != nullptr) {
      bone->quaternion.copy(worldQuaternion(bone->parent, qParent_).invert().multiply(qWorld_));
    } else {
      bone->quaternion.copy(qWorld_);
    }
  }
}

Vec3 HandFingers::direction(const std::vector<Bone*>& chain, int i, Vec3& out) {
  const Vec3 from = bonePosition(chain[static_cast<size_t>(i)]);
  // Next phalanx, or the bone's child (in many rigs, the fingertip).
  Bone* next = nullptr;
  if (i + 1 < static_cast<int>(chain.size())) {
    next = chain[static_cast<size_t>(i + 1)];
  } else if (!chain[static_cast<size_t>(i)]->children.empty()) {
    next = chain[static_cast<size_t>(i)]->children[0].get();
  }
  if (next != nullptr) return out.copy(bonePosition(next)).sub(from).normalize();
  if (i > 0) return direction(chain, i - 1, out);
  Quat q;
  chain[0]->getWorldQuaternion(q);
  return out.set(0, 1, 0).applyQuaternion(q).normalize();
}

}  // namespace loco
