// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/HumanRig.ts (functions only; types are in human_rig.h).
#include "loco/rig/human_rig.h"

namespace loco {

Vec3 estimateForward(const HumanRig& rig, const std::string& source, Vec3& out) {
  static const Vec3 kUp(0, 1, 0);
  out.set(0, 0, 0);
  Vec3 a, b;
  if (source == "toes") {
    for (const LegBones* leg : {&rig.left, &rig.right}) {
      if (leg->toe == nullptr) continue;
      leg->toe->getWorldPosition(a);
      leg->foot->getWorldPosition(b);
      out.add(a.sub(b));
    }
  } else {
    rig.right.thigh->getWorldPosition(a);
    rig.left.thigh->getWorldPosition(b);
    out.crossVectors(kUp, a.sub(b));
  }
  out.y = 0;
  return out.lengthSq() > 1e-12 ? out.normalize() : out;
}

double measureLegLength(const HumanRig& rig) {
  rig.root->updateWorldMatrix(true, true);
  Vec3 a, b, c;
  const auto length = [&](Side side) {
    const LegBones& leg = rig.leg(side);
    leg.thigh->getWorldPosition(a);
    leg.shin->getWorldPosition(b);
    leg.foot->getWorldPosition(c);
    return a.distanceTo(b) + b.distanceTo(c);
  };
  return (length(Side::kLeft) + length(Side::kRight)) / 2.0;
}

}  // namespace loco
