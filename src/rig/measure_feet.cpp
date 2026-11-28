// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/measureFeet.ts.
#include "loco/rig/measure_feet.h"

namespace loco {

namespace {

// The per-foot half of measureFeet. Kept as its own function, as in TS, so
// the degenerate-`along` guard (toe joint straight above the ankle, or a
// zero `forward`) behaves exactly as in the original.
std::optional<FootExtent> measureFoot(const LegBones& leg, const Vec3& forward) {
  Vec3 ankle, toePos;
  leg.foot->getWorldPosition(ankle);
  const bool hasToe = leg.toe != nullptr;
  if (hasToe) leg.toe->getWorldPosition(toePos);
  Vec3 along;
  if (hasToe) {
    along = toePos;
    along.sub(ankle);
    along.setY(0);
  } else {
    along = forward;
    along.setY(0);
  }
  if (along.lengthSq() < 1e-12) return std::nullopt;
  along.normalize();
  (void)along;
  // No SkinnedMesh type exists in this port: the model is a skeleton only,
  // so no vertex is ever counted and the count stays below MIN_VERTICES (8)
  // — the measure is null, exactly as the TS original returns null for a
  // model without meshes. (The TS mesh walk is not ported; see
  // docs/deviations_rig.md.)
  return std::nullopt;
}

}  // namespace

std::array<std::optional<FootExtent>, 2> measureFeet(const HumanRig& rig, const Vec3& forward) {
  rig.root->updateWorldMatrix(true, true);
  // No meshes exist in this port, so both sides measure null; the per-foot
  // degenerate-direction guard still runs inside measureFoot.
  return {measureFoot(rig.left, forward), measureFoot(rig.right, forward)};
}

}  // namespace loco
