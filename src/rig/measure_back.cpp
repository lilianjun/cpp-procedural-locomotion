// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/measureBack.ts.
#include "loco/rig/measure_back.h"

#include <algorithm>

namespace loco {

BackBands backBands(const HumanRig& rig) {
  rig.root->updateWorldMatrix(true, true);
  Vec3 v;
  const double root = rig.root->getWorldPosition(v).y;
  const double hips = rig.hips->getWorldPosition(v).y - root;
  Bone* top = rig.neck != nullptr ? rig.neck : rig.chest;
  const double shoulders =
      top != nullptr ? std::max(top->getWorldPosition(v).y - root, hips * 1.2) : hips * 1.5;
  BackBands bands;
  bands.hips = {hips * 0.8, hips * 1.1};
  bands.chest = {hips + (shoulders - hips) * 0.5, shoulders};
  return bands;
}

std::optional<BackExtent> measureBack(const HumanRig& rig, const Vec3& forward) {
  (void)forward;
  rig.root->updateWorldMatrix(true, true);
  // No SkinnedMesh type exists in this port: the model is a skeleton only,
  // so there are no skinned vertices and the measure is null, exactly as
  // the TS original returns null for a model without such vertices.
  // (The TS mesh walk — MIN_VERTICES = 8 per band, most-weighted trunk
  // bone per vertex — is not ported; see docs/deviations_rig.md.)
  return std::nullopt;
}

}  // namespace loco
