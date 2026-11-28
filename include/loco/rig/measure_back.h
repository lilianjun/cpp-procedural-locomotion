// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/measureBack.ts.
#pragma once

#include <array>
#include <optional>

#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// How far the back of the model sticks out behind its hips (the bone),
// measured on its mesh (world, m).
struct BackExtent {
  double hips = 0;   // At the height of the hips (the buttocks).
  double chest = 0;  // At the height of the chest (the shoulder blades).
};

// Heights of the two bands the back is measured in, from the root (m, world).
struct BackBands {
  std::array<double, 2> hips;
  std::array<double, 2> chest;
};

// Heights of the two bands the back is measured in, from the root (m, world):
// the hips (around the hip joints, the buttocks) and the chest (from halfway
// up the trunk to the shoulders). Without a neck or a chest bone, the
// shoulders are taken to be at 1.5 × the height of the hips.
BackBands backBands(const HumanRig& rig);

// Measures, on the skinned meshes of the model in its current pose (when the
// character is created, its rest pose, standing), how far behind the hips
// bone (horizontally, against `forward`) the back reaches. Standing upright
// with its back against a wall, the hips are that far from it.
//
// Deviation: this port loads skeletons only, with no meshes, so there are
// never skinned vertices to measure — it always returns nullopt. The mesh
// walk of the TS original is not ported; see docs/deviations_rig.md.
// std::nullopt for a model without such vertices (only the skeleton) or a
// band with too few.
std::optional<BackExtent> measureBack(const HumanRig& rig, const Vec3& forward);

}  // namespace loco
