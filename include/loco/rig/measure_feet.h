// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/measureFeet.ts.
#pragma once

#include <array>
#include <optional>

#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// How far the foot of the model reaches, measured on its mesh (world, m).
struct FootExtent {
  double front = 0;  // From the ankle, ahead (along the foot, horizontally), to the tips of the toes.
  double back = 0;   // From the ankle, behind, to the back of the heel (0 if it doesn't stick out behind the ankle).
};

// Measures the feet on the skinned meshes of the model, in its current pose
// (when the character is created, its rest pose, standing): of the vertices
// that the foot, the toes or the shin move most, those below the ankle (the
// sole and the shoe), how far they reach ahead of the ankle and behind it,
// along the foot (ankle → toe joint; `forward` if there is no toe bone).
//
// Deviation: this port loads skeletons only, with no meshes, so there are
// never skinned vertices to measure — each side returns nullopt. The mesh
// walk of the TS original is not ported; see docs/deviations_rig.md.
// nullopt for a side without such vertices (a model without meshes, e.g.
// only the skeleton) or a measure that doesn't make sense (the tips behind
// the toe joint).
std::array<std::optional<FootExtent>, 2> measureFeet(const HumanRig& rig, const Vec3& forward);

}  // namespace loco
