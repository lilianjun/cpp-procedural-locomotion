// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/checkModel.ts.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "loco/math.h"
#include "loco/rig/human_rig.h"

namespace loco {

// Checks that the model meets the requirements of the locomotion (see
// docs/en/skeletons.md) and returns readable warnings, one per problem,
// saying what to check. It doesn't throw: a model with warnings may work,
// but it will most likely look wrong. It is measured in the current pose,
// which must be the rest pose.
//
// `forward`: the forward direction passed when creating the character, if any.
std::vector<std::string> checkModel(const HumanRig& rig, std::optional<Vec3> forward = std::nullopt);

}  // namespace loco
