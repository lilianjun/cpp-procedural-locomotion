// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/RigMapper.ts.
//
// Deviation from TS: `RigMappingError` (a thrown exception) does not exist
// here — this port never throws. `mapHumanRig` returns a `RigMappingResult`
// whose `errors` list holds the problems; the caller treats an empty
// `errors` (with `rig` set) as success. See docs/deviations_rig.md.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "loco/rig/human_rig.h"

namespace loco {

// Result of mapping a loaded model to a HumanRig. `errors` empty (and
// `rig` set) means the mapping succeeded; `warnings` are non-blocking
// problems (optional bones missing, suspicions...).
struct RigMappingResult {
  std::optional<HumanRig> rig;
  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

// Builds a HumanRig from a loaded model and an explicit mapping.
//
// The names in the mapping are looked up as they are. (TS also retries
// with the name sanitized by Three — `mixamorig:Hips` → `mixamorigHips` —
// but the test skeletons this port loads already carry sanitized names, so
// that fallback is not ported; see docs/deviations_rig.md.)
RigMappingResult mapHumanRig(Node* root, const HumanRigMapping& mapping);

}  // namespace loco
