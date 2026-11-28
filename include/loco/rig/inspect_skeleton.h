// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/inspectSkeleton.ts.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "loco/rig/node.h"

namespace loco {

// A bone found in the model, with its position in the hierarchy.
struct BoneInfo {
  std::string name;
  int depth = 0;
  std::optional<std::string> parentName;
};

struct SkeletonReport {
  std::vector<BoneInfo> bones;
  std::vector<std::string> skinnedMeshes;
  // Bone hierarchy as indented text, ready to show or copy.
  std::string tree;
};

// Walks a loaded object and lists all its bones.
// It doesn't interpret names: it only shows them, so that you can then write
// an explicit rig mapping.
//
// Note: GLTFLoader sanitizes node names (it removes `[ ] . : /` and turns
// spaces into `_`), so `mixamorig:Hips` shows up here as `mixamorigHips`.
// These are the names to use.
//
// Deviation: this port has no meshes, so `skinnedMeshes` is always empty;
// see docs/deviations_rig.md.
SkeletonReport inspectSkeleton(Node* root);

}  // namespace loco
