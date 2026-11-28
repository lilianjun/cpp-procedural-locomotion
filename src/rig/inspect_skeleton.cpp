// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/rig/inspectSkeleton.ts.
#include "loco/rig/inspect_skeleton.h"

#include <functional>

namespace loco {

SkeletonReport inspectSkeleton(Node* root) {
  SkeletonReport report;
  std::vector<std::string> lines;

  const std::function<void(Node*, int)> visit = [&](Node* obj, int depth) {
    int childDepth = depth;
    if (obj->isBone) {
      std::optional<std::string> parentName;
      if (obj->parent != nullptr && obj->parent->isBone) parentName = obj->parent->name;
      report.bones.push_back(BoneInfo{obj->name, depth, parentName});
      std::string line;
      for (int i = 0; i < depth; i++) line += "  ";
      line += obj->name;
      lines.push_back(line);
      childDepth = depth + 1;
    }
    // No SkinnedMesh type exists in this port (no meshes are loaded), so
    // `skinnedMeshes` stays empty; see docs/deviations_rig.md.
    for (auto& child : obj->children) visit(child.get(), childDepth);
  };

  visit(root, 0);

  for (size_t i = 0; i < lines.size(); i++) {
    if (i > 0) report.tree += "\n";
    report.tree += lines[i];
  }
  return report;
}

}  // namespace loco
