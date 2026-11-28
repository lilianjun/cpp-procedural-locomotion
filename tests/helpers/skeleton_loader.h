// Test helper: rebuilds the test-model skeleton from the generated data in
// tests/data/skeleton_data.h. Port of tests/helpers/skeleton.ts
// (`loadSkeleton`), minus the .glb parsing: the node hierarchy (names and
// transforms) was dumped from modelos/human_mix_propio.glb by
// tools/dump_skeleton.mjs, with the names already sanitized the way
// GLTFLoader leaves them (`mixamorig:Hips` → `mixamorigHips`).
//
// The returned tree is owned by the caller. Nodes with parent -1 hang under
// the returned root (the TS `Group`); `isBone` marks the skin joints, the
// same nodes THREE would make `Bone`s. There is no mesh data: the tests
// only use the bones.
#pragma once

#include <memory>
#include <string>

#include "loco/rig/node.h"

namespace loco::test {

// Builds the test skeleton and returns its root. Callers get a fresh tree
// on every call, so tests can mutate it freely.
std::unique_ptr<Node> loadSkeleton();

// Depth-first search by name; nullptr when absent (THREE's getObjectByName).
Node* findNodeByName(Node* root, const std::string& name);

// Number of nodes in the tree (root included).
int countNodes(Node* root);

// Number of bones (`isBone`) in the tree.
int countBones(Node* root);

}  // namespace loco::test
