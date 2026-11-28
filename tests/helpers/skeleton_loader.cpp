// Test helper: rebuilds the test-model skeleton from generated data.
// See skeleton_loader.h.
#include "helpers/skeleton_loader.h"

#include <vector>

#include "data/skeleton_data.h"

namespace loco::test {

std::unique_ptr<Node> loadSkeleton() {
  auto root = std::make_unique<Node>();
  // Raw pointers stay valid while nodes are moved into the tree (the tree
  // owns them after `add`), so parents can be resolved by index afterwards.
  std::vector<Node*> byIndex;
  std::vector<std::unique_ptr<Node>> nodes;
  for (int i = 0; i < test_data::kSkeletonNodeCount; i++) {
    const test_data::SkeletonNode& def = test_data::kSkeletonNodes[i];
    auto node = std::make_unique<Node>(def.name);
    node->position.set(def.px, def.py, def.pz);
    node->quaternion.set(def.qx, def.qy, def.qz, def.qw);
    node->scale.set(def.sx, def.sy, def.sz);
    node->isBone = def.isBone;
    byIndex.push_back(node.get());
    nodes.push_back(std::move(node));
  }
  for (int i = 0; i < test_data::kSkeletonNodeCount; i++) {
    const int parent = test_data::kSkeletonNodes[i].parent;
    Node* parentNode = parent == -1 ? root.get() : byIndex[parent];
    parentNode->add(std::move(nodes[i]));
  }
  root->updateWorldMatrix(true, true);
  return root;
}

Node* findNodeByName(Node* root, const std::string& name) {
  if (root == nullptr) return nullptr;
  if (root->name == name) return root;
  for (auto& child : root->children) {
    Node* found = findNodeByName(child.get(), name);
    if (found != nullptr) return found;
  }
  return nullptr;
}

int countNodes(Node* root) {
  if (root == nullptr) return 0;
  int n = 1;
  for (auto& child : root->children) n += countNodes(child.get());
  return n;
}

int countBones(Node* root) {
  if (root == nullptr) return 0;
  int n = root->isBone ? 1 : 0;
  for (auto& child : root->children) n += countBones(child.get());
  return n;
}

}  // namespace loco::test
