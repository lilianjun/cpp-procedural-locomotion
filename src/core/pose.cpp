// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/core/pose.ts.
#include "loco/core/pose.h"

#include <vector>

namespace loco {

void updateDown(Node* ancestor, Node* obj) {
  std::vector<Node*> chain;
  Node* node = obj;
  while (node != nullptr && node != ancestor) {
    chain.push_back(node);
    node = node->parent;
  }
  if (node == nullptr) {
    // Not under `ancestor`: safest is to update with all its ancestors.
    obj->updateWorldMatrix(true, false);
    return;
  }
  for (auto it = chain.rbegin(); it != chain.rend(); ++it) (*it)->updateWorldMatrix(false, false);
}

void setWorldQuaternionNode(Node* obj, const Quat& worldQuat) {
  if (obj->parent != nullptr) {
    Quat parentQuat;
    worldQuaternion(obj->parent, parentQuat);
    obj->quaternion.copy(parentQuat.invert().multiply(worldQuat));
  } else {
    obj->quaternion.copy(worldQuat);
  }
  updateNode(obj);
}

void setWorldPositionNode(Node* obj, const Vec3& worldPos) {
  Vec3 p(worldPos);
  if (obj->parent != nullptr) obj->parent->worldToLocal(p);
  obj->position.copy(p);
  updateNode(obj);
}

}  // namespace loco
