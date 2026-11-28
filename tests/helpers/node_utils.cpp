// Test-only scene-graph helpers.
#include "helpers/node_utils.h"

#include <cmath>

namespace loco::test {

Node* reparent(Node* node, Node* newParent) {
  if (!node || !node->parent || node->parent == newParent) return node;
  Node* old = node->parent;
  for (auto it = old->children.begin(); it != old->children.end(); ++it) {
    if (it->get() == node) {
      std::unique_ptr<Node> owned = std::move(*it);
      old->children.erase(it);
      return newParent->add(std::move(owned));
    }
  }
  return node;
}

void rotateX(Node* node, double angle) {
  Quat q;
  q.setFromAxisAngle(Vec3(1, 0, 0), angle);
  node->quaternion.multiply(q);
}
void rotateY(Node* node, double angle) {
  Quat q;
  q.setFromAxisAngle(Vec3(0, 1, 0), angle);
  node->quaternion.multiply(q);
}
void rotateZ(Node* node, double angle) {
  Quat q;
  q.setFromAxisAngle(Vec3(0, 0, 1), angle);
  node->quaternion.multiply(q);
}
void setRotationX(Node* node, double angle) { node->quaternion.setFromAxisAngle(Vec3(1, 0, 0), angle); }
void setRotationY(Node* node, double angle) { node->quaternion.setFromAxisAngle(Vec3(0, 1, 0), angle); }
void setRotationZ(Node* node, double angle) { node->quaternion.setFromAxisAngle(Vec3(0, 0, 1), angle); }

void lookAtYaw(Node* node, const Vec3& target) {
  Vec3 p;
  node->getWorldPosition(p);
  double yaw = std::atan2(target.x - p.x, target.z - p.z);
  node->quaternion.setFromAxisAngle(Vec3(0, 1, 0), yaw);
}

}  // namespace loco::test
