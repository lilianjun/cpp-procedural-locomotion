// Test-only scene-graph helpers (port of the THREE.Object3D bits the TS
// tests use that the library's minimal Node does not provide).
#pragma once

#include <memory>

#include "loco/math.h"
#include "loco/rig/node.h"

namespace loco::test {

// Depth-first traversal (THREE's traverse).
template <typename F>
void traverse(Node* node, F&& fn) {
  if (!node) return;
  fn(node);
  for (auto& child : node->children) traverse(child.get(), fn);
}

// (findNodeByName already exists in helpers/skeleton_loader.h.)

// Moves `node` from its current parent to `newParent` (THREE's add()
// reparents). Returns the node.
Node* reparent(Node* node, Node* newParent);

// THREE's Object3D.rotateX / rotateY / rotateZ (local-axis rotation:
// quaternion *= axis-angle).
void rotateX(Node* node, double angle);
void rotateY(Node* node, double angle);
void rotateZ(Node* node, double angle);

// Sets the local rotation from a single-axis Euler angle (THREE's
// rotation.set on one axis, with the other two at 0).
void setRotationX(Node* node, double angle);
void setRotationY(Node* node, double angle);
void setRotationZ(Node* node, double angle);

// THREE's Object3D.lookAt for a node at `eye` looking at `target` (+Z
// towards the target is NOT three's convention: Object3D.lookAt orients
// -Z... for the touch tests only the yaw matters: the node is rotated so
// its local +Z faces `target - eye` horizontally is wrong; use three's
// exact behaviour: the object's +Z axis points AWAY from the target for
// cameras, but for plain objects lookAt rotates so +Z points from target
// to eye? THREE Object3D.lookAt: rotates the object so that its internal
// +Z axis points at the target for non-camera objects... Actually
// Object3D.lookAt orients the object's positive Z axis toward the target
// (cameras use -Z). Keep the yaw-only version used by the tests: yaw =
// atan2(dx, dz).
void lookAtYaw(Node* node, const Vec3& target);

}  // namespace loco::test
