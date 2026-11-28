// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Minimal scene-graph node: the subset of THREE.Object3D used by the library
// (local position/quaternion/scale, parent/children, world matrices).
// TS type `Bone` is the same thing (see rig/human_rig.h: `using Bone = Node;`).
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "loco/math.h"

namespace loco {

class Node {
 public:
  std::string name;
  Vec3 position;
  Quat quaternion;
  Vec3 scale{1, 1, 1};
  Node* parent = nullptr;
  std::vector<std::unique_ptr<Node>> children;
  Mat4 matrix;
  Mat4 matrixWorld;
  bool matrixAutoUpdate = true;
  bool isBone = false;

  Node() = default;
  explicit Node(std::string name_) : name(std::move(name_)) {}

  // Adds a child (takes ownership); returns the raw pointer, like THREE's add().
  Node* add(std::unique_ptr<Node> child) {
    child->parent = this;
    Node* raw = child.get();
    children.push_back(std::move(child));
    return raw;
  }

  void updateMatrix() { matrix.compose(position, quaternion, scale); }

  // THREE.Object3D.updateWorldMatrix(updateParents, updateChildren).
  void updateWorldMatrix(bool updateParents, bool updateChildren) {
    if (matrixAutoUpdate) updateMatrix();
    if (parent == nullptr) {
      matrixWorld.copy(matrix);
    } else {
      if (updateParents) parent->updateWorldMatrix(true, false);
      matrixWorld.multiplyMatrices(parent->matrixWorld, matrix);
    }
    if (updateChildren) {
      for (auto& child : children) child->updateWorldMatrix(false, true);
    }
  }

  // THREE.Object3D.applyMatrix4: premultiplies the local matrix and decomposes it.
  void applyMatrix4(const Mat4& m) {
    updateMatrix();
    matrix.premultiply(m);
    matrix.decompose(position, quaternion, scale);
  }

  Vec3 getWorldPosition(Vec3& out) {
    updateWorldMatrix(true, false);
    return matrixWorld.getPosition(out);
  }
  Quat getWorldQuaternion(Quat& out) {
    updateWorldMatrix(true, false);
    Vec3 p, s;
    matrixWorld.decompose(p, out, s);
    return out;
  }
  // THREE.Object3D.worldToLocal: converts a world-space vector to this
  // object's local space (updates the world matrix first).
  Vec3& worldToLocal(Vec3& v) {
    updateWorldMatrix(true, false);
    Mat4 inv(matrixWorld);
    inv.invert();
    return v.applyMatrix4(inv);
  }
  // THREE.Object3D.localToWorld.
  Vec3& localToWorld(Vec3& v) {
    updateWorldMatrix(true, false);
    return v.applyMatrix4(matrixWorld);
  }
  // THREE.Object3D.getWorldScale.
  Vec3& getWorldScale(Vec3& out) {
    updateWorldMatrix(true, false);
    Vec3 p;
    Quat q;
    matrixWorld.decompose(p, q, out);
    return out;
  }
};

}  // namespace loco
