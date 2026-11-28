// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/core/pose.ts: access to the pose of the bones without
// unnecessary recomputation. Same contract as the TS module: reading
// (worldPosition/worldQuaternion) takes the world matrix as it is (the
// caller guarantees it is up to date); writing updates only that bone.
#pragma once

#include "loco/math.h"
#include "loco/rig/node.h"

namespace loco {

// Recomputes the world matrix of `obj` (only its own; its parent must be up to date).
inline void updateNode(Node* obj) { obj->updateWorldMatrix(false, false); }

// Recomputes, top-down, the nodes between `ancestor` (excluded; must be up
// to date) and `obj` (included). If `ancestor` is not an ancestor of `obj`,
// recomputes the whole chain of ancestors.
void updateDown(Node* ancestor, Node* obj);

// Recomputes everything below `obj` (and `obj`), with its parent up to date.
inline void updateSubtree(Node* obj) { obj->updateWorldMatrix(false, true); }

// World position of `obj`, read from its matrix (must be up to date).
// Returns `out` itself (the same object), matching the TS three.js
// convention: callers chain in-place mutations on the result
// (e.g. `worldPosition(hips, tmp).add(shift)`), and they must land in `out`.
// (Returning by value used to silently drop those mutations — see
// docs/deviations_tests.md — because the chain then modified a copy.)
inline Vec3& worldPosition(Node* obj, Vec3& out) { return out.setFromMatrixPosition(obj->matrixWorld); }

// World rotation of `obj`, read from its matrix (must be up to date).
// Returns `out` itself, same convention as above.
inline Quat& worldQuaternion(Node* obj, Quat& out) {
  Vec3 p, s;
  obj->matrixWorld.decompose(p, out, s);
  return out;
}

// Sets a world rotation on `obj` (with its parent up to date) and updates only its matrix.
void setWorldQuaternionNode(Node* obj, const Quat& worldQuat);

// Sets a world position on `obj` (with its parent up to date) and updates only its matrix.
void setWorldPositionNode(Node* obj, const Vec3& worldPos);

}  // namespace loco
