// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/core/transforms.ts.
#include "loco/core/transforms.h"

namespace loco {

void setWorldQuaternion(Node* obj, const Quat& worldQuat) {
  if (obj->parent != nullptr) {
    Quat q;
    obj->parent->getWorldQuaternion(q);
    obj->quaternion.copy(q.invert().multiply(worldQuat));
  } else {
    obj->quaternion.copy(worldQuat);
  }
  obj->updateWorldMatrix(false, true);
}

void setWorldPosition(Node* obj, const Vec3& worldPos) {
  Vec3 v(worldPos);
  if (obj->parent != nullptr) {
    obj->parent->updateWorldMatrix(true, false);
    obj->parent->worldToLocal(v);
  }
  obj->position.copy(v);
  obj->updateWorldMatrix(false, true);
}

}  // namespace loco
