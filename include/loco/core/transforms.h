// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/core/transforms.ts.
#pragma once

#include "loco/math.h"
#include "loco/rig/node.h"

namespace loco {

// Sets a world rotation on an object, converting it to its local space.
void setWorldQuaternion(Node* obj, const Quat& worldQuat);

// Sets a world position on an object, converting it to its local space.
void setWorldPosition(Node* obj, const Vec3& worldPos);

}  // namespace loco
