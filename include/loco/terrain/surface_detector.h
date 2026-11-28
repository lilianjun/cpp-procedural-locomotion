// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/SurfaceDetector.ts (interface + result type only).
//
// The TS implementation raycasts THREE meshes. In this port the detector is
// an interface: tests implement it over analytic primitives, and a UE project
// implements it with line traces (see docs/ue-port.md).
#pragma once

#include "loco/math.h"

namespace loco {

// Result of looking for a surface. All in world space.
struct SurfaceHit {
  Vec3 point;
  Vec3 normal{0, 0, 1};  // unit length, pointing towards whoever cast the ray
  double distance = 0;
  // Object hit (optional, opaque identity): so as not to touch the same one
  // again while it is still within reach.
  const void* object = nullptr;
};

inline SurfaceHit createSurfaceHit() { return SurfaceHit{}; }

// Abstraction of "what is within reach of the hand?" (columns, walls,
// railings...), like GroundDetector for the ground.
class SurfaceDetector {
 public:
  virtual ~SurfaceDetector() = default;

  // Casts a ray (`direction` unit length). Returns false if it hits nothing
  // within `maxDistance`.
  virtual bool cast(const Vec3& origin, const Vec3& direction, double maxDistance, SurfaceHit& out) = 0;
};

}  // namespace loco
