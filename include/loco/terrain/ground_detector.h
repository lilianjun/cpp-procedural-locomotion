// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/GroundDetector.ts (interface + result type only).
//
// The TS implementation raycasts THREE meshes. In this port the detector is
// an interface: tests implement it over analytic heightfields
// (tests/helpers/terrains), and a UE project implements it with line traces
// (see docs/ue-port.md). The inside-search semantics (INSIDE_SEARCH /
// INSIDE_TOLERANCE) are part of the interface contract and are reproduced by
// the test implementations.
#pragma once

#include "loco/math.h"

namespace loco {

// Result of querying the ground. All in world space.
struct GroundHit {
  Vec3 point;
  Vec3 normal{0, 1, 0};  // unit length, pointing up
  double distance = 0;   // from the origin down to the point (m); negative
                         // if the origin is inside the ground (see castDown)
};

inline GroundHit createGroundHit() { return GroundHit{}; }

// How far above the origin it looks for the top of the ground the origin may
// be inside (m).
inline constexpr double kInsideSearch = 1000;
// Surfaces closer than this in height (m) are at the same height.
inline constexpr double kInsideTolerance = 1e-7;

// Abstraction of "where is the ground?".
class GroundDetector {
 public:
  virtual ~GroundDetector() = default;

  // Casts a vertical ray downwards. Returns false if there is no ground
  // within `maxDistance`. If the origin is inside the ground, returns the top
  // above the origin (negative `distance`).
  virtual bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) = 0;
};

}  // namespace loco
