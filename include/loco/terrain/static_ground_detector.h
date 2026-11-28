// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/StaticGroundDetector.ts.
//
// Deviation (see docs/deviations_terrain.md): the TS version precomputes a
// triangle tree from THREE meshes. There are no meshes in this port, so this
// detector is built over an analytic height function instead: one ground
// height per (x, z), NaN where there is no ground. The `castDown` contract
// of GroundDetector is kept, including the inside-search: an origin under
// the surface returns the surface above it (negative `distance`), because a
// heightfield surface is single-sided like the top of a block. Normals come
// from central differences of the height function.
#pragma once

#include <functional>
#include <limits>

#include "loco/math.h"
#include "loco/terrain/ground_detector.h"

namespace loco {

// GroundDetector for STATIC ground given as a height function: one ground
// height per (x, z), or NaN where there is no ground (a gap, a cliff edge).
// A snapshot of the function as given: if the ground moves or changes,
// build a new detector (for ground that moves every frame, a raycast
// detector is used instead). One detector serves all the characters in the
// scene.
class StaticGroundDetector : public GroundDetector {
 public:
  // Height of the ground at (x, z) (m, world); NaN where there is no ground.
  using HeightFunction = std::function<double(double x, double z)>;

  // `normalStep` (m) is the step of the central differences the normals are
  // estimated with.
  explicit StaticGroundDetector(HeightFunction height, double normalStep = 0.01);

  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override;

  // Height of the ground at (x, z) (m, world); NaN where there is no ground.
  double heightAt(double x, double z) const { return height_ ? height_(x, z) : kNoGround; }

 private:
  static constexpr double kNoGround = std::numeric_limits<double>::quiet_NaN();

  Vec3 normalAt(double x, double z) const;

  HeightFunction height_;
  double normalStep_;
};

}  // namespace loco
