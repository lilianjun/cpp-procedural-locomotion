// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/Ledge.ts.
#pragma once

#include <functional>
#include <limits>

#include "loco/math.h"
#include "loco/terrain/ground_detector.h"

namespace loco {

// The wall of a ledge has to rise at least this much above it (x stepLength;
// 1.1 m with the default one, and never more than groundProbeHeight):
// against a lower one (a parapet) it walks as usual.
inline constexpr double LEDGE_WALL = 1.4;

// Where and how it looks for a ledge (see Ledge::probe).
struct LedgeProbe {
  // Horizontal direction of travel (unit, world).
  Vec3 forward;
  // Point on the line of travel where it measures, at the height of the
  // ground under the body (world).
  Vec3 point;
  // Height of the ground under the body (m, world).
  double ground = 0;
  // Ledges narrower than this (from the wall to the edge) count (m).
  double width = 0;
  // Ground lower than `ground` by more than this is a drop it can't step
  // down (m).
  double drop = 0;
  // Ground higher than `ground` by at least this is a wall (m).
  double wall = 0;
  // Height above `ground` the rays start from (m).
  double rayHeight = 0;
};

// Ledges: a strip of ground with a wall on one side and a drop it can't step
// down on the other (a cornice on a cliff, the ledge of a building). It needs
// nothing marked: it looks at the ground with a few rays across the line of
// travel, like NarrowPath.
//
// Each probe casts one ray, alternating sides, at half the width: on open
// ground that is all. If that side drops, it looks for the edge (bisection)
// and then for a wall within `width` of it on the other side; if it finds a
// wall, for its face and then for a drop on the other side. With both, it is
// a ledge: it finds the wall again a little behind to know which way the
// ledge runs.
class Ledge {
 public:
  explicit Ledge(GroundDetector& detector);

  // The last probe found a ledge.
  bool ledge = false;
  // Horizontal direction from the wall towards the drop (unit, world): where
  // the body faces along it.
  Vec3 out{0, 0, 1};
  // A point of the face of the wall where it was last measured (world; on
  // the ground of the ledge).
  Vec3 wallPoint;
  // Width of the ledge where it was last measured, from the wall to the edge
  // (m; Infinity if there is none).
  double width = std::numeric_limits<double>::infinity();
  // Where the ledge ended ahead (world; NaN if it hasn't ended): the probe
  // looks ahead of the body.
  Vec3 end{std::numeric_limits<double>::quiet_NaN(), 0, 0};

  // Forgets the ledge (after a reset or a teleport).
  void reset();

  // Moves the stored world positions (see `LocomotionController.shift`).
  void shift(const Vec3& offset);

  // On a ledge, or still before the point where it ended (going `forward`
  // from `position`).
  bool onLedge(const Vec3& position, const Vec3& forward);

  // Distance (m, horizontal) from `point` to the face of the wall, along
  // `out` (negative: behind it).
  double fromWall(const Vec3& point) const;

  // Measures across `probe.forward` at `probe.point`; returns the rays it
  // cast.
  int probe(const LedgeProbe& probe);

  // Distance (m) from `point` (world) to the wall, looking along -`out`
  // (horizontal, unit: from the wall towards the body), with the wall
  // between heights `bottom` and `top` (world): the most it sticks out
  // between them (a vertical ray from `top` finds something above
  // `bottom`). `from`: about where it was (m; NaN = unknown): it looks
  // round it first. `reach`: how far it looks (m). Infinity if there is no
  // wall within `reach`. `rays` counts the rays it cast.
  double wallDistance(const Vec3& point, const Vec3& out, double bottom, double top, double reach,
                      double from, int& rays);

 private:
  // What a vertical ray finds across the line of travel.
  enum class Cut { kGround, kDrop, kWall, kOther };

  // No ledge from `point` (where the probe looked).
  int setNone(const Vec3& point, int rays);
  // Where the ground (at `inside`) gives way to `kind` (at `outside`),
  // lateral offsets (m), by bisection.
  double boundary(double inside, double outside, Cut kind,
                  const std::function<Cut(double)>& cut, int steps = 5);
  // What there is `x` m to the right of `base` (left if negative).
  Cut cutAt(const LedgeProbe& probe, const Vec3& right, double x);

  GroundDetector& detector_;
  GroundHit hit_ = createGroundHit();
  Vec3 origin_;
  Vec3 right_;
  Vec3 base_;
  Vec3 first_;
  // Side the next probe looks at first (+1 right, -1 left).
  int side_ = 1;
};

}  // namespace loco
