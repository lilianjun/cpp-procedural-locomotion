// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/NarrowPath.ts.
#pragma once

#include <array>
#include <functional>
#include <limits>

#include "loco/math.h"
#include "loco/terrain/ground_detector.h"

namespace loco {

// Ground lower than the path by this much (x stepLength; 10 cm with the
// default one) is a drop at its side: a path between such drops, narrower
// than `narrowWidth`, is narrow.
inline constexpr double NARROW_DROP = 0.125;

// Where and how it looks for the edges of the path (see NarrowPath::probe).
struct NarrowProbe {
  // Horizontal direction of travel (unit, world).
  Vec3 forward;
  // Point on the line of travel where it measures, at the height of the
  // ground under the body (world).
  Vec3 point;
  // Height of the ground under the body (m, world).
  double ground = 0;
  // Paths narrower than this are narrow (m).
  double width = 0;
  // Ground lower than `ground` by at least this much is a drop (m).
  double drop = 0;
  // Height above `ground` the rays start from (m).
  double rayHeight = 0;
  // The ground ahead may be at another level (a step: a beam that starts
  // higher than the body): it measures the middle first and compares the
  // sides with it. One more ray.
  bool levelAhead = false;
};

// Narrow paths: a beam, the top of a wall, a rail. A path is narrow when,
// across the direction of travel, the ground at the level of the body drops
// on both sides (more than `drop`) within less than `width`. It needs
// nothing marked: it looks at the ground with a few rays across the line of
// travel, ahead of the body.
//
// Each probe casts one ray, alternating sides, at half the width: on open
// ground that is all. Only if that side drops does it look for the edge
// (bisection), then on the other side at `width` from it and, if that drops
// too, for the other edge: the path is narrow, and its centre is between
// both.
class NarrowPath {
 public:
  explicit NarrowPath(GroundDetector& detector);

  // The last probe found a narrow path (or the one before, if the last one
  // couldn't tell).
  bool narrow = false;
  // Centre of the path where it was last measured (world; on the ground of
  // the body).
  Vec3 center;
  // Direction across the path (horizontal, unit; to the right of the
  // travel): from its edge, measured where it crosses the probe and a little
  // behind (ALONG_PROBE). The path runs perpendicular to it through
  // `center`.
  Vec3 across{1, 0, 0};
  // Width of the path where it was last measured (m; Infinity if not
  // narrow).
  double width = std::numeric_limits<double>::infinity();
  // Where the narrow path ended ahead (world; NaN if it hasn't ended): the
  // probe looks ahead of the body, which is still on the path until it gets
  // there.
  Vec3 end{std::numeric_limits<double>::quiet_NaN(), 0, 0};

  // Forgets the path (after a reset or a teleport).
  void reset();

  // Moves the stored world positions (see `LocomotionController.shift`).
  void shift(const Vec3& offset);

  // On a narrow path, or still before the point where it ended (going
  // `forward` from `position`).
  bool onPath(const Vec3& position, const Vec3& forward);

  // Measures the path across `probe.forward` at `probe.point`; returns the
  // rays it cast.
  int probe(const NarrowProbe& probe);

  // On side `side` of the path (+1 towards `across`, -1 against it),
  // `beyond` m past its edge, the ground is more than `maxDown` below the
  // path, or missing: it can't step down there. One raycast per side each
  // time the path is measured (`rayHeight`: from how high above the path).
  bool dropsAway(int side, double maxDown, double beyond, double rayHeight);

  // Distance (m, horizontal) from `point` to the middle of the path, in the
  // direction of `across` (negative: against it).
  double offset(const Vec3& point) const;

 private:
  // `across`: the edge on side `s` (at `edge`, lateral offset from the
  // probe) found again ALONG_PROBE behind, and the path along the line
  // between both; `right` if it can't find it there or the path goes almost
  // along the travel. Returns the rays it cast.
  int direction(const NarrowProbe& probe, const Vec3& right, double s, double edge, double middle);
  // Past the centre of the path just measured, GOES_ON along it (ahead), the
  // ground drops: it ends there.
  bool endsAt(const NarrowProbe& probe, const Vec3& right);
  // The path is no longer narrow from `point` (where the probe looked).
  void setWide(const Vec3& point);
  // Edge between `inside` (ground) and `outside` (drop), lateral offsets
  // (m), by bisection.
  double edge(double inside, double outside, const std::function<bool(double)>& drops,
              int steps = 5);
  // The ground `x` m to the right of `base` (left if negative) is lower
  // than `level` by `drop`, or missing.
  bool dropAt(const NarrowProbe& probe, const Vec3& right, double x);

  GroundDetector& detector_;
  GroundHit hit_ = createGroundHit();
  Vec3 origin_;
  Vec3 right_;
  // Height the sides are compared with in the current probe (m, world).
  double level_ = 0;
  // Point the rays are cast across from (the probe's, or the one behind it).
  Vec3 base_;
  // Side the next probe looks at first (+1 right, -1 left).
  int side_ = 1;
  // `dropsAway` of each side (-1, +1 of `across`) since the path was last
  // measured: 1 yes, 0 no, NaN not looked.
  std::array<double, 2> away_{std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::quiet_NaN()};
};

}  // namespace loco
