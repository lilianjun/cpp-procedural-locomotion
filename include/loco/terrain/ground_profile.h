// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/GroundProfile.ts.
#pragma once

#include <algorithm>
#include <limits>
#include <vector>

#include "loco/math.h"
#include "loco/terrain/ground_detector.h"

namespace loco {

// Flat (or gently sloped) stretch of ground between two edges: positions in
// meters along the profile's direction, height linear between its ends.
struct Tread {
  double start = 0;
  double end = 0;
  // Height of the ground (world) at `start` and at `end`.
  double startHeight = 0;
  double endHeight = 0;
  // Whether `start` / `end` is a real edge (false: the end of the sampled
  // range).
  bool startEdge = false;
  bool endEdge = false;
  // A gap between two higher treads, too short to step on (see `markGaps`):
  // it is stepped over.
  bool gap = false;
  // The gap is a drop it can't step down, between two treads it can step
  // from one to the other, no wider than `maxGapStep` (see `markGaps`): it
  // crosses it with a long step.
  bool cross = false;
};

// Height profile of the ground along a horizontal path, a straight line or an
// arc (curved and spiral stairs): the treads it is made of, separated by
// edges (a jump in height of at least `edgeHeight` between two neighboring
// samples). Each edge is located by bisection, so the samples can be spaced
// well apart.
//
// Positions along the path (`u`) are meters on the path through `origin`. On
// an arc, a point off that path gets the position of its angle about the
// center: the edges of curved stairs point to the center, so the treads are
// the same whatever the radius (only narrower inside; see `pathScale`).
class GroundProfile {
 public:
  // Point of the path at position 0 (world; its height is not used).
  Vec3 origin;
  // Horizontal unit direction of the path at `origin` (world).
  Vec3 direction{0, 0, 1};
  // Center of the arc (world; only with `turn` != 0).
  Vec3 center;
  // 0: straight line; +1: arc turning left (counterclockwise seen from
  // above); -1: turning right.
  int turn = 0;
  // Radius of the arc through `origin` (m).
  double radius = 0;
  std::vector<Tread> treads;
  // Treads in use (`treads` keeps the rest allocated).
  int count = 0;

  // The path of the next `sample`: through `origin`, heading `direction`
  // (horizontal), straight or, with a `center` (world), an arc about it.
  void setPath(const Vec3& originIn, const Vec3& directionIn, const Vec3* centerIn = nullptr);

  // Samples the ground on the path (see `setPath`) from `from` to `to` (m)
  // every `spacing` m. On an arc, at most MAX_ARC_ANGLE each way from the
  // origin. Each sample looks for the ground from `castHeight` above the
  // previous one (the first, above `startHeight`; never from lower than
  // that) down to `castDepth` below it: it follows the ground however much
  // it rises, without starting inside a high step, above a ceiling or under
  // a higher floor behind which it started. Where there is no ground (a gap
  // over the void, a cliff) it is taken as a hole lower than anything, and
  // it goes on looking for the ground beyond. With `steepCos` (the cosine of
  // the steepest slope it walks on), ground steeper than that is not part of
  // a tread (see `firmTreads`).
  void sample(GroundDetector& detector, double from, double to, double spacing, double edgeHeight,
              double startHeight, double castHeight, double castDepth,
              double steepCos = -std::numeric_limits<double>::infinity(), double minTread = 0);

  // Marks as gaps the treads lower than both neighbors (by an edge or more)
  // and shorter than `maxLength`: the gaps between the treads of stairs
  // without risers, which are stepped over. Also, as gaps it crosses
  // (`cross`), those up to `crossLength` long more than `stepDown` below
  // the tread before them, when it can step from that tread to the next one
  // (up to `stepUp` up and `stepDown` down): a gap in the ground with
  // ground on the other side. And those up to `crossLength` long more than
  // `dipDepth` below the treads on both sides (a crevice between two rocks,
  // a trench), also if it could step down into them.
  void markGaps(double maxLength, double crossLength = 0, double stepUp = 0, double stepDown = 0,
                double dipDepth = std::numeric_limits<double>::infinity());

  // Number of edges in the profile.
  int edges() const { return std::max(count - 1, 0); }

  // Position along the path (m) of a world point (on an arc, of its angle
  // about the center).
  double along(const Vec3& point) const;

  // World point of the path at `u` (height 0).
  Vec3& point(double u, Vec3& out);

  // Moves `point` (world) along the path to position `u`, keeping its
  // distance to it: on a straight line, parallel to it; on an arc, at the
  // same radius. Height 0.
  Vec3& moveAlong(const Vec3& point, double u, Vec3& out);

  // Horizontal unit direction of the path at `u` (world).
  Vec3& tangent(double u, Vec3& out);

  // Meters at `point` (world) per meter along the path: on an arc, its
  // radius over the path's (inside, the treads are narrower); 1 on a
  // straight line.
  double pathScale(const Vec3& point) const;

  // Moves the path and the heights by `offset` (see
  // `LocomotionController.shift`).
  void shift(const Vec3& offset);

  // Keeps only the first `count` treads: the profile ends at the end of the
  // last one.
  void truncate(int count);

  // Drops the first `count` treads: the profile starts at the start of the
  // next one.
  void dropFirst(int count);

  // Index of the tread at `u` (-1 outside the profile).
  int treadIndex(double u) const;

  // Height of the profile at `u` (world; -Infinity outside it).
  double height(double u) const;

  // Highest ground of the profile between `u0` and `u1` (world; -Infinity
  // if none).
  double maxHeight(double u0, double u1) const;

  // Smooth line over the treads (world height at `u`; NaN outside the
  // profile): through the middle of each tread shorter than 2*`reach` and,
  // on longer ones, flat up to `reach` from each edge; over the gaps and
  // the stretches without ground. It rises like the stairs on average,
  // without steps.
  double line(double u, double reach) const;

 private:
  // A stretch of the profile while `firmTreads` rebuilds it.
  struct Piece {
    double start = 0;
    double end = 0;
    double startHeight = 0;
    double endHeight = 0;
    // Its lowest point (m).
    double low = 0;
    bool startEdge = false;
    bool endEdge = false;
    // 0: firm ground; 1: steeper than the slope it walks; 2: no ground.
    int kind = 0;
    // Not stood on: steep, without ground, or a firm stretch too short for
    // a foot between two such.
    bool unstandable = false;
  };

  // The tread is a stretch without ground (see `holeHeight_`).
  bool hole(const Tread& t) const {
    return t.startHeight <= holeHeight_ && t.endHeight <= holeHeight_;
  }
  int addTread(double start, double height, bool edge);
  // Height of the ground at `u`, looking for it around the height `near`;
  // -Infinity if there is none.
  double heightAt(GroundDetector& detector, double u, double near);
  void shiftHeights(double dy);
  void firmTreads(double minTread);
  void span(GroundDetector& detector, double a, double ha, double b, double hb, double near,
            int splits);

  Tread& tread() { return treads[treadIndex_]; }

  GroundHit hit_ = createGroundHit();
  Vec3 probe_;
  Vec3 offset_;
  double castHeight_ = 0;
  double castDepth_ = 0;
  double edgeHeight_ = 0;
  double holeHeight_ = 0;
  // The samples of the last `sample` (position, height, on firm ground) and
  // the stretches `firmTreads` makes.
  std::vector<double> sampleU_;
  std::vector<double> sampleHeight_;
  std::vector<bool> sampleFirm_;
  std::vector<Piece> pieces_;
  // Tread being built while sampling (index into `treads`).
  int treadIndex_ = -1;
};

// Height of a tread at `u` (linear between its ends).
double treadHeight(const Tread& t, double u);

}  // namespace loco
