// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/navigation/PathPlanner.ts.
//
// Plans a route over the ground to a destination, going round what the
// character can't step: risers higher than `maxStepUp`, drops deeper than
// `maxStepDown` and holes, with room for the feet (and a little more when
// there is space). Stairs and ramps it can walk on are part of the route (it
// goes up a platform by its stairs).
//
// It queries the ground with the same detector and rules as the steps, on a
// grid of `CELL` × stepLength that it only samples where it searches (A*),
// and pulls the route taut so it has few points (the character follows it
// with curves: see `MoveToController`). If the straight line is clear, it
// doesn't search. If the destination can't be reached, the route ends at the
// reachable point closest to it.
//
// Besides, it goes round the colliders (see Colliders): what isn't ground and
// is between the step it can take and its height.
//
// Narrow paths (a beam or the top of a wall between drops, narrower than
// `narrowWidth`) are walked on, though all of them may be next to an edge:
// the character crosses them balancing. They cost much more than open ground
// (it goes along them only if it can't go round them). A low one (a beam it
// can step onto) it crosses over if it is in the way; but if the destination
// is on one, it gets on it only at its end, in line with it.
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <vector>

#include "loco/locomotion/locomotion_config.h"
#include "loco/math.h"
#include "loco/terrain/colliders.h"
#include "loco/terrain/ground_detector.h"

namespace loco {

class PathPlanner {
 public:
  PathPlanner(GroundDetector& detector, std::function<const LocomotionConfig&()> config,
              std::function<double()> clearance,
              std::function<Colliders*()> colliders = []() -> Colliders* { return nullptr; },
              std::function<double()> height = []() { return 0.0; });

  // Raycasts of the last plan (to measure its cost).
  int raycasts = 0;
  // The last route ends on a narrow path got on from its side (see
  // SIDE_APPROACH): the direction (world, horizontal, unit) to turn to
  // there, along the path. NaN (x) otherwise.
  Vec3 arrival{std::numeric_limits<double>::quiet_NaN(), 0, 0};

  // Route from `start` (world, on the ground at `start.y`) to `target`: puts
  // its points in `out` (world, at the height of the ground; the first one
  // after `start`, the last one the destination or, if it can't be reached,
  // the reachable point closest to it). Returns false if it found no route
  // out of where it is (`out` empty). In `narrow`, for each point, whether
  // the stretch that ends at it goes along a narrow path.
  bool plan(const Vec3& start, const Vec3& target, std::vector<Vec3>& out,
            std::vector<bool>& narrow, bool run = false);

 private:
  struct Cell {
    // Height of the ground (m; −∞ if there is none).
    double height = -std::numeric_limits<double>::infinity();
    // Indices of the cell.
    int i = 0;
    int j = 0;
    // Normal of its ground (world): vertical component (1: flat) and
    // horizontal ones (downhill).
    double up = 1;
    double nx = 0;
    double nz = 0;
    // On a slope steeper than `maxSlope` (see isSteep): it isn't walked on.
    // nullopt: not known yet.
    std::optional<bool> steep;
    // Next to a change of level it can't step (or no ground): it isn't
    // walked on. nullopt: not known yet.
    std::optional<bool> edge;
    // On a narrow path (see `narrowWidth`): an edge, but with drops on both
    // sides close enough; it is walked on, balancing. nullopt: not known yet.
    std::optional<bool> narrow;
    // On a narrow path: the direction across it (index in ACROSS).
    std::optional<int> across;
    // On a ledge (see `ledgeWidth`): an edge, but with a wall on one side
    // and a drop on the other close enough; it is walked on, sideways with
    // the back to the wall. nullopt: not known yet.
    std::optional<bool> ledge;
    // On a ledge: the direction across it (index in ACROSS) and which way
    // along it the wall is (±1).
    std::optional<int> ledgeAcross;
    std::optional<int> ledgeWall;
    // Within reach of a narrow path (to get on and off it), though close to
    // an edge. nullopt: not known yet.
    std::optional<bool> nearNarrow;
    // What `nearNarrow` found within reach is a ledge (not a narrow path).
    std::optional<bool> nearLedge;
    // Room: distance to the nearest edge cell, up to `berth`, or to a
    // collider (m). NaN: not known yet.
    double clearance = std::numeric_limits<double>::quiet_NaN();
    // Distance to the nearest collider (m; negative inside). NaN: not known
    // yet.
    double apart = std::numeric_limits<double>::quiet_NaN();
    // In each direction of NEIGHBORS, how many cells away the other side of
    // a gap it steps across is (0: none; see `gapLink`). nullopt: not known
    // yet. Entries are −1 until computed (TS leaves holes `undefined`).
    std::optional<std::vector<int>> gaps;
    // In each direction of NEIGHBORS, whether that gap is jumped across
    // (wider than `maxGapStep`, see `maxGapJump`).
    std::optional<std::vector<char>> jumps;
    // In each direction of NEIGHBORS, how wide that gap is (m).
    std::optional<std::vector<double>> widths;
    // Route cost from the start; parent cell (key) and whether it is closed
    // (A*).
    double cost = std::numeric_limits<double>::infinity();
    int64_t parent = -1;
    bool closed = false;
    // The same searching from the destination (cost to it, next cell towards
    // it).
    double back = std::numeric_limits<double>::infinity();
    int64_t parentBack = -1;
    bool closedBack = false;
  };

  struct BoundResult {
    int k = 0;
    enum class Kind { kDrop, kWall, kNone };
    Kind kind = Kind::kNone;
  };

  struct SideRouteResult {
    std::vector<Vec3> points;
    Vec3 arrival;
  };

  // Route to a destination on a low narrow path getting on it from its side
  // (see SIDE_APPROACH), or nullopt if the destination isn't on one, it is
  // on it already, or it can't get there. `end` is the route to it at an
  // end.
  std::optional<SideRouteResult> sideRoute(const Vec3& start, const Vec3& target,
                                           const std::vector<Vec3>& end);

  // Starts a new search from `start`: the grid around it, empty.
  void reset(const Vec3& start);

  // `plan` without getting on narrow paths from their side.
  bool route(const Vec3& start, const Vec3& target, std::vector<Vec3>& out, std::vector<bool>& narrow);

  // Where a stretch of the route gets onto a slope from flat ground at an
  // angle (see SLOPE_APPROACH), it first goes to a point before it in line
  // with its fall line, if it can walk there (with `room` from the edges)
  // and from there on.
  void approachSlope(const Vec3& start, std::vector<Vec3>& points, double room);

  // Where the route gets on a ledge from open ground, it first goes to a
  // point before it on its line (LEDGE_APPROACH, at LEDGE_LINE from the
  // wall), if it can walk there and from there on.
  void approachLedge(const Vec3& start, std::vector<Vec3>& points);

  // The points of the route on a ledge, to LEDGE_LINE from its wall: the
  // body goes along it with its back to the wall, and the cells can be right
  // at the edge of the drop.
  void alongWall(std::vector<Vec3>& points);

  // Where the route gets off a narrow path at an angle (a stretch along it
  // to a point off its cells, and the next one not along it), it adds a
  // point in line with the path past where it leaves it (NARROW_DEPART), if
  // it can walk there and from there on.
  void departNarrow(const Vec3& start, std::vector<Vec3>& points, std::vector<bool>& narrow);

  // The points of the route on a narrow path, to its middle: the cells are
  // as wide as half a path, and their centre can be right at its edge.
  void centerNarrow(std::vector<Vec3>& points, const std::vector<bool>& narrow);

  // Middle of the narrow path at cell (i, j), across it from (`x`, `z`):
  // finds both edges by bisection (NARROW_EDGE_STEPS raycasts each). Puts
  // it in `out` (x, z); if it doesn't find both, (`x`, `z`), and returns
  // false: there it isn't really a narrow path (one side doesn't drop).
  bool narrowMiddle(double x, double z, int i, int j, Vec3& out);

  // Where the route gets on a narrow path at an angle (a stretch marked in
  // `narrow` after one that isn't), it adds a point before it in line with
  // the path (NARROW_APPROACH), if it can walk there and from there on.
  void approachNarrow(const Vec3& start, std::vector<Vec3>& points, std::vector<bool>& narrow);

  // For each point of the route (after `start`), whether the stretch that
  // ends at it goes along a narrow path (on its cells and not across it:
  // crossing a low beam over is not walking along it).
  void markNarrow(const Vec3& start, const std::vector<Vec3>& points, std::vector<bool>& narrow);

  // Rounds the corners of the route `points` (after the start, at `x0`,
  // `z0`, on ground at `y0`), cutting each one (Chaikin) while the cut
  // passes at least `room` m from the edges.
  void round(double x0, double z0, double y0, double room, std::vector<Vec3>& points);

  // Cell (i, j), sampling its ground (from around `near`) the first time.
  Cell& cell(int i, int j, double near);

  // Cell by key (created empty when missing: callers only ask for cells the
  // search has already created).
  Cell& cellByKey(int64_t k);

  // The cell is on a slope steeper than `maxSlope`.
  bool isSteep(Cell& c);

  Cell* cellAt(int i, int j);

  // From `a` to the cell next to it `b`: a step it can take.
  bool canStep(Cell& a, Cell& b);

  // From cell (i, j), with room for the feet (`hard`: not by an edge, so
  // neither on a narrow path nor on a ledge), in the direction `d` of
  // NEIGHBORS: how many cells away there is one on the other side of a gap
  // it steps across, also with room for the feet; 0 if none.
  int gapLink(int i, int j, int d, double hard);

  // `gapLink` for a gap of ground more than `drop` below the cell (i, j), no
  // wider than `widest`, within `most` cells: stores it (`gaps`, `jumps`,
  // `widths` of the cell) and returns how many cells away the other side is;
  // 0 if none.
  int gapAcross(int i, int j, int d, double hard, double drop, double widest, int most);

  // Width of the gap going from cell (i, j) in steps of (di, dj), coming
  // from ground at `ground`: it starts between the cells `from` − 1 and
  // `from`, and ends between `to` − 1 and `to` (m, along that direction; by
  // bisection).
  double gapWidth(int i, int j, int di, int dj, int from, int to, double ground, double drop);

  // Going from cell (i, j), on ground at `ground`, in a diagonal (di, dj),
  // the "gap" between the cells `from` − 1 and `to` is only the corner of
  // lower ground between two surfaces at its level that meet beside it.
  bool cornerCut(int i, int j, int di, int dj, int from, int to, double ground);

  // Cell (i, j) is next to a change of level it can't step (either way) or
  // has no ground.
  bool isEdge(int i, int j);

  // Cell (i, j) is on a narrow path or a ledge, or close enough to one
  // (`hard` m and a cell) to get on or off it, without being an edge itself.
  bool onNarrow(int i, int j, double hard);

  // Going in the direction (`dx`, `dz`) over the narrow cell (i, j) crosses
  // its path (see NARROW_SIDE_COS).
  bool acrossNarrow(int i, int j, double dx, double dz);

  // Change of level at the sides of a narrow path (m; see NARROW_DROP).
  double narrowDrop();

  // The step from cell (ai, aj) to the next one (bi, bj) doesn't get on or
  // off a narrow path across it (see NARROW_SIDE_COS).
  bool alongNarrow(int ai, int aj, int bi, int bj);

  // Cell (i, j) is on a narrow path.
  bool isNarrow(int i, int j);

  // Cell (i, j) is on a ledge.
  bool isLedge(int i, int j);

  // Going from cell `c` (i, j) in steps of (di, dj): after how many it finds
  // a drop it can't step down (or no ground) or a wall (ground LEDGE_WALL ×
  // stepLength higher), within `most`; 'none' if neither.
  BoundResult boundAt(int i, int j, Cell& c, int di, int dj, int most);

  // Going from cell `c` (i, j) in steps of (di, dj): after how many it finds
  // a drop (NARROW_DROP or more, or no ground), within `most`; 0 if none.
  int dropAt(int i, int j, Cell& c, int di, int dj, int most);

  // Room at cell (i, j) (m): distance to the nearest edge cell, up to
  // `berth` (Infinity if none that close), or to a collider, if it is
  // closer (measured exactly: negative inside it).
  double clearance(int i, int j);

  // Distance (m, horizontal, exact) from the center of cell (i, j) to the
  // nearest collider at its height; Infinity without them.
  double apart(int i, int j);

  // The straight line from (`ax`, `az`), on ground at `ay`, to (`bx`, `bz`)
  // can be walked: each step of it can be taken and it passes at least
  // `room` m from the edges (`ignoreEnds`: except within `room` of each end,
  // where it can be closer). It also crosses a dip as a gap, at any angle.
  bool lineClear(double ax, double az, double ay, double bx, double bz, double room, bool ignoreEnds);

  // Cosine of `maxSlope`: a cell whose ground normal is less upright than
  // this is too steep for a foot.
  double steepCos();

  // For `lineClear`, from the sample `from` of the line (`samples` of them)
  // on ground at `base`.height: the sample past a dip it crosses as a gap,
  // or −1.
  int dipAcross(double ax, double az, double bx, double bz, int samples, int from, Cell& base, int first,
                bool ignoreEnds);

  // Planning a route to go running (moveTo with `run`): it may jump across
  // gaps up to `maxGapJumpRun`.
  bool run_ = false;

  GroundDetector& detector_;
  std::function<const LocomotionConfig&()> config_;
  // Room it needs from an edge (m): the root, from the feet of the
  // controller (`stairs.toeFront + heelBack`).
  std::function<double()> clearanceNeeded_;
  // Colliders (or null) and the height of the character for them (m; see
  // LocomotionController.bodyHeight).
  std::function<Colliders*()> colliders_;
  std::function<double()> height_;
  Colliders* blockers_ = nullptr;
  GroundHit hit_ = createGroundHit();
  Vec3 origin_;
  std::map<int64_t, Cell> cells_;
  double x0_ = 0;
  double z0_ = 0;
  double size_ = 0.15;
  double berth_ = 0.5;
  // The destination is on a narrow path: it gets on narrow paths only at
  // their ends (see alongNarrow).
  bool narrowEnds_ = false;
};

}  // namespace loco
