// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/navigation/PathPlanner.ts.
#include "loco/navigation/path_planner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include "loco/terrain/ledge.h"
#include "loco/terrain/narrow_path.h"
#include "loco/locomotion/stair_planner.h"

namespace loco {
namespace {

// Side of the cells of the grid it searches on (× stepLength; 15 cm with the
// default one).
constexpr double kCell = 0.19;
// It keeps this far from an edge it can't step when it can (× stepLength;
// ~50 cm): closer, each cell costs more, up to `BERTH_COST` times more right
// at the edge. It looks like going round it rather than brushing it.
constexpr double kBerth = 0.6;
constexpr double kBerthCost = 4;
// On a narrow path (or getting on or off it) each cell costs this much more
// than on open ground, besides the cost of the edge: it goes along it only
// if going round is much longer.
constexpr double kNarrowCost = 6;
// Along a ledge (or getting on or off it) each cell costs this much more
// than on open ground, instead of the cost of the edge and NARROW_COST: with
// its back to the wall it is safe, only slower. It goes round it only if
// that is less than about twice as long as going along it.
constexpr double kLedgeCost = 1;
// If the destination can't be reached, it goes to the reachable point
// closest to it, counting as this much more (per metre) what that point is
// below it: a click on the side of a step or a platform (a point halfway up
// a vertical face) means going up there, not to the floor beside it, which
// is closer seen from above.
constexpr double kBelowTarget = 2;
// Searching also from the destination: if the character can't stand right on
// it (next to a railing), from the nearest cell at its level where it can,
// at most this far (m).
constexpr double kGoalSearch = 0.6;
// Crossing a gap it steps across (see `maxGapStep`) costs this much more
// than walking as far: if going round it is not much longer, it goes round.
// It crosses gaps up to this share of `maxGapStep` wide along the route, a
// little more than all of it: measured with raycasts, a gap of exactly
// `maxGapStep` came out a few millimetres wider (the steps allow a little
// more, see StairPlanner).
constexpr double kGapCost = 1;
constexpr double kGapShare = 1.03;
// Jumping across one (see `maxGapJump`, up to GAP_SHARE of it), this much
// more: only if going round is much longer.
constexpr double kGapJumpCost = 3;
// Bisection steps to find each edge of a gap along a route (to ≈ 1 cm with
// cells of 15 cm).
constexpr int kGapEdgeSteps = 4;
// Most cells it looks at for a route (then it goes to the reachable one
// closest to the destination).
constexpr int kMaxExpansions = 15000;
// It searches as far as this from the straight line to the destination (m, ×
// stepLength), besides 1.5 × its length.
constexpr double kSearchMargin = 8;
// Weight of the estimate of what is left (A*). With 2 it finds a route much
// sooner (round a platform to its stairs, without exploring the whole face
// that looks at the destination); a little longer than the shortest, but it
// is pulled taut afterwards.
constexpr double kHeuristicWeight = 2;

// Rounding the corners of the route (Chaikin): passes, fraction of each side
// it cuts, and at most this much (× cell). The cut passes at least the room
// the feet need, plus this (× stepLength), from the edges.
constexpr int kRoundPasses = 3;
constexpr double kRoundCut = 0.25;
constexpr double kRoundMaxCut = 6;
constexpr double kRoundMargin = 0.2;

// Ground steeper than `maxSlope` isn't walked on (see isSteep); a change of
// level with this share or more in one of the two cells next to it is a
// step, not a slope.
constexpr double kSlopeStepShare = 0.7;
// Cells on each side over which it measures a slope (see isSteep).
constexpr int kSlopeCells = 2;
// Getting onto a slope from flat ground (less tilted than SLOPE_FLAT_COS) at
// an angle (more than SLOPE_ALIGNED_COS off its fall line), if it is a slope
// where it slows down (SLOPE_APPROACH_MIN or steeper, also a step further
// on: not a bump), the route first goes to a point this far before it, in
// line with the fall line (× stepLength; half if there isn't room).
constexpr double kSlopeApproach = 1;
const double kSlopeApproachMin = (15 * kPi) / 180;
const double kSlopeFlatCos = std::cos((5 * kPi) / 180);
const double kSlopeAlignedCos = std::cos((20 * kPi) / 180);
// Directions across which it measures the width of a narrow path: along X,
// along Z and the two diagonals.
constexpr std::array<std::array<int, 2>, 4> kAcross{{{1, 0}, {0, 1}, {1, 1}, {1, -1}}};
// A narrow path is got on and off only at its ends: a step that changes
// level by NARROW_DROP or more onto it or off it can't go across it (closer
// than this to its direction across, cosine).
constexpr double kNarrowSideCos = 0.5;
// Getting on a narrow path at an angle, the route first goes to a point this
// far before its end, in line with it (× stepLength): the character gets on
// straight. Less if there isn't room.
constexpr double kNarrowApproach = 1;
// Getting off a narrow path at an angle, the route first goes on along it to
// a point this far past where it leaves its cells (× stepLength; less if the
// next point is closer).
constexpr double kNarrowDepart = 0.5;
// Getting off a narrow path, a stretch this close to its middle where it
// leaves it (m) needs no point in line.
constexpr double kNarrowDepartInLine = 0.03;
// A route already in line with the narrow path (closer than this to its
// line, × stepLength) needs no approach.
constexpr double kNarrowInLine = 0.15;
// A stretch of the route within this angle of a narrow path (cosine; 30°)
// comes in line with it.
const double kNarrowAlignedCos = std::cos(kPi / 6);
// To a destination on a low narrow path (one it can step onto from the
// ground beside it), it can also get on it from its side, right there: the
// route goes first to the ground this far from its middle (× stepLength),
// across it, and from there straight onto it; there it turns to stand along
// it (`arrival`).
constexpr double kSideApproach = 0.6;
// Along a ledge, the route goes this far from its wall (× stepLength; 16 cm
// with the default one): about where the root goes with the back against it.
constexpr double kLedgeLine = 0.2;
// Getting on a ledge from open ground, the route first goes to a point this
// far before it, on its line (LEDGE_LINE from the wall; × stepLength).
constexpr double kLedgeApproach = 1;
// The approach point of a ledge, this far from its wall (× stepLength).
constexpr double kLedgeApproachLine = 0.3;
// A route already on the line of the ledge (closer than this to it, ×
// stepLength) needs no approach.
constexpr double kLedgeInLine = 0.1;
// Bisection steps to find each edge of a narrow path (to ≈ 1 cm with cells
// of 15 cm).
constexpr int kNarrowEdgeSteps = 4;

constexpr std::array<std::array<double, 3>, 8> kNeighbors{{
    {1, 0, 1},
    {-1, 0, 1},
    {0, 1, 1},
    {0, -1, 1},
    {1, 1, 1.4142135623730951},
    {1, -1, 1.4142135623730951},
    {-1, 1, 1.4142135623730951},
    {-1, -1, 1.4142135623730951},
}};

// Length (m, horizontal) of the route `points` from `start`.
double routeLength(const Vec3& start, const std::vector<Vec3>& points) {
  double total = 0;
  Vec3 from = start;
  for (const Vec3& p : points) {
    total += std::hypot(p.x - from.x, p.z - from.z);
    from = p;
  }
  return total;
}

// Key of cell (i, j) (|i|, |j| < 32768). int64_t: the value reaches 2^32 − 1,
// past int32.
int64_t cellKey(int i, int j) { return (static_cast<int64_t>(i) + 32768) * 65536 + (j + 32768); }

std::array<int, 2> unkey(int64_t k) {
  return {static_cast<int>(k / 65536) - 32768, static_cast<int>(k % 65536) - 32768};
}

// Binary min-heap of keys by priority.
class MinHeap {
 public:
  int size() const { return static_cast<int>(keys_.size()); }

  void push(int64_t k, double priority) {
    int n = static_cast<int>(keys_.size());
    keys_.push_back(k);
    priorities_.push_back(priority);
    while (n > 0) {
      const int parent = (n - 1) >> 1;
      if (priorities_[parent] <= priorities_[n]) break;
      std::swap(keys_[parent], keys_[n]);
      std::swap(priorities_[parent], priorities_[n]);
      n = parent;
    }
  }

  int64_t pop() {
    const int64_t top = keys_[0];
    const int64_t lastKey = keys_.back();
    const double lastPriority = priorities_.back();
    keys_.pop_back();
    priorities_.pop_back();
    if (!keys_.empty()) {
      keys_[0] = lastKey;
      priorities_[0] = lastPriority;
      int n = 0;
      for (;;) {
        const int l = 2 * n + 1;
        const int r = l + 1;
        int m = n;
        if (l < static_cast<int>(keys_.size()) && priorities_[l] < priorities_[m]) m = l;
        if (r < static_cast<int>(keys_.size()) && priorities_[r] < priorities_[m]) m = r;
        if (m == n) break;
        std::swap(keys_[m], keys_[n]);
        std::swap(priorities_[m], priorities_[n]);
        n = m;
      }
    }
    return top;
  }

 private:
  std::vector<int64_t> keys_;
  std::vector<double> priorities_;
};

double mathSign(double v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

int roundCell(double v) { return static_cast<int>(std::lround(v)); }

}  // namespace

PathPlanner::PathPlanner(GroundDetector& detector, std::function<const LocomotionConfig&()> config,
                         std::function<double()> clearance, std::function<Colliders*()> colliders,
                         std::function<double()> height)
    : detector_(detector),
      config_(std::move(config)),
      clearanceNeeded_(std::move(clearance)),
      colliders_(std::move(colliders)),
      height_(std::move(height)) {}

bool PathPlanner::plan(const Vec3& start, const Vec3& target, std::vector<Vec3>& out,
                       std::vector<bool>& narrow, bool run) {
  run_ = run;
  arrival.x = std::numeric_limits<double>::quiet_NaN();
  raycasts = 0;
  const bool found = route(start, target, out, narrow);
  // If it reaches the destination (if not, the route ends at the reachable
  // point closest to it).
  const Vec3* last = out.empty() ? nullptr : &out.back();
  const bool reached = found && last != nullptr &&
                       std::hypot(last->x - target.x, last->z - target.z) < size_ &&
                       std::fabs(last->y - target.y) < narrowDrop();
  // To a low narrow path, also from its side: the shorter of the two, or
  // this one if the other doesn't reach.
  const std::optional<SideRouteResult> side = sideRoute(start, target, out);
  if (side && (!reached || routeLength(start, side->points) < routeLength(start, out))) {
    out.clear();
    narrow.clear();
    out.insert(out.end(), side->points.begin(), side->points.end());
    narrow.assign(side->points.size(), false);
    arrival.copy(side->arrival);
    return true;
  }
  return found;
}

std::optional<PathPlanner::SideRouteResult> PathPlanner::sideRoute(const Vec3& start, const Vec3& target,
                                                                   const std::vector<Vec3>& end) {
  const LocomotionConfig& config = config_();
  if (!(config.narrowWidth > 0)) return std::nullopt;
  reset(start);
  const double s = size_;
  const int ti = roundCell((target.x - x0_) / s);
  const int tj = roundCell((target.z - z0_) / s);
  Cell& c = cell(ti, tj, target.y);
  if (!isNarrow(ti, tj)) return std::nullopt;
  // Already on it (or on another at its height): it goes along it.
  Cell& here = cell(0, 0, start.y);
  if (isNarrow(0, 0) && std::fabs(here.height - c.height) < narrowDrop()) return std::nullopt;
  Vec3 middle(target.x, c.height, target.z);
  narrowMiddle(target.x, target.z, ti, tj, middle);
  const int acrossIdx = c.across.value_or(0);
  const int di = kAcross[acrossIdx][0];
  const int dj = kAcross[acrossIdx][1];
  const double across = std::hypot(di, dj);
  const double ax = di / across;
  const double az = dj / across;
  // The height of the path and its direction across, copied before the
  // resets below clear the cells (references into the grid would dangle).
  const double pathHeight = c.height;
  // For each side, from the ground beside it (if it steps up from it in one
  // step): the side it arrives from first and the other (against a platform,
  // it only steps up from it); the shortest of the routes that arrive.
  double near = mathSign((start.x - middle.x) * ax + (start.z - middle.z) * az);
  if (near == 0) near = 1;
  const double d = kSideApproach * config.stepLength;
  std::optional<std::vector<Vec3>> points;
  for (const double side : {near, -near}) {
    const double px = middle.x + ax * side * d;
    const double pz = middle.z + az * side * d;
    // The rays, from the height of the path (route() empties the grid: each
    // side, again).
    reset(start);
    Cell& ground = cell(roundCell((px - x0_) / s), roundCell((pz - z0_) / s), pathHeight);
    const double rise = pathHeight - ground.height;
    if (!(rise >= narrowDrop() && rise <= config.maxStepUp)) continue;
    const Vec3 approach(px, ground.height, pz);
    std::vector<Vec3> candidate;
    std::vector<bool> candidateNarrow;
    if (!route(start, approach, candidate, candidateNarrow)) continue;
    const Vec3& endPoint = candidate.back();
    if (std::hypot(endPoint.x - approach.x, endPoint.z - approach.z) > s ||
        std::fabs(endPoint.y - approach.y) > narrowDrop())
      continue;
    candidate.push_back(middle.clone());
    if (!points || routeLength(start, candidate) < routeLength(start, *points)) points = candidate;
  }
  if (!points) return std::nullopt;
  // There it stands along the path, towards where it was going (or, if it
  // arrives head-on, towards the side of the end of the other route).
  double ux = -az;
  double uz = ax;
  const Vec3& towards = !end.empty() ? end[0] : start;
  if ((middle.x - towards.x) * ux + (middle.z - towards.z) * uz < 0) {
    ux = -ux;
    uz = -uz;
  }
  return SideRouteResult{*points, Vec3(ux, 0, uz)};
}

void PathPlanner::reset(const Vec3& start) {
  const LocomotionConfig& config = config_();
  size_ = kCell * config.stepLength;
  berth_ = kBerth * config.stepLength;
  x0_ = start.x;
  z0_ = start.z;
  cells_.clear();
  blockers_ = colliders_();
  if (blockers_ != nullptr) blockers_->update();
}

bool PathPlanner::route(const Vec3& start, const Vec3& target, std::vector<Vec3>& out,
                        std::vector<bool>& narrow) {
  out.clear();
  narrow.clear();
  const LocomotionConfig& config = config_();
  size_ = kCell * config.stepLength;
  berth_ = kBerth * config.stepLength;
  x0_ = start.x;
  z0_ = start.z;
  cells_.clear();
  blockers_ = colliders_();
  if (blockers_ != nullptr) blockers_->update();
  const double hard = clearanceNeeded_();
  const double s = size_;
  Cell& start0 = cell(0, 0, start.y);

  // In a straight line, if it fits.
  const int ti = roundCell((target.x - x0_) / s);
  const int tj = roundCell((target.z - z0_) / s);
  narrowEnds_ = false;
  cell(ti, tj, target.y);
  narrowEnds_ = isNarrow(ti, tj);
  if (lineClear(start.x, start.z, start0.height, target.x, target.z, hard, true)) {
    Cell* end = cellAt(ti, tj);
    out.push_back(
        Vec3(target.x, end != nullptr && std::isfinite(end->height) ? end->height : target.y, target.z));
    markNarrow(start, out, narrow);
    return true;
  }

  // A*, with more cost near the edges, from both sides at once: from where
  // it is and, if the destination can be stood on, from it, until they meet.
  const int limit =
      static_cast<int>(std::ceil((1.5 * std::hypot(ti, tj) * s + kSearchMargin * config.stepLength) / s));
  const int64_t startKey = cellKey(0, 0);
  start0.cost = 0;
  // What a cell still lacks to the destination: in plan and, if it is below
  // it, more (see BELOW_TARGET).
  auto away = [&](int i, int j, double height) {
    return std::hypot(ti - i, tj - j) * s + kBelowTarget * std::max(target.y - height, 0.0);
  };
  // Cost of entering the cell (ni, nj) from (i, j), the cell `c` (by `step`
  // cells), or NaN if it can't. `backward`: searching from the destination,
  // the step is taken the other way (from (ni, nj) to (i, j)).
  auto enter = [&](Cell& c, int i, int j, int ni, int nj, double step, bool backward) -> double {
    if (std::abs(ni) > limit + std::abs(ti) || std::abs(nj) > limit + std::abs(tj))
      return std::numeric_limits<double>::quiet_NaN();
    Cell& n = cell(ni, nj, c.height);
    auto steps = [&](Cell& a, Cell& b) { return backward ? canStep(b, a) : canStep(a, b); };
    if (!steps(c, n) || !alongNarrow(i, j, ni, nj))
      return std::numeric_limits<double>::quiet_NaN();
    // Diagonally, without cutting a corner: also through the two beside it.
    if (ni != i && nj != j &&
        (!steps(c, cell(ni, j, c.height)) || !steps(c, cell(i, nj, c.height))))
      return std::numeric_limits<double>::quiet_NaN();
    const double room = clearance(ni, nj);
    // Not at the edge, except leaving where it is or arriving at the
    // destination (it may be next to an edge).
    const bool nearStart = std::hypot(ni, nj) * s <= hard + s;
    // Inside a collider or brushing it, never (not even next to the
    // destination: it stays at its edge).
    if (apart(ni, nj) < hard && !nearStart) return std::numeric_limits<double>::quiet_NaN();
    const bool nearGoal = std::hypot(ni - ti, nj - tj) * s <= hard + s;
    // Not at the edge, except along a narrow path (or to get on or off it),
    // and then it costs more.
    const bool tight = ((room < hard && !nearGoal) || isEdge(ni, nj)) && !nearStart;
    if (tight && !onNarrow(ni, nj, hard)) return std::numeric_limits<double>::quiet_NaN();
    // Along a ledge (or getting on and off it), with its back to the wall:
    // slower, but without risk.
    if (isLedge(ni, nj) || (tight && !isNarrow(ni, nj) && cell(ni, nj, 0).nearLedge.value_or(false)))
      return step * s * (1 + kLedgeCost);
    const double crowd = room >= berth_ ? 0 : kBerthCost * (1 - std::max(room - hard, 0.0) / (berth_ - hard));
    // Going along a narrow path costs more; crossing over it (a low one),
    // not.
    const bool along = (tight || isNarrow(ni, nj)) && !(isNarrow(ni, nj) && acrossNarrow(ni, nj, ni - i, nj - j));
    return step * s * (1 + crowd + (along ? kNarrowCost : 0));
  };
  MinHeap forward;
  forward.push(startKey, kHeuristicWeight * std::hypot(ti, tj) * s);
  // From the destination, if it can stand on it or, if not (next to a
  // railing, on the side of a step), from the cell a little way from it that
  // lacks least (like the closest point it reaches: see BELOW_TARGET). There
  // the route will end.
  int64_t goalKey = -1;
  double goalAway = std::numeric_limits<double>::infinity();
  const int reach = static_cast<int>(std::ceil(kGoalSearch / s));
  for (int di = -reach; di <= reach; ++di) {
    for (int dj = -reach; dj <= reach; ++dj) {
      if (std::hypot(di, dj) * s > kGoalSearch) continue;
      const int i = ti + di;
      const int j = tj + dj;
      Cell& c = cell(i, j, target.y);
      if (!std::isfinite(c.height) || (isEdge(i, j) && !isNarrow(i, j) && !isLedge(i, j)) ||
          apart(i, j) < hard)
        continue;
      const double d = away(i, j, c.height);
      if (d < goalAway) {
        goalAway = d;
        goalKey = cellKey(i, j);
      }
    }
  }
  MinHeap backward;
  if (goalKey >= 0) {
    const std::array<int, 2> goal = unkey(goalKey);
    cellByKey(goalKey).back = 0;
    backward.push(goalKey, kHeuristicWeight * std::hypot(goal[0], goal[1]) * s);
  }
  int64_t best = startKey;
  double bestDistance = away(0, 0, start0.height);
  // Cell where the two searches meet (or the destination's, if it reaches it
  // from where it is).
  int64_t meet = -1;
  int expansions = 0;
  int turn = 0;
  const int neighborCount = static_cast<int>(kNeighbors.size());
  while (expansions < kMaxExpansions && meet < 0 && (forward.size() > 0 || backward.size() > 0)) {
    const bool fromGoal = backward.size() > 0 && (forward.size() == 0 || (turn++ & 1) == 1);
    const int64_t k = (fromGoal ? backward : forward).pop();
    Cell& c = cellByKey(k);
    if (fromGoal ? c.closedBack : c.closed) continue;
    if (fromGoal) c.closedBack = true;
    else c.closed = true;
    ++expansions;
    const std::array<int, 2> ij = unkey(k);
    const int i = ij[0];
    const int j = ij[1];
    if (!fromGoal) {
      const double distance = away(i, j, c.height);
      if (distance < bestDistance) {
        best = k;
        bestDistance = distance;
      }
    }
    if (fromGoal ? (c.closed || k == startKey) : (c.closedBack || k == goalKey)) {
      meet = k;
      break;
    }
    for (int d = 0; d < 2 * neighborCount; ++d) {
      const std::array<double, 3>& nb = kNeighbors[d % neighborCount];
      const int di = static_cast<int>(nb[0]);
      const int dj = static_cast<int>(nb[1]);
      const double step = nb[2];
      int ni = i + di;
      int nj = j + dj;
      double cost;
      if (d < neighborCount) {
        cost = enter(c, i, j, ni, nj, step, fromGoal);
      } else {
        // Over a gap it crosses in one step (see gapLink), to the cell on
        // the other side.
        const int dir = d - neighborCount;
        const int gap = gapLink(i, j, dir, hard);
        if (gap == 0) continue;
        bool jump = false;
        double width = 0;
        if (c.jumps.has_value() && dir < static_cast<int>(c.jumps->size())) jump = (*c.jumps)[dir] != 0;
        if (c.widths.has_value() && dir < static_cast<int>(c.widths->size())) width = (*c.widths)[dir];
        // One wider than maxGapJump, only when going running (see
        // maxGapJumpRun).
        const double walkable = kGapShare * std::max(config.maxGapStep, config.maxGapJump);
        if (!run_ && width > walkable) continue;
        ni = i + gap * di;
        nj = j + gap * dj;
        if (std::abs(ni) > limit + std::abs(ti) || std::abs(nj) > limit + std::abs(tj)) continue;
        Cell& n = cell(ni, nj, c.height);
        if (fromGoal ? !canStep(n, c) : !canStep(c, n)) continue;
        cost = gap * step * s * (1 + (jump ? kGapJumpCost : kGapCost));
      }
      if (std::isnan(cost)) continue;
      Cell& n = cellByKey(cellKey(ni, nj));
      if (fromGoal) {
        if (n.closedBack || c.back + cost >= n.back) continue;
        n.back = c.back + cost;
        n.parentBack = k;
        backward.push(cellKey(ni, nj), n.back + kHeuristicWeight * std::hypot(ni, nj) * s);
      } else {
        if (n.closed || c.cost + cost >= n.cost) continue;
        n.cost = c.cost + cost;
        n.parent = k;
        forward.push(cellKey(ni, nj), n.cost + kHeuristicWeight * std::hypot(ti - ni, tj - nj) * s);
      }
    }
  }
  const bool reached = meet >= 0;
  const int64_t end = reached ? meet : best;
  if (!reached && end == startKey) return false;

  // Cells of the route: from where it is to `end` and, if they met, from
  // there to the destination.
  std::vector<int64_t> routeKeys;
  for (int64_t k = end; k != startKey && k >= 0; k = cellByKey(k).parent) routeKeys.push_back(k);
  std::reverse(routeKeys.begin(), routeKeys.end());
  if (reached)
    for (int64_t k = cellByKey(meet).parentBack; k >= 0; k = cellByKey(k).parentBack) routeKeys.push_back(k);
  if (routeKeys.empty()) return false;
  struct RoutePoint {
    double x, z, y, room;
  };
  std::vector<RoutePoint> points;
  for (const int64_t k : routeKeys) {
    const std::array<int, 2> ij = unkey(k);
    points.push_back(RoutePoint{x0_ + ij[0] * s, z0_ + ij[1] * s, cellByKey(k).height, clearance(ij[0], ij[1])});
  }
  RoutePoint& last = points.back();
  if (reached && goalKey == cellKey(ti, tj)) {
    last.x = target.x;
    last.z = target.z;
  }

  // Pulls the route taut: from each point, to the furthest one seen in a
  // straight line without passing closer to an edge than the route itself.
  RoutePoint from{start.x, start.z, start0.height, clearance(0, 0)};
  size_t index = 0;
  while (index < points.size()) {
    size_t far = index;
    double room = std::min(from.room, points[index].room);
    for (size_t m = index + 1; m < points.size(); ++m) {
      room = std::min(room, points[m].room);
      if (!lineClear(from.x, from.z, from.y, points[m].x, points[m].z, std::min(room, berth_), false)) break;
      far = m;
    }
    const RoutePoint& p = points[far];
    out.push_back(Vec3(p.x, p.y, p.z));
    from = p;
    index = far + 1;
  }
  approachSlope(Vec3(start.x, start0.height, start.z), out, hard);
  round(start.x, start.z, start0.height, hard + kRoundMargin * config.stepLength, out);
  markNarrow(start, out, narrow);
  approachNarrow(start, out, narrow);
  departNarrow(start, out, narrow);
  centerNarrow(out, narrow);
  alongWall(out);
  approachLedge(start, out);
  return true;
}

void PathPlanner::approachSlope(const Vec3& start, std::vector<Vec3>& points, double room) {
  const double s = size_;
  const double step = config_().stepLength;
  const double minUp = std::cos(kSlopeApproachMin);
  for (size_t k = 0; k < points.size(); ++k) {
    const Vec3& a = k == 0 ? start : points[k - 1];
    const Vec3& b = points[k];
    const double length = std::hypot(b.x - a.x, b.z - a.z);
    if (length < 1e-6) continue;
    const double dx = (b.x - a.x) / length;
    const double dz = (b.z - a.z) / length;
    // Where it enters the slope: the first cell that tilted after a flat
    // one.
    const int samples = std::max(static_cast<int>(std::ceil(length / (s / 2))), 1);
    bool flat = false;
    Cell* entry = nullptr;
    double t = 0;
    for (int n = 0; n <= samples && entry == nullptr; ++n) {
      t = static_cast<double>(n) / samples;
      Cell& c = cell(roundCell((a.x + (b.x - a.x) * t - x0_) / s),
                     roundCell((a.z + (b.z - a.z) * t - z0_) / s), a.y + (b.y - a.y) * t);
      if (!std::isfinite(c.height)) break;
      if (c.up >= kSlopeFlatCos) flat = true;
      else if (c.up < minUp && flat) entry = &c;
    }
    if (entry == nullptr) continue;
    // Its fall line, towards where the stretch goes; if it already goes
    // along it, nothing.
    const double h = std::hypot(entry->nx, entry->nz);
    if (h < 1e-6) continue;
    double ux = entry->nx / h;
    double uz = entry->nz / h;
    const double along = ux * dx + uz * dz;
    if (along < 0) {
      ux = -ux;
      uz = -uz;
    }
    if (std::fabs(along) > kSlopeAlignedCos) continue;
    const double ex = a.x + (b.x - a.x) * t;
    const double ez = a.z + (b.z - a.z) * t;
    // A slope, not a bump: one step further on, along that line, it keeps
    // changing that high.
    Cell& further = cell(roundCell((ex + ux * step - x0_) / s), roundCell((ez + uz * step - z0_) / s),
                         entry->height);
    if (!(std::fabs(further.height - entry->height) >= step * std::tan(kSlopeApproachMin))) continue;
    // If `a` is already close to the entry, instead of it (if not, it went
    // to it, came back and turned). The whole approach stretch: closer, it
    // turned already on the crest and entered without slowing down.
    const double approach = kSlopeApproach * step;
    const double before = (ex - a.x) * ux + (ez - a.z) * uz;
    const bool replace = k > 0 && before > 0 && before < approach * 1.5;
    const Vec3& from = replace ? (k > 1 ? points[k - 2] : start) : a;
    for (const double d : {approach, approach / 2}) {
      const double px = ex - ux * d;
      const double pz = ez - uz * d;
      Cell& pc = cell(roundCell((px - x0_) / s), roundCell((pz - z0_) / s), a.y);
      if (!std::isfinite(pc.height)) continue;
      if (!lineClear(from.x, from.z, from.y, px, pz, room, true) ||
          !lineClear(px, pz, pc.height, b.x, b.z, room, true))
        continue;
      const Vec3 p(px, pc.height, pz);
      if (replace) points[k - 1] = p;
      else {
        points.insert(points.begin() + static_cast<std::ptrdiff_t>(k), p);
        ++k;
      }
      break;
    }
  }
}

void PathPlanner::approachLedge(const Vec3& start, std::vector<Vec3>& points) {
  const LocomotionConfig& config = config_();
  if (!(config.ledgeWidth > 0)) return;
  const double s = size_;
  const double step = config.stepLength;
  auto at = [&](double x, double z, double y) {
    const int i = roundCell((x - x0_) / s);
    const int j = roundCell((z - z0_) / s);
    cell(i, j, y);
    return std::array<int, 2>{i, j};
  };
  for (size_t k = 0; k < points.size(); ++k) {
    const Vec3& a = k == 0 ? start : points[k - 1];
    const Vec3& b = points[k];
    // A stretch that arrives at the ledge: `b` on it (already on its line,
    // see alongWall) and `a` off it.
    const std::array<int, 2> bij = at(b.x, b.z, b.y);
    const std::array<int, 2> aij = at(a.x, a.z, a.y);
    if (!isLedge(bij[0], bij[1]) || isLedge(aij[0], aij[1])) continue;
    // The ledge at `b`: along it, towards where the route comes from
    // (towards `a`).
    Cell& c = cell(bij[0], bij[1], b.y);
    const int di = kAcross[c.ledgeAcross.value_or(0)][0];
    const int dj = kAcross[c.ledgeAcross.value_or(0)][1];
    const double across = std::hypot(di, dj);
    double ux = -dj / across;
    double uz = di / across;
    if ((a.x - b.x) * ux + (a.z - b.z) * uz < 0) {
      ux = -ux;
      uz = -uz;
    }
    // Along its line, from `b` backwards (no further than `a`) to where, a
    // ledge width further out, there is already ground at its height: there
    // it ends (the entrance). The cells don't say it: next to the corner of
    // the platform, with the drop diagonal, they are ledge too.
    const double ox = (-di / across) * c.ledgeWall.value_or(1);
    const double oz = (-dj / across) * c.ledgeWall.value_or(1);
    const double limit = (a.x - b.x) * ux + (a.z - b.z) * uz;
    double back = -1;
    for (double t = 0; t <= limit; t += s / 2) {
      origin_.set(b.x + ux * t + ox * config.ledgeWidth, b.y + config.groundProbeHeight,
                  b.z + uz * t + oz * config.ledgeWidth);
      ++raycasts;
      if (detector_.castDown(origin_, config.groundProbeHeight + config.maxStepDown, hit_) &&
          std::fabs(hit_.point.y - b.y) <= config.maxStepDown) {
        back = t;
        break;
      }
    }
    // The whole stretch is ledge: it already arrives along it.
    if (back < 0) continue;
    const double ex = b.x + ux * back;
    const double ez = b.z + uz * back;
    const double approach = kLedgeApproach * step;
    // What `a` is before the entrance (along, out of the ledge) and to the
    // side.
    const double before = (a.x - ex) * ux + (a.z - ez) * uz;
    const double side = std::fabs((a.x - ex) * uz - (a.z - ez) * ux);
    if (side < kLedgeInLine * step && before >= 0.5 * approach) continue;
    // If it is already close to the entrance, the point no further than
    // where it is (going back to turn gave turns); and instead of the point
    // before, if this one (of the route, not the exit) is less than an
    // approach from the entrance: if not, the route went to it, then to the
    // approach point and then to the ledge, in a zigzag.
    const double d0 = before <= 0 ? approach : std::min(approach, std::max(before, approach / 2));
    const bool replace = k > 0 && before > 0 && before < approach * 1.5;
    const Vec3& from = replace ? (k > 1 ? points[k - 2] : start) : a;
    const double off = (kLedgeApproachLine - kLedgeLine) * step;
    for (const double d : {d0, d0 / 2}) {
      const double px = ex + ux * d + ox * off;
      const double pz = ez + uz * d + oz * off;
      const std::array<int, 2> pij = at(px, pz, a.y);
      Cell& pc = cell(pij[0], pij[1], a.y);
      if (!std::isfinite(pc.height)) continue;
      if (!lineClear(from.x, from.z, from.y, px, pz, 0, false) ||
          !lineClear(px, pz, pc.height, b.x, b.z, 0, false))
        continue;
      if (replace) points[k - 1] = Vec3(px, pc.height, pz);
      else {
        points.insert(points.begin() + static_cast<std::ptrdiff_t>(k), Vec3(px, pc.height, pz));
        ++k;
      }
      break;
    }
  }
}

void PathPlanner::alongWall(std::vector<Vec3>& points) {
  const LocomotionConfig& config = config_();
  if (!(config.ledgeWidth > 0)) return;
  const double s = size_;
  const double wallHeight = std::min(LEDGE_WALL * config.stepLength, config.groundProbeHeight);
  for (Vec3& p : points) {
    const int i = roundCell((p.x - x0_) / s);
    const int j = roundCell((p.z - z0_) / s);
    cell(i, j, p.y);
    if (!isLedge(i, j)) continue;
    Cell& c = cell(i, j, 0);
    const int di = kAcross[c.ledgeAcross.value_or(0)][0];
    const int dj = kAcross[c.ledgeAcross.value_or(0)][1];
    const double length = std::hypot(di, dj) * c.ledgeWall.value_or(1);
    const double ax = di / length;
    const double az = dj / length;
    // From p, `t` m towards the wall: already the wall (or it starts inside
    // it).
    auto wallAt = [&](double t) {
      origin_.set(p.x + ax * t, c.height + config.groundProbeHeight, p.z + az * t);
      ++raycasts;
      if (!detector_.castDown(origin_, config.groundProbeHeight, hit_)) return false;
      return hit_.distance < 0 || hit_.point.y >= c.height + wallHeight;
    };
    double inside = 0;
    double outside = config.ledgeWidth + s;
    if (!wallAt(outside)) continue;
    for (int k = 0; k < kNarrowEdgeSteps + 1; ++k) {
      const double mid = (inside + outside) / 2;
      if (wallAt(mid)) outside = mid;
      else inside = mid;
    }
    const double move = (inside + outside) / 2 - kLedgeLine * config.stepLength;
    p.x += ax * move;
    p.z += az * move;
  }
}

void PathPlanner::departNarrow(const Vec3& start, std::vector<Vec3>& points, std::vector<bool>& narrow) {
  const double s = size_;
  const double step = config_().stepLength;
  for (size_t k = 0; k < points.size(); ++k) {
    if (!narrow[k] || (k + 1 < points.size() && narrow[k + 1])) continue;
    const Vec3& a = k == 0 ? start : points[k - 1];
    const Vec3& b = points[k];
    // It ends on the path (the destination is on it): nothing.
    if (isNarrow(roundCell((b.x - x0_) / s), roundCell((b.z - z0_) / s))) continue;
    // Where it leaves it: the last cell of the path on the stretch.
    const double length = std::hypot(b.x - a.x, b.z - a.z);
    const int samples = std::max(static_cast<int>(std::ceil(length / (s / 2))), 1);
    bool found = false;
    int ei = 0;
    int ej = 0;
    for (int n = samples; n >= 0 && !found; --n) {
      ei = roundCell((a.x + ((b.x - a.x) * n) / samples - x0_) / s);
      ej = roundCell((a.z + ((b.z - a.z) * n) / samples - z0_) / s);
      cell(ei, ej, b.y);
      found = isNarrow(ei, ej);
    }
    if (!found) continue;
    Cell& exitCell = cell(ei, ej, b.y);
    const int di = kAcross[exitCell.across.value_or(0)][0];
    const int dj = kAcross[exitCell.across.value_or(0)][1];
    // Without its middle (one side doesn't drop: it isn't really a narrow
    // path), nothing.
    Vec3 middle;
    if (!narrowMiddle(x0_ + ei * s, z0_ + ej * s, ei, ej, middle)) continue;
    // Along the path, towards `b`.
    double ux = -dj;
    double uz = di;
    const double u = std::hypot(ux, uz);
    ux /= u;
    uz /= u;
    const double along = (b.x - middle.x) * ux + (b.z - middle.z) * uz;
    if (along < 0) {
      ux = -ux;
      uz = -uz;
    }
    const double ahead = std::fabs(along);
    // How far the stretch departs from the middle of the path where it
    // leaves it.
    const double off = std::fabs((middle.x - a.x) * (b.z - a.z) - (middle.z - a.z) * (b.x - a.x)) /
                       std::max(length, 1e-6);
    if (off < kNarrowDepartInLine || ahead < 1e-3) continue;
    for (const double out : {kNarrowDepart * step, (kNarrowDepart * step) / 2}) {
      const double d = std::min(out, ahead);
      const double px = middle.x + ux * d;
      const double pz = middle.z + uz * d;
      Cell& pc = cell(roundCell((px - x0_) / s), roundCell((pz - z0_) / s), b.y);
      if (!std::isfinite(pc.height) || std::fabs(pc.height - exitCell.height) >= narrowDrop()) continue;
      if (!lineClear(a.x, a.z, a.y, px, pz, 0, false) ||
          !lineClear(px, pz, pc.height, b.x, b.z, 0, false))
        continue;
      points.insert(points.begin() + static_cast<std::ptrdiff_t>(k), Vec3(px, pc.height, pz));
      narrow.insert(narrow.begin() + static_cast<std::ptrdiff_t>(k), true);
      narrow[k + 1] = false;
      ++k;
      break;
    }
  }
}

void PathPlanner::centerNarrow(std::vector<Vec3>& points, const std::vector<bool>& narrow) {
  const double s = size_;
  for (size_t k = 0; k < points.size(); ++k) {
    // Only those of a stretch along it (crossing it, the middle is on its
    // line).
    const bool nextNarrow = k + 1 < narrow.size() ? narrow[k + 1] : false;
    if (!narrow[k] && !nextNarrow) continue;
    Vec3& p = points[k];
    const int i = roundCell((p.x - x0_) / s);
    const int j = roundCell((p.z - z0_) / s);
    cell(i, j, p.y);
    if (isNarrow(i, j)) narrowMiddle(p.x, p.z, i, j, p);
  }
}

bool PathPlanner::narrowMiddle(double x, double z, int i, int j, Vec3& out) {
  Cell& c = cell(i, j, 0);
  const int di = kAcross[c.across.value_or(0)][0];
  const int dj = kAcross[c.across.value_or(0)][1];
  const double length = std::hypot(di, dj);
  const double ax = di / length;
  const double az = dj / length;
  const double drop = narrowDrop();
  const LocomotionConfig& config = config_();
  // From (x, z), `t` m across: the ground drops (or there is none).
  auto drops = [&](double t) {
    origin_.set(x + ax * t, c.height + config.groundProbeHeight, z + az * t);
    ++raycasts;
    if (!detector_.castDown(origin_, config.groundProbeHeight + drop, hit_)) return true;
    return hit_.point.y < c.height - drop;
  };
  const double most = config.narrowWidth + size_;
  auto edge = [&](double sign) {
    double inside = 0;
    double outside = sign * most;
    if (!drops(outside)) return std::numeric_limits<double>::quiet_NaN();
    for (int k = 0; k < kNarrowEdgeSteps; ++k) {
      const double mid = (inside + outside) / 2;
      if (drops(mid)) outside = mid;
      else inside = mid;
    }
    return (inside + outside) / 2;
  };
  const double plus = edge(1);
  const double minus = edge(-1);
  // Without both edges, where it was asked: before `out` stayed as it came,
  // and whoever passed a new one received (0, 0) and put in the route a
  // point at the origin of the world.
  if (std::isnan(plus) || std::isnan(minus)) {
    out.x = x;
    out.z = z;
    return false;
  }
  const double middle = (plus + minus) / 2;
  out.x = x + ax * middle;
  out.z = z + az * middle;
  return true;
}

void PathPlanner::approachNarrow(const Vec3& start, std::vector<Vec3>& points, std::vector<bool>& narrow) {
  const double s = size_;
  const double step = config_().stepLength;
  for (size_t k = 0; k < points.size(); ++k) {
    if (!narrow[k] || (k > 0 && narrow[k - 1])) continue;
    const Vec3& a = k == 0 ? start : points[k - 1];
    const Vec3& b = points[k];
    // Where the narrow path starts on this stretch, and its direction along
    // (towards `b`).
    const double length = std::hypot(b.x - a.x, b.z - a.z);
    const int samples = std::max(static_cast<int>(std::ceil(length / (s / 2))), 1);
    double entry = -1;
    int ei = 0;
    int ej = 0;
    for (int n = 0; n <= samples && entry < 0; ++n) {
      ei = roundCell((a.x + ((b.x - a.x) * n) / samples - x0_) / s);
      ej = roundCell((a.z + ((b.z - a.z) * n) / samples - z0_) / s);
      cell(ei, ej, b.y);
      if (isNarrow(ei, ej)) entry = static_cast<double>(n) / samples;
    }
    // Already on it (the route leaves a cell of the path): nothing. The
    // point before stayed behind, and from the middle of a beam, with the
    // destination ahead, it turned, went back a few steps and turned again.
    if (entry < 0 || (k == 0 && entry == 0)) continue;
    const int di = kAcross[cell(ei, ej, b.y).across.value_or(0)][0];
    const int dj = kAcross[cell(ei, ej, b.y).across.value_or(0)][1];
    // The entrance, in the middle of the path (not in the centre of its
    // cell, which may be at its edge). Without it (one side doesn't drop:
    // it isn't really a narrow path), nothing.
    Vec3 middle;
    if (!narrowMiddle(x0_ + ei * s, z0_ + ej * s, ei, ej, middle)) continue;
    const double ex = middle.x;
    const double ez = middle.z;
    double ux = -dj;
    double uz = di;
    const double u = std::hypot(ux, uz);
    ux /= u;
    uz /= u;
    // Towards where it goes along the path: the last point followed on it
    // (the first may be right at the entrance).
    size_t last = k;
    while (last + 1 < points.size() && narrow[last + 1]) ++last;
    const Vec3& far = points[last];
    if ((far.x - ex) * ux + (far.z - ez) * uz < 0) {
      ux = -ux;
      uz = -uz;
    }
    const double approach = kNarrowApproach * step;
    // What arrives before the entrance, along the path, and what goes to the
    // side.
    const double before = (ex - a.x) * ux + (ez - a.z) * uz;
    const double side = std::fabs((a.x - ex) * uz - (a.z - ez) * ux);
    const bool inLine = side < kNarrowInLine * step;
    // Already arriving in line with it and from well before (from half an
    // approach if it also arrives at that point in line; if it turns on it,
    // from the whole one): nothing.
    const Vec3& prev = k > 1 ? points[k - 2] : start;
    const double incoming = std::hypot(a.x - prev.x, a.z - prev.z);
    const bool aligned =
        incoming > 1e-6 && ((a.x - prev.x) * ux + (a.z - prev.z) * uz) / incoming > kNarrowAlignedCos;
    if (inLine && before >= (aligned ? 0.5 : 0.8) * approach) continue;
    // In line but right beside the end (it arrives at that point diagonally):
    // the point before, further back.
    const bool replace = inLine && k > 0;
    const Vec3& from = replace ? (k > 1 ? points[k - 2] : start) : a;
    // The whole approach stretch, unless that point is very close to where
    // it already is (going back a little to turn at once gave turns round
    // the point): then no further back than where it is. If it doesn't fit,
    // half.
    const bool close = std::hypot(a.x - (ex - ux * approach), a.z - (ez - uz * approach)) < approach / 2;
    const double back = replace || before <= 0 || !close
                            ? approach
                            : std::min(approach, std::max(before, approach / 2));
    for (const double backStep : {back, back / 2}) {
      const double px = ex - ux * backStep;
      const double pz = ez - uz * backStep;
      Cell& pc = cell(roundCell((px - x0_) / s), roundCell((pz - z0_) / s), a.y);
      if (!std::isfinite(pc.height)) continue;
      if (!lineClear(from.x, from.z, from.y, px, pz, 0, false) ||
          !lineClear(px, pz, pc.height, b.x, b.z, 0, false))
        continue;
      if (replace) {
        points[k - 1] = Vec3(px, pc.height, pz);
      } else {
        points.insert(points.begin() + static_cast<std::ptrdiff_t>(k), Vec3(px, pc.height, pz));
        narrow.insert(narrow.begin() + static_cast<std::ptrdiff_t>(k), false);
        ++k;
      }
      break;
    }
  }
}

void PathPlanner::markNarrow(const Vec3& start, const std::vector<Vec3>& points, std::vector<bool>& narrow) {
  narrow.clear();
  const double s = size_;
  const bool on = config_().narrowWidth > 0;
  double ax = start.x;
  double az = start.z;
  for (const Vec3& p : points) {
    bool found = false;
    const int samples = std::max(static_cast<int>(std::ceil(std::hypot(p.x - ax, p.z - az) / (s / 2))), 1);
    for (int n = 0; n <= samples && on && !found; ++n) {
      const double t = static_cast<double>(n) / samples;
      const int i = roundCell((ax + (p.x - ax) * t - x0_) / s);
      const int j = roundCell((az + (p.z - az) * t - z0_) / s);
      cell(i, j, p.y);
      found = isNarrow(i, j) && !acrossNarrow(i, j, p.x - ax, p.z - az);
    }
    narrow.push_back(found);
    ax = p.x;
    az = p.z;
  }
}

void PathPlanner::round(double x0, double z0, double y0, double room, std::vector<Vec3>& points) {
  const double s = size_;
  std::vector<Vec3> route;
  route.push_back(Vec3(x0, y0, z0));
  for (const Vec3& p : points) route.push_back(p);
  for (int pass = 0; pass < kRoundPasses; ++pass) {
    std::vector<Vec3> next;
    next.push_back(route[0]);
    for (size_t k = 1; k + 1 < route.size(); ++k) {
      const Vec3& a = route[k - 1];
      const Vec3& p = route[k];
      const Vec3& b = route[k + 1];
      Vec3 cutA = p.clone();
      cutA.lerp(a, std::min(kRoundCut, kRoundMaxCut * s / std::max(p.distanceTo(a), 1e-6)));
      Vec3 cutB = p.clone();
      cutB.lerp(b, std::min(kRoundCut, kRoundMaxCut * s / std::max(p.distanceTo(b), 1e-6)));
      if (!lineClear(cutA.x, cutA.z, p.y, cutB.x, cutB.z, room, false)) {
        next.push_back(p);
        continue;
      }
      cutA.y = cell(roundCell((cutA.x - x0_) / s), roundCell((cutA.z - z0_) / s), p.y).height;
      cutB.y = cell(roundCell((cutB.x - x0_) / s), roundCell((cutB.z - z0_) / s), p.y).height;
      next.push_back(cutA);
      next.push_back(cutB);
    }
    next.push_back(route.back());
    route = next;
  }
  points.clear();
  for (size_t k = 1; k < route.size(); ++k) points.push_back(route[k]);
}

PathPlanner::Cell& PathPlanner::cell(int i, int j, double near) {
  const int64_t k = cellKey(i, j);
  auto it = cells_.find(k);
  if (it != cells_.end()) return it->second;
  const LocomotionConfig& config = config_();
  const double top = (std::isfinite(near) ? near : 0) + config.groundProbeHeight;
  origin_.set(x0_ + i * size_, top, z0_ + j * size_);
  ++raycasts;
  const bool found = detector_.castDown(origin_, config.groundProbeHeight + config.groundProbeDepth, hit_);
  Cell c;
  c.height = found ? hit_.point.y : -std::numeric_limits<double>::infinity();
  c.i = i;
  c.j = j;
  c.up = found ? hit_.normal.y : 1;
  c.nx = found ? hit_.normal.x : 0;
  c.nz = found ? hit_.normal.z : 0;
  auto inserted = cells_.emplace(k, std::move(c));
  return inserted.first->second;
}

PathPlanner::Cell& PathPlanner::cellByKey(int64_t k) {
  auto it = cells_.find(k);
  if (it == cells_.end()) it = cells_.emplace(k, Cell{}).first;
  return it->second;
}

bool PathPlanner::isSteep(Cell& c) {
  if (c.steep.has_value()) return *c.steep;
  c.steep = false;
  const LocomotionConfig& config = config_();
  if (!(config.maxSlope < 90) || !std::isfinite(c.height)) return false;
  const double angle = (config.maxSlope * kPi) / 180;
  if (c.up >= std::cos(angle)) return false;
  const double most = std::tan(angle);
  std::vector<double> heights;
  for (const std::array<int, 2>& dir : kAcross) {
    heights.clear();
    for (int k = -kSlopeCells; k <= kSlopeCells; ++k)
      heights.push_back(k == 0 ? c.height : cell(c.i + k * dir[0], c.j + k * dir[1], c.height).height);
    bool allFinite = true;
    for (const double h : heights)
      if (!std::isfinite(h)) allFinite = false;
    if (!allFinite) continue;
    double total = 0;
    double jump = 0;
    for (size_t k = 1; k < heights.size(); ++k) {
      const double change = std::fabs(heights[k] - heights[k - 1]);
      total += change;
      jump = std::max(jump, change);
    }
    if (jump >= kSlopeStepShare * total) continue;
    const double rise = std::fabs(heights.back() - heights.front());
    if (rise / (2 * kSlopeCells * size_ * std::hypot(dir[0], dir[1])) > most) {
      c.steep = true;
      break;
    }
  }
  return *c.steep;
}

PathPlanner::Cell* PathPlanner::cellAt(int i, int j) {
  auto it = cells_.find(cellKey(i, j));
  return it == cells_.end() ? nullptr : &it->second;
}

bool PathPlanner::canStep(Cell& a, Cell& b) {
  if (!std::isfinite(b.height)) return false;
  if (isSteep(b)) return false;
  const double rise = b.height - a.height;
  const LocomotionConfig& c = config_();
  return rise <= c.maxStepUp && rise >= -c.maxStepDown;
}

int PathPlanner::gapLink(int i, int j, int d, double hard) {
  const LocomotionConfig& config = config_();
  const double widest =
      kGapShare * std::max({config.maxGapStep, config.maxGapJump, config.maxGapJumpRun});
  if (!(widest > 0)) return 0;
  Cell& c = cell(i, j, 0);
  if (!c.gaps.has_value()) {
    c.gaps = std::vector<int>();
    c.jumps = std::vector<char>();
    c.widths = std::vector<double>();
  }
  if (static_cast<int>(c.gaps->size()) <= d) c.gaps->resize(d + 1, -1);
  const int known = (*c.gaps)[d];
  if (known >= 0) return known;
  (*c.gaps)[d] = 0;
  // From a narrow path, no: next to where it joins a platform, it saw a
  // diagonal shortcut over the void.
  if (!std::isfinite(c.height) || isEdge(i, j)) return 0;
  // A dip, also from a cell next to an edge (not from it: the lip of a
  // crevice is often steep): the rock on each side of a crevice is often
  // this narrow, and it didn't cross it.
  const double room = clearance(i, j);
  const double length = kNeighbors[d][2] * size_;
  const int most = static_cast<int>(std::ceil((widest / kGapShare + 2 * hard) / length)) + 2;
  if (room >= hard && gapAcross(i, j, d, hard, config.maxStepDown, widest, most) > 0) return (*c.gaps)[d];
  const double dip = GAP_DIP * config.stepLength;
  const double near = std::min(hard, size_);
  // Up to what it jumps, as a gap: from firm ground to firm ground, a
  // crevice between rounded rocks is often wider than a step.
  if (room >= near && dip < config.maxStepDown && config.maxGapStep > 0)
    gapAcross(i, j, d, near, dip, widest, most);
  return (*c.gaps)[d];
}

int PathPlanner::gapAcross(int i, int j, int d, double hard, double drop, double widest, int most) {
  const LocomotionConfig& config = config_();
  Cell& c = cell(i, j, 0);
  const int di = static_cast<int>(kNeighbors[d][0]);
  const int dj = static_cast<int>(kNeighbors[d][1]);
  int gapFrom = 0;
  int gapTo = 0;
  const double steep = steepCos();
  for (int k = 1; k <= most; ++k) {
    Cell& n = cell(i + k * di, j + k * dj, c.height);
    // Also ground steeper than maxSlope at its height (the lip of a crevice
    // between rounded rocks): it isn't stood on, and it is part of the gap.
    if (!(n.height >= c.height - drop) || (n.up < steep && n.height <= c.height + config.maxStepUp)) {
      if (gapTo > 0) return 0;  // another change of level past the gap
      if (gapFrom == 0) gapFrom = k;
      continue;
    }
    if (n.height > c.height + config.maxStepUp) return 0;
    if (gapFrom == 0) continue;  // on this side, next to the edge
    if (gapTo == 0) gapTo = k;
    if (k == gapTo && cornerCut(i, j, di, dj, gapFrom, gapTo, c.height)) return 0;
    const int ni = i + k * di;
    const int nj = j + k * dj;
    if (isEdge(ni, nj) || clearance(ni, nj) < hard || apart(ni, nj) < hard) continue;
    const double width = gapWidth(i, j, di, dj, gapFrom, gapTo, c.height, drop);
    if (!c.gaps.has_value()) c.gaps = std::vector<int>();
    if (static_cast<int>(c.gaps->size()) <= d) c.gaps->resize(d + 1, -1);
    if (width <= widest) {
      (*c.gaps)[d] = k;
      if (!c.jumps.has_value()) c.jumps = std::vector<char>();
      if (static_cast<int>(c.jumps->size()) <= d) c.jumps->resize(d + 1, 0);
      (*c.jumps)[d] = width > kGapShare * config.maxGapStep ? 1 : 0;
      if (!c.widths.has_value()) c.widths = std::vector<double>();
      if (static_cast<int>(c.widths->size()) <= d) c.widths->resize(d + 1, 0);
      (*c.widths)[d] = width;
    }
    return (*c.gaps)[d] >= 0 ? (*c.gaps)[d] : 0;
  }
  return 0;
}

double PathPlanner::gapWidth(int i, int j, int di, int dj, int from, int to, double ground, double drop) {
  const LocomotionConfig& config = config_();
  const double s = size_;
  const double x = x0_ + i * s;
  const double z = z0_ + j * s;
  const double length = std::hypot(di, dj) * s;
  const double ux = (di * s) / length;
  const double uz = (dj * s) / length;
  const double steep = steepCos();
  auto level = [&](double t) {
    origin_.set(x + ux * t, ground + config.groundProbeHeight, z + uz * t);
    ++raycasts;
    const bool found = detector_.castDown(origin_, config.groundProbeHeight + config.groundProbeDepth, hit_);
    return found && hit_.point.y >= ground - drop && hit_.normal.y >= steep;
  };
  auto edge = [&](double lo, double hi, bool loLevel) {
    for (int k = 0; k < kGapEdgeSteps; ++k) {
      const double mid = (lo + hi) / 2;
      if (level(mid) == loLevel) lo = mid;
      else hi = mid;
    }
    return (lo + hi) / 2;
  };
  return edge((to - 1) * length, to * length, false) - edge((from - 1) * length, from * length, true);
}

bool PathPlanner::cornerCut(int i, int j, int di, int dj, int from, int to, double ground) {
  if (di == 0 || dj == 0) return false;
  const double down = config_().maxStepDown;
  auto level = [&](int ci, int cj) { return cell(ci, cj, ground).height >= ground - down; };
  // The last cell before the gap and the first after it; from each, the one
  // beside it in X and the one beside it in Z, towards the gap.
  const int ai = i + (from - 1) * di;
  const int aj = j + (from - 1) * dj;
  const int bi = i + to * di;
  const int bj = j + to * dj;
  const bool leaveX = level(ai + di, aj);
  const bool leaveZ = level(ai, aj + dj);
  const bool landX = level(bi - di, bj);
  const bool landZ = level(bi, bj - dj);
  return leaveX != leaveZ && landX != landZ && leaveX != landX;
}

bool PathPlanner::isEdge(int i, int j) {
  Cell& c = cell(i, j, 0);
  if (c.edge.has_value()) return *c.edge;
  bool edge = !std::isfinite(c.height);
  for (int n = 0; n < 4 && !edge; ++n) {
    const int di = kNeighbors[n][0];
    const int dj = kNeighbors[n][1];
    Cell& other = cell(i + di, j + dj, c.height);
    edge = !canStep(c, other) || !canStep(other, c);
  }
  c.edge = edge;
  return edge;
}

bool PathPlanner::onNarrow(int i, int j, double hard) {
  if (!(config_().narrowWidth > 0) && !(config_().ledgeWidth > 0)) return false;
  if (isEdge(i, j)) return isNarrow(i, j) || isLedge(i, j);
  Cell& c = cell(i, j, 0);
  if (c.nearNarrow.has_value()) return *c.nearNarrow;
  const double reach = hard + size_;
  const int r = static_cast<int>(std::ceil(reach / size_));
  bool near = false;
  for (int di = -r; di <= r && !near; ++di) {
    for (int dj = -r; dj <= r && !near; ++dj) {
      if (std::hypot(di, dj) * size_ > reach) continue;
      // At the same height: the path, not the ground below beside it.
      Cell& n = cell(i + di, j + dj, c.height);
      if (!canStep(c, n) || !canStep(n, c) || !(std::fabs(n.height - c.height) < narrowDrop())) continue;
      if (isNarrow(i + di, j + dj)) near = true;
      else if (isLedge(i + di, j + dj)) {
        c.nearLedge = true;
        near = true;
      }
    }
  }
  c.nearNarrow = near;
  return near;
}

bool PathPlanner::acrossNarrow(int i, int j, double dx, double dz) {
  const double length = std::hypot(dx, dz);
  if (length < 1e-6) return false;
  const int di = kAcross[cell(i, j, 0).across.value_or(0)][0];
  const int dj = kAcross[cell(i, j, 0).across.value_or(0)][1];
  return std::fabs(dx * di + dz * dj) / (length * std::hypot(di, dj)) > kNarrowSideCos;
}

double PathPlanner::narrowDrop() { return NARROW_DROP * config_().stepLength; }

bool PathPlanner::alongNarrow(int ai, int aj, int bi, int bj) {
  // Only going to a destination on a narrow path: crossing a low one over
  // (passing to the other side), yes.
  if (!narrowEnds_ || !(config_().narrowWidth > 0)) return true;
  Cell& a = cell(ai, aj, 0);
  Cell& b = cell(bi, bj, a.height);
  if (!(std::fabs(b.height - a.height) >= narrowDrop())) return true;
  const int si = bi - ai;
  const int sj = bj - aj;
  const double length = std::hypot(si, sj);
  struct Check {
    int i, j;
    Cell* cell;
  };
  for (const Check ch : {Check{ai, aj, &a}, Check{bi, bj, &b}}) {
    if (!isNarrow(ch.i, ch.j)) continue;
    const int di = kAcross[ch.cell->across.value_or(0)][0];
    const int dj = kAcross[ch.cell->across.value_or(0)][1];
    if (std::fabs(si * di + sj * dj) / (length * std::hypot(di, dj)) > kNarrowSideCos) return false;
  }
  return true;
}

bool PathPlanner::isNarrow(int i, int j) {
  const double width = config_().narrowWidth;
  if (!(width > 0)) return false;
  Cell& c = cell(i, j, 0);
  if (c.narrow.has_value()) return *c.narrow;
  bool narrow = false;
  if (std::isfinite(c.height)) {
    for (size_t a = 0; a < kAcross.size(); ++a) {
      const int di = kAcross[a][0];
      const int dj = kAcross[a][1];
      const double length = std::hypot(di, dj) * size_;
      const int most = static_cast<int>(std::floor(width / length)) + 2;
      const int da = dropAt(i, j, c, di, dj, most);
      const int db = da > 0 ? dropAt(i, j, c, -di, -dj, most) : 0;
      if (db > 0 && (da + db - 2) * length < width) {
        narrow = true;
        c.across = static_cast<int>(a);
        break;
      }
    }
  }
  c.narrow = narrow;
  return narrow;
}

bool PathPlanner::isLedge(int i, int j) {
  const LocomotionConfig& config = config_();
  const double width = config.ledgeWidth;
  if (!(width > 0)) return false;
  Cell& c = cell(i, j, 0);
  if (c.ledge.has_value()) return *c.ledge;
  bool ledge = false;
  if (std::isfinite(c.height)) {
    for (size_t a = 0; a < kAcross.size(); ++a) {
      const int di = kAcross[a][0];
      const int dj = kAcross[a][1];
      const double length = std::hypot(di, dj) * size_;
      const int most = static_cast<int>(std::floor(width / length)) + 2;
      for (const int sign : {1, -1}) {
        const BoundResult drop = boundAt(i, j, c, sign * di, sign * dj, most);
        if (drop.kind != BoundResult::Kind::kDrop) continue;
        const BoundResult wall = boundAt(i, j, c, -sign * di, -sign * dj, most);
        if (wall.kind == BoundResult::Kind::kWall && (drop.k + wall.k - 2) * length < width) {
          ledge = true;
          c.ledgeAcross = static_cast<int>(a);
          c.ledgeWall = -sign;
          break;
        }
      }
      if (ledge) break;
    }
  }
  c.ledge = ledge;
  return ledge;
}

PathPlanner::BoundResult PathPlanner::boundAt(int i, int j, Cell& c, int di, int dj, int most) {
  const LocomotionConfig& config = config_();
  const double wall = std::min(LEDGE_WALL * config.stepLength, config.groundProbeHeight);
  for (int k = 1; k <= most; ++k) {
    Cell& n = cell(i + k * di, j + k * dj, c.height);
    if (!(n.height >= c.height - config.maxStepDown)) return BoundResult{k, BoundResult::Kind::kDrop};
    if (n.height >= c.height + wall) return BoundResult{k, BoundResult::Kind::kWall};
    if (std::fabs(n.height - c.height) >= narrowDrop()) return BoundResult{k, BoundResult::Kind::kNone};
  }
  return BoundResult{0, BoundResult::Kind::kNone};
}

int PathPlanner::dropAt(int i, int j, Cell& c, int di, int dj, int most) {
  const double drop = narrowDrop();
  Cell* previous = &c;
  for (int k = 1; k <= most; ++k) {
    Cell& n = cell(i + k * di, j + k * dj, previous->height);
    if (!(n.height > previous->height - drop)) return k;
    if (n.height >= previous->height + drop) return 0;
    previous = &n;
  }
  return 0;
}

double PathPlanner::clearance(int i, int j) {
  Cell& c = cell(i, j, 0);
  if (!std::isnan(c.clearance)) return c.clearance;
  const double apartValue = apart(i, j);
  const int r = static_cast<int>(std::ceil(berth_ / size_));
  double nearest = std::numeric_limits<double>::infinity();
  for (int di = -r; di <= r; ++di) {
    for (int dj = -r; dj <= r; ++dj) {
      const double d = std::hypot(di, dj) * size_;
      if (d > berth_ || d >= nearest) continue;
      // From the height of this cell: those around it, if they weren't
      // known yet.
      cell(i + di, j + dj, c.height);
      if (isEdge(i + di, j + dj)) nearest = d;
    }
  }
  c.clearance = std::min(nearest, apartValue);
  return c.clearance;
}

double PathPlanner::apart(int i, int j) {
  Cell& c = cell(i, j, 0);
  if (!std::isnan(c.apart)) return c.apart;
  c.apart = (blockers_ != nullptr && std::isfinite(c.height))
                ? blockers_->distance(x0_ + i * size_, z0_ + j * size_, c.height + config_().maxStepUp,
                                      c.height + height_())
                : std::numeric_limits<double>::infinity();
  return c.apart;
}

bool PathPlanner::lineClear(double ax, double az, double ay, double bx, double bz, double room,
                            bool ignoreEnds) {
  const double s = size_;
  const double length = std::hypot(bx - ax, bz - az);
  const int samples = std::max(static_cast<int>(std::ceil(length / (s / 2))), 1);
  const double spacing = length / samples;
  int pi = roundCell((ax - x0_) / s);
  int pj = roundCell((az - z0_) / s);
  Cell* previous = &cell(pi, pj, ay);
  // The last sample without an edge beside it (from where it would jump a
  // dip) and up to where, past one, it doesn't look at the edges.
  int takeoff = isEdge(pi, pj) ? -1 : 0;
  Cell* takeoffCell = previous;
  int lipUntil = -1;
  for (int n = 1; n <= samples; ++n) {
    const double t = static_cast<double>(n) / samples;
    const int i = roundCell((ax + (bx - ax) * t - x0_) / s);
    const int j = roundCell((az + (bz - az) * t - z0_) / s);
    Cell* c = &cell(i, j, previous->height);
    const double fromEnd = std::min(t, 1 - t) * length;
    const bool blocked =
        (c != previous && (!canStep(*previous, *c) || !alongNarrow(pi, pj, i, j))) ||
        (!(ignoreEnds && fromEnd <= room + s) && n > lipUntil && clearance(i, j) < room);
    if (blocked) {
      const int lip = static_cast<int>(std::ceil((room + s) / spacing));
      const int land =
          takeoff >= 0 ? dipAcross(ax, az, bx, bz, samples, takeoff, *takeoffCell, n - lip, ignoreEnds) : -1;
      if (land < 0) return false;
      n = land;
      lipUntil = land + lip;
      const double lt = static_cast<double>(land) / samples;
      pi = roundCell((ax + (bx - ax) * lt - x0_) / s);
      pj = roundCell((az + (bz - az) * lt - z0_) / s);
      previous = &cell(pi, pj, takeoffCell->height);
      continue;
    }
    pi = i;
    pj = j;
    // A collider, not even next to the destination (if it is inside one,
    // the route ends at its edge); next to the exit yes (it may be close
    // against it).
    if (!(ignoreEnds && t * length <= room + s) && apart(i, j) < room) return false;
    if (!isEdge(i, j)) {
      takeoff = n;
      takeoffCell = c;
    }
    previous = c;
  }
  return true;
}

double PathPlanner::steepCos() {
  const double max = config_().maxSlope;
  return max < 90 ? std::cos((max * kPi) / 180) : -std::numeric_limits<double>::infinity();
}

int PathPlanner::dipAcross(double ax, double az, double bx, double bz, int samples, int from, Cell& base,
                           int first, bool ignoreEnds) {
  const LocomotionConfig& config = config_();
  const double dip = GAP_DIP * config.stepLength;
  if (!(config.maxGapStep > 0) || !(dip < config.maxStepDown)) return -1;
  const double s = size_;
  const double spacing = std::hypot(bx - ax, bz - az) / samples;
  const double widest = kGapShare * config.maxGapStep;
  const int most =
      std::min(samples, from + static_cast<int>(std::ceil((widest + 2 * (clearanceNeeded_() + s)) / spacing)) + 1);
  double lowest = std::numeric_limits<double>::infinity();
  Cell* previous = &base;
  std::vector<double> heights;
  std::vector<char> firms;
  const double steep = steepCos();
  for (int n = from + 1; n <= most; ++n) {
    const double t = static_cast<double>(n) / samples;
    const int i = roundCell((ax + (bx - ax) * t - x0_) / s);
    const int j = roundCell((az + (bz - az) * t - z0_) / s);
    Cell* c = &cell(i, j, previous->height);
    // Without ground, a gap (see gapLink); higher than it climbs, a wall.
    if (!std::isfinite(c->height) || c->height > base.height + config.maxStepUp) return -1;
    heights.push_back(c->height);
    firms.push_back(c->up >= steep ? 1 : 0);
    previous = c;
    lowest = std::min(lowest, c->height);
    const bool level = c->height >= base.height - config.maxStepDown && !isSteep(*c) && c->up >= steep;
    if (!level || !(lowest < std::min(base.height, c->height) - dip)) continue;
    if (isEdge(i, j) && !(ignoreEnds && n == samples)) continue;
    // What is left deeper than both sides: from the first sample like that
    // to the last.
    const double bottom = std::min(base.height, c->height) - dip;
    int start = -1;
    for (size_t k = 0; k < heights.size(); ++k) {
      if (heights[k] < bottom) {
        start = static_cast<int>(k);
        break;
      }
    }
    if (start < 0) return -1;  // unreachable: some height is below `bottom` (see `lowest`)
    // From firm ground to firm ground: from the last firm sample before the
    // dip (or the exit one) to the first after it.
    auto firmAt = [&](int k) { return firms[k] != 0 && heights[k] >= bottom; };
    int before = start - 1;
    while (before >= 0 && !firmAt(before)) --before;
    int after = start + 1;
    while (after < static_cast<int>(heights.size()) - 1 && (heights[after] < bottom || !firmAt(after)))
      ++after;
    if (from + 1 + start < first || (after - before - 1) * spacing > widest) return -1;
    return n;
  }
  return -1;
}

}  // namespace loco
