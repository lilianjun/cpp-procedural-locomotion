// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/StairPlanner.ts.
#include "loco/locomotion/stair_planner.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "loco/math.h"

namespace loco {
namespace {

// Jump in height between two samples of the ground that counts as an edge
// (x foot length).
constexpr double kEdgeHeight = 0.12;
// Spacing of the samples of the profile (x foot length): the edges are then
// located by bisection.
constexpr double kSampleSpacing = 0.25;
// Margin between the foot and an edge (x foot length).
constexpr double kEdgeMargin = 0.1;
// Without a measure of the foot on the model's mesh (see measureFeet): the
// heel sticks out this much behind the ankle, and the toes this much ahead of
// the toe joint (x foot length).
constexpr double kHeelBack = 0.3;
constexpr double kToeTip = 0.35;
// The profile starts this far behind the foot that takes off and ends this
// far beyond the landing (x stepLength).
constexpr double kLookBehind = 1;
constexpr double kLookAhead = 1;
// On treads longer than this (x stepLength) the line over the stairs is flat,
// except near the edges.
constexpr double kLineReach = 0.5;
// Half the distance over which the slope of the line is measured (x foot
// length).
constexpr double kSlopeSpan = 0.5;
// Time for the body to start or stop following the line over the stairs (s).
constexpr double kBlendTime = 0.3;
// To know which way the edge of a wall (or a drop it can't step down) runs,
// it looks for it again this far to one side (x foot length), within this
// distance before and after (x foot length).
constexpr double kWallSide = 2;
constexpr double kWallSearch = 4;
// Bisection steps to locate that second point of the edge.
constexpr int kWallRefineSteps = 8;
// It brakes before the wall where it would cross its edge within this
// distance of the point found (x stepLength), or less if the edge ends before
// (a corner).
constexpr double kWallExtent = 1.5;
// Where it didn't see the edge end, it assumes it goes on this much further
// than it measured (x its extent).
constexpr double kWallAssumed = 2;
// If it can't find the edge again to the sides, it looks for its direction
// this far around the point (x foot length).
constexpr double kWallAround = 1;
// To check an edge, it looks this far in front of it and behind it (x foot
// length).
constexpr double kWallProbe = 0.5;
// An edge found still on ground it stands on is moved on to where that ends,
// up to this far (x foot length; see toEdge).
constexpr double kEdgeRefine = 1;
// Closer than this to where the ground stops being stood on (m), a point
// found is already at the edge.
constexpr double kEdgeEpsilon = 0.005;
// Bisection steps to find where the edge ends, if it ends within `WALL_SIDE`.
constexpr int kWallEndSteps = 5;
// Coming at the wall at an angle, the toes keep off it as if it came at less
// than this angle off its normal (cosine): more askew, the landing would have
// to stay far behind.
constexpr double kWallMinCos = 0.2;
// It brakes only when going towards the wall (cosine with its normal above
// this). Almost along it, only once it is about to be closer than allowed
// (see `wallAhead`).
constexpr double kWallAheadCos = 0.02;
// A slope steeper than `maxSlope` is measured this far on each side of the
// point (x stepLength; see lookFarAhead).
constexpr double kSteepSpan = 0.5;
// Ground with a normal less vertical than this (cosine; 5 degrees) is a
// slope, not a tread (see aheadSlope).
const double kSlopeTilted = std::cos((5 * kPi) / 180.0);
// It forgets the wall once the stance foot is farther than this from it
// (x stepLength).
constexpr double kWallForget = 2;
// The look for a wall far ahead goes one step further than needed, so the
// next step doesn't repeat it if it keeps going in the same direction (within
// this angle; cosine).
const double kLookedSameCos = std::cos((10 * kPi) / 180.0);
// That step further (x `stride`), and a little more: the stance foot advances
// more or less than the body.
constexpr double kFarStrides = 1.25;
// Before braking at a remembered edge (or keeping a foot off it), it looks at
// the ground this far beyond it (x foot length) where it would cross it: if
// it can step there, the edge has a gap (a beam or a narrow wall leaves from
// it) and it goes on.
constexpr double kGapProbe = 0.3;
// On a narrow path, going almost along it (cosine with the normal of its side
// below this: within 15 degrees of the path) it doesn't brake for its sides;
// going towards one, it stops this far from its edge (x foot length): the
// feet, together under the body, stay on it.
const double kNarrowAlongCos = std::sin((15 * kPi) / 180.0);
constexpr double kNarrowEdgeRoom = 0.25;
// Gaps it steps across (`maxGapStep`): it looks for the ground on the other
// side every this much (x foot length), and then where it starts by
// bisection, in this many steps.
constexpr double kGapSample = 0.25;
constexpr int kGapRefineSteps = 3;
// A gap this much wider than `maxGapStep` (x foot length) still counts: what
// the edges are located to.
constexpr double kGapTolerance = 0.1;
// Most rays it looks for the other side of a gap with, before locating it
// (wider gaps, more spaced).
constexpr double kGapMaxSamples = 16;
// It jumps across a gap (`maxGapJump`) only going at it within this angle of
// square on (cosine; 35 degrees), and stopped at most this far from its edge,
// beyond where it stops in front of it (x foot length).
const double kJumpMinCos = std::cos((35 * kPi) / 180.0);
// Standing at the edge (see `gapJump`), up to this much off it (the way the
// route goes; the width is measured that way): at the edge of a curved
// crevice, the route went 40 degrees off the edge it found, and it stood
// there.
const double kJumpStandingCos = std::cos((50 * kPi) / 180.0);
// Moving (see `gapAhead`), a gap still counts as ahead with the root over it
// up to this fraction of its width: braking late before a crevice it saw
// late, the root went a few centimetres past the edge just as the foot landed
// at it, the jump it had decided was off then, and it went on over the
// crevice without jumping or braking.
constexpr double kJumpOver = 0.5;
constexpr double kJumpEdgeSlack = 1;
// Faster than walkSpeed, a gap it jumps across has to be seen in time to take
// off before it (or brake): between the point it looked at far ahead the step
// before and the one now, it also looks at the ground every `maxGapStep` (a
// gap wider than that falls between two of them; a narrower one, it steps
// across).
constexpr double kGapScanSpeed = 1;
// Across a gap, the longest step (ankle to ankle, along the way it goes):
// from the stance foot just before the edge to the landing just past the
// other one, over the widest gap (`maxGapStep`), and this much more
// (x foot length).
constexpr double kGapStepSlack = 0.4;
// Before a gap it crosses, with the step it would take landing in it (and
// going on at least this much past the stance foot, x stepLength: not stepping
// in place), it puts the foot just before the edge or crosses it, whichever is
// closer in proportion to that step. Crossing, the step can be up to
// `gapReach` long or, running, GAP_STRETCH times that step (see `gapStretch`;
// walking, a longer step sank the hips more than slowing down). If it stops
// at the edge with a step so short that the next one, with the body going on
// as before (about two steps minus this one), would be longer than that, it
// slows down to GAP_WAIT_SPEED (x walkSpeed) until it crosses (`gapWait`):
// the next step was 1.2-1.5 m long. If it can't slow down before the edge (it
// saw the gap late), it crosses with a step up to GAP_STRETCH times as long:
// the body passed over the gap with both feet behind it.
constexpr double kGapMinAdvance = 0.25;
// A dip under the landing it crosses (see `crossDip`): the ground is looked
// at every 1 / DIP_SAMPLES of `maxGapStep`.
constexpr double kDipSamples = 8;
// Its sides, at most this much below the stance foot (x GAP_DIP; not the face
// of the dip, sloping up to the far one).
constexpr double kDipRim = 2;
// Looking for firm ground for a foot (see `firmLanding`): every this much
// along the step (x foot length).
constexpr double kFirmSample = 0.5;
// ...and up to this far to each side (x foot length), each metre to a side
// costing this many along the step.
constexpr double kFirmSide = 0.5;
constexpr double kFirmSideCost = 1.5;
// ...never closer than this to the stance foot (ankle to ankle, x foot
// length).
constexpr double kFirmApart = 0.6;
// ...and, with the body still, first the spots no farther than this from it
// (x gapReach), or with it between the two feet: as close as
// LocomotionController holds the body up over a gap beside a foot
// (BRIDGE_NEAR).
constexpr double kRootNear = 0.5;
constexpr double kGapStretch = 1.35;
// Jumping a gap, the other side can be this much lower than a step down
// (x `maxStepDown`): from the higher rock of a crevice to a lower one, 35 cm
// below with a step down of 32, it didn't see where to land and stood at the
// edge.
constexpr double kJumpDrop = 2;
constexpr double kGapWaitSpeed = 0.4;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

}  // namespace

StairPlanner::StairPlanner(GroundDetector& detector, const LocomotionConfig& config, double footLength,
                           const FootExtent* extent)
    : config_(config), detector_(detector), footLength_(footLength), extent_(extent) {}

double StairPlanner::edgeHeight() const { return kEdgeHeight * footLength_; }

double StairPlanner::heelBack() const {
  return extent_ != nullptr ? extent_->back : kHeelBack * footLength_;
}

double StairPlanner::toeFront() const {
  return extent_ != nullptr ? extent_->front : (1 + kToeTip) * footLength_;
}

double StairPlanner::gapReach() const {
  const double margin = kEdgeMargin * footLength_;
  return gapWidth() + 2 * margin + toeFront() + heelBack() + kGapStepSlack * footLength_;
}

void StairPlanner::setMotion(double run, double speed) {
  gapStretch = 1 + (kGapStretch - 1) * run;
  speed_ = speed;
}

double StairPlanner::gapWaitSpeed() const { return kGapWaitSpeed * config_.walkSpeed; }

double StairPlanner::jumpWidth() const {
  const LocomotionConfig& c = config_;
  const double run = std::max(c.maxGapJumpRun, c.maxGapJump);
  const double k =
      std::min(std::max((speed_ - c.walkSpeed) / std::max(c.jogSpeed - c.walkSpeed, 1e-6), 0.0), 1.0);
  const double max = c.maxGapJump + (run - c.maxGapJump) * k;
  return max > 0 ? max + kGapTolerance * footLength_ : 0;
}

bool StairPlanner::gapJump(const Vec3& position, const Vec3& direction, double ground,
                           GapJumpOut& out) {
  // Measured as the guard measures it (perpendicular to the edge): coming in
  // diagonal, along the way it was further away and it didn't jump. And also
  // one it would cross in one step: measured where it goes (not where the
  // guard measured it), by a few centimetres, and it stood still at the edge.
  return gapAhead(position, direction, ground,
                  toeFront() + heelBack() + kJumpEdgeSlack * footLength_, out, true);
}

bool StairPlanner::gapAhead(const Vec3& position, const Vec3& direction, double ground, double within,
                            GapJumpOut& out, bool square) {
  if (!(jumpWidth() > 0)) return false;
  for (int k = 0; k < kMaxWalls; k++) {
    if (!load(k) || !std::isfinite(wallJump) || std::isnan(wallJumpFar)) continue;
    const Vec3& n = wallNormal;
    const double c = direction.x * n.x + direction.z * n.z;
    if (c < (square ? kJumpStandingCos : kJumpMinCos)) continue;
    const double perpendicular = (wall.x - position.x) * n.x + (wall.z - position.z) * n.z;
    const double edge = perpendicular / c;
    const double over = square ? heelBack() : std::max(heelBack(), kJumpOver * wallJump);
    if (perpendicular < -over || (square ? perpendicular : edge) > within) continue;
    if (!alongWall(position.x + direction.x * edge, position.z + direction.z * edge)) continue;
    const double width = wallJump / c;
    const double rise = wallJumpFar - ground;
    // Wider than what it crosses in one step, or so much lower that it
    // doesn't step down in one step (see JUMP_DROP).
    if (width > jumpWidth() || rise > config_.maxStepUp || rise < -kJumpDrop * config_.maxStepDown)
      continue;
    // One it crosses in one step, not (standing before it, `square`, yes: if
    // the guard stopped it, it didn't cross it in one step).
    if (!square && !crossHeld && width <= gapWidth() && passable(rise)) continue;
    out.edge = edge;
    out.width = width;
    out.far = wallJumpFar;
    return true;
  }
  return false;
}

double StairPlanner::gapWidth() const {
  const double max = config_.maxGapStep;
  return max > 0 ? max + kGapTolerance * footLength_ : 0;
}

void StairPlanner::reset() {
  blend = 0;
  clearProfile();
  wall.x = kNaN;
  steepPoint_.x = kNaN;
  for (auto& w : walls_) w.point.x = kNaN;
  lookedAt_.x = kNaN;
  scannedAt_.x = kNaN;
  gapWait = false;
  crossHeld = false;
  gapCrossing = false;
  leaping = false;
}

void StairPlanner::update(double dt) {
  const double step = dt / kBlendTime;
  blend = std::min(std::max(blend + (active && !level ? step : -step), 0.0), 1.0);
}

void StairPlanner::shift(const Vec3& offset) {
  profile.shift(offset);
  wall.add(offset);
  for (auto& w : walls_) w.point.add(offset);
  lookedAt_.add(offset);
  scannedAt_.add(offset);
}

double StairPlanner::wallAhead(const Vec3& position, const Vec3& forward, double clearance,
                               double ground) {
  if (std::isnan(ground)) ground = position.y;
  double nearest = kInf;
  for (int k = 0; k < kMaxWalls; k++) {
    if (load(k)) nearest = std::min(nearest, aheadOfWall(position, forward, clearance, ground));
  }
  return nearest;
}

double StairPlanner::slopeAhead(const Vec3& position, const Vec3& forward) {
  const Vec3& p = lookedAt_;
  if (std::isnan(p.x)) return 0;
  const Vec3& d = lookedDirection_;
  if (forward.x * d.x + forward.z * d.z < kLookedSameCos) return 0;
  if ((p.x - position.x) * d.x + (p.z - position.z) * d.z <= 0) return 0;
  return aheadSlope_;
}

double StairPlanner::steepAhead(const Vec3& position, const Vec3& forward, double clearance) {
  Vec3& p = steepPoint_;
  if (std::isnan(p.x)) return kInf;
  const Vec3& n = steepDirection_;
  const double perpendicular = (p.x - position.x) * n.x + (p.z - position.z) * n.z;
  if (perpendicular < -heelBack()) {
    p.x = kNaN;
    return kInf;
  }
  const double c = forward.x * n.x + forward.z * n.z;
  if (c < kWallAheadCos) return kInf;
  const double distance = perpendicular / c;
  const double x = position.x + forward.x * distance - p.x;
  const double z = position.z + forward.z * distance - p.z;
  if (std::hypot(x, z) > kWallExtent * config_.stepLength) return kInf;
  return (perpendicular - clearance) / c;
}

void StairPlanner::noteLedge(const Vec3& position, const Vec3& direction, double ground) {
  const double reach = kWallProbe * footLength_;
  auto blocked = [&](double t) {
    return !passable(heightAt(position.x + direction.x * t, position.z + direction.z * t, ground) -
                     ground);
  };
  if (!blocked(reach)) return;
  double lo = 0;
  double hi = reach;
  for (int k = 0; k < kWallEndSteps; k++) {
    const double mid = (lo + hi) / 2;
    if (blocked(mid)) hi = mid;
    else lo = mid;
  }
  const double at = (lo + hi) / 2;
  foundAt_.set(position.x + direction.x * at, ground, position.z + direction.z * at);
  foundWall(foundAt_, direction, ground);
}

double StairPlanner::gapLine(double fromX, double fromZ, double toX, double toZ, double ground) {
  if (!(config_.maxGapStep > 0)) return kNaN;
  if (overGap(toX, toZ)) return ground;
  Vec3& dir = tmp_.set(toX - fromX, 0, toZ - fromZ);
  if (dir.lengthSq() < 1e-12) return kNaN;
  dir.normalize();
  noteLedge(checked_.set(fromX, ground, fromZ), dir_.copy(dir), ground);
  return overGap(toX, toZ) ? ground : kNaN;
}

bool StairPlanner::overGap(double x, double z) {
  for (int k = 0; k < kMaxWalls; k++) {
    if (!load(k) || !(wallGap <= gapWidth())) continue;
    const Vec3& n = wallNormal;
    const double past = (x - wall.x) * n.x + (z - wall.z) * n.z;
    const double slack = kEdgeMargin * footLength_;
    if (past > -slack && past < wallGap + slack && alongWall(x, z)) return true;
  }
  return false;
}

double StairPlanner::wallPush(const Vec3& position, double clearance, Vec3& out, double ground) {
  if (std::isnan(ground)) ground = position.y;
  out.set(0, 0, 0);
  for (int k = 0; k < kMaxWalls; k++) {
    if (!load(k)) continue;
    const Vec3& n = wallNormal;
    const double perpendicular = (wall.x - position.x) * n.x + (wall.z - position.z) * n.z;
    if (perpendicular >= clearance || perpendicular < -heelBack() || !alongWall(position.x, position.z))
      continue;
    if (passable(wallBeyond - ground)) continue;
    // Nor of a gap it crosses: standing halfway across it, it stays with one
    // foot on each side.
    if (wallGap <= gapWidth()) continue;
    // Nor of the side of a narrow path: it moved it away towards the other
    // edge, and it wanted to walk again.
    if (narrowAt(position.x + n.x * perpendicular, position.z + n.z * perpendicular, ground)) continue;
    out.x -= n.x * (clearance - perpendicular);
    out.z -= n.z * (clearance - perpendicular);
  }
  return std::hypot(out.x, out.z);
}

double StairPlanner::aheadOfWall(const Vec3& position, const Vec3& forward, double clearance,
                                 double ground) {
  if (std::isnan(wall.x) || passable(wallBeyond - ground)) return kInf;
  const Vec3& n = wallNormal;
  const double c = forward.x * n.x + forward.z * n.z;
  if (c < kWallAheadCos) return kInf;
  // A gap it crosses in one step, going towards it (in diagonal it is
  // wider): it doesn't brake.
  if (wallGap <= gapWidth() * c && !crossHeld) return kInf;
  // Nor before one it is going to jump running (see `leaping`).
  if (leaping && wallJump <= jumpWidth() * c) return kInf;
  const double perpendicular = (wall.x - position.x) * n.x + (wall.z - position.z) * n.z;
  // Already on the other side (the edge ended and it went around it): it
  // isn't this edge.
  if (perpendicular < -heelBack()) return kInf;
  const double distance = perpendicular / c;
  // Where it would cross the edge, along it: far from the point found, or
  // past a corner, it no longer follows.
  const double x = position.x + forward.x * distance;
  const double z = position.z + forward.z * distance;
  if (!alongWall(x, z)) return kInf;
  // Through a gap of the edge (a beam or a narrow wall leaves from it),
  // neither.
  if (gapAt(x, z, ground)) return kInf;
  // The side of a narrow path (it also drops on the other side): it goes
  // along it closer to the edge than `clearance`. Almost along it
  // (NARROW_ALONG_COS), it doesn't brake; going towards it, it stops at
  // NARROW_EDGE_ROOM from the edge (and stays stopped: before it came closer
  // without stopping and took steps in place against the edge).
  if (clearance > perpendicular && narrowAt(x, z, ground)) {
    if (c < kNarrowAlongCos) return kInf;
    return (perpendicular - std::min(clearance, kNarrowEdgeRoom * footLength_)) / c;
  }
  return (perpendicular - clearance) / c;
}

bool StairPlanner::narrowAt(double x, double z, double ground) {
  const double width = config_.narrowWidth;
  if (!(width > 0)) return false;
  const Vec3& n = wallNormal;
  const double back = (wall.x - x) * n.x + (wall.z - z) * n.z - width;
  return heightAt(x + n.x * back, z + n.z * back, ground) < ground - NARROW_DROP * config_.stepLength;
}

bool StairPlanner::gapAt(double x, double z, double ground) {
  const Vec3& n = wallNormal;
  const double beyond = (wall.x - x) * n.x + (wall.z - z) * n.z + kGapProbe * footLength_;
  const double h = heightAt(x + n.x * beyond, z + n.z * beyond, ground);
  // The steep lip of a gap it jumps (with the other side measured) is not a
  // step: with it, the edge didn't brake and the body crossed the crevice
  // alone. On rocks, the steep faces are (climbing up them).
  if (std::isfinite(wallJump) && hit_.normal.y < steepCos()) return false;
  return passable(h - ground);
}

double StairPlanner::gapAcross(double x, double z, double dx, double dz, double ground, double drop) {
  if (std::isnan(drop)) drop = config_.maxStepDown;
  gapFar_ = kNaN;
  const double max = std::max(gapWidth(), jumpWidth());
  if (!(max > 0)) return kInf;
  // Ground that can be stepped on: a step up and no steeper than maxSlope
  // (the lip of a crevice between two rounded rocks, which steepens towards
  // the bottom, is part of the gap).
  auto ok = [&](double d) {
    const double rise = heightAt(x + dx * d, z + dz * d, ground) - ground;
    return rise <= config_.maxStepUp && rise >= -drop && hit_.normal.y >= steepCos();
  };
  // Past the edge, the gap (if there it can already be stepped on, it is a
  // crevice: the profile sees it, as in stairs without a riser).
  double lo = kWallProbe * footLength_;
  if (lo > max || ok(lo)) return kInf;
  const double step = std::max(kGapSample * footLength_, max / kGapMaxSamples);
  double hi = kNaN;
  for (double d = lo + step;; d += step) {
    const double at = std::min(d, max);
    if (ok(at)) {
      hi = at;
      break;
    }
    lo = at;
    if (at >= max) return kInf;
  }
  for (int k = 0; k < kGapRefineSteps; k++) {
    const double mid = (lo + hi) / 2;
    if (ok(mid)) hi = mid;
    else lo = mid;
  }
  // That the whole foot fits on the other side.
  const double room = hi + heelBack() + toeFront();
  if (!ok(room)) return kInf;
  gapFar_ = heightAt(x + dx * room, z + dz * room, ground);
  return hi;
}

bool StairPlanner::load(int k) {
  const WallRecord& w = walls_[k];
  if (std::isnan(w.point.x)) return false;
  wall.copy(w.point);
  wallNormal.copy(w.normal);
  wallFrom = w.from;
  wallTo = w.to;
  wallBeyond = w.beyond;
  wallGap = w.gap;
  wallFar = w.far;
  wallJump = w.jump;
  wallJumpFar = w.jumpFar;
  return true;
}

void StairPlanner::store(int k) {
  WallRecord& w = walls_[k];
  w.point.copy(wall);
  w.normal.copy(wallNormal);
  w.from = wallFrom;
  w.to = wallTo;
  w.beyond = wallBeyond;
  w.gap = wallGap;
  w.far = wallFar;
  w.jump = wallJump;
  w.jumpFar = wallJumpFar;
}

bool StairPlanner::alongWall(double x, double z) {
  const Vec3& n = wallNormal;
  const double along = (x - wall.x) * n.z - (z - wall.z) * n.x;
  // Where it didn't see it end, it may go on: a little beyond what it
  // measured also counts (followWall measures it again as it advances).
  const double full = kWallExtent * config_.stepLength;
  const double from = wallFrom <= -full ? -kWallAssumed * full : wallFrom;
  const double to = wallTo >= full ? kWallAssumed * full : wallTo;
  return along >= from && along <= to;
}

double StairPlanner::groundHeight(const Vec3& position, double ground) {
  if (profile.edges() == 0) return ground;
  const double u = profile.along(position);
  // Over a gap it crosses, the whole line: the ground below is the bottom of
  // the gap (or none).
  const int i = profile.treadIndex(u);
  const bool over = i >= 0 && profile.treads[i].cross;
  if (blend <= 0 && !over) return ground;
  const double line = profile.line(u, kLineReach * config_.stepLength);
  if (std::isnan(line)) return ground;
  const double b = over ? 1 : blend;
  return std::isnan(ground) ? line : ground + (line - ground) * b;
}

double StairPlanner::slope(const Vec3& position, const Vec3& forward) {
  if (blend <= 0 || profile.edges() == 0) return 0;
  const double reach = kLineReach * config_.stepLength;
  const double u = profile.along(position);
  const double h = kSlopeSpan * footLength_;
  const double a = profile.line(u - h, reach);
  const double b = profile.line(u + h, reach);
  if (std::isnan(a) || std::isnan(b)) return 0;
  Vec3& d = profile.tangent(u, dir_);
  const double facing = forward.x * d.x + forward.z * d.z;
  // Per metre where it is (on a curve, inside the stairs are steeper).
  return (((b - a) / (2 * h)) * facing * blend) / profile.pathScale(position);
}

bool StairPlanner::planLanding(const Vec3& start, const Vec3& stance, double stanceGround,
                               const Vec3& landing, const FootGroundState& ground, double ankleHeight,
                               const Vec3& direction, const Vec3* center, Vec3& out, bool probe,
                               double reach, double stride, double sampleReach) {
  if (std::isnan(sampleReach)) sampleReach = reach;  // default: `reach`
  const LocomotionConfig& c = config_;
  const double edge = edgeHeight();
  // Far already from the last wall (more than what it looks ahead), it
  // forgets it.
  const double keep = kWallForget * config_.stepLength + reach + kFarStrides * stride;
  for (int k = 0; k < kMaxWalls; k++) {
    WallRecord& w = walls_[k];
    if (std::hypot(stance.x - w.point.x, stance.z - w.point.z) > keep) {
      w.point.x = kNaN;
    } else if (probe && load(k)) {
      followWall(stance, stanceGround);
      store(k);
    }
  }
  if (!active && !levelChange(stance, stanceGround, landing, ground, direction, edge, probe) &&
      !crossesGap(stance, landing)) {
    if (probe) lookFarAhead(stance, stanceGround, direction, reach, stride);
    return keepOffWall(stance, landing, out, stanceGround);
  }

  // On a curve, along the circle of the landing: it is the one the foot
  // moves along when adjusting it (even if the center of the turn, which
  // changes from one moment to another, is not exactly that of the stairs).
  double uStart = 0;
  double uStance = 0;
  double uLanding = 0;
  auto sample = [&](const Vec3* arc) {
    profile.setPath(arc != nullptr ? landing : start, horizontal(direction), arc);
    uStart = profile.along(start);
    uStance = profile.along(stance);
    uLanding = profile.along(landing);
    const double from = std::min(uStart, uStance) - kLookBehind * c.stepLength;
    // At least up to where the longest step over a gap reaches, with the
    // whole foot: if the profile ends inside the gap, it doesn't see the
    // other side and takes it for a change of level.
    const double gapEnd =
        gapWidth() > 0 ? uStance + gapReach() + toeFront() : -kInf;
    const double to = std::max({std::max(uLanding, uStance) + toeFront() + kLookAhead * c.stepLength,
                                uStance + sampleReach, gapEnd});
    // At the edges, what is steeper than maxSlope isn't stepped on (the lip
    // of a crevice between two rounded rocks).
    profile.sample(detector_, from, to, kSampleSpacing * footLength_, edge, start.y - ankleHeight,
                   c.groundProbeHeight, c.groundProbeDepth,
                   probe ? steepCos() : -kInf, toeFront() + heelBack());
    // Gaps (stairs without a riser): shorter than what the foot needs to rest
    // on. And gaps it crosses with a long step (`maxGapStep`). Along an arc,
    // only the one between the two feet (one on each side): one that leaves a
    // platform by its edge and comes back into it looked like a gap ahead
    // (and the root left the platform over it); those it looks at in a
    // straight line (see dropAhead).
    profile.markGaps(toeFront(), gapWidth(), c.maxStepUp, c.maxStepDown, GAP_DIP * c.stepLength);
    if (arc != nullptr) {
      const double lo = std::min(uStart, uStance);
      const double hi = std::max(uStart, uStance);
      for (int i = 0; i < profile.count; i++) {
        Tread& t = profile.treads[i];
        if (t.cross && (t.start < lo || t.end > hi)) {
          t.cross = false;
          t.gap = false;
        }
      }
    }
  };
  sample(center);
  // Turning, if along the arc it meets a change of level it can't go down,
  // it also looks in a straight line: along the arc, a gap it crosses (the
  // route crosses it in a straight line) looked much wider, and it stopped at
  // the edge with the body following.
  if (center != nullptr && gapWidth() > 0 && dropAhead(uStance)) {
    sample(nullptr);
    if (!crossAhead(uStance)) sample(center);
  }
  active = profile.edges() > 0;
  run = 0;
  if (!active) {
    // A change of level without edges (the crest or the foot of a ramp) after
    // turning: it also looks ahead. If not, the slope it was going to step on
    // it only saw if it had looked at it before, from further away, towards
    // there (coming to a ramp through a turn, it didn't). Going straight it
    // doesn't: on rocks, it braked for each face.
    const Vec3& dir = horizontal(direction);
    const bool turned =
        dir.x * lookedDirection_.x + dir.z * lookedDirection_.z < kLookedSameCos;
    if (probe && turned) lookFarAhead(stance, stanceGround, direction, reach, stride);
    return false;
  }

  // Footprint of the stance foot: the reference for not skipping steps and
  // for the highest step.
  const int stanceTreadIdx = stanceTread(uStance, stanceGround);
  if (stanceTreadIdx < 0) {
    // The profile doesn't match the ground of the stance foot (on a very
    // tight arc next to a change of level it can go through another level):
    // better not to follow it.
    clearProfile();
    return false;
  }
  const double stanceHeight = treadHeight(profile.treads[stanceTreadIdx], uStance);
  // Behind the stance foot, what is left beyond a riser it can't climb (or a
  // change of level it can't go down) doesn't count: neither stepped on nor
  // does the body follow the line towards there.
  int first = 0;
  for (int i = stanceTreadIdx - 1, next = stanceTreadIdx; i >= 0; i--) {
    const Tread& t = profile.treads[i];
    if (t.gap) continue;
    if (!passable(t.endHeight - profile.treads[next].startHeight)) {
      first = next;
      break;
    }
    next = i;
  }
  // Ahead of the stance foot, the first riser too high (a wall) or change of
  // level too deep: neither that tread nor the ones after. Measured from the
  // last tread that can be stepped on (the gaps are skipped).
  int end = profile.count;
  int beforeWall = -1;
  // Cosine between the path and the normal of the wall: coming in diagonal,
  // the toes are closer to it than along the path.
  double wallCos = 1;
  for (int i = first, solid = -1; i < profile.count; i++) {
    const Tread& t = profile.treads[i];
    if (t.gap) continue;
    const double below = solid >= 0 ? profile.treads[solid].endHeight : stanceHeight;
    // The last tread, if it is shorter than the foot, can be a gap cut at the
    // end of the profile.
    const bool cut = i == profile.count - 1 && t.end - t.start < toeFront();
    if (solid >= 0 && !cut && !passable(t.startHeight - below) && i > stanceTreadIdx) {
      Vec3& at = profile.point(t.start, foundAt_);
      at.y = treadHeight(t, (t.start + t.end) / 2);
      Vec3& d = profile.tangent(t.start, dir_);
      foundWall(at, d, below);
      // A change of level that doesn't go down (not a gap it crosses in one
      // step): even if the edge measured it as one (by a few centimetres,
      // from another point), the guard doesn't let it pass (see crossHeld).
      if (t.startHeight < below) crossHeld = true;
      wallCos = std::max(d.x * wallNormal.x + d.z * wallNormal.z, kWallMinCos);
      end = i;
      beforeWall = solid;
      break;
    }
    solid = i;
  }
  const double margin = kEdgeMargin * footLength_;
  // Where the whole foot can rest on tread `i` (`lo`-`hi`, along the
  // profile).
  double lo = 0;
  double hi = 0;
  auto bounds = [&](int i) {
    const Tread& t = profile.treads[i];
    lo = t.startEdge ? t.start + margin +
                             std::min(heelBack(),
                                      std::max(t.end - t.start - 2 * margin - toeFront(), 0.0))
                     : -kInf;
    // In front of a wall, the tip of the foot at `margin` from it even if the
    // foot looks at it head-on. But not behind the stance foot, at most
    // beside it: at a glancing angle (small cosine), the landing ended up
    // further back each step and the feet moved away from the body. What is
    // missing, perpendicular to the wall: keepOffWall.
    hi = !t.endEdge
             ? kInf
             : i == beforeWall
                   ? std::max(t.end - (margin + toeFront()) / wallCos,
                              std::min(uStance, t.end - margin - toeFront()))
                   : t.end - margin - toeFront();
    return lo <= hi;
  };
  // Past a gap it crosses, no further from the stance foot than the longest
  // step (see GAP_STRETCH).
  const double natural = uLanding - uStance;
  const double farthest = uStance + std::max(gapReach(), natural * gapStretch);
  bool crossed = false;
  double best = kNaN;
  int bestTread = -1;
  for (int i = first; i < end; i++) {
    const Tread& t = profile.treads[i];
    if (t.cross && t.start > uStance) crossed = true;
    if (t.gap) continue;
    const double height = treadHeight(t, (t.start + t.end) / 2);
    if (bounds(i) && crossed) hi = std::min(hi, farthest);
    if (lo <= hi) {
      const double u = std::min(std::max(uLanding, lo), hi);
      if (std::isnan(best) || std::abs(u - uLanding) < std::abs(best - uLanding)) {
        best = u;
        bestTread = i;
      }
      // Without skipping steps: the first tread of another level ahead of the
      // stance foot is the last possible one.
      if (t.start > uStance && std::abs(height - stanceHeight) >= edge) break;
    }
  }
  // Held back by a gap it crosses: at the edge or past the gap, the closest
  // to the step it would take (see GAP_MIN_ADVANCE).
  const int next = bestTread + 2;
  gapWait = false;
  if (bestTread >= 0 && next < end && profile.treads[bestTread + 1].cross && best < uLanding &&
      natural > kGapMinAdvance * c.stepLength) {
    const double near = std::max(best - uStance, 1e-6);
    const bool reachable = bounds(next) && lo <= farthest;
    bool cross = reachable &&
                 std::abs(std::log((lo - uStance) / natural)) <= std::abs(std::log(near / natural));
    // At the edge of one it would cross in one step, but from here it
    // doesn't reach (see crossHeld): until it crosses it.
    if (!reachable) crossHeld = true;
    if (!cross && 2 * natural - near > farthest - uStance) {
      // It would have to wait: if it can't brake before the edge, it crosses
      // stretching the step (see GAP_STRETCH).
      const double v = speed_;
      const double slow = gapWaitSpeed();
      const double brake =
          v > slow ? (v * v - slow * slow) / (2 * c.deceleration) + (v * c.speedEasing) / 2 : 0;
      cross = brake > profile.treads[bestTread].end - uStance && bounds(next) &&
              lo - uStance <= natural * kGapStretch;
      gapWait = !cross;
    }
    if (cross) {
      best = lo;
      bestTread = next;
      crossHeld = false;
    }
  }
  gapCrossing = false;
  for (int i = stanceTreadIdx + 1; i < bestTread; i++)
    if (profile.treads[i].cross) gapCrossing = true;
  if (bestTread >= 0 && bestTread + 1 < profile.count && profile.treads[bestTread + 1].cross &&
      best < uLanding)
    gapCrossing = true;
  // The body doesn't follow the line towards what it can't climb.
  if (end < profile.count) profile.truncate(end);
  // Depth of the steps: the shortest ahead of the stance (from a landing, that
  // of the stairs coming), from edge to edge of two treads in a row (without
  // a riser, with the gap). On a curve, on the path of the body (between the
  // two feet; inside the treads are narrower).
  const double bodyScale = profile.pathScale(tmp_.addVectors(start, stance).multiplyScalar(0.5));
  double previousStart = kNaN;
  for (int i = stanceTreadIdx; i < profile.count; i++) {
    const Tread& t = profile.treads[i];
    if (t.gap) continue;
    const double going = (t.start - previousStart) * bodyScale;
    if (going < 2 * c.stepLength && (run == 0 || going < run)) run = going;
    previousStart = t.startEdge ? t.start : kNaN;
  }
  bool moved = bestTread >= 0 && std::abs(best - uLanding) >= 1e-4 * footLength_;
  if (moved) {
    // Along its path (on a curve, without changing the distance to the
    // center).
    profile.moveAlong(landing, best, out);
    out.y = treadHeight(profile.treads[bestTread], best) + ankleHeight;
  }
  profile.dropFirst(first);
  if (keepOffWall(stance, moved ? out : landing, out, stanceGround)) moved = true;
  return moved;
}

bool StairPlanner::crossDip(const Vec3& start, const Vec3& stance, double stanceGround,
                            const Vec3& landing, double ankleHeight, const Vec3& direction,
                            Vec3& out) {
  const double width = gapWidth();
  const LocomotionConfig& c = config_;
  if (!(width > 0)) return false;
  const double depth = GAP_DIP * c.stepLength;
  const double sole = landing.y - ankleHeight;
  if (!(stanceGround - sole > depth)) return false;
  const Vec3& d = horizontal(direction);
  const double dx = d.x;
  const double dz = d.z;
  // What the foot advances from where it took off (catching up with the
  // other, its step crosses the crevice even if it doesn't pass the stance).
  const double natural = (landing.x - start.x) * dx + (landing.z - start.z) * dz;
  if (!(natural > kGapMinAdvance * c.stepLength)) return false;
  const double behindStance = (stance.x - start.x) * dx + (stance.z - start.z) * dz;
  const double step = width / kDipSamples;
  // Heights along the step, along the line of the landing, in s (m) from it.
  auto at = [&](double s) { return heightAt(landing.x + dx * s, landing.z + dz * s, stanceGround); };
  const double rim = std::max(sole + depth, stanceGround - kDipRim * depth);
  auto side = [&](double h) { return h >= rim && passable(h - stanceGround); };
  const double steepest = std::tan((std::min(c.maxSlope, 89.0) * kPi) / 180.0);
  // The far side (if there is none, it really goes down: stairs, a ramp).
  double far = kNaN;
  for (int k = 1; k * step <= width + step + 1e-9; k++) {
    if (side(at(k * step))) {
      far = k * step;
      break;
    }
  }
  if (std::isnan(far)) return false;
  // This side: backwards, the first ground more than `depth` above the
  // landing that can be stood on (not steeper than maxSlope). If there is
  // none on the line of the landing (a rock falling to one side), the stance
  // foot, which is on it. With a rope between the two, the sloping lip of a
  // rock counted as part of the crevice.
  double near = -natural;
  double previous = at(-step);
  for (int k = 1; (k + 1) * step < natural; k++) {
    const double next = at(-(k + 1) * step);
    if (previous >= sole + depth && std::abs(next - previous) <= steepest * step) {
      near = -k * step;
      break;
    }
    previous = next;
  }
  const double edgeNear = near + step / 2;
  const double edgeFar = far - step / 2;
  if (edgeFar - edgeNear > width) return false;
  const double margin = kEdgeMargin * footLength_;
  if (!side(at(edgeFar + heelBack() + toeFront() + margin))) return false;
  const double before = natural + edgeNear - toeFront() - margin;
  const double past = natural + edgeFar + heelBack() + margin;
  // Past it, no further from the stance foot than the longest step over a
  // gap.
  const double farthest = std::max(gapReach(), (natural - behindStance) * gapStretch);
  const bool canBefore = before > kGapMinAdvance * c.stepLength;
  const bool canPast = past - behindStance <= farthest;
  double u;
  if (canBefore && canPast) {
    u = std::abs(std::log(past / natural)) <= std::abs(std::log(before / natural)) ? past : before;
  } else if (canPast) {
    u = past;
  } else if (before > 0) {
    // If it doesn't reach either, before it with a short step (at least at
    // the height of the stance): the next step crosses it.
    u = before;
  } else {
    return false;
  }
  out.set(landing.x + dx * (u - natural), stanceGround + ankleHeight, landing.z + dz * (u - natural));
  return true;
}

bool StairPlanner::firmLanding(const Vec3& start, const Vec3& stance, double stanceGround,
                               const Vec3& landing, const FootGroundState& ground, double ankleHeight,
                               const Vec3& direction, Vec3& out, const Vec3* root) {
  const LocomotionConfig& c = config_;
  if (!ground.grounded) return false;
  // Or at the bottom of a crevice, lower than what it steps down: turning
  // around halfway across it (one foot on each side, the body above), the
  // back foot fell to the bottom, which is flat, and the body went down with
  // it.
  const bool hole = !passable(ground.hit.point.y - stanceGround);
  // With the body still (`root`) over a crevice, first where it keeps it held
  // up: next to the foot (ROOT_NEAR) or between the two feet. And a landing
  // on firm ground that doesn't hold it up (`lost`), also moves: turning in
  // place over a crevice, each foot went to the nearest firm ground, both on
  // the same side, and the body was left over the crevice.
  const double near = kRootNear * gapReach();
  auto supports = [&](double x, double z) {
    if (root == nullptr || std::hypot(root->x - x, root->z - z) <= near) return true;
    const double ax = x - stance.x;
    const double az = z - stance.z;
    const double t =
        ((root->x - stance.x) * ax + (root->z - stance.z) * az) / (ax * ax + az * az);
    return t > 0 && t < 1;
  };
  const bool over = root != nullptr && offGround(root->x, root->z, stanceGround);
  const bool lost = over && !supports(landing.x, landing.z);
  const bool around = hole || lost;
  if (!(c.maxSlope < 90) && !around) return false;
  const double flat = c.maxSlope < 90 ? std::cos((c.maxSlope * kPi) / 180.0) : 0;
  const bool steep = ground.hit.normal.y < flat;
  if (!steep && !around) return false;
  // The query, that of this landing.
  if (std::hypot(ground.rayOrigin.x - landing.x, ground.rayOrigin.z - landing.z) > footLength_)
    return false;
  const Vec3& d = horizontal(direction);
  const double dx = d.x;
  const double dz = d.z;
  const double natural = (landing.x - start.x) * dx + (landing.z - start.z) * dz;
  // A real step (see GAP_MIN_ADVANCE): stopping, the steps in place that
  // leave it still don't; once the foot is moved, it stayed far from its
  // place and took another one, without stopping. At the bottom of a crevice,
  // any.
  if (!around && !(natural > kGapMinAdvance * c.stepLength)) return false;
  const double step = kFirmSample * footLength_;
  const double farthest =
      std::max(gapReach(), std::hypot(landing.x - stance.x, landing.z - stance.z) * gapStretch);
  // Backwards, up to where it took off. At the bottom of a crevice, around,
  // up to where it reaches from the stance: turning in it, the foot pointed
  // along the crevice and that way it didn't leave it.
  const double back = around ? farthest : std::max(natural, 0.0);
  const double apart = kFirmApart * footLength_;
  std::vector<FirmCandidate>& candidates = firmCandidates_;
  candidates.clear();
  const int sides = around ? static_cast<int>(std::ceil(farthest / step))
                           : static_cast<int>(std::round(kFirmSide / kFirmSample));
  for (int i = -static_cast<int>(std::floor(back / step)); i * step <= farthest; i++) {
    for (int j = -sides; j <= sides; j++) {
      if (i == 0 && j == 0) continue;
      candidates.push_back(
          {i * step, j * step, std::abs(i * step) + kFirmSideCost * std::abs(j * step)});
    }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const FirmCandidate& a, const FirmCandidate& b) { return a.cost < b.cost; });
  auto firm = [&](double x, double z) {
    const double h = heightAt(x, z, stanceGround);
    return std::isfinite(h) && hit_.normal.y >= flat && passable(h - stanceGround);
  };
  // If there is none that holds it up: the nearest (on steep ground or the
  // bottom), or it stays (on firm ground).
  bool passes[2];
  int passCount = 0;
  if (over) {
    if (steep || hole) {
      passes[0] = true;
      passes[1] = false;
      passCount = 2;
    } else {
      passes[0] = true;
      passCount = 1;
    }
  } else {
    passes[0] = false;
    passCount = 1;
  }
  for (int pi = 0; pi < passCount; pi++) {
    const bool pass = passes[pi];
    for (const FirmCandidate& cand : candidates) {
      const double x = landing.x + dx * cand.s - dz * cand.l;
      const double z = landing.z + dz * cand.s + dx * cand.l;
      const double fromStance = std::hypot(x - stance.x, z - stance.z);
      if (fromStance > farthest || fromStance < apart || (pass && !supports(x, z))) continue;
      if (!firm(x, z) || !firm(x - dx * heelBack(), z - dz * heelBack()) ||
          !firm(x + dx * toeFront(), z + dz * toeFront()))
        continue;
      out.set(x, stanceGround + ankleHeight, z);
      return true;
    }
  }
  return false;
}

bool StairPlanner::keepOffWall(const Vec3& stance, const Vec3& landing, Vec3& out, double ground) {
  bool moved = false;
  Vec3& current = checked_.copy(landing);
  for (int k = 0; k < kMaxWalls; k++) {
    if (load(k) && keepOffOneWall(stance, current, out, ground)) {
      current.copy(out);
      moved = true;
    }
  }
  return moved;
}

bool StairPlanner::keepOffOneWall(const Vec3& stance, const Vec3& landing, Vec3& out,
                                  double ground) {
  if (std::isnan(wall.x) || passable(wallBeyond - ground)) return false;
  // A gap it crosses: where it lands (before the edge or past the gap) the
  // profile decides.
  if (wallGap <= gapWidth()) return false;
  const Vec3& n = wallNormal;
  const Vec3& w = wall;
  if ((w.x - stance.x) * n.x + (w.z - stance.z) * n.z <= 0) return false;
  const double distance = (w.x - landing.x) * n.x + (w.z - landing.z) * n.z;
  const double need = kEdgeMargin * footLength_ + toeFront();
  // Past the edge, too (walking along it, the profile doesn't cross it); much
  // further on, it is no longer this edge.
  if (distance >= need || distance < -need) return false;
  // Next to the wall it found (further away, or past a corner, it no longer
  // follows), and not through a gap of it. Nor on the side of a narrow path:
  // there the feet go through the middle (see NarrowPath).
  if (!alongWall(landing.x, landing.z) || gapAt(landing.x, landing.z, ground) ||
      narrowAt(landing.x, landing.z, ground))
    return false;
  out.copy(landing);
  out.x -= n.x * (need - distance);
  out.z -= n.z * (need - distance);
  return true;
}

bool StairPlanner::crossesGap(const Vec3& stance, const Vec3& landing) {
  const Vec3& d = horizontal(tmp_.subVectors(landing, stance));
  for (int k = 0; k < kMaxWalls; k++) {
    if (!load(k) || !(wallGap <= gapWidth())) continue;
    const Vec3& n = wallNormal;
    const double before = (wall.x - stance.x) * n.x + (wall.z - stance.z) * n.z;
    const double tip = toeFront();
    const double after =
        (wall.x - landing.x - d.x * tip) * n.x + (wall.z - landing.z - d.z * tip) * n.z;
    if (before > 0 && after < 0 && alongWall(landing.x, landing.z)) return true;
  }
  return false;
}

bool StairPlanner::dropAhead(double u) {
  for (int i = 1; i < profile.count; i++) {
    const Tread& t = profile.treads[i];
    if (t.end > u && !t.cross && profile.treads[i - 1].endHeight - t.startHeight > config_.maxStepDown)
      return true;
  }
  return false;
}

bool StairPlanner::crossAhead(double u) {
  for (int i = 0; i < profile.count; i++)
    if (profile.treads[i].cross && profile.treads[i].end > u) return true;
  return false;
}

void StairPlanner::clearProfile() {
  active = false;
  gapCrossing = false;
  gapWait = false;
  run = 0;
  profile.count = 0;
}

void StairPlanner::lookFarAhead(const Vec3& stance, double stanceGround, const Vec3& direction,
                                double reach, double stride) {
  if (!(reach > 0)) return;
  const Vec3& dir = horizontal(direction);
  // In the previous step it already looked up to here or further, going the
  // same way.
  const double lx = lookedAt_.x - stance.x;
  const double lz = lookedAt_.z - stance.z;
  const bool same = dir.x * lookedDirection_.x + dir.z * lookedDirection_.z > kLookedSameCos;
  if (same && !relook_ && lx * dir.x + lz * dir.z >= reach &&
      std::abs(lx * dir.z - lz * dir.x) < kWallSide * footLength_)
    return;
  const double distance = reach + kFarStrides * stride;
  lookedAt_.set(stance.x + dir.x * distance, stanceGround, stance.z + dir.z * distance);
  lookedDirection_.copy(dir);
  const double far = heightAt(lookedAt_.x, lookedAt_.z, stanceGround);
  // The slope it will see, with one more ray halfway: if there (or halfway)
  // the ground is tilted (a ramp, a rock; the end of a beam, the other side
  // of a gap or a tread are flat: a step or a jump, which have their own),
  // the steepest of the mean and that of that half of the way (a ramp that
  // starts before or ends before: the mean diluted it with the flat; looking
  // from the crest of a short one, `far` already falls below, on flat
  // ground). By heights: the normal of a point on the face of a loose stone
  // braked for no reason.
  const bool farTilted = hit_.normal.y < kSlopeTilted;
  const double mid =
      heightAt(stance.x + (dir.x * distance) / 2, stance.z + (dir.z * distance) / 2, stanceGround);
  const bool midTilted = hit_.normal.y < kSlopeTilted;
  const double mean = (far - stanceGround) / distance;
  double slope = 0;
  if (std::isfinite(far) && std::isfinite(mid)) {
    double candidates[3];
    int nCandidates = 0;
    candidates[nCandidates++] = mean;
    if (farTilted) candidates[nCandidates++] = (far - mid) / (distance / 2);
    if (midTilted) candidates[nCandidates++] = (mid - stanceGround) / (distance / 2);
    if (farTilted || midTilted)
      for (int i = 0; i < nCandidates; i++)
        if (std::abs(candidates[i]) > std::abs(slope)) slope = candidates[i];
  }
  aheadSlope_ = slope;
  // Towards a slope (or stairs), it looks again on the next step: it
  // measures it again closer, and whole.
  relook_ = std::isfinite(far) && std::abs(far - stanceGround) > 0.25 * config_.maxStepUp;
  // From where it looked before along this same line, if it did (see
  // GAP_SCAN_SPEED); if not, from the foot.
  const bool scan = speed_ > kGapScanSpeed * config_.walkSpeed && jumpWidth() > 0;
  const double sx = scannedAt_.x - stance.x;
  const double sz = scannedAt_.z - stance.z;
  const double scanned =
      same && !std::isnan(sx) && std::abs(sx * dir.z - sz * dir.x) < kWallSide * footLength_
          ? std::max(sx * dir.x + sz * dir.z, toeFront())
          : toeFront();
  if (scan)
    scannedAt_.set(stance.x + dir.x * distance, stanceGround, stance.z + dir.z * distance);
  else
    scannedAt_.x = kNaN;
  if (passable(far - stanceGround)) {
    if (scan) scanForGap(stance, stanceGround, dir, scanned, distance);
    return;
  }
  double lo = 0;
  double hi = distance;
  double low = stanceGround;
  double high = far;
  for (int k = 0; k < kWallRefineSteps; k++) {
    const double m = (lo + hi) / 2;
    const double h = heightAt(stance.x + dir.x * m, stance.z + dir.z * m, stanceGround);
    // Without ground (far = -Infinity), it is on the other side.
    if (std::abs(h - low) <= std::abs(h - high)) {
      lo = m;
      low = h;
    } else {
      hi = m;
      high = h;
    }
  }
  const double at = (lo + hi) / 2;
  // One foot on each side: a jump (if not, it is the gap between two treads
  // of stairs without a riser, which is jumped over) or a slope steeper than
  // maxSlope (the face of a rock, a ramp).
  const double before = heightAt(stance.x + dir.x * (at - toeFront()),
                                 stance.z + dir.z * (at - toeFront()), stanceGround);
  const double tiltBefore = hit_.normal.y;
  const double after = heightAt(stance.x + dir.x * (at + toeFront()),
                                stance.z + dir.z * (at + toeFront()), stanceGround);
  const bool jump = !passable(high - low) && !passable(after - before);
  // The slope, at the scale of a step (the bumps of a small stone don't
  // count): half a step on each side. It is the one it will see on arriving
  // (with it it brakes before; the mean up to `far` diluted it with the flat
  // before).
  bool steep = false;
  if (!jump) {
    const double span = kSteepSpan * config_.stepLength;
    const double back = heightAt(stance.x + dir.x * (at - span), stance.z + dir.z * (at - span),
                                 stanceGround);
    const double upBack = hit_.normal.y;
    const double ahead = heightAt(stance.x + dir.x * (at + span), stance.z + dir.z * (at + span),
                                  stanceGround);
    const double upAhead = hit_.normal.y;
    steep = tooSteep(ahead - back, 2 * span, std::max({tiltBefore, upAhead, upBack}));
    // Stairs (flat treads) not: the stairs carry it, and braking before them
    // delayed it.
    const bool tilted = std::min(upBack, upAhead) < kSlopeTilted;
    aheadSlope_ = tilted && std::isfinite(ahead - back) ? (ahead - back) / (2 * span) : 0;
  }
  // Neither one nor the other: stairs or a slope, which it will see on
  // arriving.
  if (!jump && !steep) return;
  aheadSlope_ = 0;
  const double wallGround = std::isfinite(high) ? high : low;
  if (steep) {
    // At the foot of the slope (or above, going down): where the ground
    // starts to be that steep.
    const double up = std::cos((config_.maxSlope * kPi) / 180.0);
    double flat = 0;
    double tilted = at;
    for (int k = 0; k < kWallRefineSteps; k++) {
      const double m = (flat + tilted) / 2;
      const double h = heightAt(stance.x + dir.x * m, stance.z + dir.z * m, stanceGround);
      if (std::isfinite(h) && hit_.normal.y < up) tilted = m;
      else flat = m;
    }
    steepPoint_.set(stance.x + dir.x * flat, stanceGround, stance.z + dir.z * flat);
    steepDirection_.copy(dir);
    return;
  }
  // Up to that edge, also a gap before it (the bisection can meet the further
  // of the two).
  if (scan) scanForGap(stance, stanceGround, dir, scanned, at - toeFront());
  foundAt_.set(stance.x + dir.x * at, wallGround, stance.z + dir.z * at);
  foundWall(foundAt_, dir, low);
}

void StairPlanner::scanForGap(const Vec3& stance, double ground, const Vec3& dir, double from,
                              double to) {
  const double spacing = std::max(config_.maxGapStep, kSampleSpacing * footLength_);
  double lo = from;
  // Ground that isn't stepped on: also steeper than maxSlope (the lip of a
  // crevice between rounded rocks).
  for (double t = from + spacing; t < to; t += spacing) {
    if (!offGround(stance.x + dir.x * t, stance.z + dir.z * t, ground)) {
      lo = t;
      continue;
    }
    double hi = t;
    for (int k = 0; k < kWallRefineSteps; k++) {
      const double mid = (lo + hi) / 2;
      if (!offGround(stance.x + dir.x * mid, stance.z + dir.z * mid, ground)) lo = mid;
      else hi = mid;
    }
    const double at = (lo + hi) / 2;
    foundAt_.set(stance.x + dir.x * at, ground, stance.z + dir.z * at);
    foundWall(foundAt_, dir, ground);
    return;
  }
}

void StairPlanner::foundWall(Vec3& point, const Vec3& direction, double ground) {
  toEdge(point, direction, ground);
  const Vec3& w = wall;
  const Vec3& n = wallNormal;
  int empty = -1;
  int farthest = 0;
  double farthestDistance = -1;
  for (int k = 0; k < kMaxWalls; k++) {
    if (!load(k)) {
      if (empty < 0) empty = k;
      continue;
    }
    const bool known = direction.x * n.x + direction.z * n.z > 0 &&
                       std::abs((point.x - w.x) * n.x + (point.z - w.z) * n.z) <
                           kWallProbe * footLength_ &&
                       alongWall(point.x, point.z);
    if (known) return;
    const double distance = std::hypot(point.x - w.x, point.z - w.z);
    if (distance > farthestDistance) {
      farthestDistance = distance;
      farthest = k;
    }
  }
  const int slot = empty >= 0 ? empty : farthest;
  wall.copy(point);
  wallNormal.set(direction.x, 0, direction.z).normalize();
  measureWall(ground);
  wallBeyond = beyondWall(ground);
  wallGap = gapAcross(wall.x, wall.z, wallNormal.x, wallNormal.z, ground);
  wallFar = gapFar_;
  wallJump = wallGap;
  wallJumpFar = wallFar;
  if (!std::isfinite(wallGap)) {
    wallJump = gapAcross(wall.x, wall.z, wallNormal.x, wallNormal.z, ground,
                         kJumpDrop * config_.maxStepDown);
    wallJumpFar = gapFar_;
    // And if not, where it goes (projected on the normal, see gapAhead): in a
    // curved crevice between rocks, the normal measured comes out skewed and
    // along it the other side was far; it braked at the edge and didn't jump.
    const double c = direction.x * wallNormal.x + direction.z * wallNormal.z;
    const Vec3& d = horizontal(direction);
    if (!std::isfinite(wallJump) && c > kJumpMinCos) {
      const double along = gapAcross(wall.x, wall.z, d.x, d.z, ground,
                                     kJumpDrop * config_.maxStepDown);
      if (std::isfinite(along)) {
        wallJump = along * c;
        wallJumpFar = gapFar_;
      }
    }
  }
  store(slot);
}

void StairPlanner::toEdge(Vec3& point, const Vec3& direction, double ground) {
  const Vec3& d = horizontal(direction);
  const double reach = kEdgeRefine * footLength_;
  const double x = point.x;
  const double z = point.z;
  if (offGround(x + d.x * kEdgeEpsilon, z + d.z * kEdgeEpsilon, ground) ||
      !offGround(x + d.x * reach, z + d.z * reach, ground))
    return;
  double lo = 0;
  double hi = reach;
  for (int k = 0; k < kWallRefineSteps; k++) {
    const double mid = (lo + hi) / 2;
    if (offGround(x + d.x * mid, z + d.z * mid, ground)) hi = mid;
    else lo = mid;
  }
  point.x = x + d.x * lo;
  point.z = z + d.z * lo;
}

void StairPlanner::followWall(const Vec3& stance, double ground) {
  const Vec3& w = wall;
  const Vec3& n = wallNormal;
  if (std::isnan(w.x) || (w.x - stance.x) * n.x + (w.z - stance.z) * n.z <= 0) return;
  const double full = kWallExtent * config_.stepLength;
  const double along = (stance.x - w.x) * n.z - (stance.z - w.z) * n.x;
  const bool goesOn = along > 0 ? wallTo >= full : wallFrom <= -full;
  if (std::abs(along) < full / 2 || !goesOn) return;
  // The parallel to the normal through the foot (edgePoint measures the
  // displacement the other way round than `along`).
  Vec3* p = edgePoint(-along, ground);
  if (p == nullptr || !isEdge(p->x, p->z, n.x, n.z, ground)) return;
  wall.x = p->x;
  wall.z = p->z;
  const double side = kWallSide * footLength_;
  // Towards the point from before, it is already known it goes on at least up
  // to it.
  wallTo = edgeEnd(1, std::max(-along, 0.0), side, full, ground);
  wallFrom = -edgeEnd(-1, std::max(along, 0.0), side, full, ground);
  wallBeyond = beyondWall(ground);
}

void StairPlanner::measureWall(double ground) {
  const Vec3& n = wallNormal;
  const Vec3& w = wall;
  const double side = kWallSide * footLength_;
  const double full = kWallExtent * config_.stepLength;
  // Where it found it again, along the edge (0 if on neither parallel).
  double confirmed = 0;
  for (double s : {side, -side}) {
    Vec3* p = edgePoint(s, ground);
    if (p == nullptr) continue;
    const double ex = p->x - w.x;
    const double ez = p->z - w.z;
    const double length = std::hypot(ex, ez);
    if (length < 1e-6) continue;
    // Perpendicular to the edge, towards the same side as the path.
    const double sign = ez * n.x - ex * n.z >= 0 ? 1 : -1;
    const double nx = (sign * ez) / length;
    const double nz = (-sign * ex) / length;
    // That it is the edge: halfway, in front this ground and behind the
    // other level. Next to a corner, the parallel can meet the other face
    // (and the straight line between the two points crosses the block).
    if (!isEdge(w.x + ex / 2, w.z + ez / 2, nx, nz, ground)) continue;
    wallNormal.set(nx, 0, nz);
    confirmed = ex * nz - ez * nx;
    break;
  }
  // Neither to one side nor the other (coming at a very glancing angle, the
  // parallels don't cross it): around the point.
  if (confirmed == 0) normalAround(ground);
  wallTo = edgeEnd(1, std::max(confirmed, 0.0), side, full, ground);
  wallFrom = -edgeEnd(-1, std::max(-confirmed, 0.0), side, full, ground);
}

void StairPlanner::normalAround(double ground) {
  const Vec3& n = wallNormal;
  const double nx = n.x;
  const double nz = n.z;
  const double r = kWallAround * footLength_;
  // Angle from the normal now, towards (n.z, -n.x).
  auto behind = [&](double a) {
    const double c = std::cos(a);
    const double s = std::sin(a);
    const double x = wall.x + (nx * c + nz * s) * r;
    const double z = wall.z + (nz * c - nx * s) * r;
    return offGround(x, z, ground);
  };
  const int count = 8;
  const double step = (2 * kPi) / count;
  std::vector<bool> sample;
  for (int k = 0; k < count; k++) sample.push_back(behind(k * step));
  // A single run of "behind" directions: where it enters and where it
  // leaves.
  int enter = -1;
  int exit = -1;
  for (int k = 0; k < count; k++) {
    const bool prev = sample[(k + count - 1) % count];
    if (!prev && sample[k]) enter = enter < 0 ? k : -2;
    if (sample[k] && !sample[(k + 1) % count]) exit = exit < 0 ? k : -2;
  }
  if (enter < 0 || exit < 0) return;
  auto refine = [&](double lo, double hi, bool loBehind) {
    for (int i = 0; i < kWallEndSteps; i++) {
      const double mid = (lo + hi) / 2;
      if (behind(mid) == loBehind) lo = mid;
      else hi = mid;
    }
    return (lo + hi) / 2;
  };
  const double from = refine((enter - 1) * step, enter * step, false);
  double to = refine(exit * step, (exit + 1) * step, true);
  if (to < from) to += 2 * kPi;
  const double mid = (from + to) / 2;
  const double c = std::cos(mid);
  const double s = std::sin(mid);
  wallNormal.set(nx * c + nz * s, 0, nz * c - nx * s).normalize();
}

Vec3* StairPlanner::edgePoint(double s, double ground) {
  const Vec3& n = wallNormal;
  const double search = kWallSearch * footLength_;
  const double x0 = wall.x - n.z * s - n.x * search;
  const double z0 = wall.z + n.x * s - n.z * search;
  const double near = heightAt(x0, z0, ground);
  // It starts on this side (on stairs climbing to the wall, it can fall on a
  // lower tread).
  if (!(std::abs(near - ground) < edgeHeight())) return nullptr;
  // The first point that isn't at that level: that of the end and, if not,
  // others before (next to a corner, the parallel can pass outside and come
  // back to this level).
  double lo = 0;
  double hi = kNaN;
  for (double k : {2.0, 4.0, 6.0, 8.0}) {
    const double t = (k / 8) * 2 * search;
    const double h = heightAt(x0 + t * n.x, z0 + t * n.z, ground);
    // Steeper than maxSlope (the lip of a crevice between rounded rocks):
    // already on the other side of the edge.
    const bool firm = hit_.normal.y >= steepCos();
    if (std::abs(h - near) < edgeHeight() && firm) {
      lo = t;
      continue;
    }
    if (passable(h - ground) && firm) return nullptr;
    hi = t;
    break;
  }
  if (std::isnan(hi)) return nullptr;
  for (int k = 0; k < kWallRefineSteps; k++) {
    const double mid = (lo + hi) / 2;
    const double h = heightAt(x0 + mid * n.x, z0 + mid * n.z, ground);
    // The first change of level from `near` (behind there can be more steps;
    // without ground, h = -Infinity).
    if (std::abs(h - near) < edgeHeight() && hit_.normal.y >= steepCos()) lo = mid;
    else hi = mid;
  }
  const double along = (lo + hi) / 2;
  return &edge_.set(x0 + along * n.x, 0, z0 + along * n.z);
}

bool StairPlanner::isEdge(double x, double z, double nx, double nz, double ground) {
  const double d = kWallProbe * footLength_;
  if (!passable(heightAt(x - nx * d, z - nz * d, ground) - ground)) return false;
  return offGround(x + nx * d, z + nz * d, ground);
}

void StairPlanner::lookBeforeSetting(const Vec3& position, double ground, const Vec3& dir,
                                     double distance) {
  scanForGap(position, ground, horizontal(dir), 0, distance);
}

double StairPlanner::firmRun(double x, double z, const Vec3& dir, double ground, double most) {
  const double step = footLength_ / 2;
  double d = 0;
  while (d < most && !offGround(x + dir.x * (d + step), z + dir.z * (d + step), ground)) d += step;
  return std::min(d, most);
}

bool StairPlanner::offGround(double x, double z, double ground) {
  return !passable(heightAt(x, z, ground) - ground) || hit_.normal.y < steepCos();
}

double StairPlanner::edgeEnd(int sign, double from, double side, double full, double ground) {
  const Vec3& n = wallNormal;
  const double d = kWallProbe * footLength_;
  auto behind = [&](double a) {
    const double x = wall.x + n.z * sign * a + n.x * d;
    const double z = wall.z - n.x * sign * a + n.z * d;
    return offGround(x, z, ground);
  };
  double lo = std::min(from, full);
  double hi = std::min(lo + side, full);
  while (lo < full && behind(hi)) {
    lo = hi;
    hi = std::min(lo + side, full);
  }
  if (lo >= full) return full;
  for (int k = 0; k < kWallEndSteps; k++) {
    const double mid = (lo + hi) / 2;
    if (behind(mid)) lo = mid;
    else hi = mid;
  }
  return hi;
}

double StairPlanner::beyondWall(double ground) {
  const double d = kWallProbe * footLength_;
  const double h = heightAt(wall.x + wallNormal.x * d, wall.z + wallNormal.z * d, ground);
  // Steeper than maxSlope (the lip of a crevice): it isn't stepped on, as if
  // there were no ground.
  return std::isfinite(h) && hit_.normal.y < steepCos() ? -kInf : h;
}

double StairPlanner::steepCos() const {
  return config_.maxSlope < 90 ? std::cos((config_.maxSlope * kPi) / 180.0) : -kInf;
}

bool StairPlanner::tooSteep(double rise, double run, double up) const {
  const double max = config_.maxSlope;
  if (!(max < 90) || !std::isfinite(rise)) return false;
  const double angle = (max * kPi) / 180.0;
  return std::abs(rise) / run > std::tan(angle) && up < std::cos(angle);
}

double StairPlanner::heightAt(double x, double z, double near) {
  const LocomotionConfig& c = config_;
  const Vec3& origin = tmp_.set(x, near + c.groundProbeHeight, z);
  return detector_.castDown(origin, c.groundProbeHeight + c.groundProbeDepth, hit_) ? hit_.point.y
                                                                                    : -kInf;
}

int StairPlanner::stanceTread(double u, double ground) {
  const double edge = edgeHeight();
  const int i = profile.treadIndex(u);
  // That of its position, if it is within a step or less of its ground (the
  // profile is straight between the edges: on uneven ground it doesn't quite
  // match).
  if (i >= 0 && passable(treadHeight(profile.treads[i], u) - ground)) return i;
  // If not (the ankle, over the gap of stairs without a riser; on a very
  // tight arc, a point off the path that falls on another level): the tread
  // nearest to the height of its ground. The foot rests on it: it isn't a
  // gap (on an arc that crosses a change of level twice, the ground between
  // the two crossings looked like the gap between two higher treads).
  int best = -1;
  double bestDistance = kInf;
  for (int j = 0; j < profile.count; j++) {
    const Tread& t = profile.treads[j];
    const double v = std::min(std::max(u, t.start), t.end);
    const double distance = std::abs(v - u);
    if (std::abs(treadHeight(t, v) - ground) < edge && distance < bestDistance) {
      best = j;
      bestDistance = distance;
    }
  }
  if (best >= 0) profile.treads[best].gap = false;
  return best;
}

bool StairPlanner::passable(double rise) const {
  return rise <= config_.maxStepUp && rise >= -config_.maxStepDown;
}

double StairPlanner::dropFraction(const Vec3& start, const Vec3& landing) {
  const double u0 = profile.along(start);
  const double u1 = profile.along(landing);
  const int i = profile.treadIndex(u1);
  if (u1 - u0 < 1e-6 || i <= 0) return 0;
  const Tread& t = profile.treads[i];
  if (!t.startEdge || t.start <= u0) return 0;
  const double pass = t.start + heelBack() + kEdgeMargin * footLength_ - u0;
  return std::min(std::max(pass / (u1 - u0), 0.0), 1.0);
}

bool StairPlanner::levelChange(const Vec3& stance, double stanceGround, const Vec3& landing,
                               const FootGroundState& ground, const Vec3& direction, double edge,
                               bool probe) {
  if (!ground.grounded) return true;
  const GroundHit& heel = ground.hit;
  const Vec3& n = heel.normal;
  if (n.y < 1e-6) return true;
  // On ground steeper than maxSlope (the lip of a crevice between two rounded
  // rocks): the profile sees it.
  if (probe && n.y < steepCos()) return true;
  auto off = [&](double x, double y, double z) {
    return std::abs(y - (heel.point.y - (n.x * (x - heel.point.x) + n.z * (z - heel.point.z)) / n.y));
  };
  if (off(stance.x, stanceGround, stance.z) >= edge) return true;
  const Vec3& toe = ground.toeHit.point;
  if (ground.toeGrounded && off(toe.x, toe.y, toe.z) >= edge) return true;
  if (!probe) return false;
  const LocomotionConfig& c = config_;
  const double low = std::min(stanceGround, heel.point.y) - c.groundProbeDepth;
  const double top = std::max(stanceGround, heel.point.y) + c.groundProbeHeight;
  Vec3& tip =
      tmp_.set(landing.x, top, landing.z).addScaledVector(horizontal(direction), toeFront());
  if (!detector_.castDown(tip, top - low, hit_)) return true;
  return off(hit_.point.x, hit_.point.y, hit_.point.z) >= edge;
}

}  // namespace loco
