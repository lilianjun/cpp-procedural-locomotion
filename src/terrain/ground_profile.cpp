// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/GroundProfile.ts.
#include "loco/terrain/ground_profile.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace loco {
namespace {

// Bisection steps to locate an edge between two samples (the error halves
// each time).
constexpr int kEdgeRefineSteps = 5;
// How many times a jump can be split in two when the bisection finds a third
// level in it.
constexpr int kMaxSplits = 3;
// Where there is no ground, the profile takes it this far below where it
// starts (m): lower than anything.
constexpr double kHoleDepth = 1000;
// Most samples of a profile.
constexpr int kMaxSamples = 96;
// Most a profile along an arc turns, each way from its origin (rad): beyond,
// the angles would wrap around.
constexpr double kMaxArcAngle = 0.8 * kPi;

// Rotates `v` (horizontal) by `angle` rad about +Y (positive = to the left,
// counterclockwise seen from above).
Vec3& rotateY(Vec3& v, double angle) {
  const double c = std::cos(angle);
  const double sn = std::sin(angle);
  return v.set(v.x * c + v.z * sn, 0, -v.x * sn + v.z * c);
}

}  // namespace

void GroundProfile::setPath(const Vec3& originIn, const Vec3& directionIn, const Vec3* centerIn) {
  origin.set(originIn.x, 0, originIn.z);
  direction.set(directionIn.x, 0, directionIn.z).normalize();
  turn = 0;
  if (centerIn == nullptr) return;
  center.set(centerIn->x, 0, centerIn->z);
  const Vec3 v = offset_.subVectors(origin, center);
  radius = v.length();
  if (radius < 1e-6) return;
  // Which way it turns: the center, to the left (+1) or to the right (-1) of
  // the direction.
  turn = direction.z * -v.x - direction.x * -v.z >= 0 ? 1 : -1;
  tangent(0, direction);
}

void GroundProfile::sample(GroundDetector& detector, double from, double to, double spacing,
                           double edgeHeight, double startHeight, double castHeight,
                           double castDepth, double steepCos, double minTread) {
  if (turn != 0) {
    const double limit = kMaxArcAngle * radius;
    from = std::max(from, -limit);
    to = std::min(to, limit);
  }
  castHeight_ = castHeight;
  castDepth_ = castDepth;
  count = 0;
  edgeHeight_ = edgeHeight;
  const int n = static_cast<int>(
      std::min(std::max(std::ceil((to - from) / spacing), 1.0), static_cast<double>(kMaxSamples - 1)));
  const double step = (to - from) / n;
  // Height with which a hole without ground is aimed at: the same in the
  // whole profile, below everything.
  holeHeight_ = startHeight - kHoleDepth;
  double previous = heightAt(detector, from, startHeight);
  // Last height with ground: from it the next one is looked for (over a hole
  // there is nothing to follow).
  double solid = std::isfinite(previous) ? previous : startHeight;
  std::vector<double>& su = sampleU_;
  std::vector<double>& sh = sampleHeight_;
  std::vector<bool>& sf = sampleFirm_;
  su.clear();
  sh.clear();
  sf.clear();
  su.push_back(from);
  sf.push_back(std::isfinite(previous) && hit_.normal.y >= steepCos);
  if (!std::isfinite(previous)) previous = holeHeight_;
  sh.push_back(previous);
  treadIndex_ = addTread(from, previous, false);
  for (int i = 1; i <= n; i++) {
    const double u = from + i * step;
    // Never from lower than where it starts: if behind there is a level,
    // from below what is above would not be seen.
    const double near = std::max(solid, startHeight);
    double h = heightAt(detector, u, near);
    const bool noGround = !std::isfinite(h);
    su.push_back(u);
    sf.push_back(!noGround && hit_.normal.y >= steepCos);
    if (noGround) h = holeHeight_;
    sh.push_back(h);
    span(detector, u - step, previous, u, h, std::max(near, h), 0);
    previous = h;
    if (!noGround) solid = h;
  }
  if (steepCos > -1) firmTreads(minTread);
}

void GroundProfile::firmTreads(double minTread) {
  const std::vector<double>& su = sampleU_;
  const std::vector<double>& sh = sampleHeight_;
  const std::vector<bool>& sf = sampleFirm_;
  const int sampleCount = static_cast<int>(su.size());
  // Steep: with ground (without it it is already a hole), neither the first
  // nor the last.
  auto steep = [&](int k) {
    return k > 0 && k < sampleCount - 1 && !sf[k] && sh[k] > holeHeight_;
  };
  bool any = false;
  for (int k = 1; k < sampleCount - 1 && !any; k++) any = steep(k);
  if (!any) return;
  std::vector<Piece>& pieces = pieces_;
  int n = 0;
  auto add = [&](double start, double end, double startHeight, double endHeight, double low,
                 bool startEdge, bool endEdge, int kind) {
    if (static_cast<int>(pieces.size()) <= n) pieces.push_back(Piece{});
    Piece& p = pieces[n++];
    p.start = start;
    p.end = end;
    p.startHeight = startHeight;
    p.endHeight = endHeight;
    p.low = low;
    p.startEdge = startEdge;
    p.endEdge = endEdge;
    p.kind = kind;
    p.unstandable = kind != 0;
  };
  // Each tread, in firm and steep stretches (each steep stretch, from the
  // last firm sample before it, or the start of the tread, to the first
  // after, or its end). The edges, only the real ones (those of the tread).
  int k = 0;
  for (int i = 0; i < count; i++) {
    const Tread& t = treads[i];
    if (hole(t)) {
      add(t.start, t.end, t.startHeight, t.endHeight, holeHeight_, t.startEdge, t.endEdge, 2);
      continue;
    }
    double from = t.start;
    double fromHeight = t.startHeight;
    while (k < sampleCount && su[k] < t.start) k++;
    while (k < sampleCount && su[k] <= t.end) {
      if (!steep(k)) {
        k++;
        continue;
      }
      double low = sh[k];
      int e = k;
      while (e + 1 < sampleCount && su[e + 1] <= t.end && steep(e + 1)) low = std::min(low, sh[++e]);
      const bool before = su[k - 1] >= t.start;
      const bool after = e + 1 < sampleCount && su[e + 1] <= t.end;
      const double startU = before ? su[k - 1] : t.start;
      const double startH = before ? sh[k - 1] : t.startHeight;
      const double endU = after ? su[e + 1] : t.end;
      const double endH = after ? sh[e + 1] : t.endHeight;
      if (startU > from)
        add(from, startU, fromHeight, startH, std::min(fromHeight, startH),
            from == t.start && t.startEdge, false, 0);
      add(startU, endU, startH, endH, std::min(low, std::min(startH, endH)),
          startU == t.start && t.startEdge, endU == t.end && t.endEdge, 1);
      from = endU;
      fromHeight = endH;
      k = e + 1;
    }
    if (t.end > from)
      add(from, t.end, fromHeight, t.endHeight, std::min(fromHeight, t.endHeight),
          from == t.start && t.startEdge, t.endEdge, 0);
  }
  // A firm stretch shorter than a foot between two that are not stood on,
  // neither (the flat bottom of the crevice).
  for (int p = 1; p < n - 1; p++) {
    Piece& piece = pieces[p];
    if (!piece.unstandable && piece.end - piece.start < minTread && pieces[p - 1].unstandable &&
        pieces[p + 1].unstandable)
      piece.unstandable = true;
  }
  // The treads again.
  count = 0;
  int previous = -1;
  auto emit = [&](const Piece& piece) {
    // Without a real edge between the two, the same tread (as it was).
    if (previous >= 0 && piece.kind != 2 && !hole(treads[previous]) && !piece.startEdge &&
        !treads[previous].endEdge && treads[previous].end == piece.start) {
      treads[previous].end = piece.end;
      treads[previous].endHeight = piece.endHeight;
      treads[previous].endEdge = piece.endEdge;
      return;
    }
    const int t = addTread(piece.start, piece.startHeight, piece.startEdge);
    treads[t].end = piece.end;
    treads[t].endHeight = piece.endHeight;
    treads[t].endEdge = piece.endEdge;
    previous = t;
  };
  for (int p = 0; p < n; p++) {
    if (!pieces[p].unstandable) {
      emit(pieces[p]);
      continue;
    }
    // What is not stood on, together: a dip if it has something steep and
    // is lower than the firm ground on both sides (and there is ground on
    // both sides).
    int last = p;
    double low = pieces[p].low;
    bool hasSteep = pieces[p].kind == 1;
    while (last + 1 < n && pieces[last + 1].unstandable) {
      last++;
      low = std::min(low, pieces[last].low);
      if (pieces[last].kind == 1) hasSteep = true;
    }
    const double sides = p > 0 && last < n - 1
                             ? std::min(pieces[p - 1].endHeight, pieces[last + 1].startHeight)
                             : -std::numeric_limits<double>::infinity();
    if (hasSteep && low < sides - edgeHeight_) {
      if (previous >= 0) treads[previous].endEdge = true;
      const int t = addTread(pieces[p].start, low, true);
      treads[t].end = pieces[last].end;
      treads[t].endEdge = true;
      pieces[last + 1].startEdge = true;
      previous = t;
    } else {
      for (int q = p; q <= last; q++) emit(pieces[q]);
    }
    p = last;
  }
}

void GroundProfile::span(GroundDetector& detector, double a, double ha, double b, double hb, double near,
                         int splits) {
  if (std::abs(hb - ha) < edgeHeight_) {
    tread().end = b;
    tread().endHeight = hb;
    return;
  }
  double lo = a;
  double hi = b;
  double loHeight = ha;
  double hiHeight = hb;
  for (int k = 0; k < kEdgeRefineSteps; k++) {
    const double mid = (lo + hi) / 2;
    double hm = heightAt(detector, mid, near);
    if (!std::isfinite(hm)) hm = holeHeight_;
    // Another level: below both sides (a hole) or above. In between it is a
    // slope.
    const bool outside = hm < std::min(ha, hb) - edgeHeight_ || hm > std::max(ha, hb) + edgeHeight_;
    if (outside && splits < kMaxSplits) {
      span(detector, lo, loHeight, mid, hm, near, splits + 1);
      span(detector, mid, hm, hi, hb, near, splits + 1);
      return;
    }
    if (std::abs(hm - ha) < std::abs(hm - hb)) {
      lo = mid;
      loHeight = hm;
    } else {
      hi = mid;
      hiHeight = hm;
    }
  }
  const int t = treadIndex_;
  if (std::abs(hiHeight - loHeight) < edgeHeight_ / 2) {
    treads[t].end = b;
    treads[t].endHeight = hb;
    return;
  }
  const double edge = (lo + hi) / 2;
  treads[t].end = edge;
  treads[t].endHeight = loHeight;
  treads[t].endEdge = true;
  treadIndex_ = addTread(edge, hb, true);
}

void GroundProfile::markGaps(double maxLength, double crossLength, double stepUp, double stepDown,
                             double dipDepth) {
  for (int i = 1; i < count - 1; i++) {
    Tread& t = treads[i];
    const double before = treads[i - 1].endHeight;
    const double after = treads[i + 1].startHeight;
    const double bottom = std::max(t.startHeight, t.endHeight);
    const double low = bottom + edgeHeight_;
    t.gap = t.end - t.start < maxLength && before >= low && after >= low;
    const bool deep = before - bottom > stepDown || (before - bottom > dipDepth && after - bottom > dipDepth);
    t.cross = !t.gap && t.end - t.start <= crossLength && deep && after - before <= stepUp &&
              before - after <= stepDown;
    if (t.cross) t.gap = true;
  }
}

double GroundProfile::along(const Vec3& point) const {
  if (turn == 0)
    return (point.x - origin.x) * direction.x + (point.z - origin.z) * direction.z;
  const double ax = origin.x - center.x;
  const double az = origin.z - center.z;
  const double bx = point.x - center.x;
  const double bz = point.z - center.z;
  // Signed angle from a to b around +Y (positive = to the left).
  return turn * std::atan2(az * bx - ax * bz, ax * bx + az * bz) * radius;
}

Vec3& GroundProfile::point(double u, Vec3& out) { return moveAlong(origin, u, out); }

Vec3& GroundProfile::moveAlong(const Vec3& point, double u, Vec3& out) {
  const double du = u - along(point);
  if (turn == 0) return out.set(point.x, 0, point.z).addScaledVector(direction, du);
  const Vec3 v = rotateY(offset_.set(point.x - center.x, 0, point.z - center.z),
                         (turn * du) / radius);
  return out.copy(center).add(v);
}

Vec3& GroundProfile::tangent(double u, Vec3& out) {
  if (turn == 0) return out.copy(direction);
  const Vec3 v = rotateY(offset_.subVectors(origin, center), (turn * u) / radius);
  // Derivative of the rotation around +Y: (z, -x), towards where the angle
  // advances.
  return out.set(turn * v.z, 0, -turn * v.x).normalize();
}

double GroundProfile::pathScale(const Vec3& point) const {
  if (turn == 0) return 1;
  return std::hypot(point.x - center.x, point.z - center.z) / radius;
}

void GroundProfile::shift(const Vec3& offset) {
  origin.x += offset.x;
  origin.z += offset.z;
  center.x += offset.x;
  center.z += offset.z;
  shiftHeights(offset.y);
}

void GroundProfile::truncate(int count) {
  this->count = std::min(this->count, count);
  if (this->count > 0) treads[this->count - 1].endEdge = false;
}

void GroundProfile::dropFirst(int count) {
  if (count <= 0) return;
  count = std::min(count, this->count);
  for (int i = 0; i < this->count - count; i++) {
    std::swap(treads[i + count], treads[i]);
  }
  this->count -= count;
  if (this->count > 0) treads[0].startEdge = false;
}

void GroundProfile::shiftHeights(double dy) {
  for (int i = 0; i < count; i++) {
    treads[i].startHeight += dy;
    treads[i].endHeight += dy;
  }
}

int GroundProfile::treadIndex(double u) const {
  for (int i = 0; i < count; i++) {
    const Tread& t = treads[i];
    if (u >= t.start && u <= t.end) return i;
  }
  return -1;
}

double GroundProfile::height(double u) const {
  const int i = treadIndex(u);
  return i < 0 ? -std::numeric_limits<double>::infinity() : treadHeight(treads[i], u);
}

double GroundProfile::maxHeight(double u0, double u1) const {
  const double a = std::min(u0, u1);
  const double b = std::max(u0, u1);
  double max = -std::numeric_limits<double>::infinity();
  for (int i = 0; i < count; i++) {
    const Tread& t = treads[i];
    if (t.end < a || t.start > b) continue;
    max = std::max(max, treadHeight(t, std::max(a, t.start)));
    max = std::max(max, treadHeight(t, std::min(b, t.end)));
  }
  return max;
}

double GroundProfile::line(double u, double reach) const {
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  if (count == 0 || u < treads[0].start || u > treads[count - 1].end) return kNaN;
  // Knots (position, height) of each tread, in order; interpolate between
  // the two around u.
  double previousU = kNaN;
  double previousH = kNaN;
  for (int i = 0; i < count; i++) {
    const Tread& t = treads[i];
    // Not where there is no ground: one at the end of the profile (at the
    // bottom of a crevice between two rocks) is not a hole (it has no tread
    // behind), and the line went down towards the height it is aimed at.
    if (t.gap || hole(t)) continue;
    const bool short_ = t.end - t.start < 2 * reach && t.startEdge && t.endEdge;
    const double a = short_ ? (t.start + t.end) / 2 : t.startEdge ? std::min(t.start + reach, t.end) : t.start;
    const double b = short_ ? a : t.endEdge ? std::max(t.end - reach, a) : t.end;
    const double ha = treadHeight(t, a);
    if (u <= a)
      return std::isnan(previousU) ? ha : previousH + ((ha - previousH) * (u - previousU)) / (a - previousU);
    if (u <= b) return treadHeight(t, u);
    previousU = b;
    previousH = treadHeight(t, b);
  }
  return previousH;
}

int GroundProfile::addTread(double start, double height, bool edge) {
  if (static_cast<int>(treads.size()) <= count) {
    treads.push_back(Tread{});
  }
  Tread& t = treads[count++];
  t.start = start;
  t.end = start;
  t.startHeight = height;
  t.endHeight = height;
  t.startEdge = edge;
  t.endEdge = false;
  t.gap = false;
  t.cross = false;
  return count - 1;
}

double GroundProfile::heightAt(GroundDetector& detector, double u, double near) {
  Vec3& p = point(u, probe_);
  p.y = near + castHeight_;
  return detector.castDown(p, castHeight_ + castDepth_, hit_) ? hit_.point.y
                                                              : -std::numeric_limits<double>::infinity();
}

double treadHeight(const Tread& t, double u) {
  const double length = t.end - t.start;
  if (length <= 1e-9) return t.startHeight;
  return t.startHeight + ((t.endHeight - t.startHeight) * (u - t.start)) / length;
}

}  // namespace loco
