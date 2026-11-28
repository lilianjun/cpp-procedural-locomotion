// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/NarrowPath.ts.
#include "loco/terrain/narrow_path.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace loco {
namespace {

// Bisection steps to find each edge (with `narrowWidth` 0.3 m, to ~0.5 cm).
constexpr int kEdgeSteps = 5;
// The direction of the path: it finds the same edge again this far behind
// the probe (m), towards the body (with one more bisection step: it starts
// from the whole width), and the path runs along the line between both (to
// ~1°). Less than ALONG_SLANT (cosine) off the travel, it is the travel:
// walking straight along it, without the noise of the measure. With more (it
// was 10°), turning on the path the error stayed: the next probes look along
// it.
constexpr double kAlongProbe = 0.25;
const double kAlongSlant = std::cos((3 * kPi) / 180);
// A new narrow path goes on: there is ground this far past its centre along
// it (m, ahead). The tip of a platform's corner, met at an angle, drops on
// both sides of the probe within `width` too, but ends right there: before,
// going to a corner it balanced, and standing there it never let go (it
// never got past where the path ended).
constexpr double kGoesOn = 0.25;

const Vec3 kUp(0, 1, 0);

}  // namespace

NarrowPath::NarrowPath(GroundDetector& detector) : detector_(detector) {}

void NarrowPath::reset() {
  narrow = false;
  width = std::numeric_limits<double>::infinity();
  end.x = std::numeric_limits<double>::quiet_NaN();
  side_ = 1;
  away_[0] = away_[1] = std::numeric_limits<double>::quiet_NaN();
}

void NarrowPath::shift(const Vec3& offset) {
  center.add(offset);
  end.add(offset);
}

bool NarrowPath::onPath(const Vec3& position, const Vec3& forward) {
  if (narrow) return true;
  if (std::isnan(end.x)) return false;
  if ((end.x - position.x) * forward.x + (end.z - position.z) * forward.z > 0) return true;
  end.x = std::numeric_limits<double>::quiet_NaN();
  return false;
}

int NarrowPath::probe(const NarrowProbe& probe) {
  const Vec3 right = right_.crossVectors(probe.forward, kUp).normalize();
  int rays = 0;
  std::function<bool(double)> drops = [&](double x) {
    rays++;
    return dropAt(probe, right, x);
  };
  base_.copy(probe.point);
  int s = side_;
  side_ = -s;
  const double half = probe.width / 2;
  level_ = probe.ground;
  if (probe.levelAhead) {
    rays++;
    Vec3 origin = origin_.copy(probe.point);
    origin.y = probe.ground + probe.rayHeight;
    if (detector_.castDown(origin, 2 * probe.rayHeight, hit_)) level_ = hit_.point.y;
  }
  // Around the line of travel or, on a narrow path, around its centre (the
  // body may go off it a little). Looking along it the other way (turning
  // round on it), `right` is against `across`: the centre, on the other
  // side.
  const double d = right.dot(across);
  const double c =
      narrow ? offset(probe.point) / (d < 0 ? std::min(d, -0.5) : std::max(d, 0.5)) : 0;
  if (!drops(c + s * half)) {
    // Ground at half the width on this side: if the path were narrow, the
    // other side would drop before half the width (the next probe looks
    // there first). On a narrow path, unless the other side drops: its
    // centre, measured further back, may be a little off, and on a path
    // almost as wide as `width` the ray fell on its edge.
    if (!narrow || !drops(c - s * half)) {
      if (narrow) setWide(probe.point);
      return rays;
    }
    s = -s;
  }
  // Without ground in the middle (the end of the path ahead, a gap), it
  // can't tell: as it was.
  if (drops(c)) return rays;
  const double edge = this->edge(c, c + s * half, drops);
  const double across = edge - s * probe.width;
  if (!drops(across)) {
    if (narrow) setWide(probe.point);
    return rays;
  }
  const double other = this->edge(c, across, drops);
  center.copy(probe.point).addScaledVector(right, (edge + other) / 2);
  center.y = level_;
  rays += direction(probe, right, s, edge, (edge + other) / 2);
  // A new one has to go on ahead (it is not the tip of a corner).
  if (!narrow) {
    rays++;
    if (endsAt(probe, right)) return rays;
  }
  narrow = true;
  end.x = std::numeric_limits<double>::quiet_NaN();
  // Measured in an oblique cut, the real width is smaller.
  width = std::abs(edge - other) * std::abs(right.dot(this->across));
  away_[0] = away_[1] = std::numeric_limits<double>::quiet_NaN();
  return rays;
}

bool NarrowPath::dropsAway(int side, double maxDown, double beyond, double rayHeight) {
  const int k = side > 0 ? 1 : 0;
  if (std::isnan(away_[k])) {
    const double reach = (side > 0 ? 1 : -1) * (width / 2 + beyond);
    Vec3 origin = origin_.copy(center).addScaledVector(across, reach);
    origin.y = center.y + rayHeight;
    const bool hit = detector_.castDown(origin, rayHeight + maxDown, hit_);
    away_[k] = !hit || hit_.point.y < center.y - maxDown ? 1 : 0;
  }
  return away_[k] == 1;
}

int NarrowPath::direction(const NarrowProbe& probe, const Vec3& right, double s, double edge,
                          double middle) {
  int rays = 0;
  across.copy(right);
  const Vec3& forward = probe.forward;
  base_.copy(probe.point).addScaledVector(forward, -kAlongProbe);
  std::function<bool(double)> drops = [&](double x) {
    rays++;
    return dropAt(probe, right, x);
  };
  // From the middle (still on the path) to the whole width on that side
  // (already outside).
  const double outside = middle + s * probe.width;
  if (drops(middle) || !drops(outside)) {
    base_.copy(probe.point);
    return rays;
  }
  const double behind = this->edge(middle, outside, drops, kEdgeSteps + 1);
  base_.copy(probe.point);
  // The edge goes from (-ALONG_PROBE, behind) to (0, edge) in (ahead,
  // right).
  const double ahead = kAlongProbe;
  const double sideways = edge - behind;
  const double length = std::hypot(ahead, sideways);
  // Along: ahead*ahead + right*sideways; across, to its right.
  const double ax = (forward.x * ahead + right.x * sideways) / length;
  const double az = (forward.z * ahead + right.z * sideways) / length;
  across.set(-az, 0, ax);
  if (across.dot(right) < 0) across.negate();
  if (across.dot(right) > kAlongSlant) across.copy(right);
  return rays;
}

bool NarrowPath::endsAt(const NarrowProbe& probe, const Vec3& right) {
  // Along: perpendicular to `across`, towards where it goes.
  double ax = -across.z;
  double az = across.x;
  if (ax * probe.forward.x + az * probe.forward.z < 0) {
    ax = -ax;
    az = -az;
  }
  base_.copy(center);
  base_.x += ax * kGoesOn;
  base_.z += az * kGoesOn;
  const bool ends = dropAt(probe, right, 0);
  base_.copy(probe.point);
  return ends;
}

double NarrowPath::offset(const Vec3& point) const {
  return (center.x - point.x) * across.x + (center.z - point.z) * across.z;
}

void NarrowPath::setWide(const Vec3& point) {
  narrow = false;
  width = std::numeric_limits<double>::infinity();
  end.copy(point);
}

double NarrowPath::edge(double inside, double outside, const std::function<bool(double)>& drops,
                        int steps) {
  for (int i = 0; i < steps; i++) {
    const double mid = (inside + outside) / 2;
    if (drops(mid))
      outside = mid;
    else
      inside = mid;
  }
  return (inside + outside) / 2;
}

bool NarrowPath::dropAt(const NarrowProbe& probe, const Vec3& right, double x) {
  Vec3 origin = origin_.copy(base_).addScaledVector(right, x);
  origin.y = level_ + probe.rayHeight;
  if (!detector_.castDown(origin, probe.rayHeight + probe.drop, hit_)) return true;
  return hit_.point.y < level_ - probe.drop;
}

}  // namespace loco
