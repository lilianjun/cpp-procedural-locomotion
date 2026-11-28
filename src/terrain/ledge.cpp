// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/Ledge.ts.
#include "loco/terrain/ledge.h"

#include <cmath>
#include <functional>
#include <limits>

namespace loco {
namespace {

// Bisection steps to find the edge and the wall (with `ledgeWidth` 0.45 m, to
// ~0.7 cm).
constexpr int kEdgeSteps = 5;
// It finds the wall again this far behind the probe (m) to know which way it
// runs (see Ledge::probe), to ~1°. Less than ALONG_SLANT (cosine) off the
// travel, it is the travel: going straight along it, without the noise of the
// measure.
constexpr double kAlongProbe = 0.3;
const double kAlongSlant = std::cos((3 * kPi) / 180);

const Vec3 kUp(0, 1, 0);

}  // namespace

Ledge::Ledge(GroundDetector& detector) : detector_(detector) {}

void Ledge::reset() {
  ledge = false;
  width = std::numeric_limits<double>::infinity();
  end.x = std::numeric_limits<double>::quiet_NaN();
  side_ = 1;
}

void Ledge::shift(const Vec3& offset) {
  wallPoint.add(offset);
  end.add(offset);
}

bool Ledge::onLedge(const Vec3& position, const Vec3& forward) {
  if (ledge) return true;
  if (std::isnan(end.x)) return false;
  if ((end.x - position.x) * forward.x + (end.z - position.z) * forward.z > 0) return true;
  end.x = std::numeric_limits<double>::quiet_NaN();
  return false;
}

double Ledge::fromWall(const Vec3& point) const {
  return (point.x - wallPoint.x) * out.x + (point.z - wallPoint.z) * out.z;
}

int Ledge::probe(const LedgeProbe& probe) {
  const Vec3 right = right_.crossVectors(probe.forward, kUp).normalize();
  int rays = 0;
  std::function<Cut(double)> cut = [&](double x) {
    rays++;
    return cutAt(probe, right, x);
  };
  base_.copy(probe.point);
  int s = side_;
  side_ = -s;
  const double half = probe.width / 2;
  Cut found = cut(s * half);
  if (found == Cut::kGround || found == Cut::kOther) {
    // On a ledge, the other side too (the body goes stuck to the wall: the
    // edge may be beyond).
    if (!ledge) return rays;
    s = -s;
    found = cut(s * half);
    if (found == Cut::kGround || found == Cut::kOther) return setNone(probe.point, rays);
  }
  // Without ground on the line (the end of the ledge ahead, a hole), it
  // can't tell: as it was.
  if (cut(0) != Cut::kGround) return rays;
  const Cut looking = found;
  const double near = boundary(0, s * half, looking, cut);
  const Cut wanted = looking == Cut::kDrop ? Cut::kWall : Cut::kDrop;
  const double far = near - s * probe.width;
  if (cut(far) != wanted) return setNone(probe.point, rays);
  const double other = boundary(0, far, wanted, cut);
  const double wallAt = looking == Cut::kWall ? near : other;
  const double edgeAt = looking == Cut::kWall ? other : near;
  // The wall, again a little behind: which way it runs.
  first_.copy(probe.point).addScaledVector(right, wallAt);
  base_.copy(probe.point).addScaledVector(probe.forward, -kAlongProbe);
  const double sideOfWall = wallAt != 0 ? (wallAt > 0 ? 1.0 : -1.0) : 1.0;
  const double behindReach = wallAt + sideOfWall * probe.width;
  double ax = probe.forward.x;
  double az = probe.forward.z;
  if (cut(edgeAt / 2 + wallAt / 2) == Cut::kGround && cut(behindReach) == Cut::kWall) {
    const double behind = boundary(edgeAt / 2 + wallAt / 2, behindReach, Cut::kWall, cut, kEdgeSteps + 1);
    const double dx = first_.x - (base_.x + right.x * behind);
    const double dz = first_.z - (base_.z + right.z * behind);
    const double length = std::hypot(dx, dz);
    if (length > 1e-6 && std::abs(dx * probe.forward.x + dz * probe.forward.z) / length < kAlongSlant) {
      ax = dx / length;
      az = dz / length;
    }
  }
  base_.copy(probe.point);
  // Perpendicular to the wall, towards the side of the edge.
  out.set(-az, 0, ax);
  const double toEdge = (edgeAt - wallAt) * (right.x * out.x + right.z * out.z);
  if (toEdge < 0) out.negate();
  wallPoint.copy(first_);
  wallPoint.y = probe.ground;
  width = std::abs(edgeAt - wallAt) * std::abs(right.x * out.x + right.z * out.z);
  ledge = true;
  end.x = std::numeric_limits<double>::quiet_NaN();
  return rays;
}

double Ledge::wallDistance(const Vec3& point, const Vec3& out, double bottom, double top, double reach,
                           double from, int& rays) {
  auto has = [&](double d) {
    rays++;
    Vec3 origin = origin_.copy(point).addScaledVector(out, -d);
    origin.y = top;
    if (!detector_.castDown(origin, top - bottom, hit_)) return false;
    return hit_.point.y >= bottom;
  };
  double lo = 0;
  double hi = reach;
  int steps = kEdgeSteps + 2;
  // Close to where it was: two rays and a few bisections.
  const double window = reach / 16;
  if (std::isfinite(from) && from - window > 0 && from + window < reach) {
    if (!has(from - window) && has(from + window)) {
      lo = from - window;
      hi = from + window;
      steps = 3;
    }
  }
  if (steps > 3) {
    if (has(0)) return 0;
    if (!has(reach)) return std::numeric_limits<double>::infinity();
  }
  for (int i = 0; i < steps; i++) {
    const double mid = (lo + hi) / 2;
    if (has(mid))
      hi = mid;
    else
      lo = mid;
  }
  return (lo + hi) / 2;
}

int Ledge::setNone(const Vec3& point, int rays) {
  if (ledge) end.copy(point);
  ledge = false;
  width = std::numeric_limits<double>::infinity();
  return rays;
}

double Ledge::boundary(double inside, double outside, Cut kind,
                       const std::function<Cut(double)>& cut, int steps) {
  for (int i = 0; i < steps; i++) {
    const double mid = (inside + outside) / 2;
    if (cut(mid) == kind)
      outside = mid;
    else
      inside = mid;
  }
  return (inside + outside) / 2;
}

Ledge::Cut Ledge::cutAt(const LedgeProbe& probe, const Vec3& right, double x) {
  Vec3 origin = origin_.copy(base_).addScaledVector(right, x);
  origin.y = probe.ground + probe.rayHeight;
  if (!detector_.castDown(origin, probe.rayHeight + probe.drop, hit_)) return Cut::kDrop;
  const double y = hit_.point.y - probe.ground;
  // Starting inside a block (higher than rayHeight), its top face: a wall.
  if (hit_.distance < 0 || y >= probe.wall) return Cut::kWall;
  if (y < -probe.drop) return Cut::kDrop;
  // A step that can be stepped up or down is neither ledge ground nor wall.
  return std::abs(y) <= probe.drop / 4 ? Cut::kGround : Cut::kOther;
}

}  // namespace loco
