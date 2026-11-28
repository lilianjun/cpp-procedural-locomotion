// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/StaticGroundDetector.ts (height-function variant; see
// the header).
#include "loco/terrain/static_ground_detector.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace loco {

StaticGroundDetector::StaticGroundDetector(HeightFunction height, double normalStep)
    : height_(std::move(height)), normalStep_(normalStep) {}

bool StaticGroundDetector::castDown(const Vec3& origin, double maxDistance, GroundHit& out) {
  if (!height_) return false;
  const double h = height_(origin.x, origin.z);
  if (!std::isfinite(h)) return false;
  if (h > origin.y) {
    // Inside the ground: the surface above the origin is the top of a block,
    // seen from inside (a heightfield surface is single-sided, and there is
    // no ceiling below it). A top that close above the origin isn't above
    // it (see kInsideTolerance).
    if (h < origin.y + kInsideTolerance || h > origin.y + kInsideSearch) return false;
    out.point.set(origin.x, h, origin.z);
    out.normal = normalAt(origin.x, origin.z);
    out.distance = origin.y - h;
    return true;
  }
  // Ground below the origin.
  if (origin.y - h > maxDistance) return false;
  out.point.set(origin.x, h, origin.z);
  out.normal = normalAt(origin.x, origin.z);
  out.distance = origin.y - h;
  return true;
}

Vec3 StaticGroundDetector::normalAt(double x, double z) const {
  const double e = normalStep_;
  const double h = height_(x, z);
  double hx = 0;
  double hz = 0;
  const double hp = height_(x + e, z);
  const double hm = height_(x - e, z);
  if (std::isfinite(hp) && std::isfinite(hm)) {
    hx = (hp - hm) / (2 * e);
  } else if (std::isfinite(hp)) {
    hx = (hp - h) / e;
  } else if (std::isfinite(hm)) {
    hx = (h - hm) / e;
  }
  const double fp = height_(x, z + e);
  const double fm = height_(x, z - e);
  if (std::isfinite(fp) && std::isfinite(fm)) {
    hz = (fp - fm) / (2 * e);
  } else if (std::isfinite(fp)) {
    hz = (fp - h) / e;
  } else if (std::isfinite(fm)) {
    hz = (h - fm) / e;
  }
  Vec3 n(-hx, 1, -hz);
  if (n.lengthSq() == 0) n.set(0, 1, 0);
  n.normalize();
  if (n.y < 0) n.negate();
  return n;
}

}  // namespace loco
