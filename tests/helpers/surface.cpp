// CompositeSurfaceDetector: ray vs yawed/pitched box (slab test in the
// box's local frame) and ray vs vertical cylinder (side + caps).
#include "helpers/surface.h"

#include <cmath>
#include <limits>

namespace loco::test {

void CompositeSurfaceDetector::addBox(const Vec3& center, const Vec3& size, double yaw, double pitch) {
  boxes_.push_back(SurfaceBox{center, Vec3(size.x / 2, size.y / 2, size.z / 2), yaw, pitch});
}
void CompositeSurfaceDetector::addCylinder(const Vec3& center, double radius, double height) {
  cylinders_.push_back(SurfaceCylinder{center, radius, height});
}

namespace {
// Ray vs box in the box's local frame (yaw about Y, then pitch about X:
// the inverse of R = Ry(yaw) * Rx(pitch)). Returns the distance along
// the ray, or -1. `normalOut` is the world-space outward normal.
double rayBox(const Vec3& origin, const Vec3& dir, const SurfaceBox& box, Vec3& normalOut) {
  double cy = std::cos(-box.yaw), sy = std::sin(-box.yaw);
  double cp = std::cos(-box.pitch), sp = std::sin(-box.pitch);
  Vec3 d = origin - box.center;
  // Local origin/direction (rotate by -yaw about Y, then -pitch about X).
  Vec3 ry(d.x * cy + d.z * sy, d.y, -d.x * sy + d.z * cy);
  Vec3 lo(ry.x, ry.y * cp - ry.z * sp, ry.y * sp + ry.z * cp);
  Vec3 rdir(dir.x * cy + dir.z * sy, dir.y, -dir.x * sy + dir.z * cy);
  Vec3 ld(rdir.x, rdir.y * cp - rdir.z * sp, rdir.y * sp + rdir.z * cp);
  double tmin = 0, tmax = std::numeric_limits<double>::infinity();
  int axis = -1;
  double sign = 0;
  const double o[3] = {lo.x, lo.y, lo.z};
  const double dd[3] = {ld.x, ld.y, ld.z};
  const double h[3] = {box.halfExtents.x, box.halfExtents.y, box.halfExtents.z};
  for (int i = 0; i < 3; ++i) {
    if (std::abs(dd[i]) < 1e-12) {
      if (o[i] < -h[i] || o[i] > h[i]) return -1;
      continue;
    }
    double t1 = (-h[i] - o[i]) / dd[i];
    double t2 = (h[i] - o[i]) / dd[i];
    double s = -1;
    if (t1 > t2) {
      std::swap(t1, t2);
      s = 1;
    }
    if (t1 > tmin) {
      tmin = t1;
      axis = i;
      sign = s;
    }
    tmax = std::min(tmax, t2);
    if (tmin > tmax) return -1;
  }
  if (tmin < 0) return -1;  // origin inside the box: no face hit from outside
  Vec3 ln(0, 0, 0);
  if (axis == 0) ln.x = sign;
  if (axis == 1) ln.y = sign;
  if (axis == 2) ln.z = sign;
  // Back to world (rotate by +pitch about X, then +yaw about Y).
  double cp2 = std::cos(box.pitch), sp2 = std::sin(box.pitch);
  Vec3 rx(ln.x, ln.y * cp2 - ln.z * sp2, ln.y * sp2 + ln.z * cp2);
  double cy2 = std::cos(box.yaw), sy2 = std::sin(box.yaw);
  normalOut.set(rx.x * cy2 + rx.z * sy2, rx.y, -rx.x * sy2 + rx.z * cy2);
  return tmin;
}

// Ray vs vertical cylinder (side + top/bottom caps). Returns the distance,
// or -1.
double rayCylinder(const Vec3& origin, const Vec3& dir, const SurfaceCylinder& cyl, Vec3& normalOut) {
  double best = std::numeric_limits<double>::infinity();
  Vec3 bestN;
  // Side: (ox + t*dx)^2 + (oz + t*dz)^2 = r^2, relative to the axis.
  double ox = origin.x - cyl.center.x, oz = origin.z - cyl.center.z;
  double a = dir.x * dir.x + dir.z * dir.z;
  if (a > 1e-12) {
    double b = 2 * (ox * dir.x + oz * dir.z);
    double c = ox * ox + oz * oz - cyl.radius * cyl.radius;
    double disc = b * b - 4 * a * c;
    if (disc >= 0) {
      double sq = std::sqrt(disc);
      for (double t : {(-b - sq) / (2 * a), (-b + sq) / (2 * a)}) {
        if (t < 0 || t >= best) continue;
        double y = origin.y + t * dir.y;
        if (y < cyl.center.y - cyl.height / 2 || y > cyl.center.y + cyl.height / 2) continue;
        best = t;
        double nx = (ox + t * dir.x) / cyl.radius;
        double nz = (oz + t * dir.z) / cyl.radius;
        bestN.set(nx, 0, nz);
      }
    }
  }
  // Caps.
  if (std::abs(dir.y) > 1e-12) {
    for (int k = 0; k < 2; ++k) {
      double yCap = cyl.center.y + (k == 0 ? -cyl.height / 2 : cyl.height / 2);
      double t = (yCap - origin.y) / dir.y;
      if (t < 0 || t >= best) continue;
      double px = origin.x + t * dir.x - cyl.center.x;
      double pz = origin.z + t * dir.z - cyl.center.z;
      if (px * px + pz * pz > cyl.radius * cyl.radius) continue;
      best = t;
      bestN.set(0, k == 0 ? -1 : 1, 0);
    }
  }
  if (best == std::numeric_limits<double>::infinity()) return -1;
  normalOut = bestN;
  return best;
}
}  // namespace

bool CompositeSurfaceDetector::cast(const Vec3& origin, const Vec3& direction, double maxDistance,
                                    SurfaceHit& out) {
  double best = maxDistance;
  Vec3 bestPoint, bestNormal;
  const void* bestObject = nullptr;
  int index = 0;
  for (const auto& box : boxes_) {
    Vec3 n;
    double t = rayBox(origin, direction, box, n);
    if (t >= 0 && t < best) {
      best = t;
      bestPoint = origin + direction * t;
      bestNormal = n;
      bestObject = &box;
    }
    ++index;
  }
  for (const auto& cyl : cylinders_) {
    Vec3 n;
    double t = rayCylinder(origin, direction, cyl, n);
    if (t >= 0 && t < best) {
      best = t;
      bestPoint = origin + direction * t;
      bestNormal = n;
      bestObject = &cyl;
    }
    ++index;
  }
  if (!bestObject) return false;
  out.point = bestPoint;
  out.normal = bestNormal;
  out.distance = best;
  out.object = bestObject;
  return true;
}

}  // namespace loco::test
