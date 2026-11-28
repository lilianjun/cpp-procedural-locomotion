// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/Colliders.ts.
#include "loco/terrain/colliders.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace loco {
namespace {

const Vec3 kUp(0, 1, 0);

// Corner `k` (0-7) of the box [`min`, `max`], in `out`.
Vec3& corner(const Vec3& min, const Vec3& max, int k, Vec3& out) {
  return out.set(k & 1 ? max.x : min.x, k & 2 ? max.y : min.y, k & 4 ? max.z : min.z);
}

Vec3& setFromMatrixColumn(Vec3& v, const Mat4& m, int col) {
  return v.set(m.e[col * 4], m.e[col * 4 + 1], m.e[col * 4 + 2]);
}

// Rotation about +Y by `yaw` (rad), counterclockwise seen from above, with
// translation `center`: the world matrix of a ColliderBox.
Mat4 boxMatrix(const Vec3& center, double yaw) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  Mat4 m;
  // Columns: +X -> (c, 0, -s), +Y -> (0, 1, 0), +Z -> (s, 0, c).
  m.set(c, 0, s, center.x, 0, 1, 0, center.y, -s, 0, c, center.z, 0, 0, 0, 1);
  return m;
}

}  // namespace

Colliders::Colliders(std::vector<Collider> items) : items_(std::move(items)) { update(); }

void Colliders::update() {
  used_ = 0;
  for (const Collider& item : items_) {
    if (std::holds_alternative<ColliderCylinder>(item)) continue;
    const ColliderBox& box = std::get<ColliderBox>(item);
    const Vec3 min(-box.halfExtents.x, -box.halfExtents.y, -box.halfExtents.z);
    const Vec3 max(box.halfExtents.x, box.halfExtents.y, box.halfExtents.z);
    addFootprint(boxMatrix(box.center, box.yaw), min, max);
  }
}

double Colliders::distance(double x, double z, double bottom, double top, Vec3* away) const {
  const double kInfinity = std::numeric_limits<double>::infinity();
  double nearest = kInfinity;
  Vec3 local, closest, axis;
  for (const Collider& item : items_) {
    if (!std::holds_alternative<ColliderCylinder>(item)) continue;
    const ColliderCylinder& cyl = std::get<ColliderCylinder>(item);
    const double base = cyl.center.y;
    if (base > top || base + cyl.height.value_or(kInfinity) < bottom) continue;
    const double dx = x - cyl.center.x;
    const double dz = z - cyl.center.z;
    const double r = std::hypot(dx, dz);
    const double d = r - cyl.radius;
    if (d < nearest) {
      nearest = d;
      if (away != nullptr) away->set(r > 1e-9 ? dx / r : 1, 0, r > 1e-9 ? dz / r : 0);
    }
  }
  for (int k = 0; k < used_; k++) {
    const Footprint& f = footprints_[k];
    if (f.bottom > top || f.top < bottom) continue;
    local.set(x, 0, z).applyMatrix4(f.inverse);
    const bool inside =
        local.x >= f.min.x && local.x <= f.max.x && local.z >= f.min.z && local.z <= f.max.z;
    double d;
    if (!inside) {
      // The closest point of the rectangle, in world.
      closest
          .set(std::min(std::max(local.x, f.min.x), f.max.x), 0,
               std::min(std::max(local.z, f.min.z), f.max.z))
          .applyMatrix4(f.matrix);
      const double dx = x - closest.x;
      const double dz = z - closest.z;
      d = std::hypot(dx, dz);
      if (d < nearest) {
        nearest = d;
        if (away != nullptr) away->set(d > 1e-9 ? dx / d : 1, 0, d > 1e-9 ? dz / d : 0);
      }
    } else {
      // Inside: towards the closest side (in metres).
      const double sides[4] = {(local.x - f.min.x) * f.scaleX, (f.max.x - local.x) * f.scaleX,
                               (local.z - f.min.z) * f.scaleZ, (f.max.z - local.z) * f.scaleZ};
      int side = 0;
      for (int s = 1; s < 4; s++) {
        if (sides[s] < sides[side]) side = s;
      }
      d = -sides[side];
      if (d < nearest) {
        nearest = d;
        if (away != nullptr) {
          setFromMatrixColumn(axis, f.matrix, side < 2 ? 0 : 2).setY(0).normalize();
          away->copy(axis).multiplyScalar(side % 2 == 0 ? -1 : 1);
        }
      }
    }
  }
  return nearest;
}

void Colliders::addFootprint(const Mat4& matrix, const Vec3& min, const Vec3& max) {
  if (used_ == static_cast<int>(footprints_.size())) {
    footprints_.push_back(Footprint{});
  }
  Footprint& f = footprints_[used_++];
  const double kInfinity = std::numeric_limits<double>::infinity();
  f.bottom = kInfinity;
  f.top = -kInfinity;
  Vec3 cornerV, axis;
  for (int k = 0; k < 8; k++) {
    corner(min, max, k, cornerV).applyMatrix4(matrix);
    f.bottom = std::min(f.bottom, cornerV.y);
    f.top = std::max(f.top, cornerV.y);
  }
  // Turned only around the vertical (its y axis stays vertical): its box, in
  // plan, with its axes.
  if (setFromMatrixColumn(axis, matrix, 1).normalize().dot(kUp) > 0.999) {
    f.matrix.copy(matrix);
    f.min.copy(min);
    f.max.copy(max);
    f.scaleX = setFromMatrixColumn(axis, matrix, 0).length();
    f.scaleZ = setFromMatrixColumn(axis, matrix, 2).length();
  } else {
    // Tilted (a stair railing): its box in world, in plan.
    f.matrix.identity();
    f.min.set(kInfinity, 0, kInfinity);
    f.max.set(-kInfinity, 0, -kInfinity);
    for (int k = 0; k < 8; k++) {
      corner(min, max, k, cornerV).applyMatrix4(matrix);
      f.min.set(std::min(f.min.x, cornerV.x), 0, std::min(f.min.z, cornerV.z));
      f.max.set(std::max(f.max.x, cornerV.x), 0, std::max(f.max.z, cornerV.z));
    }
    f.scaleX = 1;
    f.scaleZ = 1;
  }
  f.inverse.copy(f.matrix).invert();
}

}  // namespace loco
