// A SurfaceDetector over analytic primitives (yawed/pitched boxes and
// vertical cylinders), the C++ analogue of the TS tests' `human.touchables =
// [mesh, ...]` (THREE meshes raycast by SurfaceDetector). The TouchController
// only needs the nearest surface along a ray, so a closed-form ray vs
// primitive test is exact.
#pragma once

#include <vector>

#include "loco/math.h"
#include "loco/terrain/surface_detector.h"

namespace loco::test {

struct SurfaceBox {
  Vec3 center;
  Vec3 halfExtents;
  double yaw = 0;    // rotation about +Y (rad)
  double pitch = 0;  // rotation about +X (rad), applied before the yaw (THREE Euler XYZ)
};

struct SurfaceCylinder {
  Vec3 center;  // centre of the cylinder (mid-height)
  double radius = 0;
  double height = 0;  // vertical extent
};

class CompositeSurfaceDetector : public SurfaceDetector {
 public:
  void addBox(const Vec3& center, const Vec3& size, double yaw = 0, double pitch = 0);
  void addCylinder(const Vec3& center, double radius, double height);

  // Number of primitives (used as the `object` identity: each primitive
  // reports its own index as the hit object, so the TouchController does
  // not touch the same one again while it is within reach).
  int size() const { return static_cast<int>(boxes_.size() + cylinders_.size()); }

  bool cast(const Vec3& origin, const Vec3& direction, double maxDistance, SurfaceHit& out) override;

 private:
  std::vector<SurfaceBox> boxes_;
  std::vector<SurfaceCylinder> cylinders_;
};

}  // namespace loco::test
