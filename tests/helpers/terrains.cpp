// Port of tests/helpers/terrains.ts (analytic version).
#include "helpers/terrains.h"

#include <cmath>
#include <limits>

namespace loco::test {

namespace {
const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kTan15 = 0.2679491924311227;  // tan(15 deg)
const double kCos15 = 0.9659258262890683;  // cos(15 deg)
}  // namespace

double terrainHalfExtent(TerrainKind kind) {
  switch (kind) {
    case TerrainKind::kFlat: return 45;
    case TerrainKind::kSlopeSide:
    case TerrainKind::kSlopeFront: return 8;
    case TerrainKind::kBumpy: return 7;
  }
  return 45;
}

double bumpHeight(double x, double z) {
  return 0.03 * std::sin((2 * M_PI * x) / 0.9) * std::cos((2 * M_PI * z) / 1.1) +
         0.02 * std::sin((2 * M_PI * (x + 0.7 * z)) / 0.5);
}

Terrain::Terrain(TerrainKind kind)
    : kind_(kind), detector_([this](double x, double z) { return heightAt(x, z); }) {
  if (kind_ == TerrainKind::kBumpy) {
    meshTris_ = makeBumpyMesh();
    meshValid_ = true;
    baseMeshAdded_ = true;
    rebuildMeshDetector();
  }
}

void Terrain::rebuildMeshDetector() {
  meshDetector_ = std::make_unique<MeshGroundDetector>(meshTris_);
}

// The base plane as triangles (local coordinates), added once, the first
// time a box or ellipsoid needs the mesh. Flat: the 100x100 plane of TS
// makePlane(100). Slopes: the 20x20 plane rotated 15 deg, corners at
// u/v = +/-10 along the slope (x = +/-10*cos15 for slopeSide, z =
// +/-10*cos15 for slopeFront), y = baseHeight_ + the slope height.
void Terrain::ensureBaseMesh() {
  if (baseMeshAdded_) return;
  baseMeshAdded_ = true;
  const double y0 = baseHeight_;
  switch (kind_) {
    case TerrainKind::kFlat: {
      std::vector<MeshTriangle> plane = makePlaneMesh(100, y0);
      meshTris_.insert(meshTris_.end(), plane.begin(), plane.end());
      break;
    }
    case TerrainKind::kSlopeSide: {
      const double hx = 10 * kCos15;  // x at u = +/-10
      const double hy = 10 * std::sin(15 * M_PI / 180);  // y at u = +/-10
      addQuad(meshTris_, Vec3(-hx, y0 - hy, -10), Vec3(hx, y0 + hy, -10), Vec3(hx, y0 + hy, 10),
              Vec3(-hx, y0 - hy, 10));
      break;
    }
    case TerrainKind::kSlopeFront: {
      const double hz = 10 * kCos15;  // z at v = +/-10
      const double hy = 10 * std::sin(15 * M_PI / 180);  // y at v = +/-10
      addQuad(meshTris_, Vec3(-10, y0 + hy, -hz), Vec3(10, y0 + hy, -hz), Vec3(10, y0 - hy, hz),
              Vec3(-10, y0 - hy, hz));
      break;
    }
    case TerrainKind::kBumpy:
      break;  // already added in the constructor
  }
  meshValid_ = true;
}

void Terrain::setScale(double s) {
  scale_ = s;
  detector_ = StaticGroundDetector([this](double x, double z) { return heightAt(x, z); }, 0.01 * s);
}

void Terrain::addBox(const Vec3& center, const Vec3& size, double yaw, double pitch) {
  boxes_.push_back(BoxSurface{center, Vec3(size.x / 2, size.y / 2, size.z / 2), yaw, pitch});
  if (yaw == 0 && pitch == 0) {
    ensureBaseMesh();
    std::vector<MeshTriangle> box = makeBoxMesh(center, size);
    meshTris_.insert(meshTris_.end(), box.begin(), box.end());
    rebuildMeshDetector();
  } else {
    meshValid_ = false;
  }
}
void Terrain::addEllipsoid(const Vec3& center, const Vec3& radii) {
  ellipsoids_.push_back(EllipsoidSurface{center, radii});
  ensureBaseMesh();
  // TS: SphereGeometry(1, 12, 8) scaled non-uniformly.
  std::vector<MeshTriangle> ellipsoid = makeEllipsoidMesh(center, radii, 0, 0, 12, 8);
  meshTris_.insert(meshTris_.end(), ellipsoid.begin(), ellipsoid.end());
  rebuildMeshDetector();
}
void Terrain::addCylinderSector(const CylinderSector& sector) {
  sectors_.push_back(sector);
  meshValid_ = false;
}
void Terrain::addHeightFn(std::function<double(double, double)> fn) {
  heightFns_.push_back(std::move(fn));
  meshValid_ = false;
}

void Terrain::addTriangles(const std::vector<MeshTriangle>& tris) {
  ensureBaseMesh();
  meshTris_.insert(meshTris_.end(), tris.begin(), tris.end());
  rebuildMeshDetector();
}

double Terrain::baseHeightAt(double x, double z) const {
  switch (kind_) {
    case TerrainKind::kFlat:
      if (std::abs(x) <= 50 && std::abs(z) <= 50) return baseHeight_;
      return kNaN;
    case TerrainKind::kSlopeSide: {
      // Plane rotated about +Z by 15 deg: y = x * tan(15 deg).
      double u = x / kCos15;
      if (std::abs(u) <= 10 && std::abs(z) <= 10) return baseHeight_ + x * kTan15;
      return kNaN;
    }
    case TerrainKind::kSlopeFront: {
      // Plane rotated about +X by 15 deg: y = -z * tan(15 deg).
      double v = z / kCos15;
      if (std::abs(x) <= 10 && std::abs(v) <= 10) return baseHeight_ - z * kTan15;
      return kNaN;
    }
    case TerrainKind::kBumpy:
      if (std::abs(x) <= 2.5 && std::abs(z) <= 8) return baseHeight_ + bumpHeight(x, z);
      return kNaN;
  }
  return kNaN;
}

double Terrain::boxHeightAt(const BoxSurface& box, double x, double z) const {
  // Point in the box's local frame (rotation Ry(yaw) * Rx(pitch); a single
  // axis is used in every test, so the order does not matter there).
  // The top face is a plane; iterate twice: the local z extent of a
  // pitched box depends on the height, which depends on the plane.
  double y = box.center.y + box.halfExtents.y;
  for (int iter = 0; iter < 3; ++iter) {
    double dx = x - box.center.x;
    double dy = y - box.center.y;
    double dz = z - box.center.z;
    // Inverse pitch (about X): (dy, dz) -> (dy*cos+dz*sin, -dy*sin+dz*cos)
    double cp = std::cos(-box.pitch);
    double sp = std::sin(-box.pitch);
    double ly = dy * cp - dz * sp;
    double lz = dy * sp + dz * cp;
    // Inverse yaw (about Y): (dx, lz) -> (dx*cos+lz*sin, -dx*sin+lz*cos)
    double cy = std::cos(-box.yaw);
    double sy = std::sin(-box.yaw);
    double lx = dx * cy + lz * sy;
    double lz2 = -dx * sy + lz * cy;
    if (std::abs(lx) > box.halfExtents.x || std::abs(lz2) > box.halfExtents.z) return kNaN;
    // Top face plane: normal n = R * (0, 1, 0); y from n . (p - topCentre) = 0.
    // R * (0,1,0) for Ry(yaw)*Rx(pitch): (sin(yaw)*cos(pitch), cos(pitch), -sin(pitch))... 
    // computed directly: Rx(pitch) maps (0,1,0) to (0, cos p, sin p); Ry(yaw) maps that to
    // (sin(yaw)*sin(p), cos(p), cos(yaw)*sin(p)).
    double sp2 = std::sin(box.pitch);
    double cp2 = std::cos(box.pitch);
    double sy2 = std::sin(box.yaw);
    double cy2 = std::cos(box.yaw);
    Vec3 n(sy2 * sp2, cp2, cy2 * sp2);
    Vec3 topCentre(box.center.x + n.x * box.halfExtents.y, box.center.y + n.y * box.halfExtents.y,
                   box.center.z + n.z * box.halfExtents.y);
    (void)ly;
    if (std::abs(n.y) < 1e-9) return kNaN;
    double yNew = topCentre.y - (n.x * (x - topCentre.x) + n.z * (z - topCentre.z)) / n.y;
    if (std::abs(yNew - y) < 1e-12) return yNew;
    y = yNew;
  }
  return y;
}

double Terrain::heightAt(double x, double z) const {
  // Local coordinates (terrain scale + offset, as the THREE group).
  double lx = (x - offset_.x) / scale_;
  double lz = (z - offset_.z) / scale_;
  double best = baseHeightAt(lx, lz);
  for (const auto& box : boxes_) {
    double h = boxHeightAt(box, lx, lz);
    if (!std::isnan(h) && (std::isnan(best) || h > best)) best = h;
  }
  for (const auto& e : ellipsoids_) {
    double dx = (lx - e.center.x) / e.radii.x;
    double dz = (lz - e.center.z) / e.radii.z;
    double q = 1 - dx * dx - dz * dz;
    if (q >= 0) {
      double h = e.center.y + e.radii.y * std::sqrt(q);
      if (std::isnan(best) || h > best) best = h;
    }
  }
  for (const auto& s : sectors_) {
    double dx = lx - s.center.x;
    double dz = lz - s.center.z;
    if (std::hypot(dx, dz) > s.outer) continue;
    double phi = std::atan2(dx, dz) * 180.0 / M_PI;
    if (phi < 0) phi += 360;
    double start = std::fmod(s.thetaStartDeg, 360.0);
    if (start < 0) start += 360;
    double rel = std::fmod(phi - start + 360.0, 360.0);
    if (rel <= s.thetaLengthDeg) {
      if (std::isnan(best) || s.height > best) best = s.height;
    }
  }
  for (const auto& fn : heightFns_) {
    double h = fn(lx, lz);
    if (!std::isnan(h) && (std::isnan(best) || h > best)) best = h;
  }
  if (std::isnan(best)) return kNaN;
  return best * scale_ + offset_.y;
}

bool Terrain::castDown(const Vec3& origin, double maxDistance, GroundHit& out) {
  if (meshValid_ && meshDetector_ != nullptr) {
    // The mesh lives in local coordinates (unscaled, unshifted): query it
    // there and transform the hit back. The normal is unchanged by a
    // uniform scale + translation.
    Vec3 local = origin - offset_;
    local.multiplyScalar(1.0 / scale_);
    GroundHit hit = createGroundHit();
    if (!meshDetector_->castDown(local, maxDistance / scale_, hit)) return false;
    out = hit;
    out.point.multiplyScalar(scale_).add(offset_);
    out.distance = origin.y - out.point.y;
    return true;
  }
  return detector_.castDown(origin, maxDistance, out);
}

void addBumpyProps(Terrain& terrain) {
  // Step of ~8 cm to the right (+X). BoxGeometry(0.7, 0.13, 1.4) at
  // (1.3, 0.015, 0): top at y = 0.08.
  terrain.addBox(Vec3(1.3, 0.015, 0), Vec3(0.7, 0.13, 1.4));
  // Low rock to the left (-X): sphere scaled (0.28, 0.07, 0.3) at
  // (-1.2, 0, 0.05).
  terrain.addEllipsoid(Vec3(-1.2, 0, 0.05), Vec3(0.28, 0.07, 0.3));
  // Cross step on the way forward (-Z). BoxGeometry(1.6, 0.12, 0.6) at
  // (0, 0.0, -3): top at y = 0.06.
  terrain.addBox(Vec3(0, 0.0, -3), Vec3(1.6, 0.12, 0.6));
  // Rock on the path. Sphere scaled (0.2, 0.08, 0.25) at (-0.12, 0, -5.5).
  terrain.addEllipsoid(Vec3(-0.12, 0, -5.5), Vec3(0.2, 0.08, 0.25));
}

}  // namespace loco::test
