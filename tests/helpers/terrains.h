// Port of tests/helpers/terrains.ts: the four test terrains as analytic
// heightfields, plus the boxes / ellipsoids / wedges the behaviour tests
// add on top of them (TS: THREE meshes added as children of the terrain
// group; here: analytic surfaces in terrain-local coordinates, so the
// terrain scale and offset apply to them exactly as the group transform
// does in TS).
//
// A Terrain is itself a GroundDetector. For flat / slopes it delegates to
// a StaticGroundDetector over heightAt(), which reproduces the
// heightfield semantics of the C++ StaticGroundDetector (an origin under
// a surface returns the surface above it, negative distance). For bumpy
// it delegates to a MeshGroundDetector over the same triangles TS
// raycasts against (PlaneGeometry 5 x 16 with bumpHeight vertices, plus
// the step/rock props as box/sphere meshes): the analytic heightfield
// looks identical but its continuously-varying normals amplify double
// rounding chaotically on the bumps (dynamic-similarity diff 5.6e-02 m
// at x1.5, vs 2.4e-15 m with the mesh), so the mesh is the faithful
// ground for bumpy. heightAt() stays analytic (within ~3 mm of the mesh:
// the faceting sagitta); the detector-level tests in ground.test.ts use
// MeshGroundDetector directly for the cases the heightfield semantics
// get wrong on purpose (a floating bridge: the top of the bridge is not
// the ground below it).
#pragma once

#include <functional>
#include <limits>
#include <memory>
#include <vector>

#include "helpers/mesh_ground.h"
#include "loco/math.h"
#include "loco/terrain/ground_detector.h"
#include "loco/terrain/static_ground_detector.h"

namespace loco::test {

enum class TerrainKind { kFlat, kSlopeSide, kSlopeFront, kBumpy };

inline constexpr double kSlopeDeg = 15.0;

// Maximum distance the character can walk from the origin without leaving
// the terrain (m), as in TS.
double terrainHalfExtent(TerrainKind kind);

// Smooth bumps of about +/-5 cm (TS bumpHeight).
double bumpHeight(double x, double z);

struct BoxSurface {
  Vec3 center;       // local, box centre
  Vec3 halfExtents;  // local, half sizes
  double yaw = 0;    // rotation about +Y (rad)
  double pitch = 0;  // rotation about +X (rad), applied before yaw
};

struct EllipsoidSurface {
  Vec3 center;  // local
  Vec3 radii;   // local
};

// A wedge of a cylinder (spiral stairs): the top of a sector of a
// cylinder, from y = 0 to `height`. Angles follow THREE's
// CylinderGeometry: a point at angle theta is (r*sin(theta), r*cos(theta))
// in (x, z).
struct CylinderSector {
  Vec3 center;  // local (x, z used; y ignored)
  double outer = 0;
  double thetaStartDeg = 0;
  double thetaLengthDeg = 0;
  double height = 0;
};

class Terrain : public GroundDetector {
 public:
  explicit Terrain(TerrainKind kind = TerrainKind::kFlat);

  TerrainKind kind() const { return kind_; }

  // Position of the terrain in the world (THREE Object3D.position).
  // heightAt() is evaluated in world coordinates; the base and the added
  // surfaces live in local coordinates and are scaled by `scale_`.
  Vec3& offset() { return offset_; }
  const Vec3& offset() const { return offset_; }
  double scale() const { return scale_; }
  // Uniform scale of the terrain (similarity tests). The ground detector's
  // central-difference step is scaled too, so the step in local (unscaled)
  // coordinates stays 0.01 m and the normals are exactly scale-invariant —
  // as in TS, where the mesh normals are computed once from the unscaled
  // geometry and the group scale only transforms positions.
  void setScale(double s);

  // Height of the base plane (flat / slopes / bumpy). TS lowers the flat
  // plane to -5 m for the overVoid stairs tests (terrain.children[0]).
  void setBaseHeight(double y) { baseHeight_ = y; }

  void addBox(const Vec3& center, const Vec3& size, double yaw = 0, double pitch = 0);
  void addEllipsoid(const Vec3& center, const Vec3& radii);
  void addCylinderSector(const CylinderSector& sector);
  // Extra height function in local coordinates; NaN = no surface there.
  void addHeightFn(std::function<double(double x, double z)> fn);
  // Extra triangles (world coordinates, as built by the mesh_ground.h
  // builders): appended to the mesh the castDown detector uses. The
  // analytic heightAt() does not see them.
  void addTriangles(const std::vector<MeshTriangle>& tris);

  // Height of the ground at world (x, z) (m); NaN where there is no
  // ground. The topmost surface wins (a box on the ground, a rock on a
  // bump, ...).
  double heightAt(double x, double z) const;

  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override;

 private:
  double baseHeightAt(double x, double z) const;  // local coords
  double boxHeightAt(const BoxSurface& box, double x, double z) const;

  TerrainKind kind_;
  Vec3 offset_;
  double scale_ = 1;
  double baseHeight_ = 0;
  std::vector<BoxSurface> boxes_;
  std::vector<EllipsoidSurface> ellipsoids_;
  std::vector<CylinderSector> sectors_;
  std::vector<std::function<double(double, double)>> heightFns_;
  // Built last: captures `this` (heightAt) and is only called after
  // construction, so the capture is safe.
  StaticGroundDetector detector_;
  // Ground as triangles (local coordinates; the terrain scale and
  // offset are applied at query time in castDown). The base mesh plus one
  // box/sphere mesh per added surface, exactly as in TS, where the ground
  // is always the terrain meshes under a StaticGroundDetector. Null when
  // the mesh cannot represent the added surfaces (rotated box, wedge,
  // custom height function): castDown then falls back to the analytic
  // detector. The analytic detector's finite-difference normals are
  // wrong within a normal step of a box edge, which the planner's
  // isSteep reads as a steep slope and blocks the A* across stairs, so
  // any terrain with boxes must go through the mesh.
  std::vector<MeshTriangle> meshTris_;
  std::unique_ptr<MeshGroundDetector> meshDetector_;
  bool meshValid_ = false;
  bool baseMeshAdded_ = false;

  void rebuildMeshDetector();
  void ensureBaseMesh();
};

// Adds the TS bumpy-terrain props (step, rock, cross step, path rock) to
// a bumpy terrain. Port of the 'bumpy' branch of createTerrain().
void addBumpyProps(Terrain& terrain);

}  // namespace loco::test
