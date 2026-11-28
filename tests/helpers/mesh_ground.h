// Triangle-mesh ground detectors: a faithful port of the TS
// StaticGroundDetector (triangle tree, brute force instead of the tree)
// and of the TS RaycastGroundDetector (THREE raycast semantics), both
// over explicit triangle lists. Used by ground.test.ts (detector-level
// comparisons the analytic heightfield cannot express: faces pointing
// down, negative scales, drawRange, layers, ceilings, floating bridges)
// and by rocks.test.ts (icosahedron rocks).
//
// The two detectors share the same triangles, so comparing them is the
// C++ analogue of the TS test comparing RaycastGroundDetector with
// StaticGroundDetector on the same THREE meshes.
#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "loco/math.h"
#include "loco/terrain/ground_detector.h"

namespace loco::test {

enum class MeshSide { kFront, kBack, kDouble };

struct MeshTriangle {
  Vec3 a, b, c;
  // Vertex normals (world); zero = use the face normal.
  Vec3 na, nb, nc;
  MeshSide side = MeshSide::kFront;
};

// Height of the triangle at (x, z) (TS triangleHeight, with EDGE_EPSILON);
// NaN when (x, z) is outside its footprint.
double triangleHeight(const MeshTriangle& t, double x, double z);

// Face normal from the winding, (b - a) x (c - a).
Vec3 faceNormal(const MeshTriangle& t);

// Uniform grid over triangle XZ footprints, so a castDown only tests the
// triangles near (x, z). Triangles whose footprint is larger than a few
// cells (e.g. a 100 m plane is 2 triangles) live in `overflow_` and are
// always tested. The grid is exact: a triangle is either indexed in every
// cell its XZ bbox overlaps, or in the overflow list.
struct TriangleGrid {
  static constexpr double kCell = 0.25;
  // Max triangle extent (m) to index; larger ones go to the overflow list.
  static constexpr double kMaxIndexed = 2.0;

  std::unordered_map<long long, std::vector<int>> cells;
  std::vector<int> overflow;

  void build(const std::vector<MeshTriangle>& tris);
  // Indices of the triangles whose XZ bbox may contain (x, z): the cell's
  // list plus the overflow list. Returns false when both are empty.
  bool candidates(double x, double z, const std::vector<int>*& cellList) const;

 private:
  static long long key(int ix, int iz) {
    // Unsigned arithmetic: left-shifting a negative value is UB.
    return static_cast<long long>((static_cast<unsigned long long>(static_cast<uint32_t>(ix)) << 32) |
                                  static_cast<uint32_t>(iz));
  }
};

// A MeshGroundDetector over a list of triangles: port of
// StaticGroundDetector.castDown (brute force; no tree).
class MeshGroundDetector : public GroundDetector {
 public:
  explicit MeshGroundDetector(std::vector<MeshTriangle> triangles);

  int triangleCount() const { return static_cast<int>(tops_.size() + ceilings_.size()); }

  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override;

 private:
  void fill(const MeshTriangle& t, double x, double y, double z, GroundHit& out) const;
  // Lowest triangle of `list` at (x, z) with height in [low, high],
  // skipping two-sided ones when `skipTwoSided`; its height in `foundY`.
  int lowestAbove(const std::vector<MeshTriangle>& list, const TriangleGrid& grid, double x, double z, double low,
                  double high, bool skipTwoSided, double& foundY) const;

  std::vector<MeshTriangle> tops_;
  std::vector<MeshTriangle> ceilings_;
  TriangleGrid gridTops_;
  TriangleGrid gridCeilings_;
};

// Port of RaycastGroundDetector.castDown over the same triangles
// (Moller-Trumbore ray vs triangle, with THREE's side culling).
class RaycastMeshDetector : public GroundDetector {
 public:
  explicit RaycastMeshDetector(std::vector<MeshTriangle> triangles);

  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override;

 private:
  struct Hit {
    double t = 0;
    const MeshTriangle* tri = nullptr;
    double u = 0, v = 0;  // barycentric (b, c)
    Vec3 point;
  };
  bool intersect(const Vec3& origin, const Vec3& dir, double maxT, std::vector<Hit>& hits) const;
  void fill(const Hit& hit, GroundHit& out) const;
  bool ceilingBelow(const Vec3& origin, double topY) const;

  std::vector<MeshTriangle> triangles_;
  TriangleGrid grid_;
};

// --- Mesh builders (world coordinates; winding CCW seen from outside,
// i.e. face normals point outwards, as in THREE) ---

// Two triangles for the quad (a, b, c, d), CCW seen from outside (normal
// (c-a)x(b-a) points out).
void addQuad(std::vector<MeshTriangle>& out, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
             MeshSide side = MeshSide::kFront);
// Flat plane of `size` x `size` at height `y`, facing up (FrontSide by
// default; `side` chooses the material side).
std::vector<MeshTriangle> makePlaneMesh(double size, double y = 0, MeshSide side = MeshSide::kFront);
// Axis-aligned box (top at center.y + size.y / 2).
std::vector<MeshTriangle> makeBoxMesh(const Vec3& center, const Vec3& size, MeshSide side = MeshSide::kFront);
// Ellipsoid (sphere scaled by `radii`, rotated by `yaw` about Y then
// `pitch` about X, translated to `center`). Vertex normals are the smooth
// sphere normals, transformed like THREE's normal matrix.
std::vector<MeshTriangle> makeEllipsoidMesh(const Vec3& center, const Vec3& radii, double yaw = 0,
                                            double pitch = 0, int widthSeg = 16, int heightSeg = 12);
// The bumpy ground of terrains.ts as triangles (PlaneGeometry 5 x 16,
// ~8 cm cells, bumpHeight, smooth vertex normals like
// computeVertexNormals).
std::vector<MeshTriangle> makeBumpyMesh();
// Icosahedron of radius 1, subdivided once (THREE IcosahedronGeometry(1,
// 1)), scaled / rotated (Euler XYZ) / translated like a THREE mesh.
// Vertex normals are the unit-sphere directions.
std::vector<MeshTriangle> makeIcosahedronMesh(const Vec3& scale, const Vec3& rotationEulerXYZ,
                                              const Vec3& position);

}  // namespace loco::test
