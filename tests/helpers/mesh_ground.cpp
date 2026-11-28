// Triangle-mesh ground detectors (ports of StaticGroundDetector and
// RaycastGroundDetector over explicit triangles).
#include "helpers/mesh_ground.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "helpers/terrains.h"

namespace loco::test {

namespace {
const double kEdgeEpsilon = 1e-9;
const double kNaN = std::numeric_limits<double>::quiet_NaN();
}

double triangleHeight(const MeshTriangle& t, double x, double z) {
  double ax = t.a.x, ay = t.a.y, az = t.a.z;
  double bx = t.b.x, by = t.b.y, bz = t.b.z;
  double cx = t.c.x, cy = t.c.y, cz = t.c.z;
  double wc = (bx - ax) * (z - az) - (bz - az) * (x - ax);
  double wa = (cx - bx) * (z - bz) - (cz - bz) * (x - bx);
  double wb = (ax - cx) * (z - cz) - (az - cz) * (x - cx);
  double area = wa + wb + wc;
  double tol = -kEdgeEpsilon * std::abs(area);
  if (area > 0 ? (wa < tol || wb < tol || wc < tol) : (wa > -tol || wb > -tol || wc > -tol)) return kNaN;
  return (wa * ay + wb * by + wc * cy) / area;
}

Vec3 faceNormal(const MeshTriangle& t) {
  Vec3 ab = t.b - t.a;
  Vec3 ac = t.c - t.a;
  return ab.cross(ac);
}

// --- TriangleGrid ---

void TriangleGrid::build(const std::vector<MeshTriangle>& tris) {
  cells.clear();
  overflow.clear();
  for (int i = 0; i < static_cast<int>(tris.size()); ++i) {
    const auto& t = tris[i];
    double minX = std::min({t.a.x, t.b.x, t.c.x});
    double maxX = std::max({t.a.x, t.b.x, t.c.x});
    double minZ = std::min({t.a.z, t.b.z, t.c.z});
    double maxZ = std::max({t.a.z, t.b.z, t.c.z});
    if (maxX - minX > kMaxIndexed || maxZ - minZ > kMaxIndexed) {
      overflow.push_back(i);
      continue;
    }
    int ix0 = static_cast<int>(std::floor(minX / kCell));
    int ix1 = static_cast<int>(std::floor(maxX / kCell));
    int iz0 = static_cast<int>(std::floor(minZ / kCell));
    int iz1 = static_cast<int>(std::floor(maxZ / kCell));
    for (int ix = ix0; ix <= ix1; ++ix) {
      for (int iz = iz0; iz <= iz1; ++iz) cells[key(ix, iz)].push_back(i);
    }
  }
}

bool TriangleGrid::candidates(double x, double z, const std::vector<int>*& cellList) const {
  int ix = static_cast<int>(std::floor(x / kCell));
  int iz = static_cast<int>(std::floor(z / kCell));
  auto it = cells.find(key(ix, iz));
  cellList = it == cells.end() ? nullptr : &it->second;
  return cellList != nullptr || !overflow.empty();
}

// --- MeshGroundDetector (StaticGroundDetector, brute force) ---

MeshGroundDetector::MeshGroundDetector(std::vector<MeshTriangle> triangles) {
  for (const auto& t : triangles) {
    Vec3 n = faceNormal(t);
    if (n.y == 0) continue;  // vertical (walls): no footprint in plan
    if (t.side == MeshSide::kFront && n.y < 0) {
      ceilings_.push_back(t);
      continue;
    }
    if (t.side == MeshSide::kBack && n.y > 0) {
      ceilings_.push_back(t);
      continue;
    }
    tops_.push_back(t);
  }
  gridTops_.build(tops_);
  gridCeilings_.build(ceilings_);
}

void MeshGroundDetector::fill(const MeshTriangle& t, double x, double y, double z, GroundHit& out) const {
  out.point.set(x, y, z);
  // Barycentric weights like TS fill().
  const Vec3& v0 = t.a;
  const Vec3& v1 = t.b;
  const Vec3& v2 = t.c;
  double wc = (v1.x - v0.x) * (z - v0.z) - (v1.z - v0.z) * (x - v0.x);
  double wa = (v2.x - v1.x) * (z - v1.z) - (v2.z - v1.z) * (x - v1.x);
  double area = (v1.x - v0.x) * (v2.z - v0.z) - (v1.z - v0.z) * (v2.x - v0.x);
  double la = area != 0 ? wa / area : 0;
  double lc = area != 0 ? wc / area : 0;
  double lb = 1 - la - lc;
  auto interp = [&](const Vec3& n0, const Vec3& n1, const Vec3& n2) {
    return Vec3(la * n0.x + lb * n1.x + lc * n2.x, la * n0.y + lb * n1.y + lc * n2.y,
                la * n0.z + lb * n1.z + lc * n2.z);
  };
  Vec3 normal;
  if (t.na.lengthSq() == 0 && t.nb.lengthSq() == 0 && t.nc.lengthSq() == 0) {
    normal = faceNormal(t);
  } else {
    normal = interp(t.na, t.nb, t.nc);
  }
  if (normal.lengthSq() == 0) normal.set(0, 1, 0);
  normal.normalize();
  if (normal.y < 0) normal.negate();
  out.normal = normal;
}

int MeshGroundDetector::lowestAbove(const std::vector<MeshTriangle>& list, const TriangleGrid& grid, double x,
                                    double z, double low, double high, bool skipTwoSided, double& foundY) const {
  // Candidates in list order (as the brute-force loop), so ties resolve the
  // same way.
  std::vector<int> idx;
  const std::vector<int>* cellList = nullptr;
  if (grid.candidates(x, z, cellList)) {
    if (cellList) idx.insert(idx.end(), cellList->begin(), cellList->end());
    idx.insert(idx.end(), grid.overflow.begin(), grid.overflow.end());
    std::sort(idx.begin(), idx.end());
  }
  double bestY = std::numeric_limits<double>::infinity();
  int best = -1;
  for (int i : idx) {
    const auto& t = list[i];
    if (skipTwoSided && t.side == MeshSide::kDouble) continue;
    // Cheap XZ bbox reject.
    double minX = std::min({t.a.x, t.b.x, t.c.x});
    double maxX = std::max({t.a.x, t.b.x, t.c.x});
    double minZ = std::min({t.a.z, t.b.z, t.c.z});
    double maxZ = std::max({t.a.z, t.b.z, t.c.z});
    if (x < minX || x > maxX || z < minZ || z > maxZ) continue;
    double y = triangleHeight(t, x, z);
    if (!(y >= low) || y > high || y >= bestY) continue;
    bestY = y;
    best = i;
  }
  foundY = bestY;
  return best;
}

bool MeshGroundDetector::castDown(const Vec3& origin, double maxDistance, GroundHit& out) {
  double x = origin.x, z = origin.z;
  double topY = 0;
  int top = lowestAbove(tops_, gridTops_, x, z, origin.y + kInsideTolerance, origin.y + kInsideSearch, true, topY);
  if (top >= 0) {
    double ignored = 0;
    if (lowestAbove(ceilings_, gridCeilings_, x, z, origin.y, topY - kInsideTolerance, false, ignored) < 0) {
      fill(tops_[top], x, topY, z, out);
      out.distance = origin.y - topY;
      return true;
    }
  }
  if (tops_.empty()) return false;
  double ceiling = origin.y;
  double bottom = origin.y - maxDistance;
  double bestY = -std::numeric_limits<double>::infinity();
  int best = -1;
  std::vector<int> idx;
  const std::vector<int>* cellList = nullptr;
  if (gridTops_.candidates(x, z, cellList)) {
    if (cellList) idx.insert(idx.end(), cellList->begin(), cellList->end());
    idx.insert(idx.end(), gridTops_.overflow.begin(), gridTops_.overflow.end());
    std::sort(idx.begin(), idx.end());
  }
  for (int i : idx) {
    const auto& t = tops_[i];
    double minX = std::min({t.a.x, t.b.x, t.c.x});
    double maxX = std::max({t.a.x, t.b.x, t.c.x});
    double minZ = std::min({t.a.z, t.b.z, t.c.z});
    double maxZ = std::max({t.a.z, t.b.z, t.c.z});
    if (x < minX || x > maxX || z < minZ || z > maxZ) continue;
    double y = triangleHeight(t, x, z);
    if (!(y <= ceiling) || y < bottom || y <= bestY) continue;
    bestY = y;
    best = i;
  }
  if (best < 0) return false;
  fill(tops_[best], x, bestY, z, out);
  out.distance = ceiling - bestY;
  return true;
}

// --- RaycastMeshDetector (RaycastGroundDetector) ---

RaycastMeshDetector::RaycastMeshDetector(std::vector<MeshTriangle> triangles)
    : triangles_(std::move(triangles)) {
  grid_.build(triangles_);
}

bool RaycastMeshDetector::intersect(const Vec3& origin, const Vec3& dir, double maxT,
                                    std::vector<Hit>& hits) const {
  // Vertical rays (all castDown uses): only the triangles near (x, z) can
  // be hit. Other directions fall back to the full list.
  std::vector<int> idx;
  const std::vector<int>* cellList = nullptr;
  bool useGrid = dir.x == 0 && dir.z == 0 && grid_.candidates(origin.x, origin.z, cellList);
  if (useGrid) {
    if (cellList) idx.insert(idx.end(), cellList->begin(), cellList->end());
    idx.insert(idx.end(), grid_.overflow.begin(), grid_.overflow.end());
    std::sort(idx.begin(), idx.end());
  } else {
    idx.resize(triangles_.size());
    for (size_t i = 0; i < triangles_.size(); ++i) idx[i] = static_cast<int>(i);
  }
  for (int i : idx) {
    const auto& t = triangles_[i];
    // Moller-Trumbore with THREE side culling.
    Vec3 n = faceNormal(t);
    double dn = dir.dot(n);
    if (t.side == MeshSide::kFront && dn >= 0) continue;   // ray hits the back face
    if (t.side == MeshSide::kBack && dn <= 0) continue;    // ray hits the front face
    Vec3 e1 = t.b - t.a;
    Vec3 e2 = t.c - t.a;
    Vec3 p(dir);
    p.cross(e2);
    double det = e1.dot(p);
    if (std::abs(det) < 1e-12) continue;
    double inv = 1.0 / det;
    Vec3 s = origin - t.a;
    double u = s.dot(p) * inv;
    if (u < -1e-9 || u > 1 + 1e-9) continue;
    Vec3 q(s);
    q.cross(e1);
    double v = dir.dot(q) * inv;
    if (v < -1e-9 || u + v > 1 + 1e-9) continue;
    double tt = e2.dot(q) * inv;
    if (tt < 0 || tt > maxT) continue;
    Hit hit;
    hit.t = tt;
    hit.tri = &t;
    hit.u = u;
    hit.v = v;
    hit.point = origin + dir * tt;
    hits.push_back(hit);
  }
  return !hits.empty();
}

void RaycastMeshDetector::fill(const Hit& hit, GroundHit& out) const {
  const MeshTriangle& t = *hit.tri;
  out.point = hit.point;
  Vec3 normal;
  if (t.na.lengthSq() == 0 && t.nb.lengthSq() == 0 && t.nc.lengthSq() == 0) {
    normal = faceNormal(t);
  } else {
    double w = 1 - hit.u - hit.v;
    normal = Vec3(w * t.na.x + hit.u * t.nb.x + hit.v * t.nc.x,
                  w * t.na.y + hit.u * t.nb.y + hit.v * t.nc.y,
                  w * t.na.z + hit.u * t.nb.z + hit.v * t.nc.z);
  }
  if (normal.lengthSq() == 0) normal.set(0, 1, 0);
  normal.normalize();
  if (normal.y < 0) normal.negate();
  out.normal = normal;
}

bool RaycastMeshDetector::ceilingBelow(const Vec3& origin, double topY) const {
  std::vector<Hit> hits;
  if (!intersect(origin, Vec3(0, 1, 0), topY - origin.y - kInsideTolerance, hits)) return false;
  for (const auto& h : hits) {
    if (h.tri->side != MeshSide::kDouble) return true;
  }
  return false;
}

bool RaycastMeshDetector::castDown(const Vec3& origin, double maxDistance, GroundHit& out) {
  std::vector<Hit> hits;
  Vec3 above(origin.x, origin.y + kInsideSearch, origin.z);
  intersect(above, Vec3(0, -1, 0), kInsideSearch + maxDistance, hits);
  std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) { return a.t < b.t; });
  const Hit* top = nullptr;
  const Hit* ground = nullptr;
  for (const auto& hit : hits) {
    if (hit.point.y <= origin.y) {
      ground = &hit;
      break;
    }
    if (hit.point.y >= origin.y + kInsideTolerance && hit.tri->side != MeshSide::kDouble) top = &hit;
  }
  const Hit* hit = (top && !ceilingBelow(origin, top->point.y)) ? top : ground;
  if (!hit) return false;
  fill(*hit, out);
  out.distance = origin.y - hit->point.y;
  return true;
}

// --- Builders ---

void addQuad(std::vector<MeshTriangle>& out, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
             MeshSide side) {
  // Two triangles, CCW seen from outside (normal (c-a)x(b-a) points out):
  // the vertices are listed in CCW order as seen from outside.
  out.push_back(MeshTriangle{a, c, b, Vec3(), Vec3(), Vec3(), side});
  out.push_back(MeshTriangle{a, d, c, Vec3(), Vec3(), Vec3(), side});
}

namespace {
// Rotation matrix for Euler XYZ (THREE.Matrix4.makeRotationFromEuler,
// order 'XYZ'; Mat4::e is column-major: e[0]=m11, e[4]=m12, e[8]=m13,
// e[1]=m21, ...).
Mat4 eulerXYZ(double x, double y, double z) {
  double cx = std::cos(x), sx = std::sin(x);
  double cy = std::cos(y), sy = std::sin(y);
  double cz = std::cos(z), sz = std::sin(z);
  Mat4 m;
  m.e[0] = cy * cz;
  m.e[4] = -cy * sz;
  m.e[8] = sy;
  m.e[1] = cx * sz + sx * sy * cz;
  m.e[5] = cx * cz - sx * sy * sz;
  m.e[9] = -sx * cy;
  m.e[2] = sx * sz - cx * sy * cz;
  m.e[6] = sx * cz + cx * sy * sz;
  m.e[10] = cx * cy;
  return m;
}
}  // namespace

std::vector<MeshTriangle> makePlaneMesh(double size, double y, MeshSide side) {
  double h = size / 2;
  std::vector<MeshTriangle> out;
  // PlaneGeometry rotated -PI/2 about X: normal +Y, CCW from above.
  addQuad(out, Vec3(-h, y, -h), Vec3(h, y, -h), Vec3(h, y, h), Vec3(-h, y, h), side);
  return out;
}

std::vector<MeshTriangle> makeBoxMesh(const Vec3& center, const Vec3& size, MeshSide side) {
  double hx = size.x / 2, hy = size.y / 2, hz = size.z / 2;
  Vec3 v[8] = {
      Vec3(center.x - hx, center.y - hy, center.z - hz), Vec3(center.x + hx, center.y - hy, center.z - hz),
      Vec3(center.x + hx, center.y - hy, center.z + hz), Vec3(center.x - hx, center.y - hy, center.z + hz),
      Vec3(center.x - hx, center.y + hy, center.z - hz), Vec3(center.x + hx, center.y + hy, center.z - hz),
      Vec3(center.x + hx, center.y + hy, center.z + hz), Vec3(center.x - hx, center.y + hy, center.z + hz),
  };
  std::vector<MeshTriangle> out;
  addQuad(out, v[4], v[5], v[6], v[7], side);  // top (+Y)
  addQuad(out, v[3], v[2], v[1], v[0], side);  // bottom (-Y)
  addQuad(out, v[1], v[2], v[6], v[5], side);  // +X
  addQuad(out, v[0], v[4], v[7], v[3], side);  // -X
  addQuad(out, v[2], v[3], v[7], v[6], side);  // +Z
  addQuad(out, v[0], v[1], v[5], v[4], side);  // -Z
  return out;
}

std::vector<MeshTriangle> makeEllipsoidMesh(const Vec3& center, const Vec3& radii, double yaw, double pitch,
                                            int widthSeg, int heightSeg) {
  // UV sphere (THREE SphereGeometry convention): phi from 0..2PI around Y,
  // theta from 0 (top) to PI (bottom); vertex = (r sin theta cos phi... ).
  // THREE uses x = -r cos(phi) sin(theta), y = r cos(theta), z = r sin(phi)
  // sin(theta); the exact phi offset does not change the surface.
  std::vector<Vec3> pos;
  std::vector<Vec3> nor;
  for (int iy = 0; iy <= heightSeg; ++iy) {
    double theta = M_PI * iy / heightSeg;
    for (int ix = 0; ix <= widthSeg; ++ix) {
      double phi = 2 * M_PI * ix / widthSeg;
      double sx = -std::cos(phi) * std::sin(theta);
      double sy = std::cos(theta);
      double sz = std::sin(phi) * std::sin(theta);
      pos.push_back(Vec3(sx, sy, sz));
      nor.push_back(Vec3(sx, sy, sz));
    }
  }
  Mat4 rot = eulerXYZ(pitch, yaw, 0);
  // Normal matrix for R * S: R * S^-1 (rotation * inverse scale).
  std::vector<MeshTriangle> out;
  auto transform = [&](const Vec3& p, const Vec3& n, Vec3& tp, Vec3& tn) {
    Vec3 scaled(p.x * radii.x, p.y * radii.y, p.z * radii.z);
    tp = scaled.applyMatrix4(rot) + center;
    Vec3 ns(n.x / radii.x, n.y / radii.y, n.z / radii.z);
    tn = ns.applyMatrix4(rot);
    tn.normalize();
  };
  for (int iy = 0; iy < heightSeg; ++iy) {
    for (int ix = 0; ix < widthSeg; ++ix) {
      int a = iy * (widthSeg + 1) + ix;
      int b = a + widthSeg + 1;
      int c = b + 1;
      int d = a + 1;
      Vec3 pa, pb, pc, pd, na, nb, nc, nd;
      transform(pos[a], nor[a], pa, na);
      transform(pos[b], nor[b], pb, nb);
      transform(pos[c], nor[c], pc, nc);
      transform(pos[d], nor[d], pd, nd);
      // THREE SphereGeometry: top row only (b, c, d), bottom row only
      // (a, b, d) (the pole row's other diagonal is degenerate).
      if (iy == 0) {
        out.push_back(MeshTriangle{pb, pc, pd, nb, nc, nd, MeshSide::kFront});
      } else if (iy == heightSeg - 1) {
        out.push_back(MeshTriangle{pa, pb, pd, na, nb, nd, MeshSide::kFront});
      } else {
        out.push_back(MeshTriangle{pa, pb, pd, na, nb, nd, MeshSide::kFront});
        out.push_back(MeshTriangle{pb, pc, pd, nb, nc, nd, MeshSide::kFront});
      }
    }
  }
  return out;
}

std::vector<MeshTriangle> makeBumpyMesh() {
  int nx = static_cast<int>(std::round(5.0 / 0.083));
  int nz = static_cast<int>(std::round(16.0 / 0.083));
  std::vector<Vec3> pos;
  for (int j = 0; j <= nz; ++j) {    double z = -8.0 + 16.0 * j / nz;
    for (int i = 0; i <= nx; ++i) {
      double x = -2.5 + 5.0 * i / nx;
      pos.push_back(Vec3(x, bumpHeight(x, z), z));
    }
  }
  std::vector<Vec3> nor(pos.size(), Vec3());
  auto idx = [&](int i, int j) { return j * (nx + 1) + i; };
  std::vector<MeshTriangle> out;
  for (int j = 0; j < nz; ++j) {
    for (int i = 0; i < nx; ++i) {
      int a = idx(i, j), b = idx(i, j + 1), c = idx(i + 1, j + 1), d = idx(i + 1, j);
      // THREE PlaneGeometry triangulation: (a, b, d) and (b, c, d),
      // with b = (i, j+1) and d = (i+1, j); the winding faces +Y.
      out.push_back(MeshTriangle{pos[a], pos[b], pos[d], Vec3(), Vec3(), Vec3(), MeshSide::kFront});
      out.push_back(MeshTriangle{pos[b], pos[c], pos[d], Vec3(), Vec3(), Vec3(), MeshSide::kFront});
    }
  }
  // Smooth vertex normals exactly like THREE's computeVertexNormals: each
  // face contributes its UNNORMALIZED cross product (magnitude = 2x the
  // face area, i.e. area-weighted), and the vertex sums are normalized
  // only at the end. Normalizing each face normal first (equal weight)
  // tilts the bumpy-ground normals by up to 4e-3 rad vs THREE, which
  // moved planted feet by up to ~4e-4 m in golden pista-irregular.
  std::vector<Vec3> acc(pos.size(), Vec3());
  auto accum = [&](int a, int b, int c) {
    Vec3 fn = faceNormal(MeshTriangle{pos[a], pos[b], pos[c], Vec3(), Vec3(), Vec3(), MeshSide::kFront});
    acc[a].add(fn);
    acc[b].add(fn);
    acc[c].add(fn);
  };
  for (int j = 0; j < nz; ++j) {
    for (int i = 0; i < nx; ++i) {
      int a = idx(i, j), b = idx(i, j + 1), c = idx(i + 1, j + 1), d = idx(i + 1, j);
      accum(a, b, d);
      accum(b, c, d);
    }
  }
  for (auto& n : acc) n.normalize();
  // Assign: triangles were pushed in grid order, two per cell.
  size_t k = 0;
  for (int j = 0; j < nz; ++j) {
    for (int i = 0; i < nx; ++i) {
      int a = idx(i, j), b = idx(i, j + 1), c = idx(i + 1, j + 1), d = idx(i + 1, j);
      out[k].na = acc[a];
      out[k].nb = acc[b];
      out[k].nc = acc[d];
      ++k;
      out[k].na = acc[b];
      out[k].nb = acc[c];
      out[k].nc = acc[d];
      ++k;
    }
  }
  (void)nor;
  return out;
}

std::vector<MeshTriangle> makeIcosahedronMesh(const Vec3& scale, const Vec3& rotationEulerXYZ,
                                              const Vec3& position) {
  // Base icosahedron (THREE PolyhedronGeometry): 12 vertices on the unit
  // sphere, 20 faces; subdivided once (detail 1): each edge split at its
  // midpoint, projected back onto the sphere.
  const double t = (1.0 + std::sqrt(5.0)) / 2.0;
  std::vector<Vec3> verts = {
      Vec3(-1, t, 0), Vec3(1, t, 0), Vec3(-1, -t, 0), Vec3(1, -t, 0),
      Vec3(0, -1, t), Vec3(0, 1, t), Vec3(0, -1, -t), Vec3(0, 1, -t),
      Vec3(t, 0, -1), Vec3(t, 0, 1), Vec3(-t, 0, -1), Vec3(-t, 0, 1),
  };
  for (auto& v : verts) v.normalize();
  std::vector<std::array<int, 3>> faces = {
      {0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11},
      {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
      {3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9},
      {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1},
  };
  // Subdivide once.
  std::vector<Vec3> v2 = verts;
  std::vector<std::array<int, 3>> f2;
  auto midpoint = [&](int a, int b) {
    Vec3 m = (v2[a] + v2[b]) * 0.5;
    m.normalize();
    v2.push_back(m);
    return static_cast<int>(v2.size()) - 1;
  };
  for (const auto& f : faces) {
    int ab = midpoint(f[0], f[1]);
    int bc = midpoint(f[1], f[2]);
    int ca = midpoint(f[2], f[0]);
    f2.push_back({f[0], ab, ca});
    f2.push_back({f[1], bc, ab});
    f2.push_back({f[2], ca, bc});
    f2.push_back({ab, bc, ca});
  }
  Mat4 rot = eulerXYZ(rotationEulerXYZ.x, rotationEulerXYZ.y, rotationEulerXYZ.z);
  std::vector<MeshTriangle> out;
  for (const auto& f : f2) {
    Vec3 p[3];
    Vec3 n[3];
    for (int k = 0; k < 3; ++k) {
      Vec3 scaled(v2[f[k]].x * scale.x, v2[f[k]].y * scale.y, v2[f[k]].z * scale.z);
      p[k] = scaled.applyMatrix4(rot) + position;
      Vec3 ns(v2[f[k]].x / scale.x, v2[f[k]].y / scale.y, v2[f[k]].z / scale.z);
      n[k] = ns.applyMatrix4(rot);
      n[k].normalize();
    }
    out.push_back(MeshTriangle{p[0], p[1], p[2], n[0], n[1], n[2], MeshSide::kFront});
  }
  return out;
}

}  // namespace loco::test
