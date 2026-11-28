// Tests for the terrain layer: Colliders, GroundProfile, Ledge, NarrowPath
// and StaticGroundDetector (ports of src/terrain/*.ts).
#include <cmath>
#include <limits>

#include "loco/terrain/colliders.h"
#include "loco/terrain/ground_profile.h"
#include "loco/terrain/ledge.h"
#include "loco/terrain/narrow_path.h"
#include "loco/terrain/static_ground_detector.h"
#include "test_harness.h"

using namespace loco;

namespace {

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

// Analytic heightfields (NaN = no ground).
double flatHeight(double /*x*/, double /*z*/) { return 0; }
double slopeHeight(double /*x*/, double z) { return 0.2 * z; }
double stepHeight(double /*x*/, double z) { return z < 0 ? 0 : 0.3; }
double gapHeight(double /*x*/, double z) { return (z > 0.2 && z < 0.5) ? kNaN : 0; }
double beamHeight(double x, double /*z*/) { return std::abs(x) <= 0.12 ? 0 : kNaN; }
double ledgeHeight(double x, double /*z*/) {
  if (x < -0.2) return 1.5;  // wall block
  if (x <= 0.2) return 0;    // ledge strip
  return kNaN;               // drop
}
double dipHeight(double /*x*/, double z) {
  if (std::abs(z) >= 0.2) return 0;
  return -0.3 * (1 - std::abs(z) / 0.2);  // steep V dip
}

}  // namespace

// ------------------------------------------------------- StaticGroundDetector

LOCO_TEST(static_ground_flat) {
  StaticGroundDetector d(flatHeight);
  GroundHit hit;
  LOCO_CHECK(d.castDown(Vec3(0, 2, 0), 5, hit));
  LOCO_CHECK_NEAR(hit.point.y, 0, 1e-12);
  LOCO_CHECK_NEAR(hit.normal.x, 0, 1e-12);
  LOCO_CHECK_NEAR(hit.normal.y, 1, 1e-12);
  LOCO_CHECK_NEAR(hit.normal.z, 0, 1e-12);
  LOCO_CHECK_NEAR(hit.distance, 2, 1e-12);
  // Beyond maxDistance: nothing.
  LOCO_CHECK(!d.castDown(Vec3(0, 5, 0), 2, hit));
  LOCO_CHECK(d.castDown(Vec3(0, 5, 0), 6, hit));
  LOCO_CHECK_NEAR(hit.distance, 5, 1e-12);
}

LOCO_TEST(static_ground_slope_normal) {
  StaticGroundDetector d(slopeHeight);
  GroundHit hit;
  LOCO_CHECK(d.castDown(Vec3(0, 2, 1), 5, hit));
  LOCO_CHECK_NEAR(hit.point.y, 0.2, 1e-12);
  // Normal of h = 0.2*z: (0, 1, -0.2) normalized.
  LOCO_CHECK_NEAR(hit.normal.y, 1 / std::sqrt(1.04), 1e-9);
  LOCO_CHECK_NEAR(hit.normal.z, -0.2 / std::sqrt(1.04), 1e-9);
}

LOCO_TEST(static_ground_inside) {
  StaticGroundDetector d(flatHeight);
  GroundHit hit;
  // Origin under the surface: the top above it, negative distance.
  LOCO_CHECK(d.castDown(Vec3(0, -0.5, 0), 0.1, hit));
  LOCO_CHECK_NEAR(hit.point.y, 0, 1e-12);
  LOCO_CHECK_NEAR(hit.distance, -0.5, 1e-12);
  // Further than INSIDE_SEARCH below it: not found.
  LOCO_CHECK(!d.castDown(Vec3(0, -1500, 0), 0.1, hit));
}

LOCO_TEST(static_ground_hole) {
  StaticGroundDetector d(gapHeight);
  GroundHit hit;
  LOCO_CHECK(!d.castDown(Vec3(0, 2, 0.35), 5, hit));  // over the gap
  LOCO_CHECK(d.castDown(Vec3(0, 2, 0.1), 5, hit));    // beside it
  LOCO_CHECK_NEAR(hit.point.y, 0, 1e-12);
}

LOCO_TEST(static_ground_bump) {
  StaticGroundDetector d([](double x, double z) { return 0.1 * std::sin(x) * std::cos(z); });
  GroundHit hit;
  LOCO_CHECK(d.castDown(Vec3(0.5, 2, 0.3), 5, hit));
  LOCO_CHECK_NEAR(hit.point.y, 0.1 * std::sin(0.5) * std::cos(0.3), 1e-12);
  LOCO_CHECK_FINITE(hit.normal.x);
  LOCO_CHECK_NEAR(hit.normal.length(), 1, 1e-12);
}

// ------------------------------------------------------------------- Colliders

LOCO_TEST(colliders_cylinder) {
  Colliders c({ColliderCylinder{Vec3(0, 0, -4), 0.15, std::nullopt}});
  Vec3 away;
  // Dead centre: inside, 0.15 m to the edge; away defaults to +X.
  LOCO_CHECK_NEAR(c.distance(0, -4, 0, 2, &away), -0.15, 1e-12);
  LOCO_CHECK_NEAR(away.x, 1, 1e-12);
  LOCO_CHECK_NEAR(away.z, 0, 1e-12);
  // 1 m in front of the trunk.
  LOCO_CHECK_NEAR(c.distance(0, -3, 0, 2, &away), 0.85, 1e-12);
  LOCO_CHECK_NEAR(away.x, 0, 1e-12);
  LOCO_CHECK_NEAR(away.z, 1, 1e-12);
  // To the side.
  LOCO_CHECK_NEAR(c.distance(0.65, -4, 0, 2, nullptr), 0.5, 1e-12);
  // Nothing between those heights: a short trunk, asked above it.
  Colliders shortTrunk({ColliderCylinder{Vec3(0, 0, -4), 0.15, 1.0}});
  LOCO_CHECK(shortTrunk.distance(0, -4, 2, 3, nullptr) == kInf);
  LOCO_CHECK_NEAR(shortTrunk.distance(0, -4, 0.5, 2, nullptr), -0.15, 1e-12);
  // No colliders at all.
  Colliders none({});
  LOCO_CHECK(none.distance(0, 0, 0, 2, nullptr) == kInf);
}

LOCO_TEST(colliders_box) {
  // A wall 3 m x 2 m x 20 cm at z = -4.
  Colliders c({ColliderBox{Vec3(0, 1, -4), Vec3(1.5, 1, 0.1), 0}});
  Vec3 away;
  // Inside: 0.1 m to the closest face (-Z).
  LOCO_CHECK_NEAR(c.distance(0, -4, 0, 2, &away), -0.1, 1e-12);
  LOCO_CHECK_NEAR(away.x, 0, 1e-12);
  LOCO_CHECK_NEAR(away.z, -1, 1e-12);
  // 0.4 m in front of its face (z = -3.9).
  LOCO_CHECK_NEAR(c.distance(0, -3.5, 0, 2, &away), 0.4, 1e-12);
  LOCO_CHECK_NEAR(away.z, 1, 1e-12);
  // Half a metre past its end.
  LOCO_CHECK_NEAR(c.distance(2, -4, 0, 2, nullptr), 0.5, 1e-12);
  // A lintel above the head does not block.
  Colliders lintel({ColliderBox{Vec3(0, 2.25, -4), Vec3(1.5, 0.15, 0.15), 0}});
  LOCO_CHECK(lintel.distance(0, -4, 0, 1.8, nullptr) == kInf);
  LOCO_CHECK_NEAR(lintel.distance(0, -4, 0, 2.5, nullptr), -0.15, 1e-12);
}

LOCO_TEST(colliders_box_yaw) {
  // The same wall turned 90°: 20 cm across X, 3 m along Z.
  Colliders c({ColliderBox{Vec3(0, 1, -4), Vec3(1.5, 1, 0.1), kPi / 2}});
  Vec3 away;
  LOCO_CHECK_NEAR(c.distance(0, -4, 0, 2, &away), -0.1, 1e-12);
  LOCO_CHECK_NEAR(away.x, -1, 1e-12);
  LOCO_CHECK_NEAR(away.z, 0, 1e-12);
  // 0.5 m past its (now short) end in X, still inside in Z.
  LOCO_CHECK_NEAR(c.distance(0.6, -4, 0, 2, nullptr), 0.5, 1e-12);
  // 1 m along Z is still inside (it is 3 m long that way).
  LOCO_CHECK(c.distance(0, -5, 0, 2, nullptr) < 0);
}

// --------------------------------------------------------------- GroundProfile

LOCO_TEST(profile_flat) {
  StaticGroundDetector d(flatHeight);
  GroundProfile p;
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  p.sample(d, -1, 1, 0.2, 0.03, 0, 0.5, 0.5);
  LOCO_CHECK_NEAR(p.count, 1, 0);
  LOCO_CHECK_NEAR(p.edges(), 0, 0);
  LOCO_CHECK_NEAR(p.treads[0].start, -1, 1e-12);
  LOCO_CHECK_NEAR(p.treads[0].end, 1, 1e-12);
  LOCO_CHECK_NEAR(p.treads[0].startHeight, 0, 1e-12);
  LOCO_CHECK_NEAR(p.treads[0].endHeight, 0, 1e-12);
  LOCO_CHECK_NEAR(p.height(0), 0, 1e-12);
  LOCO_CHECK_NEAR(p.line(0, 0.2), 0, 1e-12);
  LOCO_CHECK_NEAR(p.maxHeight(-1, 1), 0, 1e-12);
  LOCO_CHECK_NEAR(treadHeight(p.treads[0], 0.5), 0, 1e-12);
  LOCO_CHECK(p.height(2) == -kInf);  // outside the profile
  LOCO_CHECK_NEAR(p.treadIndex(0), 0, 0);
  LOCO_CHECK_NEAR(p.treadIndex(2), -1, 0);
}

LOCO_TEST(profile_slope) {
  StaticGroundDetector d(slopeHeight);
  GroundProfile p;
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  p.sample(d, -1, 1, 0.2, 0.03, 0, 0.5, 0.5);
  LOCO_CHECK_NEAR(p.count, 1, 0);
  LOCO_CHECK_NEAR(p.treads[0].startHeight, -0.2, 1e-9);
  LOCO_CHECK_NEAR(p.treads[0].endHeight, 0.2, 1e-9);
  LOCO_CHECK_NEAR(p.height(0), 0, 1e-9);
  LOCO_CHECK_NEAR(p.height(0.5), 0.1, 1e-9);
  LOCO_CHECK_NEAR(p.maxHeight(-0.5, 0.5), 0.1, 1e-9);
}

LOCO_TEST(profile_step) {
  StaticGroundDetector d(stepHeight);
  GroundProfile p;
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  p.sample(d, -1, 1, 0.2, 0.03, 0, 0.5, 0.5);
  LOCO_CHECK_NEAR(p.count, 2, 0);
  LOCO_CHECK_NEAR(p.edges(), 1, 0);
  LOCO_CHECK_NEAR(p.treads[0].end, 0, 0.01);  // bisection finds the edge
  LOCO_CHECK(p.treads[0].endEdge);
  LOCO_CHECK_NEAR(p.treads[1].start, 0, 0.01);
  LOCO_CHECK(p.treads[1].startEdge);
  LOCO_CHECK_NEAR(p.treads[0].startHeight, 0, 1e-9);
  LOCO_CHECK_NEAR(p.treads[0].endHeight, 0, 1e-9);
  LOCO_CHECK_NEAR(p.treads[1].startHeight, 0.3, 1e-9);
  LOCO_CHECK_NEAR(p.treads[1].endHeight, 0.3, 1e-9);
  LOCO_CHECK_NEAR(p.height(-0.5), 0, 1e-9);
  LOCO_CHECK_NEAR(p.height(0.5), 0.3, 1e-9);
}

LOCO_TEST(profile_gap) {
  StaticGroundDetector d(gapHeight);
  GroundProfile p;
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  p.sample(d, -1, 1, 0.1, 0.03, 0, 0.5, 0.5);
  LOCO_CHECK_NEAR(p.count, 3, 0);
  // The middle tread is the hole: a kilometre down.
  LOCO_CHECK(p.treads[1].startHeight < -900);
  LOCO_CHECK(p.treads[1].endHeight < -900);
  LOCO_CHECK(p.height(0.35) < -900);
  LOCO_CHECK_NEAR(p.height(-0.5), 0, 1e-9);
  LOCO_CHECK_NEAR(p.height(0.8), 0, 1e-9);
  // Short and lower than both neighbours: stepped over.
  p.markGaps(0.5);
  LOCO_CHECK(p.treads[1].gap);
  LOCO_CHECK(!p.treads[0].gap);
  LOCO_CHECK(!p.treads[2].gap);
}

LOCO_TEST(profile_arc) {
  GroundProfile p;
  const Vec3 center(1, 0, 0);
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1), &center);
  LOCO_CHECK_NEAR(p.turn, 1, 0);
  LOCO_CHECK_NEAR(p.radius, 1, 1e-12);
  LOCO_CHECK_NEAR(p.direction.z, 1, 1e-12);
  Vec3 at;
  p.point(0.5, at);
  LOCO_CHECK_NEAR(p.along(at), 0.5, 1e-9);
  Vec3 tan;
  p.tangent(0, tan);
  LOCO_CHECK_NEAR(tan.x, 0, 1e-12);
  LOCO_CHECK_NEAR(tan.z, 1, 1e-12);
  // On the path the scale is 1; halfway to the centre it is 0.5.
  LOCO_CHECK_NEAR(p.pathScale(at), 1, 1e-12);
  LOCO_CHECK_NEAR(p.pathScale(Vec3(0.5, 0, 0)), 0.5, 1e-12);
  // A straight path: along/point are linear.
  GroundProfile s;
  s.setPath(Vec3(1, 0, 2), Vec3(0, 0, -1));
  LOCO_CHECK_NEAR(s.along(Vec3(1, 0, -3)), 5, 1e-12);
  s.point(2, at);
  LOCO_CHECK_NEAR(at.x, 1, 1e-12);
  LOCO_CHECK_NEAR(at.z, 0, 1e-12);
  LOCO_CHECK_NEAR(s.pathScale(Vec3(9, 0, 9)), 1, 0);
}

LOCO_TEST(profile_steep_dip) {
  // A steep V dip between flat ground: with steepCos = cos(35°), the dip
  // becomes one tread at its lowest sample, between edges.
  StaticGroundDetector d(dipHeight);
  GroundProfile p;
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  p.sample(d, -1, 1, 0.05, 0.03, 0, 0.5, 0.5, std::cos(35 * kPi / 180));
  LOCO_CHECK_NEAR(p.count, 3, 0);
  LOCO_CHECK(p.treads[1].startEdge && p.treads[1].endEdge);
  LOCO_CHECK_NEAR(p.treads[1].startHeight, -0.3, 1e-9);
  LOCO_CHECK_NEAR(p.treads[1].endHeight, -0.3, 1e-9);
  LOCO_CHECK_NEAR(p.height(0), -0.3, 1e-9);
  // The same dip, with no steepCos, stays one tread.
  GroundProfile q;
  q.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  q.sample(d, -1, 1, 0.05, 0.03, 0, 0.5, 0.5);
  LOCO_CHECK_NEAR(q.count, 1, 0);
}

LOCO_TEST(profile_shift_truncate_drop) {
  StaticGroundDetector d(stepHeight);
  GroundProfile p;
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  p.sample(d, -1, 1, 0.2, 0.03, 0, 0.5, 0.5);
  LOCO_CHECK_NEAR(p.count, 2, 0);
  p.shift(Vec3(1, 2, 3));
  LOCO_CHECK_NEAR(p.origin.x, 1, 1e-12);
  LOCO_CHECK_NEAR(p.origin.z, 3, 1e-12);
  LOCO_CHECK_NEAR(p.treads[0].startHeight, 2, 1e-9);
  LOCO_CHECK_NEAR(p.treads[1].endHeight, 2.3, 1e-9);
  p.truncate(1);
  LOCO_CHECK_NEAR(p.count, 1, 0);
  LOCO_CHECK(!p.treads[0].endEdge);
  // Again, on a fresh path (shift moved the path with the world), then drop
  // the first tread.
  p.setPath(Vec3(0, 0, 0), Vec3(0, 0, 1));
  p.sample(d, -1, 1, 0.2, 0.03, 0, 0.5, 0.5);
  p.dropFirst(1);
  LOCO_CHECK_NEAR(p.count, 1, 0);
  LOCO_CHECK(!p.treads[0].startEdge);
  LOCO_CHECK_NEAR(p.treads[0].startHeight, 0.3, 1e-9);
}

// ---------------------------------------------------------------------- Ledge

LOCO_TEST(ledge_detect) {
  StaticGroundDetector d(ledgeHeight);
  Ledge ledge(d);
  LedgeProbe probe;
  probe.forward = Vec3(0, 0, -1);
  probe.point = Vec3(0, 0, 0);
  probe.ground = 0;
  probe.width = 0.45;
  probe.drop = 0.35;
  probe.wall = 1.12;  // LEDGE_WALL * stepLength
  probe.rayHeight = 0.5;
  const int rays = ledge.probe(probe);
  LOCO_CHECK(rays > 0);
  LOCO_CHECK(ledge.ledge);
  LOCO_CHECK_NEAR(ledge.width, 0.4, 0.02);
  LOCO_CHECK_NEAR(ledge.out.x, 1, 1e-9);  // wall -> drop is +X
  LOCO_CHECK_NEAR(ledge.out.z, 0, 1e-9);
  LOCO_CHECK_NEAR(ledge.wallPoint.x, -0.2, 0.02);
  LOCO_CHECK_NEAR(ledge.wallPoint.y, 0, 1e-12);
  LOCO_CHECK_NEAR(ledge.fromWall(Vec3(0, 0, 0)), 0.2, 0.02);
  LOCO_CHECK(ledge.onLedge(Vec3(0, 0, 0), Vec3(0, 0, -1)));
  ledge.reset();
  LOCO_CHECK(!ledge.ledge);
  LOCO_CHECK(ledge.width == kInf);
  LOCO_CHECK(std::isnan(ledge.end.x));
}

LOCO_TEST(ledge_open_ground) {
  StaticGroundDetector d(flatHeight);
  Ledge ledge(d);
  LedgeProbe probe;
  probe.forward = Vec3(0, 0, -1);
  probe.point = Vec3(0, 0, 0);
  probe.ground = 0;
  probe.width = 0.45;
  probe.drop = 0.35;
  probe.wall = 1.12;
  probe.rayHeight = 0.5;
  const int rays = ledge.probe(probe);
  LOCO_CHECK_NEAR(rays, 1, 0);  // one ray on open ground
  LOCO_CHECK(!ledge.ledge);
}

LOCO_TEST(ledge_wall_distance) {
  StaticGroundDetector d(ledgeHeight);
  Ledge ledge(d);
  int rays = 0;
  // From the ledge, looking -X: the wall face is 0.2 m away.
  const double dist = ledge.wallDistance(Vec3(0, 0, 0), Vec3(1, 0, 0), 0.5, 1.5, 1.0, kNaN, rays);
  LOCO_CHECK_NEAR(dist, 0.2, 0.01);
  LOCO_CHECK(rays > 0);
  // With a hint of where it was, fewer rays.
  int raysHint = 0;
  const double dist2 = ledge.wallDistance(Vec3(0, 0, 0), Vec3(1, 0, 0), 0.5, 1.5, 1.0, 0.2, raysHint);
  LOCO_CHECK_NEAR(dist2, 0.2, 0.01);
  LOCO_CHECK(raysHint < rays);
  // No wall that way on flat ground.
  StaticGroundDetector flat(flatHeight);
  Ledge flatLedge(flat);
  int raysFlat = 0;
  LOCO_CHECK(flatLedge.wallDistance(Vec3(0, 0, 0), Vec3(1, 0, 0), 0.5, 1.5, 1.0, kNaN, raysFlat) ==
              kInf);
}

// ----------------------------------------------------------------- NarrowPath

LOCO_TEST(narrow_detect) {
  StaticGroundDetector d(beamHeight);
  NarrowPath path(d);
  NarrowProbe probe;
  probe.forward = Vec3(0, 0, -1);
  probe.point = Vec3(0, 0, 0);
  probe.ground = 0;
  probe.width = 0.3;
  probe.drop = 0.1;  // NARROW_DROP * stepLength
  probe.rayHeight = 0.5;
  const int rays = path.probe(probe);
  LOCO_CHECK(rays > 0);
  LOCO_CHECK(path.narrow);
  LOCO_CHECK_NEAR(path.width, 0.24, 0.02);
  LOCO_CHECK_NEAR(path.center.x, 0, 0.02);
  LOCO_CHECK_NEAR(path.center.y, 0, 1e-12);
  LOCO_CHECK_NEAR(path.across.x, 1, 1e-9);
  LOCO_CHECK_NEAR(path.across.z, 0, 1e-9);
  LOCO_CHECK_NEAR(path.offset(Vec3(0.1, 0, 0)), -0.1, 0.02);
  LOCO_CHECK(path.onPath(Vec3(0, 0, 0), Vec3(0, 0, -1)));
  // Both sides drop away past the edge.
  LOCO_CHECK(path.dropsAway(1, 0.1, 0.1, 0.5));
  LOCO_CHECK(path.dropsAway(-1, 0.1, 0.1, 0.5));
  path.reset();
  LOCO_CHECK(!path.narrow);
  LOCO_CHECK(path.width == kInf);
}

LOCO_TEST(narrow_open_ground) {
  StaticGroundDetector d(flatHeight);
  NarrowPath path(d);
  NarrowProbe probe;
  probe.forward = Vec3(0, 0, -1);
  probe.point = Vec3(0, 0, 0);
  probe.ground = 0;
  probe.width = 0.3;
  probe.drop = 0.1;
  probe.rayHeight = 0.5;
  const int rays = path.probe(probe);
  LOCO_CHECK_NEAR(rays, 1, 0);  // one ray on open ground
  LOCO_CHECK(!path.narrow);
}

LOCO_TEST(narrow_level_ahead) {
  // A beam 0.2 m higher than the body: with levelAhead the sides are
  // compared with the beam, not with the ground under the body.
  StaticGroundDetector d([](double x, double /*z*/) { return std::abs(x) <= 0.12 ? 0.2 : kNaN; });
  NarrowPath path(d);
  NarrowProbe probe;
  probe.forward = Vec3(0, 0, -1);
  probe.point = Vec3(0, 0, 0);
  probe.ground = 0;
  probe.width = 0.3;
  probe.drop = 0.1;
  probe.rayHeight = 0.5;
  probe.levelAhead = true;
  LOCO_CHECK(path.probe(probe) > 0);
  LOCO_CHECK(path.narrow);
  LOCO_CHECK_NEAR(path.center.y, 0.2, 1e-9);
}
