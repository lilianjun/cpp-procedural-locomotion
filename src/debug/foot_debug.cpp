// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/FootDebug.ts.
#include "loco/debug/foot_debug.h"

namespace loco {

void FootDebug::update() {
  const FootGroundState& s = state_;
  draw.clear();
  draw.visible = visible;

  const Vec3& end = s.grounded ? s.hit.point : s.rayEnd;
  DebugLine ray;
  ray.a = s.rayOrigin;
  ray.b = end;
  ray.color = s.grounded ? kFootDebugRayHit : kFootDebugRayMiss;
  draw.lines.push_back(ray);

  const Vec3& toeEnd = s.toeGrounded ? s.toeHit.point : s.toeRayEnd;
  const std::uint32_t toeColor =
      !s.toeGrounded ? kFootDebugRayMiss : (s.usedToe ? kFootDebugToeUsed : kFootDebugRayHit);
  DebugLine toeRay;
  toeRay.a = s.toeRayOrigin;
  toeRay.b = toeEnd;
  toeRay.color = toeColor;
  draw.lines.push_back(toeRay);

  DebugPoint hit;
  hit.p = s.hit.point;
  hit.size = 0.012;
  hit.color = kFootDebugRayHit;
  hit.shape = DebugPointShape::kSphere;
  hit.visible = s.grounded;
  draw.points.push_back(hit);

  DebugPoint toeHit;
  toeHit.p = s.toeHit.point;
  toeHit.size = 0.012;
  toeHit.color = toeColor;
  toeHit.shape = DebugPointShape::kSphere;
  toeHit.visible = s.toeGrounded;
  draw.points.push_back(toeHit);

  DebugPoint target;
  target.p = s.ankleTarget;
  target.size = 0.03;
  target.color = kFootDebugTargetColor;
  target.shape = DebugPointShape::kOctahedron;
  target.visible = true;
  draw.points.push_back(target);

  DebugArrow normal;
  normal.origin = s.hit.point;
  normal.direction = s.hit.normal;
  normal.length = 0.15;
  normal.color = kFootDebugNormalColor;
  normal.headLength = 0.04;
  normal.headWidth = 0.025;
  normal.visible = s.grounded;
  draw.arrows.push_back(normal);
}

}  // namespace loco
