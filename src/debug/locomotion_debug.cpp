// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/LocomotionDebug.ts.
#include "loco/debug/locomotion_debug.h"

namespace loco {

void LocomotionDebug::update() {
  const LocomotionDebugSource& c = source_;
  draw.clear();
  draw.visible = visible;

  const bool airborne = c.bodyState.airborne;
  for (int s = 0; s < 2; ++s) {
    const Side side = s == 0 ? Side::kLeft : Side::kRight;
    const FootTarget& foot = c.feet[sideIndex(side)];
    const std::uint32_t color =
        side == Side::kLeft ? kLocomotionDebugLeftColor : kLocomotionDebugRightColor;

    Vec3 home;
    c.planner.homePosition(side, home);
    DebugRing ring;
    ring.p = home;
    ring.innerRadius = 0.04;
    ring.outerRadius = 0.055;
    ring.color = color;
    ring.visible = true;
    draw.rings.push_back(ring);

    const bool swinging = foot.phase == FootPhase::kSwing && !airborne;
    DebugPoint landing;
    landing.p = foot.swing.landing;
    landing.size = 0.035;
    landing.color = color;
    landing.shape = DebugPointShape::kOctahedron;
    landing.visible = swinging || airborne;
    draw.points.push_back(landing);

    if (swinging) {
      Vec3 p, prev;
      Quat q;
      for (int i = 0; i <= kLocomotionDebugArcSamples; ++i) {
        evaluateSwing(foot.swing, static_cast<double>(i) / kLocomotionDebugArcSamples,
                      foot.swing.height, p, q);
        if (i > 0) {
          DebugLine seg;
          seg.a = prev;
          seg.b = p;
          seg.color = color;
          seg.opacity = 0.7;
          draw.lines.push_back(seg);
        }
        prev = p;
      }
    }
  }

  const BodyState& body = c.bodyState;
  DebugPoint com;
  com.p.set(body.com.x, body.position.y + 0.01, body.com.z);
  com.size = 0.025;
  com.color = kLocomotionDebugComColor;
  com.shape = DebugPointShape::kSphere;
  com.visible = true;
  draw.points.push_back(com);

  DebugPoint support;
  support.p = body.supportCenter;
  support.p.setY(body.supportCenter.y + 0.01);
  support.size = 0.03;
  support.color = kLocomotionDebugSupportColor;
  support.shape = DebugPointShape::kOctahedron;
  support.visible = true;
  draw.points.push_back(support);

  DebugLine comLine;
  comLine.a = body.com;
  comLine.b.set(body.com.x, body.position.y + 0.01, body.com.z);
  comLine.color = kLocomotionDebugComColor;
  comLine.opacity = 0.6;
  draw.lines.push_back(comLine);

  const double speed = c.velocity.length();
  DebugArrow velocityArrow;
  velocityArrow.origin.set(0, 0, 0);
  velocityArrow.direction.set(0, 0, -1);
  velocityArrow.length = 0.5;
  velocityArrow.color = kLocomotionDebugVelocityColor;
  velocityArrow.headLength = 0.1;
  velocityArrow.headWidth = 0.05;
  velocityArrow.visible = speed > 1e-3;
  if (speed > 1e-3) {
    Vec3 dir = c.velocity;
    dir.divideScalar(speed);
    velocityArrow.direction = dir;
    velocityArrow.length = 0.3 + speed * 0.5;
    velocityArrow.headLength = 0.08;
    velocityArrow.headWidth = 0.05;
    Vec3 homeLeft, homeRight;
    c.planner.homePosition(Side::kLeft, homeLeft);
    c.planner.homePosition(Side::kRight, homeRight);
    velocityArrow.origin = homeLeft;
    velocityArrow.origin.add(homeRight).multiplyScalar(0.5);
  }
  draw.arrows.push_back(velocityArrow);
}

}  // namespace loco
