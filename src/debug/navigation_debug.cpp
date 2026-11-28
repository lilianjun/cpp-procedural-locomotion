// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/NavigationDebug.ts.
#include "loco/debug/navigation_debug.h"

#include <cmath>

namespace loco {

void NavigationDebug::update() {
  const NavigationDebugSource& s = source_;
  draw.clear();
  draw.visible = visible;

  const bool hasTarget = s.active && s.target.has_value();
  DebugRing ring;
  ring.innerRadius = 0.12;
  ring.outerRadius = 0.17;
  ring.color = color_;
  ring.visible = hasTarget;
  if (hasTarget) {
    ring.p = *s.target;
    ring.p.y += kNavigationDebugRingLift;
  }
  draw.rings.push_back(ring);

  // The line: from the feet (the height of the ground under the body), along
  // what is left of the route; without a route, straight to the destination
  // if asked.
  const std::size_t left =
      hasTarget && s.path.size() > s.pathIndex ? s.path.size() - s.pathIndex : 0;
  const bool planned = left > 0;
  const bool lineVisible = hasTarget && (planned || straightLine_);
  if (!lineVisible) return;

  std::vector<Vec3> points;
  points.reserve(static_cast<std::size_t>(maxPoints_));
  points.emplace_back(s.position.x, s.groundHeight + kNavigationDebugLineLift, s.position.z);
  if (planned) {
    for (std::size_t i = s.pathIndex;
         i < s.path.size() && points.size() < static_cast<std::size_t>(maxPoints_); ++i) {
      const Vec3& q = s.path[i];
      points.emplace_back(q.x, q.y + kNavigationDebugLineLift, q.z);
    }
  } else {
    points.emplace_back(s.target->x, s.target->y + kNavigationDebugLineLift, s.target->z);
  }
  for (std::size_t i = 1; i < points.size(); ++i) {
    DebugLine seg;
    seg.a = points[i - 1];
    seg.b = points[i];
    seg.color = color_;
    seg.opacity = 0.6;
    draw.lines.push_back(seg);
  }
}

}  // namespace loco
