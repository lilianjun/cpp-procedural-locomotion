// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/RigDebug.ts.
#include "loco/debug/rig_debug.h"

namespace loco {

void RigDebug::addMarker(Bone* bone, std::uint32_t color, double scale) {
  if (bone == nullptr) return;
  markers_.push_back({bone, color, scale});
}

void RigDebug::addLeg(const LegBones& leg, std::uint32_t color) {
  addMarker(leg.thigh, color);
  addMarker(leg.shin, color, 1.2);
  addMarker(leg.foot, color);
  addMarker(leg.toe, color, 0.7);
}

void RigDebug::buildMarkers() {
  addMarker(rig_.hips, kRigDebugCenterColor, 1.3);
  addLeg(rig_.left, kRigDebugLeftColor);
  addLeg(rig_.right, kRigDebugRightColor);
}

void RigDebug::update() {
  draw.clear();
  draw.visible = visible;

  for (const Marker& m : markers_) {
    Vec3 p;
    m.bone->getWorldPosition(p);
    DebugPoint point;
    point.p = p;
    point.size = radius_ * m.scale;
    point.color = m.color;
    point.shape = DebugPointShape::kSphere;
    point.visible = true;
    draw.points.push_back(point);
  }

  const std::string source =
      (rig_.left.toe != nullptr && rig_.right.toe != nullptr) ? "toes" : "lateral";
  Vec3 dir;
  estimateForward(rig_, source, dir);
  Vec3 hipsPos;
  rig_.hips->getWorldPosition(hipsPos);
  DebugArrow forward;
  forward.origin.set(hipsPos.x, 0.01, hipsPos.z);
  forward.direction = dir;
  forward.length = 0.5;
  forward.color = kRigDebugForwardColor;
  forward.headLength = 0.1;
  forward.headWidth = 0.05;
  forward.visible = true;
  draw.arrows.push_back(forward);
}

}  // namespace loco
