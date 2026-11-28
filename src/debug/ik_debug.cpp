// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/IKDebug.ts.
#include "loco/debug/ik_debug.h"

namespace loco {

void IKDebug::update() {
  draw.clear();
  draw.visible = visible;

  Vec3 targetPos, polePos, hip, knee, ankle;
  target_->getWorldPosition(targetPos);
  pole_->getWorldPosition(polePos);
  leg_.thigh->getWorldPosition(hip);
  leg_.shin->getWorldPosition(knee);
  leg_.foot->getWorldPosition(ankle);

  DebugPoint target;
  target.p = targetPos;
  target.size = 0.035;
  target.color = kIkDebugTargetColor;
  target.shape = DebugPointShape::kOctahedron;
  draw.points.push_back(target);

  DebugPoint pole;
  pole.p = polePos;
  pole.size = 0.025;
  pole.color = kIkDebugPoleColor;
  pole.shape = DebugPointShape::kSphere;
  draw.points.push_back(pole);

  DebugLine hipKnee{hip, knee, legColor_, 1.0};
  draw.lines.push_back(hipKnee);
  DebugLine kneeAnkle{knee, ankle, legColor_, 1.0};
  draw.lines.push_back(kneeAnkle);
  DebugLine kneePole{knee, polePos, kIkDebugPoleColor, 0.5};
  draw.lines.push_back(kneePole);
}

}  // namespace loco
