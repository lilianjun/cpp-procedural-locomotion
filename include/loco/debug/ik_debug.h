// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/IKDebug.ts.
#pragma once

#include <cstdint>

#include "loco/debug/debug_draw.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/node.h"

namespace loco {

inline constexpr std::uint32_t kIkDebugTargetColor = 0xff5252;
inline constexpr std::uint32_t kIkDebugPoleColor = 0xe040fb;

/**
 * Shows a leg IK chain:
 *  - target (red octahedron) and pole target (magenta sphere)
 *  - line hip -> knee -> ankle (color of the leg)
 *  - line knee -> pole
 * The target/pole positions are read from two external nodes (the "handles").
 *
 * Draw layout of `draw` (rebuilt by every `update()`):
 *  - lines[0]: hip -> knee (legColor); lines[1]: knee -> ankle (legColor);
 *    lines[2]: knee -> pole (POLE_COLOR, opacity 0.5).
 *  - points[0]: target octahedron (size 0.035, TARGET_COLOR);
 *    points[1]: pole sphere (size 0.025, POLE_COLOR).
 */
class IKDebug {
 public:
  IKDebug(const LegBones& leg, Node* target, Node* pole, std::uint32_t legColor)
      : leg_(leg), target_(target), pole_(pole), legColor_(legColor) {
    update();
  }

  void update();

  // Mirrors TS `set visible(value)` (group.visible).
  bool visible = true;
  DebugDraw draw;

 private:
  const LegBones& leg_;
  Node* target_;
  Node* pole_;
  std::uint32_t legColor_;
};

}  // namespace loco
