// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/FootDebug.ts.
#pragma once

#include <cstdint>

#include "loco/debug/debug_draw.h"
#include "loco/terrain/foot_placement.h"

namespace loco {

// Ray / marker colors, as in the TS source.
inline constexpr std::uint32_t kFootDebugRayHit = 0x7cff7c;
inline constexpr std::uint32_t kFootDebugRayMiss = 0xff5252;
inline constexpr std::uint32_t kFootDebugNormalColor = 0xffeb3b;
inline constexpr std::uint32_t kFootDebugToeUsed = 0x40c4ff;
inline constexpr std::uint32_t kFootDebugTargetColor = 0xff5252;

/**
 * Shows the foot placement of one foot:
 *  - raycast under the heel (green if it finds ground, red if not)
 *  - raycast under the toes (green, or blue if it was used to tilt the foot)
 *  - hit point and ground normal (yellow arrow)
 *  - ankle target (red octahedron)
 *
 * Draw layout of `draw` (rebuilt by every `update()`):
 *  - lines[0]: heel ray, rayOrigin -> hit.point (or rayEnd); color
 *    RAY_HIT when grounded, RAY_MISS otherwise.
 *  - lines[1]: toe ray, toeRayOrigin -> toeHit.point (or toeRayEnd); color
 *    RAY_MISS when not toe-grounded, TOE_USED when the toe was used to tilt
 *    the foot, RAY_HIT otherwise.
 *  - points[0]: heel hit sphere (size 0.012), visible iff grounded.
 *  - points[1]: toe hit sphere (size 0.012), visible iff toe-grounded,
 *    colored as the toe ray.
 *  - points[2]: ankle target octahedron (size 0.03, TARGET_COLOR), always
 *    visible.
 *  - arrows[0]: ground normal at the heel hit (length 0.15, head 0.04/0.025,
 *    NORMAL_COLOR), visible iff grounded.
 */
class FootDebug {
 public:
  explicit FootDebug(const FootGroundState& state) : state_(state) { update(); }

  void update();

  // Mirrors TS `set visible(value)` (group.visible).
  bool visible = true;
  DebugDraw draw;

 private:
  const FootGroundState& state_;
};

}  // namespace loco
