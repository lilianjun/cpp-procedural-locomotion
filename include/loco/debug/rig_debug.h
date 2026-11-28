// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/RigDebug.ts.
#pragma once

#include <cstdint>
#include <vector>

#include "loco/debug/debug_draw.h"
#include "loco/rig/human_rig.h"
#include "loco/rig/node.h"

namespace loco {

inline constexpr std::uint32_t kRigDebugLeftColor = 0x4fc3f7;
inline constexpr std::uint32_t kRigDebugRightColor = 0xffb74d;
inline constexpr std::uint32_t kRigDebugCenterColor = 0xffffff;
inline constexpr std::uint32_t kRigDebugForwardColor = 0x66ff66;

/**
 * Markers on the bones of the mapped rig: hips, and per leg thigh (hip joint), knee, ankle and toes.
 * Plus an arrow with the estimated "forward" direction.
 * They are drawn on top of the mesh.
 *
 * Draw layout of `draw` (rebuilt by every `update()`):
 *  - points: hips first (size radius * 1.3, CENTER_COLOR), then per leg
 *    thigh (radius), shin (radius * 1.2), foot (radius), toe (radius * 0.7),
 *    left leg first; bones that are not mapped are skipped, as in TS.
 *  - arrows[0]: forward arrow (length 0.5, head 0.1/0.05, green), from the
 *    hips' world position with y = 0.01, in the direction of
 *    `estimateForward(rig, "toes" | "lateral")`.
 *
 * Precondition (as in TS, where the rig is already mapped): `hips` and both
 * thighs are mapped; `estimateForward` needs the toes for the "toes" source
 * and the thighs for the "lateral" one.
 */
class RigDebug {
 public:
  explicit RigDebug(const HumanRig& rig, double radius = 0.02) : rig_(rig), radius_(radius) {
    buildMarkers();
    update();
  }

  /** Syncs the markers with the current pose of the bones. */
  void update();

  // Mirrors TS `set visible(value)` (group.visible).
  bool visible = true;
  DebugDraw draw;

 private:
  struct Marker {
    Bone* bone;
    std::uint32_t color;
    double scale;
  };

  void buildMarkers();
  void addMarker(Bone* bone, std::uint32_t color, double scale = 1);
  void addLeg(const LegBones& leg, std::uint32_t color);

  const HumanRig& rig_;
  double radius_;
  std::vector<Marker> markers_;
};

}  // namespace loco
