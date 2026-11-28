// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/NavigationDebug.ts.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "loco/debug/debug_draw.h"
#include "loco/math.h"

namespace loco {

/** Height of the ring and of the line above the ground (m), so they don't fight with it. */
inline constexpr double kNavigationDebugRingLift = 0.01;
inline constexpr double kNavigationDebugLineLift = 0.02;

/** Options of `NavigationDebug`. */
struct NavigationDebugOptions {
  /** Color of the ring and the line (default `0x66ff99`). */
  std::uint32_t color = 0x66ff99;
  /**
   * Also draw the line when it goes in a straight line (no planned route): from the feet to the
   * destination. Default `false`: the line only appears when there is a planned route.
   */
  bool straightLine = false;
  /** Most points of the line (size of its buffer; default 256). A longer route is drawn up to there. */
  int maxPoints = 256;
};

/**
 * The exact fields of `ProceduralHuman` / `MoveToController` that
 * `NavigationDebug` reads in TS. Neither is ported yet; this projection lets
 * the debug helper work (and be tested) now, and the human can fill it in
 * one line once it exists (`navigation.active`, `navigation.target`,
 * `navigation.path`, `navigation.pathIndex`, `position`, and
 * `locomotion.body.state.groundHeight`). All members are references to the
 * live state: `update()` reads them fresh, as the TS code does, and the
 * referents must outlive the `NavigationDebug`.
 */
struct NavigationDebugSource {
  const bool& active;                        // navigation.active
  const std::optional<Vec3>& target;         // navigation.target (null when none)
  const std::vector<Vec3>& path;             // navigation.path
  const std::size_t& pathIndex;              // navigation.pathIndex
  const Vec3& position;                      // human.position
  const double& groundHeight;                // human.locomotion.body.state.groundHeight
};

/**
 * Shows the navigation of a character (`moveTo` / `followPath`):
 *  - flat ring: the destination (`moveTarget`), while it has one
 *  - line: from its feet along what is left of the planned route (`movePath`); with `straightLine`,
 *    also straight to the destination when there is no route
 *
 * It reads the navigation state without copying it (no allocations per
 * frame, apart from the rebuilt `draw` vectors). Call `update()` after the
 * character's update.
 *
 * Draw layout of `draw` (rebuilt by every `update()`):
 *  - rings[0]: destination ring (inner 0.12, outer 0.17, options color),
 *    visible iff there is a target; at target + RING_LIFT in y.
 *  - lines: the route polyline as consecutive segments (options color,
 *    opacity 0.6); empty iff the line is hidden. First point is the feet
 *    (position.x, groundHeight + LINE_LIFT, position.z), then the remaining
 *    route points (each + LINE_LIFT in y), or the destination when there is
 *    no route and `straightLine` is set. At most `maxPoints` points.
 */
class NavigationDebug {
 public:
  NavigationDebug(const NavigationDebugSource& source, const NavigationDebugOptions& options = {})
      : source_(source),
        straightLine_(options.straightLine),
        maxPoints_(options.maxPoints < 2 ? 2 : options.maxPoints),
        color_(options.color) {
    update();
  }

  void update();

  /** Frees the produced data (TS frees the geometries and materials; there are none here). */
  void dispose() { draw.clear(); }

  // Mirrors TS `set visible(value)` (group.visible).
  bool visible = true;
  DebugDraw draw;

  int maxPoints() const { return maxPoints_; }
  std::uint32_t color() const { return color_; }

 private:
  const NavigationDebugSource& source_;
  bool straightLine_;
  int maxPoints_;
  std::uint32_t color_;
};

}  // namespace loco
