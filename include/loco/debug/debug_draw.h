// Shared plain-data output of the debug helpers (src/debug/*).
//
// In TypeScript each debug class builds THREE.Line / Mesh / ArrowHelper /
// DOM objects and adds them to a scene. This port has no renderer, so the
// drawing is replaced by plain data: every debug class fills a `DebugDraw`
// (line segments, points, arrows, rings) on each `update()` call, and the
// caller decides how to draw it (THREE, UE, or a test that just reads the
// numbers). No rendering dependency is introduced anywhere.
//
// Layout contract: each class documents the exact order of the items it
// puts in each vector, so tests and renderers can rely on it. `update()`
// rebuilds the draw from scratch (no stale hidden items, unlike the TS
// buffers, which keep their last values while hidden).
#pragma once

#include <cstdint>
#include <vector>

#include "loco/math.h"

namespace loco {

// One straight segment, in world space.
struct DebugLine {
  Vec3 a;
  Vec3 b;
  // 0xRRGGBB, as in the TS sources.
  std::uint32_t color = 0xffffff;
  double opacity = 1.0;
};

enum class DebugPointShape { kSphere, kOctahedron };

// A marker at a point: a sphere (hit points, joints, the CoM) or an
// octahedron (targets, landing points, the support center) in the TS code.
struct DebugPoint {
  Vec3 p;
  // Radius (sphere) or half-size (octahedron), in metres, as in the TS
  // geometry constructors.
  double size = 0.02;
  std::uint32_t color = 0xffffff;
  DebugPointShape shape = DebugPointShape::kSphere;
  bool visible = true;
};

// An arrow: origin + unit direction + length, as THREE.ArrowHelper.
struct DebugArrow {
  Vec3 origin;
  Vec3 direction{0, 1, 0};
  double length = 0.5;
  std::uint32_t color = 0xffffff;
  // THREE.ArrowHelper defaults (length * 0.2 / length * 0.1) unless the TS
  // code passes explicit values.
  double headLength = 0.1;
  double headWidth = 0.05;
  bool visible = true;
};

// A flat ring lying on the ground (home / destination markers in TS:
// THREE.RingGeometry rotated -PI/2 about X, i.e. in the XZ plane).
struct DebugRing {
  Vec3 p;
  double innerRadius = 0.04;
  double outerRadius = 0.055;
  std::uint32_t color = 0xffffff;
  bool visible = true;
};

// Everything one debug helper draws in one frame, in world space.
struct DebugDraw {
  std::vector<DebugLine> lines;
  std::vector<DebugPoint> points;
  std::vector<DebugArrow> arrows;
  std::vector<DebugRing> rings;
  // Mirrors the helper's `visible` (TS `group.visible`).
  bool visible = true;

  void clear() {
    lines.clear();
    points.clear();
    arrows.clear();
    rings.clear();
  }
};

}  // namespace loco
