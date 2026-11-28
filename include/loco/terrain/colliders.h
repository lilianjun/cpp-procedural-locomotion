// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/terrain/Colliders.ts.
//
// Deviation (see docs/deviations_terrain.md): the TS version takes THREE
// meshes (each mesh contributes the box of its geometry, turned like the
// mesh). There are no meshes in this port, so a mesh collider is replaced by
// an analytic box primitive: a center, half extents and a yaw about +Y.
// The query semantics (signed horizontal distance, push-out direction,
// height filtering) are unchanged.
#pragma once

#include <optional>
#include <variant>
#include <vector>

#include "loco/math.h"

namespace loco {

// A vertical cylinder the character can't go through (world): a tree trunk,
// a column, a post.
struct ColliderCylinder {
  // Center of its base.
  Vec3 center;
  double radius = 0;
  // Height above `center` (m); unlimited by default.
  std::optional<double> height;
};

// An axis-aligned (or yaw-rotated) box the character can't go through
// (world): a wall, a post, a railing made of boxes. Analytic replacement for
// a THREE mesh collider (see the header note): the box of the mesh's
// geometry, turned like the mesh.
struct ColliderBox {
  // Center of the box (world).
  Vec3 center;
  // Half extents along the box's local axes (m).
  Vec3 halfExtents;
  // Rotation about +Y (rad), counterclockwise seen from above. 0 = the box
  // axes line up with the world axes.
  double yaw = 0;
};

// Something that isn't ground and the character goes round: a box or a
// cylinder.
using Collider = std::variant<ColliderBox, ColliderCylinder>;

// Obstacles that aren't ground, seen from above: what the character goes
// round (`moveTo` plans its route round them) and doesn't go through. A
// cylinder is a circle; a box, its rectangle on the ground plane, turned by
// its yaw (exact for walls, posts and railings made of boxes; a square round
// a cylinder).
//
// Only what is between `bottom` and `top` blocks (see `distance`): lower,
// the character steps on it (if it is ground); higher (a beam, a lintel), it
// passes under it.
class Colliders {
 public:
  explicit Colliders(std::vector<Collider> items);

  // Reads the items again (where they are now).
  void update();

  // Signed horizontal distance (m) from (`x`, `z`) to the nearest footprint
  // of what is between the heights `bottom` and `top` (world): negative
  // inside. In `away` (if given), the horizontal direction (unit) that
  // leaves it soonest. Infinity if there is none.
  double distance(double x, double z, double bottom, double top, Vec3* away = nullptr) const;

 private:
  // Footprint of a box on the ground plane: a rectangle.
  struct Footprint {
    // Rectangle -> world (x, z) and back; sides in rectangle units, and
    // metres per unit along each side.
    Mat4 matrix;
    Mat4 inverse;
    Vec3 min;
    Vec3 max;
    double scaleX = 1;
    double scaleZ = 1;
    // Heights (world) between which it is.
    double bottom = 0;
    double top = 0;
  };

  void addFootprint(const Mat4& matrix, const Vec3& min, const Vec3& max);

  std::vector<Collider> items_;
  std::vector<Footprint> footprints_;
  int used_ = 0;
};

}  // namespace loco
