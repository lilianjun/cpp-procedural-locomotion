# Deviations — terrain + jump profile (worker D)

Files covered: `src/terrain/Colliders.ts`, `GroundProfile.ts`, `Ledge.ts`,
`NarrowPath.ts`, `StaticGroundDetector.ts`, `SurfaceDetector.ts` (interface
only), `src/locomotion/JumpProfile.ts`. Source of truth:
`~/workspace/tpl-ue-port` (HEAD 03e7c43). Only this worker's files are
recorded here.

## Colliders (`Colliders.ts`)

- **Meshes replaced by analytic boxes.** TS takes `Object3D` meshes and uses
  the box of each mesh's geometry, turned like the mesh. There are no meshes
  in this port, so a mesh collider is a `ColliderBox` plain struct: a world
  `center`, `halfExtents` (half sizes along the box's local axes) and a `yaw`
  about +Y. The footprint math (`addFootprint`, the inside/outside distance
  and push-out direction in `distance`) is translated verbatim from the TS
  code, driven by that box + matrix instead of by geometry + `matrixWorld`.
- **Tilted boxes.** TS falls back to the world AABB in plan for a mesh whose
  Y axis is not vertical (a stair railing). That branch is kept in
  `addFootprint`, but it is unreachable for `ColliderBox`, which only rotates
  about Y. A tilted box has no representation in this port; the UE side
  should feed its world AABB as a yaw-0 box instead.
- **`update()`.** TS re-reads the live meshes. Here the items are plain
  values owned by the `Colliders`, so `update()` just rebuilds the
  footprints from the stored items. To move a collider, build a new
  `Colliders` (or a future setter); there is no live object to re-read.
- **`distance`'s optional `away`.** TS takes an optional `Vector3`; C++
  takes a `Vec3*` (`nullptr` = not wanted).

## StaticGroundDetector (`StaticGroundDetector.ts`)

- **Triangle tree replaced by a height function.** TS copies the triangles
  of THREE meshes into a BVH. There are no meshes in this port, so the
  detector is built over `std::function<double(double x, double z)>`: one
  ground height per (x, z), NaN where there is no ground. There is no
  `triangleCount` and no `rebuild()`; a changed ground means a new detector.
- **`castDown` keeps the `GroundDetector` contract, including the
  inside-search.** An origin under the surface returns the surface above it
  (negative `distance`), because a heightfield surface is single-sided like
  the top of a block, and the `kInsideTolerance` / `kInsideSearch` window is
  applied exactly as in TS. A heightfield has no overhangs, so the TS
  ceiling check (a single-sided surface seen from below between the origin
  and the top) is vacuous here and is not performed.
- **Normals are estimated, not interpolated.** TS interpolates vertex
  normals. Here the normal comes from central differences of the height
  function with step `normalStep` (constructor parameter, default 0.01 m);
  at a hole edge it falls back to one-sided differences, and to straight up
  if neither side has ground. The normal always points up (`y >= 0`).

## SurfaceDetector (`SurfaceDetector.ts`)

- Only the interface (`SurfaceDetector`, `SurfaceHit`) is ported; it already
  lives in the base layer (`include/loco/terrain/surface_detector.h`).
- **`RaycastSurfaceDetector` has no C++ implementation.** It depends on
  `THREE.Raycaster` against meshes, which has no counterpart in this port.
  Tests use analytic primitives instead, and a UE project implements the
  interface with line traces (same split as for `GroundDetector`).

## GroundProfile / Ledge / NarrowPath

- No semantic deviations. Names, constants (`LEDGE_WALL`, `NARROW_DROP`),
  parameters and algorithms are translated as written.
- Implementation notes (no behaviour change):
  - `GroundProfile` keeps its "tread being built" as an index into
    `treads`, not a pointer: `addTread` may reallocate the vector, which
    would invalidate a pointer. The TS code holds a stable object reference;
    the observable behaviour is identical.
  - `Ledge::wallDistance` takes its ray counter as `int&` instead of the
    TS `{ count: number }` object.
  - `Math.sign(wallAt) || 1` is written as an explicit ternary.

## JumpProfile (`JumpProfile.ts`)

- No semantic deviations. `JUMP_MAX_EFFORT` and `JUMP_FORWARD_COST` keep
  their TS names (exported constants); the remaining constants are
  file-local, as in TS.
- `flightTime(...) || 1` (TS `||` on a number) is rendered as
  `if (!(ft > 0)) ft = 1;`, which matches TS for the falsy values NaN and 0.
  `input.stride ?? false` / `input.standing ?? ...` use `std::optional`
  with the same defaults.
- Cross-check: the C++ output matches the TS output (`computeJumpProfile`
  with `defaultConfig`, run in node) to 1e-9 on every field for the
  reference, standing-long, standing-high, moving, stride and unreachable
  cases; see `tests/test_jump_profile.cpp`.
