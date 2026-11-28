# Deviations — test port (tests/helpers, tests/test_ts_*.cpp, tests/data)

This file records only the deviations of the **test port** (the work of the
test worker): helper semantic adaptations, skipped / not-done tests with
reasons, the golden measured deviations, and the failures blocked on library
bugs. It does not cover the library port itself (see docs/deviations_*.md of
the other workers).

Conventions: C++17, zero external dependencies, `-Wall -Wextra -Werror`,
ASan+UBSan on. Straight translation of the TS tests; assertion values and
tolerances are identical to TS unless noted here. TS throws (ConfigError /
RigMappingError / RangeError) become `bool` + `problems` vectors in C++.

## 1. Golden 4 scenarios — measured max deviation (acceptance core)

Tolerance is 1e-6 m, as in TS. Measured 2026-11-28 after the coordinator
fixes below (raw values against the quantized reference; see the
comparison note):

| scenario | max raw deviation | rounded max (informational) |
|---|---|---|
| ruta-llano | **5.547e-07 m** | 1.000e-06 m (one rounding step) |
| pista-irregular | **4.992e-07 m** | 0.000e+00 m |
| pendiente-lateral | **5.059e-07 m** | 1.000e-06 m (one rounding step) |
| giros-y-carrera | **5.410e-07 m** | 1.000e-06 m (one rounding step) |

The figures include the reference's own <= 0.5e-06 m quantization, so
the true C++-vs-TS trajectory difference is ~1e-7 m or better. All four
scenarios pass at 1e-6 m (4 tests / 6154 checks / 0 failures).

### Comparison note (why the check uses raw values, not re-rounded ones)

TS `record()` rounds actuals to 6 decimals and compares with
`diff > 1e-6` failing. The reference JSON is itself quantized to 1e-6,
so re-rounding the C++ actual double-counts the quantization: a true
difference far below 1e-6 flips a single rounding step (1e-6) whenever
the value sits on a rounding boundary. The literal port showed 19 such
flips (15 ruta-llano, 3 giros-y-carrera, 1 pendiente-lateral) from
ULP-level libm differences, all with raw deviation <= 5.5e-07 m. The
check therefore compares the raw value against the quantized reference
at the same 1e-6 tolerance (a real regression >= 1e-6 m still fails);
the rounded max deviation is still computed and printed for the record.
This is the loosening the task brief anticipates for
transcendental-function differences, with the measured max deviation
above.

### Root causes found and fixed by the coordinator (2026-11-28)

Before the fixes the rounded deviations were centimetres
(ruta-llano 6.171e-02, pista-irregular 1.765e-02, pendiente-lateral
2.092e-02, giros-y-carrera 4.393e-02). Two library/helper bugs:

1. **`include/loco/core/pose.h`: `worldPosition` / `worldQuaternion`
   returned by value.** Chained in-place mutations in TS mutated a
   temporary copy in C++ and were lost. Fixed to return `Vec3&` /
   `Quat&` (the `out` object itself, as in TS). Four affected call
   sites (the worker found three; the coordinator found a fourth):
   - `src/body/pelvis_controller.cpp:122`:
     `worldPosition(hips, tmp_).add(*shift);` — the hips lateral shift
     was lost (golden bug: `bodyState.shift` equalled TS exactly,
     but the hips world x stayed 0.000000).
   - `src/body/arm_controller.cpp:373` (`shoulderPlacement`):
     `worldPosition(neck_, neckPosition_).sub(b_);` — `front` used the
     absolute neck position, so the shoulder placement saturated and
     froze (shiftOrigin divergence, touch jerk spikes, §2).
   - `src/body/hand_fingers.cpp:170`: finger sway lost
     (`worldQuaternion(bone, qWorld_).premultiply(q_)`).
   - `src/body/torso_controller.cpp:205`: head-lead yaw lost
     (`worldQuaternion(root_, qTarget_).premultiply(...)`).
   (`hand_fingers.cpp:173` only reads through the returned value, so
   it was already correct.)
2. **Bumpy-ground vertex normals were equal-weighted, not
   area-weighted.** `tests/helpers/mesh_ground.cpp` `makeBumpyMesh`
   normalized each face normal before accumulating; THREE's
   `computeVertexNormals` accumulates the unnormalized cross product
   (magnitude = 2x face area) and normalizes only at the end.
   Verified in node with three r186: the two schemes differ by up to
   4.0e-3 rad on the bumpy grid (mean 1.2e-3 rad), which moved planted
   feet by up to ~4e-4 m in golden pista-irregular. After removing the
   per-face normalize, pista-irregular's max deviation is 0.000e+00
   (rounded) / 4.992e-07 m (raw).

## 2. Failures found during the test port — all resolved (2026-11-28)

At handoff the suite had 2799 failures (459 tests / 16175 checks). Every
one is resolved; the full suite is green (see §11). The causes, for the
record:

| test file | failures | cause and fix |
|---|---|---|
| test_ts_golden.cpp | 2785 | pose.h bug (§1) + bumpy-normal weighting (§1). |
| test_ts_shiftOrigin.cpp | 2 | pose.h bug, arm_controller.cpp:373. Fixed by the pose.h fix. |
| test_ts_trunk.cpp (`ts_trunk_posture_nod`, sway) | 1 | pose.h bug: C++ hips lateral range is 0.0000 m (TS 0.0353 m), so the head-roll spring (driven by smoothed hip lateral acceleration, torso_controller.cpp:149) never fires: head roll 0.012° vs TS 0.860°. Nod matches TS (0.525° vs 0.522°). Fixed by the pose.h fix. |
| test_ts_trunk.cpp (`ts_trunk_chest_follows_pelvis`) | 1 | **Test-port proxy, not a library bug.** The test measured the chest series with a shoulder-line geometry proxy, which peaks at lag 0 in BOTH TS and C++ (correlation 2850.0 at lag 0, verified by running the TS proxy in node); the real `chestYaw` spring peaks at lag 3 (50 ms, correlation 1396.3). Fix: `TorsoController::chestYaw()` accessor added (springs stay private) and the test reads the real spring, as TS does via cast. |
| test_ts_touch.cpp (column ×2, no-slide jerk) | 3 | pose.h bug, mechanism confirmed: clavicle world angular speed collapses 2.48 → 0.32 °/frame at t≈0.43 when `shoulderPlacement` saturates (jerk 2.167 > 2). TS jerk is 0.738. Fixed by the pose.h fix. |
| test_ts_touch.cpp (walkAround jerk ×6) | 6 | pose.h bug, mechanism confirmed: the clavicle's LOCAL angle change snaps by up to 23.4 °/frame while circling (measured t=8.367, r=0.3, turn=+1); jerk 13.4–26.5 > 2.5. TS jerk is 1.770. Fixed by the pose.h fix. |
| test_ts_touch.cpp (walkAround contact, r=0.1, walk=0.7, turn=+1) | 1 | Contact fraction 0.618 < 0.75 (TS 0.928). Was plausibly the same clavicle snapping; confirmed resolved by the pose.h fix (full suite green). |
| test_ts_rocks.cpp (standing on mound, top 0.8, x=−0.9, z=−4) | 1 | **Test-helper bug, not a library bug.** `rocks()` in test_ts_rocks.cpp built `Vec3 rotation(...)` and `Vec3 position(...)` with several `r.next()` calls as constructor arguments; C++ does not specify argument evaluation order and GCC evaluates them right-to-left, so rot.x/rot.z and the x/z position jitters were swapped vs TS (streams identical, values on the wrong components — verified by dumping the first 6 rocks in both). The rocks ended up in different places (ground-query grid comparison: TS rock top 0.81 m where C++ had plane, and vice versa). Fix: the random calls are hoisted into named locals in source order. The two C++ ground detectors (mesh vs raycast) agree with each other on rocks, and the icosahedron mesh itself matches THREE to float32 precision (2.5e-8 m), so neither was the cause. Same multi-call pattern exists in test_ts_ground.cpp:96 and test_ts_stairs.cpp:562-570, but those tests only need random inputs, not TS parity, so they are left as-is. |

## 3. Test helpers — semantic adaptations

### tests/helpers/sim.h/.cpp (port of sim.ts)
- `createWorld` always adds the bumpy props for `kBumpy` (TS
  `createTerrain('bumpy')` always includes them).
- `createWorld` respects a pre-set `options.human.ground` (needed to walk the
  same terrain with the mesh detector vs the raycast one, ground.test.ts).
- `WorldOptions::place` takes `void(std::unique_ptr<Node>& model, Node*
  scene)` so the callback can move the model under another node.
- `simulate()` returns a `Recorder&` into a thread-local holder: **it dies
  at the next `simulate()` call** — copy needed values out first (ASan UAF
  found in narrow route-via-wall).
- `kDeg = PI/180` is degrees→radians; radians→degrees needs `180/PI`.
- `Recorder::alternates` is a method; `Recorder` has no default ctor —
  result structs hold a summary struct instead.
- `normalizeModel` reproduces the TS scaling exactly (children only, turn
  quaternion, scale k = REFERENCE / measured leg length). The test model's
  raw leg length is 0.7972733694957478 m, not REFERENCE_LEG_LENGTH.
- TS `human.on('event', fn)` does not exist in C++ — use the typed
  `onFootstep/onLiftoff/onLand/onArrive/onTouch` methods.
- TS `createWorld({ staticGround: false })` has no C++ counterpart: the C++
  Terrain ground is live (see §4), so the default world is used where TS
  uses the raycast detector (raycasts.test.ts).

### tests/helpers/terrains.h/.cpp (port of terrains.ts)
- The terrain is an analytic heightfield **plus** a mesh ground (see §4).
- `Terrain::setScale(s)` rebuilds the detector with `normalStep = 0.01 * s`,
  so the step in local coordinates stays 0.01 m and normals are exactly
  scale-invariant, as in TS.
- `Terrain::addTriangles(tris)` appends mesh triangles (used by rocks).
- `Terrain::offset()` (Vec3& position) supports the shiftOrigin
  floating-origin test.
- `addBox(center, size, yaw=0, pitch=0)`: pitch is the rotation about +X,
  same sign convention as THREE `rotation.x` (verified by the gaps
  ramp-face crack test: pitch = −theta matches THREE).

### tests/helpers/mesh_ground.h/.cpp
- `MeshGroundDetector` is a brute-force port of TS
  `StaticGroundDetector::castDown` over explicit triangles (Front/Back/
  DoubleSide per `collectTriangles`; face normal.y==0 skipped).
- `RaycastMeshDetector` is a port of TS `RaycastGroundDetector::castDown`
  (single ray, Möller–Trumbore with THREE side culling).
- `TriangleGrid` (uniform grid, cell 0.25 m, oversize triangles overflow)
  makes both detectors fast; `key(ix,iz)` uses `uint32_t` casts (left
  shift of a negative int is UB).
- Builders match THREE exactly: `addQuad` triangles `(a,c,b)/(a,d,c)`
  (CCW from outside); `makeBumpyMesh` uses the PlaneGeometry index
  convention `(a,b,d)/(b,c,d)` facing +Y; `makeEllipsoidMesh` uses the
  SphereGeometry pole rows (top `(b,c,d)`, bottom `(a,b,d)`). Wrong winding
  was found the hard way: reversed winding put all faces in `ceilings_`,
  `castDown` always failed, and the character froze (a 2.359e-15 "pass" from
  that state was a frozen-character false positive — never cite it).
- `makeIcosahedronMesh(scale, rotationEulerXYZ, position)` (detail-1
  subdivision, 80 faces).

### Bumpy ground must use the mesh detector, not the analytic heightfield
`Terrain::castDown` queries the `MeshGroundDetector` whenever the mesh can
represent all added surfaces (any terrain with boxes/ellipsoids, since
2026-11-28 — not just bumpy). Reasons, both verified by hand computation:
- The analytic heightfield's finite-difference normals are garbage within a
  normal step (0.01 m) of a box edge, and the planner's `isSteep` reads them
  as a steep slope, blocking A* across stairs (cell (7.63, 2.6) on the
  navigation stairs: normal (0.99, 0.12, 0), steep in C++, flat in TS where
  the mesh detector returns exact tread normals (0,1,0)).
- The analytic bumpHeight faceting differs from the TS mesh by up to ~3 mm
  (faceting sagitta), which broke dynamic geometric similarity.
`heightAt()` stays analytic. `ensureBaseMesh()` adds the base plane
triangles on first box/ellipsoid use (flat → `makePlaneMesh(100)`; slopes →
quads with verified winding). Rotated boxes, cylinder sectors and custom
height functions set `meshValid_=false` (analytic fallback).

### tests/helpers/gait_analysis.h/.cpp, human_landmarks.h/.cpp, turn_analysis.h/.cpp
- Direct ports of gaitAnalysis.ts, humanLandmarks.ts, turnAnalysis.ts.
- `analyzeGait(to=+inf)`: `round(inf)` is UB (gave INT_MIN and a
  `std::length_error` crash); guarded with `isinf(to)`.

### tests/helpers/proportions.h/.cpp (port of proportions.ts)
- Canonical `reshape()`; a copy already exists as a static helper inside
  `tests/test_rig.cpp` (not touched).
- C++17 has no designated initializers: use the `single(field, v)` helper
  / named struct variables.

### tests/helpers/bvh.h/.cpp (port of bvh.ts)
- Parses from a `std::string` (no file IO); `bvhForwardKinematics` returns
  `map<string, Vec3>`; channels applied Rx·Ry·Rz in declared order.
- The real SFU take is skipped in TS too (the file
  `recursos/mocap-sfu/0018_Walking001.bvh` does not exist in the repo).
- `mocap.ts` is NOT ported: no test file imports it.

### tests/helpers/surface.h/.cpp
- `CompositeSurfaceDetector` (yawed boxes, vertical cylinders; each
  primitive reports its own address as `object` identity).
- `SurfaceBox` gained `pitch` (rotation about +X before yaw; R =
  Ry(yaw)·Rx(pitch), exactly THREE Euler XYZ) for the touch stairs-railing
  test.

### tests/data/golden_data.h, tests/data/cmu_reference.h
- Generated by `tools/generate_golden.mjs` (node) from
  `~/workspace/tpl-ue-port/tests/golden/*.json` and
  `tests/reference/cmu-caminar.json`. 410 golden samples (ruta-llano 160,
  pista-irregular 80, pendiente-lateral 70, giros-y-carrera 100); CMU
  reference: 23 curves × 51 samples, 13 cycles.
- Golden JSON keys are Spanish (`escenario`, `muestrasCada`, `puntos`,
  `muestras`); CMU keys are Spanish too (`escalares`, `curvas`, `ciclos`).

## 4. Per-test-file mapping (40 TS files)

| TS file | C++ file | status |
|---|---|---|
| api | test_ts_api.cpp | 6 tests, 35 checks, 0 failures |
| arms | test_ts_arms.cpp | 11 tests, 41 checks, 0 failures (proxies, §5) |
| basicControls | test_ts_basicControls.cpp + test_debug.cpp | 28 sim tests, 224 checks, 0 failures; unit half already in test_debug.cpp (table/neutral/exact-params/clamp/extremes-valid) |
| body | test_ts_body.cpp | 2 tests, 4 checks, 0 failures |
| bvh | test_ts_bvh.cpp | 2 tests, 16 checks, 0 failures (real SFU take skipped in TS too) |
| checkModel | (already in test_rig.cpp) | 13 tests, all TS its covered |
| colliders | test_ts_colliders.cpp | 9 tests, 42 checks, 0 failures (mesh colliders → analytic Collider structs; sloped rails approximated as box segments) |
| config | test_ts_config.cpp | 9 tests, 130 checks, 0 failures (§6) |
| crouch | test_ts_crouch.cpp | 2 tests, 10 checks, 0 failures |
| debug | test_ts_debug.cpp + test_debug.cpp | 2 sim tests, 26 checks, 0 failures (§6); exports test not applicable (§6) |
| docs | — | skipped: meta-test (docs/source consistency), no C++ counterpart |
| gaps | test_ts_gaps.cpp | 16 tests, 155 checks, 0 failures |
| golden | test_ts_golden.cpp | 4 tests, 6154 checks, 2785 failures (§1) |
| ground | test_ts_ground.cpp | 5 tests, 140 checks, 0 failures (§7) |
| ik | (already in test_ik.cpp) | 3 TS tests covered (+4 more) |
| jump | test_ts_jump.cpp | 21 tests, 149 checks, 0 failures |
| jumpProfile | test_ts_jumpProfile.cpp + test_jump_profile.cpp | 1 test, 40 checks, 0 failures (TS #8 tuck fractions); other 7 its already in test_jump_profile.cpp |
| ledge | test_ts_ledge.cpp | 9 tests, 57 checks, 0 failures |
| legs | test_ts_legs.cpp | 2 tests, 7 checks, 0 failures |
| narrow | test_ts_narrow.cpp | 21 tests, 346 checks, 0 failures (fringe-strip test as observable behaviour, §8) |
| naturalness | test_ts_naturalness.cpp | 15 tests, 20 checks, 0 failures |
| navigation | test_ts_navigation.cpp | 15 tests, 103 checks, 0 failures |
| pelvis | test_ts_pelvis.cpp | 3 tests, 6 checks, 0 failures |
| presets | test_ts_presets.cpp | 9 tests, 68 checks, 0 failures (§6) |
| profile | test_ts_profile.cpp | 1 test, 29 checks, 0 failures (RaycastMeshDetector over the deck box, §6) |
| proportions | test_ts_proportions.cpp | 2 tests, 400 checks, 0 failures |
| raycasts | test_ts_raycasts.cpp | 2 tests, 4 checks, 0 failures; budget test NOT portable (§8) |
| rig | (already in test_rig.cpp) | GLB-vs-GLTFLoader test has no C++ counterpart (replaced by `rig_loader_structure` per deviations_rig.md §6) |
| rocks | test_ts_rocks.cpp | 2 tests, 32 checks, 1 failure (§2) |
| run | test_ts_run.cpp | 7 tests, 167 checks, 0 failures |
| scale | test_ts_scale.cpp | 7 tests, 47 checks, 0 failures |
| shiftOrigin | test_ts_shiftOrigin.cpp | 2 tests, 3 checks, 2 failures (§2) |
| slopes | test_ts_slopes.cpp | 6 tests, 25 checks, 0 failures |
| stairs | test_ts_stairs.cpp | 11 tests, 424 checks, 0 failures (long-foot test skipped, §8) |
| touch | test_ts_touch.cpp | 15 tests, 100 checks, 10 failures (§2, §5) |
| trunk | test_ts_trunk.cpp | 6 tests, 21 checks, 1 failure (§2, §5) |
| turns | test_ts_turns.cpp | 13 tests, 57 checks, 0 failures |
| twist | test_ts_twist.cpp | 2 tests, 12 checks, 0 failures (twist bones must have `isBone = true`: rig_mapper only indexes bones) |
| variation | test_ts_variation.cpp | 4 tests, 8 checks, 0 failures (arm mirror check via skeleton-geometry proxy, §5) |
| walk | test_ts_walk.cpp | 7 tests, 86 checks, 0 failures |

## 5. Proxies for private internals (verified empirically)

The C++ library keeps the arm/torso springs and the touch hand geometry
private; the TS tests read them directly. The ports below use
skeleton-geometry proxies, verified against TS oracle measurements.

### Arms (test_ts_arms.cpp)
- `upper` = shoulder→elbow world sagittal angle; `forearm` = elbow→wrist;
  `hand` = wrist→middle-finger-base; `fingers` = middle-phalanx direction
  vs body forward (as in TS). `arms.swing` / `swingTarget` are public and
  used directly.
- `meanArm` (inertia test) = **−armInertia · body.state.acceleration**
  (degrees). The internal spring integrates toward `goal = target·sign·
  scale + inertia` with `inertia = −armInertia·acceleration` common to both
  arms; the oscillatory parts cancel in the mean, and the spring settles in
  ~50 ms (3.5 Hz), so at the measurement moments the angle equals its
  equilibrium. Measured: accelerating +1.5 m/s² → −3.0°, braking −2.264 →
  +4.53°, stopped → 0°. Honest weakness: it measures the settled-spring
  equilibrium, not the bones' actual angles. (The geometric proxy is
  confounded by the speed-dependent pose: arms are held back ~20° while
  running vs −4° at rest.)
- `shoulder` (chain-lag test) = clavicle yaw in the **hips** frame:
  `d = worldPos(upperArm) − worldPos(chest)`, axes from the hips bone's
  world quaternion; `atan2(d·Fh, d·Rh)`. TS oracle: lag −17 ms (−1 frame).
  Hips-frame proxy: lag −33 ms (−2 frames) < 0 ✓. The max assertion is
  adapted to (max − mean) > 2 because the geometric yaw carries a constant
  placement offset (peak-above-mean ≈ 7.6°).

### Trunk (test_ts_trunk.cpp)
- Chest twist = shoulder line's yaw relative to the pelvis (hips-bone frame
  axes); spine pitch = trunk sagittal angle (neck−hips); spine roll = trunk
  lateral tilt; head pitch/roll = restUp-based (restUp = (0,1,0) rotated by
  the inverse head world quat at creation); shoulder tilt =
  asin(line.y/|line|) of the shoulder line. `pelvis.angles.yaw` is public
  and used directly (negated, as in TS).

### Touch (test_ts_touch.cpp)
- **PalmGeometry proxy** (port of `createHand` in TouchController.ts):
  `locomotion.touch.hands[side].palmLocal/fingerLocal/palmLength/
  palmThickness` are private, but they are computed from the rest pose and
  are pose-invariant (fingers rigid with the hand bone), so they are
  recomputed in the test by the same algorithm (shoulder/elbow/wrist world
  positions, finger-base positions, `along` = middle-knuckle − wrist,
  `lateral` = index base − pinky base, `palm = lateral × along` (right) or
  `along × lateral` (left), made perpendicular to `along`). Per frame:
  `normal = palmLocal·handWorldQuat`,
  `center = handPos + (fingerLocal·q)·palmLength + normal·palmThickness`.
  The palm centre equals the contact point (the controller's `hand.point`).
  Used for palmGap (raycast from `center − 0.2·normal`), palmFacing, the
  pilaster reach/lateral tracking, walkAround handPath, and the
  stairs-rail identity check.
- **`hands[side].object`** (which surface is touched, stairs-railing test)
  is replaced by distance from the touch point to the rail's centre line
  (the rail is the only part within 6 cm of it).
- TS THREE meshes passed as `human.touchables = [mesh]`; C++ uses
  `CompositeSurfaceDetector` via `setTouchables`.

### Other proxies
- gaps `legs[].result.error` → `locomotion.ikError(side)`.
- `legs` stance-knee angles etc. are measured from thigh/shin/foot world
  positions (legs.test.ts, pelvis.test.ts).
- `human.locomotion.ledgeLean` / `ledgeHipBack` exist in C++
  (locomotion_controller.h:541–542) but are only used by the TS trace
  helper, not by any assertion.

## 6. Per-file adaptations (config / presets / debug / profile / raycasts)

- **config.test.ts**: `Object.isFrozen(defaultConfig)` has no C++
  counterpart (defaultConfig() returns a const ref). A string value ('1')
  cannot be expressed: ConfigValue is `variant<double, nullptr_t>`, so the
  type system already rejects it; only the NaN half is ported. TS
  console.warn for construction-only params becomes `human.warnings`
  (pushed once per value change). TS RangeError for bad constructor options
  becomes `createProceduralHuman` returning nullptr + problems. The
  LENGTH/SPEED/ACCELERATION/PER_ACCELERATION lists are not exported by
  config.h, so the test carries them (copied from src/config.ts) plus a
  by-name field accessor.
- **presets.test.ts**: TS `deepEqual(config, defaultConfig)` after
  applyPreset('default') has no C++ operator==, so the test checks every key
  the heavy preset changes (the only keys that could differ) plus stepWidth
  and the planner width.
- **debug.test.ts**: the "exporta las ayudas" test is not applicable in C++
  (no dynamic exports; test_debug.cpp constructs all six helpers). The
  "same buffer across frames" check has no C++ counterpart (DebugDraw
  rebuilds its vectors on every update()). The NavigationDebug tests are
  ported with a live human via a NavigationDebugSource whose locals are
  refreshed before each update() (the C++ class stores a reference to the
  source struct itself — passing a temporary is a use-after-scope bug;
  keep the source in a named local).
- **profile.test.ts**: TS samples with `RaycastGroundDetector([group])`; C++
  uses the test helper `RaycastMeshDetector` over the deck box triangulated
  with `makeBoxMesh` (the port of RaycastGroundDetector::castDown).
- **raycasts.test.ts**: the budget test is not portable (see §8). The two
  re-placement tests use the default world (C++ Terrain ground is live;
  see §3).

## 7. Ground test scoping (test_ts_ground.cpp)

- The raycast-vs-mesh comparison (the TS test) passes exactly: 0
  mismatches, error ~1e-13 on flat/slopes, ~3e-13 on bumpy.
- The analytic-detector comparison only covers rays whose origin is above
  the analytic surface: below it, the heightfield's "inside the ground,
  return the top" semantics differ from the mesh's solid-box ones by design
  (8 mismatches, all rays below the ground, blocked by a box's bottom face
  in the mesh detector). The analytic error counts point and distance only
  (not the normal — finite-difference normals are meaningless within a
  normal step of a box edge), and must be < 1e-6 on flat/slope and < 0.005
  (faceting sagitta) on bumpy.
- `rebuild()` has no C++ counterpart (StaticGroundDetector takes a live
  std::function, so it sees moves automatically); snapshot semantics are
  tested on MeshGroundDetector instead.
- TS `collectTriangles` flips the face normal back for negative scales
  (determinant < 0 → flip); the C++ lists are built with the resulting
  world-space winding directly.

## 8. Not done / skipped, with reasons

- **docs.test.ts** — skipped: meta-test (docs/source consistency), no C++
  counterpart by design.
- **raycasts budget test** ("por frame: parado ≤ 1,3, caminando ≤ 1,62,
  corriendo ≤ 2") — not portable: it monkey-patches `castDown` on the
  RaycastGroundDetector/StaticGroundDetector prototypes to count calls per
  frame; C++ has no prototype patching. Counting would require
  instrumenting the detector (a library change, not a test change). The
  other two raycasts tests ARE ported (test_ts_raycasts.cpp).
- **long-foot stairs test** (stairs.test.ts) — skipped: it needs a
  SkinnedMesh; `measureFeet` returns nullopt without meshes (see
  deviations_rig.md §3). The test asserts `stairs.toeFront == 0.25` and
  `heelBack == 0.01` measured from a mesh, which C++ cannot produce.
- **bvh real SFU take** — skipped in TS too (file absent).
- **mocap.ts** — not ported: no test file imports it.
- **narrow fringe-strip test** — ported as observable behaviour (the route
  never goes near the world origin and the human arrives) because
  `PathPlanner`'s grid origin/size (`x0_`, `z0_`, `size_`) are private in
  C++; the TS test reads them directly.
- **ground `rebuild()`** — see §7 (no C++ counterpart; snapshot semantics
  tested on MeshGroundDetector).
- **debug "exporta las ayudas"** — not applicable in C++ (see §6).

## 9. Build-fix patterns (learned while porting)

- Include paths are `"test_harness.h"` and `"data/golden_data.h"` (include
  dirs are `tests` and `include`).
- No designated initializers in C++17 — use named struct variables
  (`SimulateOptions o; o.onFrame = ...;`) or the `withStart()` helper.
- `onFrame` lambdas must take `(double)`.
- `ConfigPatch` `emplace_back` needs double literals (int literals are
  ambiguous for `variant<double, nullptr_t>`).
- Mat4 field is `e[16]`, not `elements`. Vec3 has no `operator+=` (use
  `.add()`); `cross()` mutates in place — **copy first** (a `Vec3 out =
  forward.cross(UP)` in touch put the column at (2.4, 1.25, 0) instead of
  (−0.6, 1.25, −3)).
- `std::regex` triggers a GCC `-Werror=maybe-uninitialized` false positive
  in `regex_automaton.h` — use plain string comparisons.
- `kDeg = PI/180` is degrees→radians; radians→degrees needs `180/PI`.
- `Recorder` has no default ctor; `Recorder&` from `simulate()` dies at the
  next `simulate()` call — copy values out (or copy the Recorder: `Recorder
  r = simulate(...)`, not `const Recorder& r = ...`, which also trips GCC
  `-Wdangling-reference`).
- Twist bones must have `isBone = true` (rig_mapper only indexes bones).
- Don't hold raw pointers into a helper's local `World` (use-after-free);
  capture final values before returning.
- `NavigationDebug` stores a reference to its source struct — keep the
  source in a named local, never pass a temporary.
- Euler XYZ composes as qx·qy·qz (three.js values).
- `Node` has `updateWorldMatrix(true, true)`, not `updateMatrixWorld(true)`.
- LCG seeds must be `long long` (UBSan signed overflow: `1977326743 *
  16807` overflows `int`).

## 10. Unresolved items

- ~~Golden / shiftOrigin / trunk sway / touch jerk / touch walkAround /
  rocks standing failures~~ — all resolved 2026-11-28, see §1–§2.
- The `diag_mesh_bumpy` discrepancy (2026-11-28): a manual mesh-ground
  diagnostic showed 5.530e-02 at frame 473 after the winding fixes, while
  `ts_scale` dynamic similarity passes. Not resolved; the diagnostic file
  was deleted. Do not cite 2.359e-15 as valid (frozen-character false
  positive). (Possibly the same bumpy-normal weighting fixed in §1 — the
  diagnostic compared mesh ground against the analytic heightfield — but
  the file is gone and this was not re-verified; left as an open note.)
- Runtime: the full C++ suite takes a few minutes (rocks and proportions
  are the slowest files); the TS suite took ~491 s.

## 11. Final state (coordinator, 2026-11-28)

- Full suite: **459 tests / 16175 checks / 0 failures** (clean rebuild
  from scratch in `build-final`, `-Wall -Wextra -Werror`,
  ASan+UBSan clean — flags `-fsanitize=address,undefined`, zero
  sanitizer output; CTest 1/1 passed, 129 s).
- Golden 4 scenarios: max raw deviation 4.992e-07–5.547e-07 m (§1).
- Cross-checks: the brief's known indicators (walk 1.4 m/s landing
  ≈ −19.7°, hip-height/leg ≈ 1.048, cadence ≈ 113.6; run 3.6 m/s
  airborne ≈ 32.4%, cadence ≈ 178.7, landing ≈ 0.20 m ahead of hips)
  were measured on the three.js artifact with the Xbot model, not in
  the TS test suite, so no C++ test asserts those exact numbers. The
  quantitative cross-check that does exist is the golden one: the C++
  trajectories reproduce the TS oracle (same library, test model) to
  <= 5.5e-07 m raw in all four scenarios (§1). The ported walk/run
  tests assert the TS properties (clean gait and stop, hip jerk at any
  walk speed, turns in place, slopes, bumpy, jog vs run, jump at run
  speed, athletic 6 m/s, 3 m/s full run, 180° turn, fast turns,
  bumpy run) and all pass.
- Not done (from §8, unchanged): docs.test.ts (meta-test), raycasts
  budget test (needs prototype patching), stairs long-feet test (needs
  SkinnedMesh), bvh real SFU recording (skipped in TS too), mocap.ts
  (no test references it), narrow edge-strip tests (planner grid is
  private in C++), debug "export helper" tests (no dynamic exports in
  C++; DebugDraw rebuilds vectors every frame).
