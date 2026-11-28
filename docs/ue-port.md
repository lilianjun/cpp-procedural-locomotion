# UE port notes — from this C++ port to Unreal Engine 5.8

This file is the handover for dropping the C++ sources in
`~/workspace/cpp-procedural-locomotion` into a UE project as source
files. It does not repeat the full plan — see
`~/workspace/goals/procedural-walking-animation/files/UE-port-plan.md`
for the analysis of the TS original — it says what to swap, in what
order, and what to re-verify.

The library is pure math: vectors/quaternions + ground raycasts + bone
rotations. It has no renderer dependency, no three.js animation-system
dependency, no external dependencies, no exceptions, no threads. The
C++17 sources compile as-is inside a UE module (UE C++ accepts
`std::vector` / `std::array` / `std::function` / `std::optional`).

## Recommended route (from the UE port plan)

**C++ custom AnimNode carrying the core algorithm, not a pure Control
Rig graph.** `LocomotionController` is ~3,800 lines of stateful
sequential logic (phase advance, landing prediction, double-support
weights, stair decisions); a node graph is the wrong shape for it. A
C++ class translates 1:1 from the TS/C++ classes, is unit-testable and
reusable. AnimBP only wires: an `AnimInstance` feeds speed/heading
into the AnimNode every frame; the AnimNode writes bone local
rotations directly, no Control Rig needed for that last mile. (UE's own
`FAnimationRuntime::SolveTwoBoneIK` / Control Rig Two Bone IK can
replace `TwoBoneIK`/`LegIK` if wanted, but they do not have to be —
the ported IK is verified against the TS tests.)

## The three swap points (designed in from the start)

Everything else is algorithm and ports unchanged. Only these three
touch the outside world:

### 1. Math: `include/loco/math.h` → `FVector` / `FQuat`

- `Vec3` → `FVector` (double precision: `FVector` is double in UE 5;
  if the project uses float `FVector3f`, keep the locomotion math in
  double and convert at the boundary — the golden tests hold the
  trajectory to ~5.5e-07 m in double, and float would eat that).
- `Quat` → `FQuat`; `Mat4` → `FMatrix` / `FTransform`.
- **Quaternion multiplication order — re-nail it, do not assume.**
  This repo nails the THREE convention in `include/loco/math.h` and
  pins it with a test (`tests/test_math.cpp`, the quaternion-order
  test): `a.multiply(b)` == `a * b` means *apply b first, then a*
  (Hamilton product). UE's `FQuat` multiplication order is the
  opposite convention. Before swapping the math layer, port that
  single test to `FQuat` first and flip the wrapper (or the call
  sites, whichever is smaller) until it passes. Every rotation in the
  library flows through this convention, so getting it wrong mirrors
  every turn. The same applies to `Quat::setFromAxisAngle`,
  `slerp`, `premultiply` vs `multiply` (in this codebase
  `premultiply(q)` is `this = q * this`, `multiply(q)` is
  `this = this * q`, THREE-style).
- `Mat4::decompose` / `setFromMatrixPosition` / `applyAxisAngle` have
  direct `FMatrix` / `FQuat` equivalents; keep the same method names
  on the wrapper so the rest of the code does not change.

### 2. Ground query: `GroundDetector` → UE raycast

- `include/loco/terrain/ground_detector.h` is the only interface:
  `castDown(origin, maxDistance, out)` → point + up normal +
  distance. Implement it with a UE raycast (`LineTraceSingleByChannel`
  against WorldStatic, or the character's own ground detection).
  Keep the inside-ground semantics documented in the header
  (`INSIDE_SEARCH`, `INSIDE_TOLERANCE`): a probe starting inside a
  block must return the top above it, or stairs/ledges read as walls.
- The library casts a handful of rays per frame (foot placement
  probes plus planner probes); that rate is fine for a single
  character.
- `SurfaceDetector` (`surface_detector.h`) is the same idea for touch
  targets (walls, columns): a raycast that also returns which object
  was hit.
- The test helpers (`tests/helpers/mesh_ground.*`, `terrains.*`) are
  test-only stand-ins for this interface and do **not** go into the UE
  project.

### 3. Skeleton access: `Node` / `HumanRig` → `USkeletalMeshComponent`

- `include/loco/rig/node.h` (`Node`) is the minimal `Object3D`: local
  position/quaternion/scale, parent/children, world matrices. Replace
  with the skeletal mesh component: read bone world transforms
  (`GetBoneQuaternion` / `GetSocketTransform` or the equivalent for
  the UE version), write local rotations.
- `HumanRig` (`rig/human_rig.h`) is the named-bone map. Build it once
  from the UE skeleton: the mixamo mapping (`rig/presets/mixamo.ts` →
  `rig/mixamo.*`) names the bones (`mixamorig:Hips`, …). Bone names
  are sanitized the same way (`mixamorig:Hips` → `mixamorigHips`).
- The controllers only ever (a) read bone world positions, (b) write
  bone **local** rotations, (c) read the root world position. That is
  the whole interface — see `core/pose.h` (`worldPosition`,
  `worldQuaternion`, `setWorldQuaternionNode`,
  `setWorldPositionNode`).
- Bone scale: the library normalizes the model to
  `REFERENCE_LEG_LENGTH` (0.8789660528788095 m, the reference
  character) via `ProceduralHumanConfig` / `scaleConfig`; in UE do the
  same once at setup (or set `bodyScale` per character) instead of
  scaling the mesh.

## What goes in, file by file

| C++ in this repo | UE destination |
|---|---|
| `include/loco/**`, `src/**` (except `src/debug/*`, `src/i18n.cpp`, `src/tuning/*`) | The UE module, as-is, behind the three swap points above |
| `src/locomotion/locomotion_controller.cpp` (~3,800 lines) | The AnimNode's core (one class, keep the file whole) |
| `src/navigation/*`, `src/procedural_human.cpp` | `ProceduralHuman` wrapper (moveTo / followPath / events) or the character's movement component |
| `src/debug/*` | UE debug drawing: the `DebugDraw` structs (lines/points/arrows/rings) map 1:1 to `DrawDebugLine` / `DrawDebugSphere` / `DrawDebugDirectionalArrow`; the classes already output data, not rendering |
| `src/tuning/basic_controls.*` | Editor detail-panel data (13 controls → config patch); no UI code to port |
| `src/i18n.*` | Editor-facing strings only; runtime code does not need it |
| `tests/**`, `tools/**` | Do not ship; keep as the regression suite on the C++ side (see below) |

## Config (156 parameters)

`ProceduralHumanConfig` (`config.h`, `locomotion_config.h`) is a flat
struct with defaults, plus `validateConfig` / `scaleConfig` /
`applyPatch`. In UE expose it as a `USTRUCT` with `UPROPERTY`
(editable per character) or a DataAsset; the four presets
(`presets.h`: tired / sneaky / athletic / heavy) are data, not code.
`setConfig` / `applyPreset` return `bool` + problems instead of
throwing — keep that (UE has no exceptions across the boundary either).

## Verification in UE (what to re-run)

- The golden trajectories are the acceptance test: the C++ suite
  (`tests/test_ts_golden.cpp`) reproduces the TS oracle to
  <= 5.5e-07 m raw in all four scenarios. When the math layer is
  swapped to `FVector`/`FQuat`, re-run the equivalent check in UE
  (drive the same four scripts, sample root/hips/feet/head every
  0.1 s, compare against `tests/data/golden_data.h`): any swap-point
  mistake shows up immediately, with the scenario, instant and point
  that changed.
- Keep the C++ test suite running on the side: it is the regression
  net for the algorithm itself (459 tests / 16175 checks). Only the
  three swap points differ in UE; if a UE behavior diverges, the
  first suspect is a swap point, not the algorithm.
- Known non-issues: the library never touches the renderer, the
  animation blueprint graph, or the physics engine; it runs on the
  game thread once per frame (plus its internal 1/30 s substeps,
  which the AnimNode should preserve).

## Things that were already adapted for C++ (do not re-adapt)

- No exceptions anywhere: TS throws became `bool` + `problems`
  vectors (config, rig mapping, `createProceduralHuman`).
- `BodyController::dirAt` returns `Vec3&` (the `out` object itself),
  matching TS — if the math wrapper returns by value, `predict()`'s
  end velocity silently becomes unit length and the character steps
  in place forever (found and fixed during integration, see
  `docs/deviations_locomotion.md` §6).
- `worldPosition` / `worldQuaternion` return references for the same
  reason (`docs/deviations_tests.md` §1).
- TS string-union types are `enum class`; `Record<Side, T>` is
  `std::array<T, 2>`; optional `dt` parameters use NaN sentinels.
- `NavigationDebug` / `LocomotionDebug` read projection structs
  (`LocomotionDebugSource` / `NavigationDebugSource`), not the
  controllers directly — wire those one-liners when connecting debug
  drawing.
- The full per-module deviation list lives in `docs/deviations_*.md`;
  read the one for the module being touched before changing it.
