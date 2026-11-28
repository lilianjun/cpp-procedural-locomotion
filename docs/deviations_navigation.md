# Deviations — navigation (`loco/navigation/*`, `loco/procedural_human.h/.cpp`)

Port of `src/navigation/MoveToController.ts`, `src/navigation/PathPlanner.ts`
and `src/ProceduralHuman.ts` (three-procedural-locomotion v0.11.1). No
algorithmic deviations; the notes below are representation choices forced by
C++, plus the "faithful but suspicious" behaviours kept as-is.

## Representation (C++-forced)

1. **No exceptions anywhere**: TS throws `ConfigError` / `RigMappingError` /
   `RangeError` from the `ProceduralHuman` constructor. Here construction is
   split: a private constructor takes a validated `Prepared` bundle, and the
   exported factory `createProceduralHuman(options, problems)` (mirroring the
   TS export of the same name, plus the static `ProceduralHuman::create`)
   returns `std::unique_ptr<ProceduralHuman>` or `nullptr` with the problems
   filled in. Unknown preset, bad `speedScale`, non-positive
   `maxTimeStep` / `maxFrameTime` / `bodyScale`, missing `model` / `ground`,
   invalid config patch and rig-mapping failure all take the nullptr path.
   `setConfig` / `applyPreset` return `bool` + `problems` (invalid input
   applies nothing, as in TS).
2. **No meshes in this port**: TS accepts `ground: GroundDetector |
   Object3D[]`, `touchables?: SurfaceDetector | Object3D[]` and `colliders?:
   Collider[]` (THREE meshes for boxes). There is no `RaycastGroundDetector`
   / `RaycastSurfaceDetector` in C++ (nothing to raycast against), so the
   options take `GroundDetector*` / `SurfaceDetector*` /
   `const std::vector<Collider>*` only (analytic boxes/cylinders, see
   `loco/terrain/colliders.h`). The mesh forms are dropped, not emulated.
3. **Accessors → methods**: TS property accessors become methods, as in the
   rest of this port: `targetSpeed()` / `setTargetSpeed`,
   `targetHeading()` / `setTargetHeading`, `targetCrouch()` /
   `setTargetCrouch`, `speed()`, `velocity()`, `colliders()` /
   `setColliders`, `touchables()` / `setTouchables`, `autoTouch()` /
   `setAutoTouch`, `touchSlide()` / `setTouchSlide`. `MoveToController`'s
   fields stay public fields (`target`, `active`, `run`, `path`,
   `pathIndex`, `narrow`, `arrival`), as in TS. `ProceduralHuman::config` /
   `effectiveConfig` are `const` references bound to the owned
   `mutableConfig_` / `scaledConfig_` (TS same-object semantics: `setConfig`
   mutates in place, and `LocomotionController::config` keeps referring to
   the scaled object, so the reference stays valid across `setConfig`).
4. **Events**: TS has one `on(event, listener)` / `off(event, listener)`.
   A `std::function` has no identity to remove by, so each event has its own
   typed subscription (`onFootstep` / `onLiftoff` / `onLand` / `onArrive` /
   `onTouch`), each returning an unsubscribe function; there is no
   `off(event, listener)`. Event payloads are plain structs
   (`FootstepEvent`, `LiftoffEvent`, `LandEvent`, `ArriveEvent`,
   `TouchEvent`).
5. **`MoveToConfig` partial merge**: TS takes `Partial<MoveToConfig>` and
   merges it over the defaults. C++ takes a whole `MoveToConfig` (its member
   initializers are the defaults, so `MoveToConfig()` is the default);
   `pickMoveToConfig` builds the whole struct from the scaled config.
   `ProceduralHuman::setConfig` assigns `navigation.config` wholesale,
   which is identical because `MoveToConfig` has exactly the four fields TS
   assigns with `Object.assign`.
6. **`ProceduralHumanOptions`**: `bodyScale?: number | 'auto'` is
   `std::optional<double>` (nullopt = 'auto'); `speedScale?: 'auto' |
   'off'` is a `std::string`, validated in the factory. `preset` is a
   `std::string` (empty = no style); `applyPreset` also accepts
   `"default"`. `moveTo` / `followPath` options are small structs
   (`MoveToOptions{run, avoid}`, `FollowPathOptions{run}`).
7. **Callbacks in `PathPlanner`**: TS takes `() => LocomotionConfig`,
   `() => number`, `() => Colliders | null`, `() => number`. C++ takes
   `std::function<const LocomotionConfig&()>`,
   `std::function<double()>`, `std::function<Colliders*()>`,
   `std::function<double()>` (defaults: null colliders, height 0).
   `ProceduralHuman` binds them to its `locomotion` with `[this]` lambdas.
8. **Cell storage**: TS `Map<number, Cell>` is `std::map<int64_t, Cell>`
   (not `unordered_map`): the code holds `Cell&` references across
   `cell()` calls that insert new cells, and `unordered_map` rehashing
   would invalidate them; `std::map` references stay stable, as TS `Map`
   references do. Cell keys are `int64_t`: `(i + 32768) * 65536 + (j +
   32768)` reaches 2^32 − 1, past `int32`.
9. **`gaps` sentinel**: TS leaves holes `undefined` in `Cell.gaps` to mean
   "not computed yet" (a computed 0 means "no gap"). C++ resizes with
   `−1` for "not computed yet"; `gapLink` returns the stored value once it
   is ≥ 0. Same observable behaviour.
10. **`std::vector<bool>` for `narrow`**: TS `boolean[]` with `splice`.
    C++ uses `std::vector<bool>` with `insert`; `narrow[k] ?? false`
    (short `narrow` array in `setTarget`) is guarded with an index check,
    and `narrow[k + 1]` past the end in `centerNarrow` reads `false`.
11. **`aim !== target`**: TS compares object identity in `MoveToController`
    (`onRoute = aim !== this.target`). C++ compares addresses
    (`&aim != &target`); `aimPoint()` returns `Vec3&` (`aim_` or `target`)
    so the comparison is meaningful.
12. **Optional parameters**: TS `arrival?: Vector3` is `const Vec3*
    arrival = nullptr`; TS `face(dt = 0)` / `update(dt = 0)` keep the `= 0`
    default. `Math.sign(bearing) || 1` is an explicit zero check.
13. **`update` step guard**: TS computes `steps = ceil(total /
    maxTimeStep − 1e-9)`; for a denormal `dt` that is 0, and `step =
    total / 0` is `Infinity` (the loop then never runs). C++ forces
    `steps >= 1`. Only reachable for a positive-but-denormal `dt`.
14. **`velocity()` returns by value**: TS returns the owned member vector
    (`velocityOut`, "copy it to keep it"). C++ returns a `Vec3` by value;
    there is no `velocityOut` member.
15. **`applyPreset` validates the overrides only**: TS validates the merged
    `{...defaultConfig, ...preset, ...overrides}` object; the preset
    patches are constants already known valid, so only the variable part
    (`overrides`) is validated here. The resulting configuration is still
    built from defaults + preset + overrides, in that order.
16. **`setConfig` construction-only warning**: TS `console.warn`s when a
    construction-only parameter is ignored. C++ appends the message to the
    public `warnings` vector instead (there is no console). The only such
    parameter is `kneePoleDistance`, as in `kConstructionOnlyParams`.
17. **Local helpers**: `clamp01` / `smoothstep` in `MoveToController.ts`
    are the `loco::clamp01` / `loco::smoothstep` from `loco/math.h`
    (identical formulae). `Math.SQRT2` in `NEIGHBORS` is the literal
    `1.4142135623730951`. `exit` (a local in `departNarrow`) is renamed
    `exitCell` (it shadows the stdlib function); the shadowed `back` loop
    variable in `approachNarrow` is renamed `backStep`.

## Faithful but suspicious (kept as-is, do not "fix")

18. **`plan()` prefers the side route**: when a route onto a low narrow
    path from its side exists, it wins if it is shorter than the
    end-of-path route — even when the end route already reaches the
    destination.
19. **Gap jump limit in `route()`**: the A* gap branch caps the walked gap
    at `GAP_SHARE × max(maxGapStep, maxGapJump)` — `maxGapJumpRun` is *not*
    in that max (it is in `gapLink`'s `widest`). Ported literally.
20. **Braking requests speed 0 once**: `MoveToController` latches
    `braking` and never re-issues a gradual brake; the body's prediction
    assumes a constant desired speed, so gradual braking would misplace the
    last step. Ported literally.
21. **`aimPoint` near/beyond advance**: a point is skipped when the
    character is past half its stretch and `beyond()` says the *next*
    stretch already passes it — including when the route doubles back on
    itself. Ported literally.
22. **`onNarrow` returns true for a nearby ledge too**: `near =
    c.nearLedge = true` (assignment chain) when a ledge, not a narrow path,
    is within reach. Ported literally.
23. **In `sideRoute`, the route ends at the path middle, not the target**:
    the last point pushed is `middle` (the target snapped to the middle of
    the narrow path); the character then faces `arrival` along the path.
    Ported literally.

## Test notes

- `tests/test_navigation.cpp` (14 tests, 300 checks): moveTo ahead /
  behind (pivot) / side / running, retarget + manual cancel, followPath,
  planner straight line / round a cylinder / round a platform / unreachable
  platform top, human end-to-end round a cylinder, shiftOrigin, create with
  invalid options, setConfig / applyPreset.
- The platform tests use a local analytic `BoxGround` (box top faces,
  normals always up), mirroring what a mesh raycast returns; the flat
  ground is `StaticGroundDetector`.
- After arrival the gait needs up to ~2 s to settle to idle (closing
  steps); the tests wait for idle instead of asserting it immediately, as
  the TS navigation test does (`idleTimes.at(-1) − arrivals[0] < 2`).
