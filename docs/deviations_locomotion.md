# Deviations — LocomotionController (`loco/locomotion/locomotion_controller.h/.cpp`)

Port of `src/locomotion/LocomotionController.ts` (three-procedural-locomotion v0.11.1).
No algorithmic deviations; the notes below are representation choices forced by
C++, plus one workaround for a bug in a dependency (item 6) that the coordinator
needs to fix at the source.

1. **String unions / records / accessors**: TS `'left' | 'right'` is `Side`;
   `Record<Side, T>` is `std::array<T, 2>` indexed by `sideIndex(side)` (left = 0,
   right = 1), so `feet` is `std::array<FootTarget, 2>` and `legs_` is
   `std::array<LegRuntime, 2>`. TS property accessors become methods:
   `targetSpeed()` / `setTargetSpeed`, `targetHeading()` / `setTargetHeading`,
   `speed()`, `velocity()` (const ref), `bodyRadius()` / `bodyHeight()`.
   `KeepOnPath` is `enum class KeepOnPath { kOn, kMoved, kOff }`.
2. **`LegRuntime`**: TS `makeLeg` returns a plain object; C++ uses a private
   nested struct with a constructor
   `(const LegBones&, Node* characterRoot, const Vec3& forward, const LocomotionConfig&)`
   that runs the same logic (thigh/shin world positions, pole,
   `FootRoll`, `restAnkle = shin.angleTo(toe)`, `ankleHeight = -toe.y`,
   `poleOffsetLocal` via the inverted root quaternion). The IK `result` is
   `std::optional<TwoBoneIKResult>`; `ikError` returns `result ? result->error : 0`.
3. **`FootPlacement` config is a copy**: TS `FootPlacement` shares the config
   object with the controller, so changing the controller's placement config
   reaches both feet. The C++ `FootPlacement` copies its config at construction
   (`config` is a value member). Mitigation, both in this port: the controller
   keeps its own `placementConfig_` (built by `makePlacementConfig(config)` in
   the init list) and `syncPlacementConfig()` writes it into
   `placementLeft_.config` / `placementRight_.config`; it is called from the
   constructor and from `update()` wherever TS mutates the shared object.
   Behaviour is identical as long as every TS mutation site has a matching
   `syncPlacementConfig()` call — they were all translated.
4. **Optional `dt` in `pivotStanceFoot`**: TS `dt?: number` becomes a NaN
   sentinel (`pivotStanceFoot(side, std::numeric_limits<double>::quiet_NaN())`
   means "no dt", same as TS `undefined`).
5. **`predictTravel`**: TS stores it as an arrow-function field
   (`predictTravel = (t, out) => ...`) that `TouchController` calls. C++ has a
   private method `predictTravel(double, Vec3&)` and `touchMotion` binds it
   into `TouchMotion::predict` with a `[this]` lambda. Same behaviour.
6. **`predictBody` workaround — RESOLVED by coordinator (2026-11-28)**:
   `BodyController::dirAt` now returns `Vec3&` (the `out` object itself, as
   in TS), so `dirAt(yaw, outVelocity).multiplyScalar(speed)` in `predict`
   scales the real output. The `predictBody` helper and its two call sites
   (touchdown `dutyAt`, `planSwingLanding`) are deleted; both call
   `body.predict` directly. The original bug description is kept below for
   the record: TS `BodyController.dirAt(yaw, out)` returns `out` itself, so
   `dirAt(yaw, outVelocity).multiplyScalar(speed)` in `predict` scales the
   output. The C++ `BodyController::dirAt` returned `Vec3` **by value**, so
   the `multiplyScalar` scaled a temporary copy and `outVelocity` kept the
   unit travel direction (magnitude 1.0) whatever the speed is. Effect,
   before the workaround: at standstill `planSwingLanding` computed
   `lead = landingLead(1.0) ≈ 0.31 m`, every settle step landed ~0.31 m ahead
   of home, `feetSettled()` never became true, and the character stepped in
   place forever instead of going idle (also `dutyAt` at touchdown used
   `fastest >= 1.0` instead of the real speed). The workaround (trapezoidal
   rescale, exact at standstill / steady speed / linear ramp, slight
   underestimate while turning) is gone now that the root cause is fixed.
7. **`worldPosition` returns by value**: `loco/core/pose.h`
   `worldPosition(Node*, Vec3&)` returns a `Vec3` copy as well as writing the
   out-parameter. Where TS keeps the returned reference alive (e.g. `const hip
   = worldPosition(...)` in `leapDrive` / `updateAirFeet`), C++ keeps a local
   copy; values are equal.
8. **`Math.sign(going) || 1`** (in `updateLedge`): written as
   `signOf(going) != 0 ? signOf(going) : 1` — same value, `signOf` being the
   local equivalent of `Math.sign`.
9. **Out objects become named structs / members**: TS out-parameters and
   ad-hoc object literals become the header's private nested types
   (`LeapState`, `LeapVary` — `arm` is `std::array<std::array<double, 3>, 2>`,
   `AirFoot`, `SettleFrom`, `SettleCheck`, `SwingIntent`, `StrideJump` as
   `std::optional<StrideJump>`, `LedgeRays`, `VariationNow`) and `GapJumpOut`
   is reused directly for `gapAhead`, so it can be passed to
   `StairPlanner::gapAhead` / `gapJump` / `leapMost`. `leapCurve` is a static
   method taking `const std::array<double, 3>&`.
10. **"Faithful but suspicious" TS behaviour kept verbatim**: the
    `JumpController` `shift()` / `reset()` quirks (e.g. `shift` not moving
    `steepPoint`) are in the dependency, not this file, and are not worked
    around here. Inside this file, `updateStrideJump` advances the stored
    `strideJump->wait` through the `std::optional` exactly as TS advances its
    nullable field, and `leapFrom` keeps the TS order (refuse late take-off by
    setting `leapRefused`, `stairs.leaping = false`) without "fixing" it.
11. **Shared math helpers not duplicated**: `clamp`, `smoothstep`, `fract`
    come from `loco/math.h`; only `signOf`, `inverseSmoothstep`,
    `signedAngle`, `strikeRoll` live in this file's anonymous namespace
    (`math.h` has no equivalents). File constants are `k`-prefixed
    `constexpr` in the anonymous namespace, same values as the TS
    `const ... =` declarations; `LEDGE_WALL` (1.4) is reused from
    `loco/terrain/ledge.h` instead of being redefined.
12. **No exceptions**: `LocomotionController` has no TS `throw` to translate;
    nothing in this file throws.
