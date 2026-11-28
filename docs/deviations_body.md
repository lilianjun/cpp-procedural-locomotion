# Deviations — body controllers

Translation notes for the six body modules (`body_controller`, `pelvis_controller`,
`torso_controller`, `arm_controller`, `twist_controller`, `hand_fingers`), ported
from `~/workspace/tpl-ue-port/src/body/` (HEAD 03e7c43). No algorithm, constant or
parameter was re-derived or re-tuned; the items below are only C++-semantic
adaptations.

## Getters become methods

- `BodyController.headingTarget` (TS getter) → `headingTarget() const`.
- `TwistController.count` (TS getter) → `count() const`.
- `HandFingers.active` (TS getter) → `active() const`.

## Optionals and defaults

- TS `T | undefined` fields/parameters become `std::optional<T>` (e.g. every
  optional field of `PelvisMotion` / `TorsoMotion` / `ArmMotion` / `ArmPose`,
  `BodyController::timeToLand`'s `ground = NaN`).
- TS optional object parameters become raw pointers: `PelvisController::update`
  takes `const Vec3* shift` / `const PelvisMotion* motion` (null = absent).
- TS default parameter values that depend on `this` cannot be expressed in C++,
  so they became overloads: `BodyController::nextSpeed(speed, rate, dt)` calls
  the 4-argument form with `cappedTargetSpeed()`; `snapToGround(blend)` calls
  the 4-argument form with `groundProbeDepth` / NaN origins.
- TS `Number.NaN` / `Number.POSITIVE_INFINITY` become
  `std::numeric_limits<double>::quiet_NaN()` / `infinity()`.

## Records keyed by Side

- TS `Record<Side, T>` becomes `std::array<T, 2>` indexed by `sideIndex(side)`
  (`.left` / `.right` become `[0]` / `[1]`). Applies to `BodyState.supportWeights`,
  `PelvisMotion`'s weight/ankle/landing records, and `ArmMotion`/`ArmPose` side
  pairs.

## Config interfaces are already flat

- TS `PelvisConfig` / `TorsoConfig` / `ArmConfig` are folded into the flat
  `LocomotionConfig` by the base layer, so the three controllers take
  `const LocomotionConfig&` and field access is unchanged.
- One consequence: TS `ArmController.update` does `motion.pose ?? this.config`,
  which type-checks in TS because `ArmConfig` structurally satisfies `ArmPose`.
  In C++ the two are distinct types, so `ArmPose::fromConfig(config)` builds
  the equivalent pose (`armAbduction`, `elbowBend`, `armSwing`,
  `elbowSwingBend`, `armForward`, `fingerCurl`).

## Function-typed fields

- `BodyController.groundLine` / `gapLine` (TS arrow-function fields) become
  `std::function<double(const Vec3&, double)>` /
  `std::function<double(double, double, double, double, double)>`; empty
  `std::function` means "not set" (TS `null`).

## `Math.sign` and `||` on numbers

- TS `Math.sign(x)` (which yields 0 for 0) is reproduced by local `signOf`
  helpers (`body_controller.cpp`, `arm_controller.cpp`); plain ternaries would
  have differed at 0.
- TS `Math.sign(x) || fallback` / `-Math.sign(x) || 1` (ArmController shoulder
  signs) are reproduced explicitly: a zero sign falls back to `arm.sign` (for
  `side`) / `1` (for `forwardSign`) / `1` (for `downSign`, i.e. `-0 || 1 == 1`,
  not `-1`).

## Other mechanical adaptations

- `TorsoController`: TS `Object.values(s)` to snap all springs becomes an
  explicit array of `Spring*`.
- `HandFingers`: TS `FingerBones = Partial<Record<FingerName, Bone[]>>`
  becomes `FingerBones::fingers`, an `std::array<std::vector<Bone*>, 5>` indexed
  by `(int)FingerName`; an empty vector means "finger absent". Finger
  iteration order (thumb, index, middle, ring, pinky) is preserved via
  `kFingerNames`.
- `BodyState`: TS `readonly state` (a mutable object behind a readonly
  reference) is a public non-const `BodyState state` member.
- `TwistController::add` adds defensive null checks for `segment`/`child`
  (TS types them non-null); no behaviour change for valid rigs.
- `HandFingers::sway`: TS asserts `bone.parent!` non-null; the C++ port falls
  back to copying the world quaternion if the parent is null. No behaviour
  change for valid rigs.

## Caller precondition (no code change)

- `PelvisController::update` requires the documented TS precondition: hips at
  rest with fresh matrices ("`reset` and then move the root"). The test honours
  it with `pelvis.reset()` + `root->updateWorldMatrix(true, true)` before each
  `update`; without it, `orient` would read a stale `matrixWorld` and compound
  the orientation frame over frame. Integration callers must do the same.

## Base layer

- No base-layer bug was found while translating these six modules.

## Coordinator fix (2026-11-28, LocomotionController integration)

- `BodyController::dirAt` return type changed from `Vec3` (by value) to
  `Vec3&`: TS `dirAt(yaw, out)` returns `out` itself (three.js convention),
  and `predict` chains `.multiplyScalar(speed)` on the result — with a
  by-value return that scaled a temporary copy, leaving `outVelocity` at unit
  length regardless of speed. Returning the reference restores TS semantics;
  the returned reference always aliases the caller-owned `out` argument, so
  no lifetime issue. See `docs/deviations_locomotion.md` §6 for the observed
  effect (character stepping in place, never idle) and the removed
  `predictBody` workaround.
