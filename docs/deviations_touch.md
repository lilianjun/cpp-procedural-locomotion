# Deviations — TouchController

Translation notes for `touch_controller` (port of
`~/workspace/tpl-ue-port/src/body/TouchController.ts`, HEAD 03e7c43). No
algorithm, constant or parameter was re-derived or re-tuned; the items below
are only C++-semantic adaptations, plus one upstream bug reproduced
verbatim.

## Config interface is already flat

- TS `TouchConfig` is folded into the flat `LocomotionConfig` by the base
  layer (same as `PelvisConfig` / `ArmConfig` / `TorsoConfig` for the other
  body controllers). `TouchController` takes `const LocomotionConfig&` and
  field access (`config.touchReachTime`, ...) is identical; the six
  `TouchConfig` fields and their defaults already live there.
- `TOUCH_FINGER_CURL` (exported by the TS module) is defined in
  `include/loco/body/touch_controller.h`. The local copy that
  `ArmController` carried (`include/loco/body/arm_controller.h`, "unify when
  TouchController is ported") was removed; `src/body/arm_controller.cpp`
  now includes `loco/body/touch_controller.h` for it. No other
  `arm_controller` content changed.

## Names the language does not allow

- TS public field `auto` is `autoTouch` (`auto` is a C++ keyword). All
  other public names (`slide`, `touched`, `phase`, `weight`, `touch`,
  `release`, `brace`, `update`, `apply`, `reset`, `shift`) are unchanged.

## Optionals and function-typed fields

- TS `T | null` / `T?` become `std::optional<T>` (`TouchOptions` fields,
  `TouchMotion::position` / `turnRate`, `release`'s side) or raw pointers
  (`SurfaceDetector*`, null = absent; `contactPose`'s `fingers`, null =
  absent).
- TS `TouchMotion::predict` (`(t, out) => number`, optional) becomes
  `std::function<double(double, Vec3&)>`; an empty function means
  "absent" (TS `undefined`).
- TS `object: unknown` (opaque identity of the surface hit) is
  `const void*`, as in `SurfaceHit::object` (`nullptr` = TS `undefined`).
  `recent` / `seenNow` / `forgetOnMove` become `std::map<const void*,
  double>` / `std::set<const void*>`.
- TS `Partial<Record<Side, Hand>>` becomes
  `std::array<std::optional<Hand>, 2>` indexed by `sideIndex(side)`,
  iterated left then right (the TS insertion order).
- TS `Hand` is a private nested struct of the class; `createHand` is a
  private static member function (same construction, same fields).
- TS module-level helpers (`continueSign`, `slerpAlong`, `softReach`,
  `perpendicular`, `minimumJerk`) are file-local free functions in
  `touch_controller.cpp`. `smoothstep` is the one already in `loco/math.h`
  (identical semantics: clamped input, `t*t*(3-2t)`).
- TS `elbowHinge` returning `Vec3 | undefined` becomes
  `std::optional<Vec3>`.
- `scan`'s `consider` / `known` closures become C++ lambdas; the
  `for...of` over `recent` with deletion during iteration becomes an
  explicit iterator loop (`erase` returns the next iterator).

## Upstream bug reproduced verbatim: `sideOf` always picks the right hand

TS `sideOf` (TouchController.ts):

```ts
const right = this.a.crossVectors(forward, UP);   // right IS this.a
...
return this.a.subVectors(point, center).dot(right) >= 0 ? ...
```

`right` aliases the scratch vector `this.a`, and the final `subVectors`
overwrites it, so `.dot(right)` is a self-dot (`|point - center|^2 >= 0`)
and the test is always true: whenever a right hand exists, the point's
side is reported as right, whatever side the point is on. (With no right
hand it falls through to the left.) The C++ port reproduces this exactly
(`a_` is both `right` and the overwritten vector; see the NOTE comment in
`sideOf`), so behaviour matches the TS oracle bit-for-bit. It is covered
by `touch_left_side_explicit`: touching a point on the left wall with no
side given fails (right hand cannot reach across), while an explicit
`side = left` succeeds. If upstream fixes this, the fix is a one-line
change (keep the right direction in its own vector).

## Defensive null checks (no behaviour change on valid input)

- The constructor guards `rig.root == nullptr` before
  `updateWorldMatrix` (TS `root` is non-nullable, so this cannot trigger
  from TS-valid input; the C++ type allows a null root).
- `scan` guards the (unreachable in practice) case of `best.side` having
  no hand, and returns instead of dereferencing.

## Not ported / deferred

- Nothing: all public methods (`phase`, `weight`, `reset`, `shift`,
  `touch`, `release`, `brace`, `update`, `apply`) and all private
  helpers (`scan`, `begin`, `chooseHandPose`, `slideAlong`,
  `surfaceBeside`, `rough`, `wideEnough`, `smoothAhead`, `startRelease`,
  `contactPose`, `estimateNormal`, `shoulderAtContact`, `predictShoulder`,
  `ahead`, `turnAhead`, `sideOf`, `elbowHinge`, `contactBend`, `softened`,
  `transport`, `outward`) are ported, as are all 40+ module constants.
- Full behaviour tests against `tests/touch.test.ts` (real skeleton,
  walking/running, columns/walls/railings, golden data) belong to the
  integration stage; `tests/test_touch.cpp` covers the unit-level
  behaviour with a hand-built skeleton and analytic detectors (see the
  file header).
