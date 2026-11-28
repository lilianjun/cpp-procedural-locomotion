# Deviations — feet & IK (worker B)

Only the five modules in this worker's brief: `ik/TwoBoneIK`, `ik/LegIK`,
`locomotion/FootRoll`, `locomotion/FootstepPlanner`, `terrain/FootPlacement`.
TS source of truth: `~/workspace/tpl-ue-port` (HEAD 03e7c43).

## 1. Base layer gaps (RESOLVED in integration)

`loco::Node` did not provide the THREE methods these modules use, and
`loco::Vec3` lacked `setFromMatrixScale`:

- `Object3D.localToWorld(v)` — needed by `FootstepPlanner::homePosition` and
  `FootPlacement::restAnklePosition`.
- `Object3D.getWorldScale(out)` — needed by `FootstepPlanner::syncStepWidth`
  and the `FootPlacement` constructor (root scale for the toe offset).
- `Vector3.setFromMatrixScale(m)` — needed by `FootstepPlanner::standHeight`
  and `naturalStepWidth`.

They were first reproduced as file-local helpers with exact THREE semantics;
during integration the coordinator moved them into the base layer
(`Node::localToWorld` / `Node::getWorldScale` in `rig/node.h`,
`Vec3::setFromMatrixScale` in `math.h`) and deleted the helpers. Behaviour
is identical; full suite still green (116 tests).

`mapHumanRig` is also not ported yet in C++, so the `ik.test.ts` port builds
its rigs by hand (see §5).

## 2. TS `number | null | undefined` → C++

- `TwoBoneIKInput.preserveEndRotation` / `hingeAxis`, `LegIK::solve`
  `footRotation`, `FootstepPlanner` constructor `forward`: `std::optional<T>`
  (`??` / `?.` become `.value_or(...)` / `.has_value()`).
- `FootstepPlanner::appliedStepWidth` is `number | null | undefined` in TS
  (three states: never applied / null / a width). C++ uses
  `std::optional<double> appliedStepWidth_` plus a `bool stepWidthApplied_`.
  The comparison semantics are unchanged (first `syncStepWidth` always applies).
- `FootstepPlanner::planLanding(..., yaw = 0, footYaw = yaw)`: a later default
  argument cannot refer to an earlier parameter in C++, so `footYaw` is
  `std::optional<double>` and resolves with `.value_or(yaw)`.
- `FootRoll::roll(about: 'heel' | 'toe')`: `enum class RollAbout { kHeel, kToe }`.
- `Record<Side, T>`: `std::array<T, 2>` indexed by `sideIndex(side)`
  (`homeLocal`, `restHomeLocal`, `thighLocal`, `restReachLocal`,
  `landingGrounded`, `placements` — the latter as `std::array<FootPlacement*, 2>`
  since TS holds references to the placements).
- `FootstepPlanner::settleError` returns `{ distance, angle }` as a named
  `SettleErrorResult` struct; the optional `adjust` callback is
  `std::function<void(Vec3&, Quat&)>` (empty = none).

## 3. Ownership / references

- `FootstepPlanner` holds `const LocomotionConfig& config` (TS holds a
  reference to the shared config object, so runtime changes to `stepWidth` /
  `ankleBack` are picked up by `syncStepWidth`); it also holds `HumanRig&` and
  non-owning `FootPlacement*`s, as in TS.
- `FootPlacement::update` returns `const FootGroundState&` to its member
  `state` (TS returns the same state object on every call).
- `LegIK`/`FootPlacement` store `LegBones` by value (a struct of pointers,
  same as the TS reference to the bones object).

## 4. No semantic changes

- All constants, field/method names, tolerances and the foot-roll geometry
  (heel rising about the toe joint, `bendToe` counter-rotation) are verbatim.
- `FootPlacement::belowSole` divides by `n.y` with no guard, exactly as TS
  (a vertical sole normal yields ±inf / NaN the same way in both languages).
- `TwoBoneIK` keeps the TS reusable temporaries as private members and the
  same 1e-4 clamp that keeps the chain from going fully straight/folded.

## 5. Tests

- `tests/test_ik.cpp` ports all three cases of `tests/ik.test.ts` (reachable
  targets + knee forward, out-of-reach stretch, requested foot orientation)
  plus direct `TwoBoneIK` checks on a synthetic 0.4 m + 0.4 m chain
  (knee/ankle error < 1e-9 against the law-of-cosines position, target at the
  hip, unreachable target, explicit `hingeAxis` + `preserveEndRotation=false`).
  The skeleton rig is built from `tests/data/skeleton_data.h` by hand because
  `mapHumanRig` is not ported yet; the TS setup's bone-scale fix
  (scales within 1e-4 of 1 → exactly 1) is reproduced.
- `tests/test_feet.cpp` uses a synthetic rig (root at the origin, hips at
  y=0.9, ankles at y=0.08, toes 0.12 m ahead) and minimal analytic ground
  detectors written inside the test file (flat plane, slopes, step, bump,
  deep floor, no ground). It covers FootRoll calibration (with/without toe),
  roll about heel/toe keeping the contact point fixed, `bendToe`, FootPlacement
  on flat/sloped/step/step-down/no ground, yaw offset, the 35° tilt clamp,
  extra-depth probing and the ankle-probe lift, and the planner's home
  position, landing (displacement/lead/yaw), deep landing, settle/home error,
  width override, landing shift and `config.stepWidth`.
