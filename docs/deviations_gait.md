# Deviations — GaitController (`loco/locomotion/gait_controller.h/.cpp`)

Port of `src/locomotion/GaitController.ts` (three-procedural-locomotion v0.11.1).
No algorithmic deviations; the notes below are representation choices forced by
C++.

1. **`GaitMode` / `GaitEvent`**: TS string unions `'idle' | 'walk'` and
   `'liftoff' | 'touchdown'` become `enum class GaitMode { kIdle, kWalk }` and
   `enum class GaitEventType { kLiftoff, kTouchdown }`; `GaitEvent` is a struct
   with `Side side` and `GaitEventType type` fields.
2. **`duty` / `offsets`**: TS `Record<Side, number>` becomes
   `std::array<double, 2>`, indexed by `sideIndex(side)` (left = 0, right = 1),
   per the conventions (`Record<Side, T>` -> array). Both stay public and
   mutable, as in TS (the TS `readonly` only freezes the object reference, not
   its fields — `reset()` and `update()` write `duty.left` / `duty.right`).
3. **`update()` return**: TS returns a `readonly GaitEvent[]` view of its
   reused internal array; C++ returns `std::vector<GaitEvent>` by value (a
   copy of the internal `events_` buffer, which is still reused across calls).
4. **`run(jogValue, runValue, pace = this.pace)`**: a C++ default argument
   cannot refer to `this`, so there are two overloads — `run(j, r)` uses the
   current `pace` member, `run(j, r, pace)` takes it explicitly. Same semantics.
5. **Module constants and helpers**: TS file-local `MAX_FREQUENCY_RATE`,
   `WALK_MAX_LIFT`, `RUN_MAX_LIFT` become `inline constexpr`
   `kMaxFrequencyRate`, `kWalkMaxLift`, `kRunMaxLift` in the header (same
   values 1.5 / 0.45 / 0.3), so tests can refer to them. The TS file-local
   helpers `clamp01` / `smoothstep` / `fract` are not duplicated: the math
   layer (`loco/math.h`) already provides identical `loco::clamp01` /
   `loco::smoothstep` / `loco::fract`, which the `.cpp` uses.
6. **Config storage**: TS stores `config: LocomotionConfig` by reference (the
   object passed to the constructor). C++ stores `const LocomotionConfig&
   config_`, same aliasing semantics — the caller must keep the config alive
   for the controller's lifetime (as in TS, where the caller keeps the object).
   Tests pass `defaultConfig()` (a function-local static), which is safe.
7. **`liftAndPlant` return type**: TS returns an anonymous `{ lift, plant }`
   object; C++ uses a private nested struct `LiftAndPlant`.
