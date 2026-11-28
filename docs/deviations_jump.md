# Deviations — JumpController / StairPlanner (H1)

Port of `src/locomotion/JumpController.ts` and `src/locomotion/StairPlanner.ts`
to C++17. Algorithms, constants, field/method names and values are a straight
translation; the items below are only where C++ cannot spell the TS form.

## JumpController

- `JumpPhase` (`'GROUNDED' | 'TAKEOFF' | 'AIRBORNE' | 'LANDING'`) is
  `enum class JumpPhase { kGrounded, kTakeoff, kAirborne, kLanding }`.
- `JumpEvent` (`'liftoff' | 'landed' | null`) is
  `std::optional<JumpEvent>` with `enum class JumpEvent { kLiftoff, kLanded }`
  (nullopt = no event this frame).
- `request(preparation, profile?)`: the optional profile is
  `const std::optional<JumpProfile>&`.
- Private field `preparation` is `preparation_`; `carry` is a `Carry` struct
  member `carry_`; `carried(key: 'hip' | 'arm' | 'lean')` is
  `carried(double value)` taking the carried value (same fade curve).
- The file-local TS `smoothstep` is the identical `loco::smoothstep` from
  `loco/math.h`.
- TS `x ** 2` is explicit multiplication; three-argument `Math.min(a, b, c)`
  is `std::min({a, b, c})` (same semantics).
- Getters become methods: `takeoffProgress()`, `standingTakeoff()`,
  `takeoffTime()`; private getter `standing` becomes `standing()`.

## StairPlanner

- Exported `GAP_DIP` is `inline constexpr double GAP_DIP = 0.1` in the header;
  all other module constants are file-scope in the `.cpp`. The cosine/sine
  constants (`SLOPE_TILTED`, `LOOKED_SAME_COS`, `NARROW_ALONG_COS`,
  `JUMP_MIN_COS`, `JUMP_STANDING_COS`) are computed with `std::cos` /
  `std::sin` at startup instead of transcribed literals (identical values).
- `gapJump` / `gapAhead` anonymous `{ edge, width, far }` out-object is a
  named `GapJumpOut` struct.
- `edgePoint` returns `Vector3 | null` in TS; here it returns `Vec3*`
  (nullptr, or `&edge_`, the same shared vector the TS returns).
- `FootExtent | null` (`extent`) is `const FootExtent*` (nullable pointer;
  same borrow semantics as the TS reference).
- Default arguments that in TS refer to another parameter or to `this` are
  not expressible in C++; a NaN sentinel is used and resolved inside:
  - `planLanding(sampleReach = reach)` → `sampleReach = NaN`, resolved to
    `reach` at the top of the function.
  - `gapAcross(drop = config.maxStepDown)` → `drop = NaN`, resolved to
    `config_.maxStepDown`.
  - `wallAhead(ground = position.y)` and `wallPush(ground = position.y)` →
    `ground = NaN`, resolved to `position.y`.
- `normalAround`'s `sample: boolean[]` is `std::vector<bool>`; elements are
  copied into `bool` immediately (no proxy is kept).
- The TS `w` / `n` aliases in `foundWall` / `measureWall` (`const w =
  this.wall`, a live reference to the member) are spelled by using the
  `wall` / `wallNormal` members directly — same aliasing.
- The shared scratch vectors (`tmp`, `dir`, `edge`, `foundAt`, `checked`)
  are members with the same aliasing behaviour as the TS originals
  (`horizontal()` returns `dir_`, `levelChange`'s tip is `tmp_`, etc.).

## Faithful-but-suspicious (kept as in TS, not "fixed")

- `StairPlanner::shift()` does not move `steepPoint` (TS shifts only
  `profile`, `wall`, the remembered `walls`, `lookedAt` and `scannedAt`).
  Looks like a TS omission; preserved verbatim.
- `JumpController::reset()` does not reset `landingDuration_`,
  `contactFlex_`, `maxDip`, `dipScale`, `crouchScale`, `stopLean`,
  `preparation_` or `profile` — exactly the TS field list.

## Test-only notes

- Near a sharp step edge the analytic test detector's central-difference
  normal tilts (normal.y ≈ 0.03 < steepCos), so `edgePoint`'s firm check
  stops the bisection ~1 cm short of the edge and the measured wall normal
  tilts by ~0.02 rad. The wall tests allow 0.03 rad for that (same mechanism
  as a TS raycast normal at a sharp edge).
