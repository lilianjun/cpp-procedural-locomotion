# Deviations — debug helpers, basic controls, i18n (`loco/debug/*`, `loco/tuning/basic_controls.h`, `loco/i18n.h`)

Ports of `src/debug/FootDebug.ts`, `src/debug/GaitDiagram.ts`, `src/debug/IKDebug.ts`,
`src/debug/LocomotionDebug.ts`, `src/debug/NavigationDebug.ts`, `src/debug/RigDebug.ts`,
`src/debug/index.ts`, `src/tuning/basicControls.ts`, `src/i18n.ts`
(three-procedural-locomotion v0.11.1).

No algorithmic deviations: all sampling, interpolation, clamping and decision
logic is a straight translation. The notes below are representation choices
forced by C++ having no renderer / DOM.

## 1. Drawing output is plain data, not THREE objects (the brief's design decision)

In TS each debug class builds `THREE.Line` / `Mesh` / `ArrowHelper` objects
(`GaitDiagram` builds DOM elements) and adds them to a scene. This port has
no renderer, so every class fills a `DebugDraw`
(`include/loco/debug/debug_draw.h`) on each `update()` call instead:

- `DebugLine { Vec3 a, b; uint32_t color; double opacity }` — a segment.
- `DebugPoint { Vec3 p; double size; uint32_t color; DebugPointShape shape; bool visible }` —
  a sphere or octahedron marker (`shape` mirrors the TS geometry:
  `SphereGeometry` vs `OctahedronGeometry`).
- `DebugArrow { Vec3 origin, direction; double length; uint32_t color; double headLength, headWidth; bool visible }` —
  a `THREE.ArrowHelper` (default head 0.2/0.1 of the length, unless TS passes
  explicit values).
- `DebugRing { Vec3 p; double innerRadius, outerRadius; uint32_t color; bool visible }` —
  a flat `RingGeometry` lying on the ground (home / destination markers).
- `DebugDraw { lines, points, arrows, rings, visible }` — everything one
  helper draws in one frame, in world space.

Each class header documents the exact order of the items it puts in each
vector, so tests and renderers can rely on it. Colors are `uint32_t`
`0xRRGGBB`, the TS numeric literals unchanged.

## 2. `update()` rebuilds the draw from scratch

TS keeps its buffers and only flips `visible` (stale positions stay in hidden
objects). C++ `update()` clears the `DebugDraw` and refills it, so a hidden
item leaves no stale data behind. Observable behavior for a renderer that
reads the vectors is the same (hidden items are absent, not stale).

## 3. `visible` is a public field, not a setter

TS `set visible(value)` writes `group.visible`. C++ exposes `bool visible`
and mirrors it into `draw.visible` on every `update()` (the constructor calls
`update()`, so they are in sync from birth).

## 4. `GaitDiagram`: DOM replaced by data + exact CSS strings

- `markerPercent()` = `phase * 100` (TS `marker.style.left`).
- `labelText()` = the exact `label.textContent` string.
- `sideName(side)` = the exact `row.title` string.
- `stanceGradient(side)` is **public** (private in TS) and returns the exact
  CSS string the TS code writes into `row.style.background`, so a caller can
  drop it into a page unchanged.
- Number formatting matches JS exactly (verified against node):
  - gradient numbers use JS `Number.prototype.toString` semantics
    (shortest round-trip digits, fixed notation iff −6 < k ≤ 21, else
    scientific like `1e-7` / `1e+21`), implemented in `gait_diagram.cpp`
    from `std::to_chars` scientific output.
  - label numbers use JS `Number.prototype.toFixed(2)` semantics (round
    half away from zero on the exact binary value; e.g. the idle phase
    `(0.61 − 0.5) / 2` formats as `"0.05"`, as in JS).

## 5. `LocomotionDebug` / `NavigationDebug` read a projection, not the real controllers

`LocomotionController` and `ProceduralHuman` / `MoveToController` are not
ported yet, so these two helpers take the exact fields they read in TS as a
small struct of references to live state:

- `LocomotionDebugSource { std::array<FootTarget, 2>& feet; BodyState& bodyState; const Vec3& velocity; FootstepPlanner& planner; }`
  (`controller.feet`, `controller.body.state`, `controller.velocity`,
  `controller.planner`). The controller can fill it in one line once ported.
- `NavigationDebugSource { const bool& active; const std::optional<Vec3>& target; const std::vector<Vec3>& path; const std::size_t& pathIndex; const Vec3& position; const double& groundHeight; }`
  (`navigation.active/target/path/pathIndex`, `human.position`,
  `human.locomotion.body.state.groundHeight`). `target` is
  `std::optional<Vec3>` (TS `Vector3 | null`); the ring/line logic
  (`target = active ? target : null`) is unchanged.

`NavigationDebug::dispose()` clears the produced data (TS frees the
geometries/materials; there are none here). `maxPoints` is `int` in C++, so
the TS `Math.floor` is a no-op; the `Math.max(2, …)` clamp is kept.

## 6. `basicControls`: pure data + arithmetic, no UI

- `BasicControlInfo.params` are config key names (`std::vector<std::string>`,
  TS `readonly Key[]`); `applyBasicControls` returns a `ConfigPatch`
  (TS `ProceduralHumanConfigInput`) with the moved parameters in the same
  order as the TS object literal (57 entries).
- `BasicControls` is `std::map<BasicControlName, double>` (TS
  `Partial<Record<BasicControlName, number>>`); missing, NaN or infinite
  values fall back to the control's neutral value, as in TS.
- `controlInfo(name)` is public (file-local in TS) so callers/tests can look
  a control up; `rollAngle` stays file-local in the `.cpp`, as in TS.
- The `intensity` params are the `Set`-deduplicated union of the
  `stepHeight` + `knees` + `hipSway` + `armSwing` params, in that order
  (21 entries; the four lists do not overlap).

## 7. `i18n`: `Language` / `LocalizedText`

TS `type Language = 'en' | 'es'` is `enum class Language { kEnglish, kSpanish }`
with `languageCode()` (`"en"` / `"es"`); `LocalizedText` is a struct with
`en` / `es` fields (TS `Readonly<Record<Language, string>>`) and `textFor()`
picks the requested language. `src/i18n.cpp` exists for the 1:1 file mapping;
the types are header-only.

## 8. `debug/index.ts` → `include/loco/debug/debug.h`

There is no barrel module in C++; the umbrella header includes all six
helpers plus `debug_draw.h` (include it, or the helpers you need directly).

## 9. Preconditions carried over from TS

- `RigDebug` assumes a mapped rig (`hips` and both thighs present), as the
  TS constructor does (`estimateForward` needs the toes for the `"toes"`
  source and the thighs for `"lateral"`); unmapped leg bones are skipped
  when building the markers, as in TS.
- `IKDebug` takes raw `Node*` handles (TS `Object3D`) that must outlive it.
- The debug classes hold references to the state they read (`FootGroundState`,
  `GaitController`, `HumanRig`, the `*Source` structs); callers must keep
  the referents alive, as in TS.
