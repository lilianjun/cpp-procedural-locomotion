# Deviations — rig (RigMapper, presets, checkModel, inspectSkeleton, measureBack, measureFeet)

Scope: only the files owned by worker E (`src/rig/rig_mapper.*`,
`src/rig/check_model.*`, `src/rig/inspect_skeleton.*`,
`src/rig/measure_back.*`, `src/rig/measure_feet.*`,
`include/loco/rig/presets/mixamo.h`, `include/loco/rig/presets/rigify.h`,
`tests/helpers/skeleton_loader.*`, `tests/test_rig.cpp`).
Source of truth: three-procedural-locomotion v0.11.1
(`~/workspace/tpl-ue-port`, HEAD 03e7c43).

## 1. `RigMappingError` → `RigMappingResult.errors` (no exceptions)

TS `mapHumanRig` throws `RigMappingError` (carrying `problems`) when
required bones are missing or a leg chain is invalid. This port never
throws (per `docs/conventions.md`): `mapHumanRig` returns
`RigMappingResult { std::optional<HumanRig> rig; warnings; errors; }`.
Callers treat empty `errors` (with `rig` set) as success. The failure
condition is identical to the TS `throw` condition
(`errors.length > 0 || !hips || !left || !right`), and the error strings
are the same as the TS `problems` entries.

## 2. `PropertyBinding.sanitizeNodeName` not ported

TS `find` retries a lookup with the name sanitized by Three
(`mixamorig:Hips` → `mixamorigHips`), so both Blender names and the names
the inspector shows work. The test skeletons this port loads already
carry sanitized names (the dump in `tests/data/skeleton_data.h` was
generated that way), so the fallback is not needed here and was not
ported, per the worker brief. Consequence: the `rigifyMapping` names
containing dots (`thigh.L`, `spine.001`, …) do **not** resolve against
sanitized skeleton data in this port, while in TS they resolve via the
sanitized fallback. A UE project that loads raw Blender names would need
the sanitize step re-added at the lookup.

## 3. No `SkinnedMesh`: `measureBack` / `measureFeet` always null, `inspectSkeleton.skinnedMeshes` always empty

The TS `measureBack` / `measureFeet` walk the model's skinned meshes
(vertex skin weights, `MIN_VERTICES = 8` per band / under the ankle).
This port loads skeletons only — there is no mesh type, no geometry, no
skin weights — so there is nothing to measure:

- `measureBack` returns `std::nullopt`, exactly as TS returns `null`
  for a model without such vertices.
- `measureFeet` returns `{nullopt, nullopt}`. The per-foot guard that
  the ankle→toe direction (or `forward`) is degenerate
  (`lengthSq < 1e-12`) is still ported in `measureFoot`, so that
  behaviour is preserved even though its result is unobservable without
  meshes.
- `inspectSkeleton` never reports skinned meshes (`skinnedMeshes` is
  always empty); the bone walk, depths and tree text are ported as-is.

`backBands` is pure bone math and is ported in full.

## 4. Number formatting in `checkModel` warnings

TS formats numbers with `x.toFixed(2)` for the measured values, but the
range endpoints in the thigh/shin, hips and feet warnings come from
`LIMITS.*.join('–')`, i.e. JS default number formatting (`0.7–1.5`).
This port formats both with `%.2f` (`0.70–1.50`). The warning texts
checked by the tests are substrings (`Thigh / shin`, `Hips`, `Feet`),
so no test depends on the difference.

## 5. `REFERENCE_LEG_LENGTH` is not the raw test model's leg length

The brief asked for `measureLegLength` to be close to
`REFERENCE_LEG_LENGTH` (0.8789660528788095). The TS oracle says otherwise:
run against the same model and mapping, TS `measureLegLength` returns
**0.7972733694957478** — identical to this port's 0.79727336949574779
(and the bone world positions match exactly, e.g. hips y 0.82526949).
`REFERENCE_LEG_LENGTH` is the leg length of the *reference character*
(a 1.83 m human; see `src/config.ts`), and the TS suite scales the model
up to it in `normalizeModel` (`tests/helpers/sim.ts`). The Armature 0.01
scale **is** in effect in this port (without it the leg would measure
~79.7). The test therefore asserts the TS-measured value
(0.7972733694957478, tol 1e-9) instead of `REFERENCE_LEG_LENGTH`;
`kReferenceLegLength` is still the same constant, only not the raw
model's measurement.

## 6. Test-only deviations

- `tests/rig.test.ts` "reads the skeleton from the .glb like
  GLTFLoader" has no C++ counterpart (no .glb loader here). It is
  replaced by `rig_loader_structure`, which pins the generated skeleton
  data (69 nodes, 65 bones, the Armature 0.01 scale). The remaining six
  rig tests are ported as-is.
- The `createProceduralHuman` forward tests of
  `tests/checkModel.test.ts` are ported at the `checkModel` level
  directly (`checkmodel_forward_without_toes`,
  `checkmodel_forward_contradicting_feet`), since `ProceduralHuman` is
  outside this worker's scope. The `reshape` proportions helper from
  `tests/helpers/proportions.ts` is ported faithfully as a static helper
  inside `tests/test_rig.cpp` (test code only) so the proportion-variant
  and proportion-limit tests could be ported.
- `Node` has no `traverse` / `getObjectByName` / `rotateX` / `remove`
  (base layer, not modified). The mapper and the test helper implement
  their own recursive traversal; the tests rotate bones by multiplying
  quaternions directly and reparent the shin by moving the
  `unique_ptr` out of the parent's public `children` vector.
