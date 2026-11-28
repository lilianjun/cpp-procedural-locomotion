# Conventions — cpp-procedural-locomotion

Full translation of three-procedural-locomotion v0.11.1 (MIT) to standalone
C++17. Source of truth: `~/workspace/tpl-ue-port` (HEAD 03e7c43).
TS oracle: `npm test` in that directory (40 test files, incl. golden).

## File mapping (1:1 with the TS sources)

| C++ | TS |
|---|---|
| `include/loco/math.h` | three.js `Vector3` / `Quaternion` / `Matrix4` (subset used) |
| `include/loco/rig/node.h` | three.js `Object3D` (subset used) |
| `include/loco/config.h`, `src/config.cpp` | `src/config.ts` |
| `include/loco/presets.h` | `src/presets.ts` |
| `include/loco/locomotion/locomotion_config.h` | `src/locomotion/LocomotionConfig.ts` |
| `include/loco/rig/human_rig.h`, `src/rig/human_rig.cpp` | `src/rig/HumanRig.ts` |
| `include/loco/terrain/ground_detector.h` | `src/terrain/GroundDetector.ts` (interface only) |
| `include/loco/<area>/<name>.h`, `src/<area>/<name>.cpp` | `src/<area>/<name>.ts` |

Keep TS class names, method names, field names and constants. Comments may
stay in English (as in the original) or Spanish (as in the original); new
notes in English.

## Translation rules

- Straight translation, no re-derivation, no re-tuning of parameters.
- C++17, zero external dependencies, `-Wall -Wextra -Werror`, ASan+UBSan clean.
- No exceptions anywhere (TS throws `ConfigError` / `RigMappingError`:
  return `bool` + `std::vector<std::string> problems`, or an
  `std::optional` / error struct — decide per module and record it).
- `namespace loco`. `double` everywhere (TS `number`). `std::optional<T>`
  for TS `T | null` / `T?` where the value is read.
- TS `Side` (`'left' | 'right'`) is `loco::Side` (`kLeft` / `kRight`).
  Struct fields stay `left` / `right`; use `leg(side)` for indexed access.
- TS arrays that are fixed-size become `std::array`; growing ones
  `std::vector`. TS `Record<Side, T>` becomes `std::array<T, 2>` indexed by
  `sideIndex(side)` or a small struct with `left`/`right` fields.
- Out-parameters: TS `out = new Vector3()` style becomes `Vec3& out`
  parameters, same as the TS signatures.
- Do not "improve" the algorithm. If TS and C++ semantics diverge
  (e.g. `||` on doubles, `Math.floor` on negatives, integer division),
  record it in `docs/deviations.md`.

## Math layer (already written, do not change its semantics)

- `include/loco/math.h`: `Vec3`, `Quat`, `Mat4` with THREE.js semantics.
- Quaternion convention (pinned by `tests/test_math.cpp`):
  `a.multiply(b)` == `a * b` applies **b first, then a** (Hamilton product).
  UE note: re-check against `FQuat::operator*` before swapping types in a
  UE project (see `docs/ue-port.md`).
- `include/loco/rig/node.h`: minimal `Object3D` (`position` / `quaternion` /
  `scale`, `parent` / `children`, `matrix` / `matrixWorld`,
  `updateWorldMatrix`, `getWorldPosition`, `getWorldQuaternion`,
  `applyMatrix4`). TS `Bone` is `loco::Node` (`using Bone = Node`).

## Ground detector

- `include/loco/terrain/ground_detector.h` ports the TS interface
  (`GroundHit`, `castDown`, `kInsideSearch`, `kInsideTolerance`).
- The TS `RaycastGroundDetector` raycasts THREE meshes — there are no meshes
  in this port. Tests implement the interface over analytic heightfields
  (`tests/helpers/terrains.*`); a UE project implements it with line traces.
  `StaticGroundDetector` is ported over a height function (see its worker
  brief). Record the decision in `docs/deviations.md`.

## Tests

- Harness: `tests/test_harness.h` (`LOCO_TEST`, `LOCO_CHECK`,
  `LOCO_CHECK_NEAR`, `LOCO_CHECK_FINITE`). No gtest.
- One binary `loco_tests`; run `./loco_tests [substring-filter]`.
- Build: `cmake -S . -B build && cmake --build build -j4 && ./build/loco_tests`
  (ASan+UBSan on by default; `-DLOCO_SANITIZERS=OFF` to disable).
- Test skeleton: `tests/data/skeleton_data.h` (generated from the TS test
  model `modelos/human_mix_propio.glb` by `tools/dump_skeleton.mjs`).
  Test helpers in `tests/helpers/` port `tests/helpers/*.ts` from the TS repo
  (`sim.ts` incl. `Recorder`, `terrains.ts`, `proportions.ts`, ...).
- The 40 TS behavior tests are the acceptance suite: port them all
  (`docs.test.ts` and other meta tests may be skipped — record which).
  Golden: `tests/golden/*.json` from the TS repo, compared at 1e-6 m;
  record the measured max deviation per scenario.

## Git

- Workers: do NOT run git commands (parallel writers share one tree).
  The coordinator commits after integration.
- Local commits only, never push a remote.
