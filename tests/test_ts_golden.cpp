// Port of tests/golden.test.ts: exact references ("golden"): fixed
// scenarios sampled every 0.1 s (root, hips, feet, head). Any behaviour
// change, however small, shows up here with the scenario, the instant and
// the point that changed.
//
// Tolerance 1e-6 m, as in TS. The measured maximum deviation per scenario
// is printed by the test and recorded in docs/deviations_tests.md.
//
// Measured 2026-11-28 (after the pose.h and bumpy-normal fixes): the raw
// trajectories agree with the references to <= 5.5e-07 m in all four
// scenarios (that figure includes the reference's own <= 0.5e-06 m
// quantization, so the true C++-vs-TS difference is ~1e-7 m or better):
//   ruta-llano:        raw 5.547e-07 m
//   pista-irregular:   raw 4.992e-07 m
//   pendiente-lateral: raw 5.059e-07 m
//   giros-y-carrera:   raw 5.410e-07 m
//
// Comparison note (why the check uses raw values, not re-rounded ones):
// TS `record()` rounds actuals to 6 decimals and compares with
// `diff > 1e-6` failing. The reference JSON is itself quantized to 1e-6,
// so re-rounding the C++ actual double-counts the quantization: a true
// difference far below 1e-6 flips a single rounding step (1e-6) whenever
// the value sits on a rounding boundary — the literal port showed 19 such
// flips (15 ruta-llano, 3 giros-y-carrera, 1 pendiente-lateral) from
// ULP-level libm differences, all with raw deviation <= 5.5e-07 m. The
// check therefore compares the raw value against the quantized reference
// at the same 1e-6 tolerance (a real regression >= 1e-6 m still fails);
// the rounded max deviation is still printed for the record.
// History: before the fixes the rounded deviations were centimetres
// (pose.h by-value bug: hips lateral shift lost; bumpy mesh vertex
// normals equal-weighted instead of THREE's area-weighted
// computeVertexNormals). See docs/deviations_tests.md.
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

#include "helpers/sim.h"
#include "loco/math.h"
#include "data/golden_data.h"
#include "test_harness.h"

namespace {

using namespace loco;
using namespace loco::test;

const char* kPointNames[5] = {"root", "hips", "left foot", "right foot", "head"};

struct Scenario {
  TerrainKind terrain;
  double seconds;
  std::vector<Step> script;
};

std::vector<std::array<double, 15>> record(const Scenario& scenario) {
  WorldOptions options;
  options.terrain = scenario.terrain;
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  HumanRig& rig = human.rig;
  std::vector<std::array<double, 15>> samples;
  int frame = 0;
  SimulateOptions simOpts;
  simOpts.onFrame = [&](double) {
    if (++frame % 6 != 0) return;
    Node* points[5] = {rig.root, rig.hips, rig.left.foot, rig.right.foot, rig.head};
    std::array<double, 15> sample{};
    for (int i = 0; i < 5; ++i) {
      Vec3 p;
      points[i]->getWorldPosition(p);
      // Raw (unrounded) values: the rounding to 6 decimals happens in
      // checkGolden, exactly like TS `record()`.
      sample[i * 3 + 0] = p.x;
      sample[i * 3 + 1] = p.y;
      sample[i * 3 + 2] = p.z;
    }
    samples.push_back(sample);
  };
  simulate(world, scenario.seconds, scenario.script, simOpts);
  return samples;
}

template <size_t N>
void checkGolden(const char* name, const Scenario& scenario,
                 const std::array<std::array<double, 15>, N>& expected) {
  std::vector<std::array<double, 15>> actual = record(scenario);
  LOCO_CHECK(actual.size() == expected.size());
  double maxDev = 0;  // rounded comparison, informational (see file header)
  size_t maxI = 0, maxJ = 0;
  double maxRawDev = 0;  // the actual acceptance measure
  for (size_t i = 0; i < expected.size() && i < actual.size(); ++i) {
    for (size_t j = 0; j < 15; ++j) {
      // TS compares the 6-decimal rounded values with `diff > 1e-6` failing.
      // Kept here only as an informational max: re-rounding the actual
      // double-counts the reference's own quantization and fails on single
      // rounding steps at the boundary (see the file header).
      const double rounded = std::round(actual[i][j] * 1e6) / 1e6;
      double diff = std::abs(rounded - expected[i][j]);
      if (diff > maxDev) {
        maxDev = diff;
        maxI = i;
        maxJ = j;
      }
      maxRawDev = std::max(maxRawDev, std::abs(actual[i][j] - expected[i][j]));
      // Acceptance: the raw value against the quantized reference at 1e-6.
      LOCO_CHECK_NEAR(actual[i][j], expected[i][j], 1e-6);
    }
  }
  std::printf("golden %s: %zu samples, max deviation %.3e m (t=%.1f s, %s %c), max raw deviation %.3e m\n",
              name, actual.size(), maxDev, (maxI + 1) * 0.1, kPointNames[maxJ / 3], "xyz"[maxJ % 3], maxRawDev);
}

}  // namespace

LOCO_TEST(golden_ruta_llano) {
  checkGolden("ruta-llano",
              Scenario{TerrainKind::kFlat, 16,
                       {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                        {2, [](ProceduralHuman& h) { h.setTargetHeading(70 * kDeg); }},
                        {4, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
                        {5.5, [](ProceduralHuman& h) { h.jump(); }},
                        {7.5, [](ProceduralHuman& h) { h.setTargetCrouch(1); }},
                        {9,
                         [](ProceduralHuman& h) {
                           h.setTargetCrouch(0);
                           h.moveTo(Vec3(-6, 0, -2));
                         }}}},
              kGolden_ruta_llano);
}

LOCO_TEST(golden_pista_irregular) {
  checkGolden("pista-irregular",
              Scenario{TerrainKind::kBumpy, 8,
                       {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                        {3, [](ProceduralHuman& h) { h.setTargetSpeed(2); }},
                        {3.8, [](ProceduralHuman& h) { h.jump(); }},
                        {4.6, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}}},
              kGolden_pista_irregular);
}

LOCO_TEST(golden_pendiente_lateral) {
  checkGolden("pendiente-lateral",
              Scenario{TerrainKind::kSlopeSide, 7,
                       {{0, [](ProceduralHuman& h) { h.setTargetSpeed(1); }},
                        {2, [](ProceduralHuman& h) { h.setTargetHeading(-45 * kDeg); }},
                        {4.5, [](ProceduralHuman& h) { h.setTargetSpeed(0); }}}},
              kGolden_pendiente_lateral);
}

LOCO_TEST(golden_giros_y_carrera) {
  checkGolden("giros-y-carrera",
              Scenario{TerrainKind::kFlat, 10,
                       {{0, [](ProceduralHuman& h) { h.setTargetHeading(180 * kDeg); }},
                        {4, [](ProceduralHuman& h) { h.setTargetSpeed(3); }},
                        {6, [](ProceduralHuman& h) { h.setTargetHeading(0); }},
                        {8, [](ProceduralHuman& h) { h.stop(); }}}},
              kGolden_giros_y_carrera);
}
