// Port of the simulation half of tests/basicControls.test.ts (TS:
// "controles básicos (capa sobre la configuración)").
//
// The unit half (neutral changes nothing, i18n labels, each control moves
// exactly its declared params, out-of-range clamping, extremes are valid
// configs) is already covered by tests/test_debug.cpp
// (basic_controls_table, basic_controls_neutral_changes_nothing,
// basic_controls_each_moves_exactly_its_params,
// basic_controls_out_of_range_clamped,
// basic_controls_extremes_are_valid_configs). This file ports only the
// per-extreme 22 s walk/trot/turn/jump/arrive simulations, which have no
// counterpart there.
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "helpers/sim.h"
#include "loco/config.h"
#include "loco/procedural_human.h"
#include "loco/tuning/basic_controls.h"
#include "test_harness.h"

using namespace loco;
using namespace loco::test;

namespace {

void cleanExtreme(const BasicControls& values) {
  WorldOptions opts;
  opts.human.config = applyBasicControls(defaultConfig(), values);
  World world = createWorld(opts);
  ProceduralHuman& human = *world.human;
  const ProceduralHumanConfig c = human.config;
  const double jog = std::min(c.jogSpeed, c.runSpeed);
  bool arrived = false;
  human.onArrive([&](const ArriveEvent&) { arrived = true; });
  Recorder r = simulate(world, 22,
                        {{0, [&](ProceduralHuman& h) { h.setTargetSpeed(c.walkSpeed); }},
                         {3, [&](ProceduralHuman& h) { h.setTargetSpeed(jog); }},
                         {5, [&](ProceduralHuman& h) { h.setTargetHeading(M_PI / 2); }},
                         {7, [&](ProceduralHuman& h) { h.jump(); }},
                         {9, [&](ProceduralHuman& h) {
                            h.moveTo(Vec3(h.position().x - 4, 0, h.position().z + 2));
                          }}});
  LOCO_CHECK(r.finiteOK);
  LOCO_CHECK(r.alternates());
  LOCO_CHECK(r.slip < 1e-6);
  LOCO_CHECK(r.stanceIK < 0.001);
  LOCO_CHECK(r.toeClearance > -0.005);
  LOCO_CHECK(r.hipDrop > -0.4);
  LOCO_CHECK(arrived);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
}

void one(BasicControlName name, double value) { cleanExtreme({{name, value}}); }

}  // namespace

// Each control at its minimum and at its maximum (the full range is tested).
LOCO_TEST(ts_basiccontrols_tempo_min) { one(BasicControlName::kTempo, controlInfo(BasicControlName::kTempo).min); }
LOCO_TEST(ts_basiccontrols_tempo_max) { one(BasicControlName::kTempo, controlInfo(BasicControlName::kTempo).max); }
LOCO_TEST(ts_basiccontrols_stride_min) { one(BasicControlName::kStride, controlInfo(BasicControlName::kStride).min); }
LOCO_TEST(ts_basiccontrols_stride_max) { one(BasicControlName::kStride, controlInfo(BasicControlName::kStride).max); }
LOCO_TEST(ts_basiccontrols_stepheight_min) { one(BasicControlName::kStepHeight, controlInfo(BasicControlName::kStepHeight).min); }
LOCO_TEST(ts_basiccontrols_stepheight_max) { one(BasicControlName::kStepHeight, controlInfo(BasicControlName::kStepHeight).max); }
LOCO_TEST(ts_basiccontrols_knees_min) { one(BasicControlName::kKnees, controlInfo(BasicControlName::kKnees).min); }
LOCO_TEST(ts_basiccontrols_knees_max) { one(BasicControlName::kKnees, controlInfo(BasicControlName::kKnees).max); }
LOCO_TEST(ts_basiccontrols_hipsway_min) { one(BasicControlName::kHipSway, controlInfo(BasicControlName::kHipSway).min); }
LOCO_TEST(ts_basiccontrols_hipsway_max) { one(BasicControlName::kHipSway, controlInfo(BasicControlName::kHipSway).max); }
LOCO_TEST(ts_basiccontrols_armswing_min) { one(BasicControlName::kArmSwing, controlInfo(BasicControlName::kArmSwing).min); }
LOCO_TEST(ts_basiccontrols_armswing_max) { one(BasicControlName::kArmSwing, controlInfo(BasicControlName::kArmSwing).max); }
LOCO_TEST(ts_basiccontrols_armspread_min) { one(BasicControlName::kArmSpread, controlInfo(BasicControlName::kArmSpread).min); }
LOCO_TEST(ts_basiccontrols_armspread_max) { one(BasicControlName::kArmSpread, controlInfo(BasicControlName::kArmSpread).max); }
LOCO_TEST(ts_basiccontrols_armforward_min) { one(BasicControlName::kArmForward, controlInfo(BasicControlName::kArmForward).min); }
LOCO_TEST(ts_basiccontrols_armforward_max) { one(BasicControlName::kArmForward, controlInfo(BasicControlName::kArmForward).max); }
LOCO_TEST(ts_basiccontrols_lean_min) { one(BasicControlName::kLean, controlInfo(BasicControlName::kLean).min); }
LOCO_TEST(ts_basiccontrols_lean_max) { one(BasicControlName::kLean, controlInfo(BasicControlName::kLean).max); }
LOCO_TEST(ts_basiccontrols_looseness_min) { one(BasicControlName::kLooseness, controlInfo(BasicControlName::kLooseness).min); }
LOCO_TEST(ts_basiccontrols_looseness_max) { one(BasicControlName::kLooseness, controlInfo(BasicControlName::kLooseness).max); }
LOCO_TEST(ts_basiccontrols_agility_min) { one(BasicControlName::kAgility, controlInfo(BasicControlName::kAgility).min); }
LOCO_TEST(ts_basiccontrols_agility_max) { one(BasicControlName::kAgility, controlInfo(BasicControlName::kAgility).max); }
LOCO_TEST(ts_basiccontrols_naturalness_min) { one(BasicControlName::kNaturalness, controlInfo(BasicControlName::kNaturalness).min); }
LOCO_TEST(ts_basiccontrols_naturalness_max) { one(BasicControlName::kNaturalness, controlInfo(BasicControlName::kNaturalness).max); }
LOCO_TEST(ts_basiccontrols_intensity_min) { one(BasicControlName::kIntensity, controlInfo(BasicControlName::kIntensity).min); }
LOCO_TEST(ts_basiccontrols_intensity_max) { one(BasicControlName::kIntensity, controlInfo(BasicControlName::kIntensity).max); }

// Realistic combinations of several controls.
LOCO_TEST(ts_basiccontrols_energetic) {
  cleanExtreme({{BasicControlName::kTempo, 1.3},
                {BasicControlName::kStride, 1.1},
                {BasicControlName::kStepHeight, 1.4},
                {BasicControlName::kArmSwing, 1.5},
                {BasicControlName::kAgility, 1.6},
                {BasicControlName::kLean, 6},
                {BasicControlName::kIntensity, 1.4}});
}
LOCO_TEST(ts_basiccontrols_tranquil) {
  cleanExtreme({{BasicControlName::kTempo, 0.7},
                {BasicControlName::kStride, 0.85},
                {BasicControlName::kStepHeight, 0.7},
                {BasicControlName::kHipSway, 0.6},
                {BasicControlName::kArmSwing, 0.5},
                {BasicControlName::kLooseness, 1.5},
                {BasicControlName::kAgility, 0.6},
                {BasicControlName::kIntensity, 0.7}});
}
