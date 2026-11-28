// Port of tests/presets.test.ts (TS: "estilos de marcha (presets)").
//
// C++ adaptations (see docs/deviations_tests.md):
// - TS throws ConfigError; C++ returns bool + problems (validateConfig /
//   applyPreset / createProceduralHuman returning nullptr).
// - TS `assert.deepEqual({...human.config}, {...defaultConfig})` after
//   applyPreset('default'): C++ has no operator== on ProceduralHumanConfig,
//   so the test checks every key the heavy preset changes (the only keys
//   that could differ) plus stepWidth and the planner width.
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "helpers/sim.h"
#include "loco/config.h"
#include "loco/presets.h"
#include "loco/procedural_human.h"
#include "test_harness.h"

using namespace loco;
using namespace loco::test;

namespace {

double patchValue(const ConfigPatch& patch, const std::string& key, double fallback = 0) {
  for (const auto& [name, value] : patch) {
    if (name == key && std::holds_alternative<double>(value)) return std::get<double>(value);
  }
  return fallback;
}

double plannerWidth(ProceduralHuman& human) {
  Vec3 l, r;
  human.locomotion.planner.homePosition(Side::kLeft, l);
  human.locomotion.planner.homePosition(Side::kRight, r);
  return horizontalDistance(l, r);
}

// Every key the heavy preset changes (from src/presets.ts).
const char* kHeavyKeys[] = {"walkSpeed",       "runSpeed",       "acceleration",   "deceleration",
                            "stepFrequency",   "minStepFrequency", "stepLength",   "stepWidth",
                            "stepHeight",      "heelStrikeAngle",  "lateralShift", "pelvisObliquity",
                            "pelvisRotation",  "armAbduction",     "idleArmAbduction", "armSwing",
                            "jumpSpeed",       "turnSpeed"};

double cfgByName(const ProceduralHumanConfig& c, const std::string& k) {
#define KV(name) \
  if (k == #name) return c.name;
  KV(walkSpeed) KV(runSpeed) KV(acceleration) KV(deceleration) KV(stepFrequency) KV(minStepFrequency)
  KV(stepLength) KV(stepHeight) KV(heelStrikeAngle) KV(lateralShift) KV(pelvisObliquity)
  KV(pelvisRotation) KV(armAbduction) KV(idleArmAbduction) KV(armSwing) KV(jumpSpeed) KV(turnSpeed)
#undef KV
  return 0;
}

void cleanWalk(const std::string& name) {
  WorldOptions opts;
  opts.human.preset = name;
  World world = createWorld(opts);
  ProceduralHuman& human = *world.human;
  const ProceduralHumanConfig& c = human.config;
  const double jog = std::min(c.jogSpeed, c.runSpeed);
  bool arrived = false;
  human.onArrive([&](const ArriveEvent&) { arrived = true; });
  const Recorder r = simulate(world, 22,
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
  LOCO_CHECK(std::abs(r.maxSpeed - jog) < 1e-6);
  LOCO_CHECK(arrived);
  LOCO_CHECK(human.gaitMode() == GaitMode::kIdle);
}

}  // namespace

LOCO_TEST(ts_presets_all_valid) {
  std::vector<std::string> problems;
  for (const auto& [name, patch] : stylePresets()) {
    LOCO_CHECK(validateConfig(patch, problems));
  }
}

LOCO_TEST(ts_presets_apply_at_create) {
  WorldOptions opts;
  opts.human.preset = "tired";
  opts.human.config = {{"walkSpeed", 0.9}};
  World world = createWorld(opts);
  ProceduralHuman& human = *world.human;
  LOCO_CHECK_NEAR(human.config.stepLength, patchValue(stylePresets().at("tired"), "stepLength"), 0);
  LOCO_CHECK_NEAR(human.config.walkSpeed, 0.9, 0);
}

LOCO_TEST(ts_presets_unknown) {
  World world = createWorld();
  ProceduralHumanOptions opts = WorldOptions().human;
  opts.model = world.model;
  opts.mapping = mixamoMapping;
  opts.ground = world.terrain.get();
  opts.preset = "zombie";
  std::vector<std::string> problems;
  LOCO_CHECK(createProceduralHuman(opts, &problems) == nullptr);
  LOCO_CHECK(!problems.empty());
}

LOCO_TEST(ts_presets_apply_runtime) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  const double restWidth = plannerWidth(human);
  std::vector<std::string> problems;
  LOCO_CHECK(human.applyPreset("heavy", {}, &problems));
  LOCO_CHECK_NEAR(human.config.lateralShift, patchValue(stylePresets().at("heavy"), "lateralShift"), 0);
  LOCO_CHECK(std::abs(plannerWidth(human) - patchValue(stylePresets().at("heavy"), "stepWidth")) < 1e-9);
  LOCO_CHECK(human.applyPreset("default", {}, &problems));
  for (const char* key : kHeavyKeys) {
    if (std::string(key) == "stepWidth") continue;
    LOCO_CHECK_NEAR(cfgByName(human.config, key), cfgByName(defaultConfig(), key), 0);
  }
  LOCO_CHECK(!human.config.stepWidth.has_value());
  LOCO_CHECK(std::abs(plannerWidth(human) - restWidth) < 1e-9);
}

LOCO_TEST(ts_presets_tired_clean_walk) { cleanWalk("tired"); }
LOCO_TEST(ts_presets_sneaky_clean_walk) { cleanWalk("sneaky"); }
LOCO_TEST(ts_presets_athletic_clean_walk) { cleanWalk("athletic"); }
LOCO_TEST(ts_presets_heavy_clean_walk) { cleanWalk("heavy"); }

LOCO_TEST(ts_presets_scaled_model_width) {
  WorldOptions opts;
  opts.modelScale = 0.6;
  opts.human.preset = "heavy";
  World world = createWorld(opts);
  ProceduralHuman& human = *world.human;
  LOCO_CHECK(std::abs(plannerWidth(human) - patchValue(stylePresets().at("heavy"), "stepWidth") * 0.6) <
             1e-6 * 0.18);
}
