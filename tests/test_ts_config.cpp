// Port of tests/config.test.ts (TS: "configuración").
//
// C++ adaptations (see docs/deviations_tests.md):
// - TS throws ConfigError; C++ resolveConfig/validateConfig/setConfig return
//   bool and fill a problems vector. `problemsOf` below is the C++ equivalent.
// - `Object.isFrozen(defaultConfig)` has no C++ counterpart: defaultConfig()
//   returns a const reference, which is the same guarantee by construction.
// - A non-numeric string value ('1') cannot be expressed in C++: ConfigValue
//   is variant<double, nullptr_t>, so the type system already rejects it; the
//   NaN half of that test is ported.
// - TS console.warn for construction-only params becomes human.warnings
//   (ProceduralHuman::setConfig pushes the warning there, once per value
//   change); the TS RangeError for bad constructor options becomes a nullptr
//   return + problems from createProceduralHuman.
#include <cmath>
#include <limits>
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

// Value of a config field by name (the TS tests iterate LENGTH_PARAMS etc.;
// C++ has no by-name accessor, so the test carries this table).
double cfgValue(const ProceduralHumanConfig& c, const std::string& k) {
#define KV(name) \
  if (k == #name) return c.name;
  KV(walkSpeed) KV(runSpeed) KV(jogSpeed) KV(runStartSpeed) KV(runTransition)
  KV(acceleration) KV(deceleration) KV(gravity) KV(maxLateralAcceleration)
  KV(leanPerAcceleration) KV(armInertia) KV(trunkInertia) KV(headInertia)
  KV(stepLength) KV(stepHeight) KV(ankleBack) KV(jogStepLength) KV(jogStepHeight)
  KV(runStepLength) KV(runStepHeight) KV(runCrouch) KV(runBounce) KV(crouchDepth)
  KV(crouchHipBack) KV(narrowWidth) KV(narrowStepWidth) KV(ledgeWidth) KV(ledgeStepWidth)
  KV(jumpCrouch) KV(jumpTuck) KV(maxLandingDip) KV(idleStepThreshold) KV(toeClearance)
  KV(maxExtraStepHeight) KV(maxStepUp) KV(maxStepDown) KV(maxGapStep) KV(maxGapJump)
  KV(maxGapJumpRun) KV(groundProbeHeight) KV(groundProbeDepth) KV(footProbeHeight)
  KV(footProbeDepth) KV(footProbeTolerance) KV(kneePoleDistance) KV(shoulderForward)
  KV(arriveRadius) KV(headingLockRadius) KV(stopTolerance) KV(touchCurveRadius)
  KV(stepFrequency) KV(speedEasing) KV(turnSpeed) KV(heelLiftAngle) KV(dutyFactor)
  KV(landingAbsorb) KV(crouchMaxSpeed) KV(narrowMaxSpeed) KV(ledgeMaxSpeed) KV(jumpSpeed)
#undef KV
  if (k == "stepWidth") return c.stepWidth.value_or(std::numeric_limits<double>::quiet_NaN());
  return std::numeric_limits<double>::quiet_NaN();
}

const char* kLengthParams[] = {
    "stepLength", "stepWidth", "stepHeight", "ankleBack", "jogStepLength", "jogStepHeight",
    "runStepLength", "runStepHeight", "runCrouch", "runBounce", "crouchDepth", "crouchHipBack",
    "narrowWidth", "narrowStepWidth", "ledgeWidth", "ledgeStepWidth", "jumpCrouch", "jumpTuck",
    "maxLandingDip", "idleStepThreshold", "toeClearance", "maxExtraStepHeight", "maxStepUp",
    "maxStepDown", "maxGapStep", "maxGapJump", "maxGapJumpRun", "groundProbeHeight",
    "groundProbeDepth", "footProbeHeight", "footProbeDepth", "footProbeTolerance",
    "kneePoleDistance", "shoulderForward", "arriveRadius", "headingLockRadius", "stopTolerance",
    "touchCurveRadius",
};
const char* kSpeedParams[] = {"walkSpeed", "runSpeed",     "jogSpeed",       "runStartSpeed",
                               "runTransition", "crouchMaxSpeed", "narrowMaxSpeed", "ledgeMaxSpeed",
                               "jumpSpeed"};
const char* kAccelerationParams[] = {"acceleration", "deceleration", "gravity", "maxLateralAcceleration"};
const char* kPerAccelerationParams[] = {"leanPerAcceleration", "armInertia", "trunkInertia", "headInertia"};

bool contains(const std::vector<std::string>& problems, const std::string& text) {
  for (const std::string& p : problems) {
    if (p.find(text) != std::string::npos) return true;
  }
  return false;
}

}  // namespace

LOCO_TEST(ts_config_partial) {
  ProceduralHumanConfig c;
  std::vector<std::string> problems;
  LOCO_CHECK(resolveConfig({{"walkSpeed", 1.2}, {"jumpSpeed", 4.0}}, c, problems));
  LOCO_CHECK_NEAR(c.walkSpeed, 1.2, 0);
  LOCO_CHECK_NEAR(c.jumpSpeed, 4.0, 0);
  LOCO_CHECK_NEAR(c.stepLength, defaultConfig().stepLength, 0);
  LOCO_CHECK_NEAR(defaultConfig().walkSpeed, 1.4, 0);
}

LOCO_TEST(ts_config_unknown_names) {
  ProceduralHumanConfig c;
  std::vector<std::string> problems;
  LOCO_CHECK(!resolveConfig({{"stepLenght", 0.8}}, c, problems));
  LOCO_CHECK(contains(problems, "stepLenght"));
}

LOCO_TEST(ts_config_non_numeric) {
  ProceduralHumanConfig c;
  std::vector<std::string> problems;
  // NaN is rejected; a string value cannot be expressed in C++ (ConfigValue
  // is variant<double, nullptr_t>), so only the NaN half is ported.
  LOCO_CHECK(!resolveConfig({{"jumpSpeed", std::numeric_limits<double>::quiet_NaN()}}, c, problems));
  LOCO_CHECK(problems.size() == 1);
  // stepWidth admits null.
  LOCO_CHECK(resolveConfig({{"stepWidth", nullptr}}, c, problems));
}

LOCO_TEST(ts_config_rejects_ranges) {
  ProceduralHumanConfig c;
  std::vector<std::string> problems;
  LOCO_CHECK(!resolveConfig({{"gravity", -1.0}, {"dutyFactor", 1.5}, {"walkSpeed", 6.0},
                             {"minStepFrequency", 3.0}},
                            c, problems));
  LOCO_CHECK(problems.size() == 4);
}

LOCO_TEST(ts_config_validate_on_base) {
  ProceduralHumanConfig base;
  std::vector<std::string> problems;
  LOCO_CHECK(resolveConfig({{"runSpeed", 5.0}}, base, problems));
  std::vector<std::string> p2;
  LOCO_CHECK(validateConfig({{"walkSpeed", 4.0}}, base, p2));
  LOCO_CHECK(!validateConfig({{"walkSpeed", 6.0}}, base, p2));
}

LOCO_TEST(ts_config_scale_lengths_only) {
  ProceduralHumanConfig c;
  std::vector<std::string> problems;
  LOCO_CHECK(resolveConfig({{"stepWidth", 0.2}}, c, problems));
  ProceduralHumanConfig s = scaleConfig(c, 0.5);
  for (const char* key : kLengthParams) {
    double expected = (std::string(key) == "stepWidth" ? 0.2 : cfgValue(defaultConfig(), key)) * 0.5;
    LOCO_CHECK_NEAR(cfgValue(s, key), expected, 0);
  }
  LOCO_CHECK_NEAR(s.walkSpeed, defaultConfig().walkSpeed, 0);
  LOCO_CHECK_NEAR(s.gravity, defaultConfig().gravity, 0);
  LOCO_CHECK_NEAR(s.heelLiftAngle, defaultConfig().heelLiftAngle, 0);
  LOCO_CHECK(!scaleConfig(defaultConfig(), 2.0).stepWidth.has_value());
}

LOCO_TEST(ts_config_scale_geometric) {
  ProceduralHumanConfig c = scaleConfig(defaultConfig(), 0.5, true);
  for (const char* key : kLengthParams) {
    if (std::string(key) == "stepWidth") continue;  // null in the default
    LOCO_CHECK_NEAR(cfgValue(c, key), cfgValue(defaultConfig(), key) * 0.5, 0);
  }
  for (const char* key : kSpeedParams) LOCO_CHECK_NEAR(cfgValue(c, key), cfgValue(defaultConfig(), key) * 0.5, 0);
  for (const char* key : kAccelerationParams)
    LOCO_CHECK_NEAR(cfgValue(c, key), cfgValue(defaultConfig(), key) * 0.5, 0);
  for (const char* key : kPerAccelerationParams)
    LOCO_CHECK_NEAR(cfgValue(c, key), cfgValue(defaultConfig(), key) / 0.5, 0);
  // No meters in them: frequencies, times, angles, fractions stay.
  for (const char* key : {"stepFrequency", "speedEasing", "turnSpeed", "heelLiftAngle", "dutyFactor", "landingAbsorb"})
    LOCO_CHECK_NEAR(cfgValue(c, key), cfgValue(defaultConfig(), key), 0);
}

LOCO_TEST(ts_config_set_config_runtime) {
  World world = createWorld();
  ProceduralHuman& human = *world.human;
  std::vector<std::string> problems;
  LOCO_CHECK(human.setConfig({{"walkSpeed", 0.7}}, &problems));
  LOCO_CHECK_NEAR(human.config.walkSpeed, 0.7, 0);
  LOCO_CHECK_NEAR(human.locomotion.config.walkSpeed, 0.7, 0);
  // Atomic on error: walkSpeed stays 0.7.
  LOCO_CHECK(!human.setConfig({{"walkSpeed", 0.5}, {"dutyFactor", 2.0}}, &problems));
  LOCO_CHECK_NEAR(human.config.walkSpeed, 0.7, 0);

  // Construction-only param warns once (in human.warnings, not console.warn).
  LOCO_CHECK(human.setConfig({{"kneePoleDistance", 0.5}}, &problems));
  LOCO_CHECK(human.setConfig({{"kneePoleDistance", 0.5}}, &problems));  // same value: no warning
  int count = 0;
  for (const std::string& w : human.warnings) {
    if (w.find("kneePoleDistance") != std::string::npos) count++;
  }
  LOCO_CHECK(count == 1);
}

LOCO_TEST(ts_config_invalid_constructor_options) {
  // TS throws RangeError; C++ createProceduralHuman returns nullptr + problems.
  World world = createWorld();
  ProceduralHumanOptions badScale = WorldOptions().human;
  badScale.model = world.model;
  badScale.mapping = mixamoMapping;
  badScale.ground = world.terrain.get();
  badScale.bodyScale = -1.0;
  std::vector<std::string> problems;
  LOCO_CHECK(createProceduralHuman(badScale, &problems) == nullptr);
  LOCO_CHECK(!problems.empty());

  ProceduralHumanOptions badStep = WorldOptions().human;
  badStep.model = world.model;
  badStep.mapping = mixamoMapping;
  badStep.ground = world.terrain.get();
  badStep.maxTimeStep = 0;
  problems.clear();
  LOCO_CHECK(createProceduralHuman(badStep, &problems) == nullptr);
  LOCO_CHECK(!problems.empty());
}
