// Foundation pins for the config layer.
#include "loco/config.h"
#include "loco/presets.h"
#include "test_harness.h"

using namespace loco;

LOCO_TEST(config_defaults) {
  const ProceduralHumanConfig& d = defaultConfig();
  LOCO_CHECK_NEAR(d.walkSpeed, 1.4, 0);
  LOCO_CHECK_NEAR(d.runSpeed, 5.0, 0);
  LOCO_CHECK_NEAR(d.stepFrequency, 1.9, 0);
  LOCO_CHECK_NEAR(d.dutyFactor, 0.61, 0);
  LOCO_CHECK(!d.stepWidth.has_value());  // null by default
  LOCO_CHECK_NEAR(d.arriveRadius, 0.05, 0);
  LOCO_CHECK_NEAR(d.maxWalkTurnAngle, 75, 0);
  LOCO_CHECK_NEAR(d.headingLockRadius, 0.4, 0);
  LOCO_CHECK_NEAR(d.stopTolerance, 0.1, 0);
  LOCO_CHECK_NEAR(kReferenceLegLength, 0.8789660528788095, 0);
}

LOCO_TEST(config_resolve_and_validate) {
  ProceduralHumanConfig out;
  std::vector<std::string> problems;
  LOCO_CHECK(resolveConfig({{"walkSpeed", 1.0}, {"stepWidth", 0.25}}, out, problems));
  LOCO_CHECK_NEAR(out.walkSpeed, 1.0, 0);
  LOCO_CHECK(out.stepWidth.has_value());
  LOCO_CHECK_NEAR(out.stepWidth.value(), 0.25, 0);
  LOCO_CHECK_NEAR(out.runSpeed, 5.0, 0);  // untouched defaults survive
  // stepWidth back to null.
  LOCO_CHECK(resolveConfig({{"stepWidth", nullptr}}, out, problems));
  LOCO_CHECK(!out.stepWidth.has_value());
  // Unknown key is rejected.
  LOCO_CHECK(!resolveConfig({{"walkSped", 1.0}}, out, problems));
  LOCO_CHECK(!problems.empty());
  // Out-of-range values are rejected.
  LOCO_CHECK(!resolveConfig({{"dutyFactor", 1.5}}, out, problems));
  LOCO_CHECK(!resolveConfig({{"runSpeed", 1.0}}, out, problems));  // < walkSpeed
  LOCO_CHECK(!resolveConfig({{"stepWidth", -0.1}}, out, problems));
  LOCO_CHECK(!resolveConfig({{"walkSpeed", 0.0}}, out, problems));
}

LOCO_TEST(config_scale) {
  ProceduralHumanConfig c = defaultConfig();
  ProceduralHumanConfig s = scaleConfig(c, 2.0, false);
  LOCO_CHECK_NEAR(s.stepLength, 1.6, 0);
  LOCO_CHECK_NEAR(s.walkSpeed, 1.4, 0);  // speeds untouched without geometric
  LOCO_CHECK_NEAR(s.kneePoleDistance, 1.2, 0);
  ProceduralHumanConfig g = scaleConfig(c, 2.0, true);
  LOCO_CHECK_NEAR(g.walkSpeed, 2.8, 0);
  LOCO_CHECK_NEAR(g.gravity, 19.62, 0);
  LOCO_CHECK_NEAR(g.leanPerAcceleration, 2.0, 0);  // divided
  LOCO_CHECK_NEAR(g.stepLength, 1.6, 0);
}

LOCO_TEST(config_presets) {
  const auto& presets = stylePresets();
  LOCO_CHECK(presets.count("tired") == 1);
  LOCO_CHECK(presets.count("sneaky") == 1);
  LOCO_CHECK(presets.count("athletic") == 1);
  LOCO_CHECK(presets.count("heavy") == 1);
  ProceduralHumanConfig out;
  std::vector<std::string> problems;
  LOCO_CHECK(resolveConfig(presets.at("tired"), out, problems));
  LOCO_CHECK_NEAR(out.walkSpeed, 0.8, 0);
  LOCO_CHECK_NEAR(out.stepLength, 0.55, 0);
  LOCO_CHECK(resolveConfig(presets.at("heavy"), out, problems));
  LOCO_CHECK(out.stepWidth.has_value());
  LOCO_CHECK_NEAR(out.stepWidth.value(), 0.3, 0);
}
