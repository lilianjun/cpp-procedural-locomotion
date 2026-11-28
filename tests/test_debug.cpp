// Tests for the debug helpers, basic controls and i18n.
// Ports of src/debug/*, src/tuning/basicControls.ts and src/i18n.ts.
// Expected values are computed from the TS formulas / constants.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "loco/body/body_controller.h"
#include "loco/config.h"
#include "loco/debug/debug.h"
#include "loco/debug/gait_diagram.h"
#include "loco/i18n.h"
#include "loco/locomotion/foot_target.h"
#include "loco/locomotion/footstep_planner.h"
#include "loco/locomotion/gait_controller.h"
#include "loco/locomotion/locomotion_config.h"
#include "loco/presets.h"
#include "loco/rig/human_rig.h"
#include "loco/terrain/foot_placement.h"
#include "loco/terrain/ground_detector.h"
#include "loco/tuning/basic_controls.h"
#include "test_harness.h"

using namespace loco;

namespace {

void checkVecNear(const Vec3& actual, const Vec3& expected, double tol) {
  LOCO_CHECK_NEAR(actual.x, expected.x, tol);
  LOCO_CHECK_NEAR(actual.y, expected.y, tol);
  LOCO_CHECK_NEAR(actual.z, expected.z, tol);
}

// --- Config value by name (for the basic-controls "changed" checks) --------
struct ConfigField {
  const char* name;
  double ProceduralHumanConfig::* member;
};

const ConfigField kConfigFields[] = {
{"walkSpeed", &ProceduralHumanConfig::walkSpeed},
{"runSpeed", &ProceduralHumanConfig::runSpeed},
{"jogSpeed", &ProceduralHumanConfig::jogSpeed},
{"runStartSpeed", &ProceduralHumanConfig::runStartSpeed},
{"runTransition", &ProceduralHumanConfig::runTransition},
{"acceleration", &ProceduralHumanConfig::acceleration},
{"deceleration", &ProceduralHumanConfig::deceleration},
{"speedEasing", &ProceduralHumanConfig::speedEasing},
{"stepFrequency", &ProceduralHumanConfig::stepFrequency},
{"minStepFrequency", &ProceduralHumanConfig::minStepFrequency},
{"stepLength", &ProceduralHumanConfig::stepLength},
{"stepHeight", &ProceduralHumanConfig::stepHeight},
{"dutyFactor", &ProceduralHumanConfig::dutyFactor},
{"walkLandingLead", &ProceduralHumanConfig::walkLandingLead},
{"jogStepFrequency", &ProceduralHumanConfig::jogStepFrequency},
{"jogStepLength", &ProceduralHumanConfig::jogStepLength},
{"jogDutyFactor", &ProceduralHumanConfig::jogDutyFactor},
{"jogStepHeight", &ProceduralHumanConfig::jogStepHeight},
{"jogLean", &ProceduralHumanConfig::jogLean},
{"jogArmSwing", &ProceduralHumanConfig::jogArmSwing},
{"runStepFrequency", &ProceduralHumanConfig::runStepFrequency},
{"runStepLength", &ProceduralHumanConfig::runStepLength},
{"runDutyFactor", &ProceduralHumanConfig::runDutyFactor},
{"runStepHeight", &ProceduralHumanConfig::runStepHeight},
{"runHeelLiftAngle", &ProceduralHumanConfig::runHeelLiftAngle},
{"runHeelStrikeAngle", &ProceduralHumanConfig::runHeelStrikeAngle},
{"runCrouch", &ProceduralHumanConfig::runCrouch},
{"runBounce", &ProceduralHumanConfig::runBounce},
{"runLandingLead", &ProceduralHumanConfig::runLandingLead},
{"runLean", &ProceduralHumanConfig::runLean},
{"walkLean", &ProceduralHumanConfig::walkLean},
{"ankleBack", &ProceduralHumanConfig::ankleBack},
{"idleArmAbduction", &ProceduralHumanConfig::idleArmAbduction},
{"idleElbowBend", &ProceduralHumanConfig::idleElbowBend},
{"idleArmForward", &ProceduralHumanConfig::idleArmForward},
{"runArmAbduction", &ProceduralHumanConfig::runArmAbduction},
{"runElbowBend", &ProceduralHumanConfig::runElbowBend},
{"runArmSwing", &ProceduralHumanConfig::runArmSwing},
{"runElbowSwingBend", &ProceduralHumanConfig::runElbowSwingBend},
{"runArmInward", &ProceduralHumanConfig::runArmInward},
{"crouchDepth", &ProceduralHumanConfig::crouchDepth},
{"crouchHipBack", &ProceduralHumanConfig::crouchHipBack},
{"crouchPelvisTilt", &ProceduralHumanConfig::crouchPelvisTilt},
{"crouchLean", &ProceduralHumanConfig::crouchLean},
{"crouchElbowBend", &ProceduralHumanConfig::crouchElbowBend},
{"crouchArmForward", &ProceduralHumanConfig::crouchArmForward},
{"crouchMaxSpeed", &ProceduralHumanConfig::crouchMaxSpeed},
{"crouchRate", &ProceduralHumanConfig::crouchRate},
{"narrowWidth", &ProceduralHumanConfig::narrowWidth},
{"narrowStepWidth", &ProceduralHumanConfig::narrowStepWidth},
{"narrowMaxSpeed", &ProceduralHumanConfig::narrowMaxSpeed},
{"narrowArmAbduction", &ProceduralHumanConfig::narrowArmAbduction},
{"narrowElbowBend", &ProceduralHumanConfig::narrowElbowBend},
{"narrowArmForward", &ProceduralHumanConfig::narrowArmForward},
{"narrowArmSwing", &ProceduralHumanConfig::narrowArmSwing},
{"narrowArmTilt", &ProceduralHumanConfig::narrowArmTilt},
{"narrowTouchRelax", &ProceduralHumanConfig::narrowTouchRelax},
{"narrowGaze", &ProceduralHumanConfig::narrowGaze},
{"narrowRate", &ProceduralHumanConfig::narrowRate},
{"ledgeWidth", &ProceduralHumanConfig::ledgeWidth},
{"ledgeStepWidth", &ProceduralHumanConfig::ledgeStepWidth},
{"ledgeMaxSpeed", &ProceduralHumanConfig::ledgeMaxSpeed},
{"ledgeKneeBend", &ProceduralHumanConfig::ledgeKneeBend},
{"ledgeArmAbduction", &ProceduralHumanConfig::ledgeArmAbduction},
{"ledgeArmForward", &ProceduralHumanConfig::ledgeArmForward},
{"ledgeElbowBend", &ProceduralHumanConfig::ledgeElbowBend},
{"ledgeGaze", &ProceduralHumanConfig::ledgeGaze},
{"ledgeRate", &ProceduralHumanConfig::ledgeRate},
{"gravity", &ProceduralHumanConfig::gravity},
{"jumpSpeed", &ProceduralHumanConfig::jumpSpeed},
{"jumpCrouch", &ProceduralHumanConfig::jumpCrouch},
{"jumpToeOff", &ProceduralHumanConfig::jumpToeOff},
{"jumpTuck", &ProceduralHumanConfig::jumpTuck},
{"jumpLandingPrep", &ProceduralHumanConfig::jumpLandingPrep},
{"landingAbsorb", &ProceduralHumanConfig::landingAbsorb},
{"maxLandingDip", &ProceduralHumanConfig::maxLandingDip},
{"landingTime", &ProceduralHumanConfig::landingTime},
{"liftFraction", &ProceduralHumanConfig::liftFraction},
{"plantFraction", &ProceduralHumanConfig::plantFraction},
{"heelLiftAngle", &ProceduralHumanConfig::heelLiftAngle},
{"heelStrikeAngle", &ProceduralHumanConfig::heelStrikeAngle},
{"variation", &ProceduralHumanConfig::variation},
{"standKneeBend", &ProceduralHumanConfig::standKneeBend},
{"stanceKneeBend", &ProceduralHumanConfig::stanceKneeBend},
{"loadingKneeBend", &ProceduralHumanConfig::loadingKneeBend},
{"idleStepThreshold", &ProceduralHumanConfig::idleStepThreshold},
{"idleTurnThreshold", &ProceduralHumanConfig::idleTurnThreshold},
{"turnSpeed", &ProceduralHumanConfig::turnSpeed},
{"turnAcceleration", &ProceduralHumanConfig::turnAcceleration},
{"maxLateralAcceleration", &ProceduralHumanConfig::maxLateralAcceleration},
{"maxTurnPerStep", &ProceduralHumanConfig::maxTurnPerStep},
{"turnSlowdown", &ProceduralHumanConfig::turnSlowdown},
{"lateralShift", &ProceduralHumanConfig::lateralShift},
{"lateralShiftResponse", &ProceduralHumanConfig::lateralShiftResponse},
{"toeClearance", &ProceduralHumanConfig::toeClearance},
{"maxExtraStepHeight", &ProceduralHumanConfig::maxExtraStepHeight},
{"maxStepUp", &ProceduralHumanConfig::maxStepUp},
{"maxStepDown", &ProceduralHumanConfig::maxStepDown},
{"maxSlope", &ProceduralHumanConfig::maxSlope},
{"maxGapStep", &ProceduralHumanConfig::maxGapStep},
{"maxGapJump", &ProceduralHumanConfig::maxGapJump},
{"maxGapJumpRun", &ProceduralHumanConfig::maxGapJumpRun},
{"groundProbeHeight", &ProceduralHumanConfig::groundProbeHeight},
{"groundProbeDepth", &ProceduralHumanConfig::groundProbeDepth},
{"footProbeHeight", &ProceduralHumanConfig::footProbeHeight},
{"footProbeDepth", &ProceduralHumanConfig::footProbeDepth},
{"footProbeTolerance", &ProceduralHumanConfig::footProbeTolerance},
{"kneePoleDistance", &ProceduralHumanConfig::kneePoleDistance},
{"pelvisRotation", &ProceduralHumanConfig::pelvisRotation},
{"pelvisObliquity", &ProceduralHumanConfig::pelvisObliquity},
{"pelvisTilt", &ProceduralHumanConfig::pelvisTilt},
{"pelvisTiltSwing", &ProceduralHumanConfig::pelvisTiltSwing},
{"pelvisFrequency", &ProceduralHumanConfig::pelvisFrequency},
{"pelvisDamping", &ProceduralHumanConfig::pelvisDamping},
{"spineCounterRotation", &ProceduralHumanConfig::spineCounterRotation},
{"chestCounterRotation", &ProceduralHumanConfig::chestCounterRotation},
{"chestRollShare", &ProceduralHumanConfig::chestRollShare},
{"leanPerAcceleration", &ProceduralHumanConfig::leanPerAcceleration},
{"maxLean", &ProceduralHumanConfig::maxLean},
{"headStabilization", &ProceduralHumanConfig::headStabilization},
{"headTurnLead", &ProceduralHumanConfig::headTurnLead},
{"maxHeadTurn", &ProceduralHumanConfig::maxHeadTurn},
{"chestTurnLead", &ProceduralHumanConfig::chestTurnLead},
{"maxChestTurn", &ProceduralHumanConfig::maxChestTurn},
{"maxTurnLean", &ProceduralHumanConfig::maxTurnLean},
{"trunkFrequency", &ProceduralHumanConfig::trunkFrequency},
{"trunkDamping", &ProceduralHumanConfig::trunkDamping},
{"trunkInertia", &ProceduralHumanConfig::trunkInertia},
{"shoulderTilt", &ProceduralHumanConfig::shoulderTilt},
{"headInertia", &ProceduralHumanConfig::headInertia},
{"armAbduction", &ProceduralHumanConfig::armAbduction},
{"armForward", &ProceduralHumanConfig::armForward},
{"elbowBend", &ProceduralHumanConfig::elbowBend},
{"armSwing", &ProceduralHumanConfig::armSwing},
{"elbowSwingBend", &ProceduralHumanConfig::elbowSwingBend},
{"armSwingFrequency", &ProceduralHumanConfig::armSwingFrequency},
{"armSwingDamping", &ProceduralHumanConfig::armSwingDamping},
{"armInertia", &ProceduralHumanConfig::armInertia},
{"shoulderSwing", &ProceduralHumanConfig::shoulderSwing},
{"shoulderDrop", &ProceduralHumanConfig::shoulderDrop},
{"shoulderForward", &ProceduralHumanConfig::shoulderForward},
{"forearmFrequency", &ProceduralHumanConfig::forearmFrequency},
{"handFrequency", &ProceduralHumanConfig::handFrequency},
{"fingerCurl", &ProceduralHumanConfig::fingerCurl},
{"fingerFrequency", &ProceduralHumanConfig::fingerFrequency},
{"touchReachTime", &ProceduralHumanConfig::touchReachTime},
{"touchReleaseTime", &ProceduralHumanConfig::touchReleaseTime},
{"touchHoldTime", &ProceduralHumanConfig::touchHoldTime},
{"touchMaxReach", &ProceduralHumanConfig::touchMaxReach},
{"touchCooldown", &ProceduralHumanConfig::touchCooldown},
{"touchCurveRadius", &ProceduralHumanConfig::touchCurveRadius},
{"arriveRadius", &ProceduralHumanConfig::arriveRadius},
{"maxWalkTurnAngle", &ProceduralHumanConfig::maxWalkTurnAngle},
{"headingLockRadius", &ProceduralHumanConfig::headingLockRadius},
{"stopTolerance", &ProceduralHumanConfig::stopTolerance},
};

double configValue(const ProceduralHumanConfig& config, const std::string& key) {
  for (const ConfigField& f : kConfigFields) {
    if (key == f.name) return config.*(f.member);
  }
  LOCO_CHECK(false);  // unknown config key
  return 0;
}

double patchValue(const ConfigPatch& patch, const std::string& key) {
  for (const auto& [name, value] : patch) {
    if (name == key) return std::get<double>(value);
  }
  LOCO_CHECK(false);  // key not in the patch
  return 0;
}

/** Parameters whose value changes w.r.t. `base`, sorted. */
std::vector<std::string> changedKeys(const ProceduralHumanConfig& base, const BasicControls& values) {
  const ConfigPatch patch = applyBasicControls(base, values);
  std::vector<std::string> out;
  for (const auto& [key, value] : patch) {
    if (std::fabs(std::get<double>(value) - configValue(base, key)) > 1e-12) out.push_back(key);
  }
  std::sort(out.begin(), out.end());
  return out;
}

std::vector<std::string> sorted(std::vector<std::string> v) {
  std::sort(v.begin(), v.end());
  return v;
}

// --- Synthetic rig (same shape as tests/test_feet.cpp) ---------------------
// Character root at the origin, hips at y=0.9, ankles at y=0.08, toes at
// y=0.02, z=+0.12 ahead of the ankle. All rotations identity.

class FlatGround : public GroundDetector {
 public:
  bool castDown(const Vec3& origin, double maxDistance, GroundHit& out) override {
    const double distance = origin.y;  // ground y = 0
    if (distance > maxDistance) return false;
    out.point.set(origin.x, 0, origin.z);
    out.normal.set(0, 1, 0);
    out.distance = distance;
    return true;
  }
};

LegBones addLeg(Node* hips, double x, bool withToe) {
  auto thigh = std::make_unique<Node>("UpLeg");
  thigh->position.set(x, 0, 0);
  auto shin = std::make_unique<Node>("Leg");
  shin->position.set(0, -0.45, 0);
  auto foot = std::make_unique<Node>("Foot");
  foot->position.set(0, -0.37, 0);
  LegBones leg;
  leg.thigh = thigh.get();
  leg.shin = shin.get();
  leg.foot = foot.get();
  if (withToe) {
    auto toeBone = std::make_unique<Node>("ToeBase");
    toeBone->position.set(0, -0.06, 0.12);
    leg.toe = toeBone.get();
    foot->add(std::move(toeBone));
  }
  shin->add(std::move(foot));
  thigh->add(std::move(shin));
  hips->add(std::move(thigh));
  return leg;
}

struct SimpleRig {
  std::unique_ptr<Node> root;
  Node* hips = nullptr;
  HumanRig rig;
};

SimpleRig buildSimpleRig(bool withToe = true) {
  SimpleRig s;
  s.root = std::make_unique<Node>("Root");
  auto hips = std::make_unique<Node>("Hips");
  hips->position.set(0, 0.9, 0);
  s.hips = hips.get();
  s.rig.left = addLeg(s.hips, -0.09, withToe);
  s.rig.right = addLeg(s.hips, 0.09, withToe);
  s.rig.hips = s.hips;
  s.rig.root = s.root.get();
  s.root->add(std::move(hips));
  s.root->updateWorldMatrix(true, true);
  return s;
}

struct PlannerFixture {
  SimpleRig rig;
  FlatGround ground;
  FootPlacement leftPl;
  FootPlacement rightPl;
  LocomotionConfig config;
  FootstepPlanner planner;
  PlannerFixture()
      : rig(buildSimpleRig()),
        leftPl(&ground, rig.root.get(), rig.rig.left),
        rightPl(&ground, rig.root.get(), rig.rig.right),
        planner(rig.rig, {&leftPl, &rightPl}, config, Vec3(0, 0, 1)) {}
};

}  // namespace

// --- i18n -------------------------------------------------------------------

LOCO_TEST(i18n_text_for) {
  const LocalizedText text{"Hello", "Hola"};
  LOCO_CHECK(textFor(text, Language::kEnglish) == "Hello");
  LOCO_CHECK(textFor(text, Language::kSpanish) == "Hola");
  LOCO_CHECK(std::string(languageCode(Language::kEnglish)) == "en");
  LOCO_CHECK(std::string(languageCode(Language::kSpanish)) == "es");
}

// --- basicControls: the table ----------------------------------------------

LOCO_TEST(basic_controls_table) {
  const std::vector<BasicControlInfo>& controls = basicControls();
  LOCO_CHECK(controls.size() == 13);
  const char* names[] = {"tempo",     "stride",    "stepHeight", "knees",    "hipSway",
                         "armSwing",  "armSpread", "armForward", "lean",     "looseness",
                         "agility",   "naturalness", "intensity"};
  for (int i = 0; i < 13; ++i) {
    LOCO_CHECK(std::string(basicControlName(controls[static_cast<std::size_t>(i)].name)) == names[i]);
  }
  // Every control has a non-empty label and description in both languages,
  // and the two languages differ.
  for (const BasicControlInfo& c : controls) {
    LOCO_CHECK(!c.label.en.empty() && !c.label.es.empty());
    LOCO_CHECK(c.label.en != c.label.es);
    LOCO_CHECK(!c.description.en.empty() && !c.description.es.empty());
    LOCO_CHECK(c.description.en != c.description.es);
    LOCO_CHECK(c.min < c.max);
    LOCO_CHECK(c.neutral >= c.min && c.neutral <= c.max);
    LOCO_CHECK(!c.params.empty());
  }
  // Exact kinds / ranges / neutrals, as in the TS table.
  const BasicControlInfo& tempo = controlInfo(BasicControlName::kTempo);
  LOCO_CHECK(tempo.kind == BasicControlKind::kFactor);
  LOCO_CHECK_NEAR(tempo.min, 0.6, 0);
  LOCO_CHECK_NEAR(tempo.max, 1.6, 0);
  LOCO_CHECK_NEAR(tempo.neutral, 1, 0);
  LOCO_CHECK(tempo.params ==
             std::vector<std::string>({"walkSpeed", "runSpeed", "jogSpeed", "runStartSpeed",
                                       "runTransition", "crouchMaxSpeed", "stepFrequency",
                                       "minStepFrequency", "jogStepFrequency", "runStepFrequency"}));
  const BasicControlInfo& stride = controlInfo(BasicControlName::kStride);
  LOCO_CHECK_NEAR(stride.min, 0.7, 0);
  LOCO_CHECK_NEAR(stride.max, 1.2, 0);
  LOCO_CHECK(stride.params ==
             std::vector<std::string>({"stepLength", "jogStepLength", "runStepLength",
                                       "stepFrequency", "minStepFrequency", "jogStepFrequency",
                                       "runStepFrequency"}));
  const BasicControlInfo& stepHeight = controlInfo(BasicControlName::kStepHeight);
  LOCO_CHECK_NEAR(stepHeight.min, 0.3, 0);
  LOCO_CHECK_NEAR(stepHeight.max, 2, 0);
  LOCO_CHECK(stepHeight.params ==
             std::vector<std::string>({"stepHeight", "jogStepHeight", "runStepHeight",
                                       "heelLiftAngle", "runHeelLiftAngle", "heelStrikeAngle",
                                       "runHeelStrikeAngle"}));
  const BasicControlInfo& knees = controlInfo(BasicControlName::kKnees);
  LOCO_CHECK_NEAR(knees.min, 0, 0);
  LOCO_CHECK_NEAR(knees.max, 2, 0);
  LOCO_CHECK(knees.params ==
             std::vector<std::string>({"stanceKneeBend", "loadingKneeBend", "runCrouch"}));
  const BasicControlInfo& hipSway = controlInfo(BasicControlName::kHipSway);
  LOCO_CHECK_NEAR(hipSway.max, 2.5, 0);
  LOCO_CHECK(hipSway.params ==
             std::vector<std::string>({"lateralShift", "pelvisRotation", "pelvisObliquity",
                                       "pelvisTiltSwing", "runBounce"}));
  const BasicControlInfo& armSwing = controlInfo(BasicControlName::kArmSwing);
  LOCO_CHECK_NEAR(armSwing.max, 2.5, 0);
  LOCO_CHECK(armSwing.params ==
             std::vector<std::string>({"armSwing", "jogArmSwing", "runArmSwing", "elbowSwingBend",
                                       "runElbowSwingBend", "shoulderSwing"}));
  const BasicControlInfo& armSpread = controlInfo(BasicControlName::kArmSpread);
  LOCO_CHECK(armSpread.kind == BasicControlKind::kDegrees);
  LOCO_CHECK_NEAR(armSpread.min, -5, 0);
  LOCO_CHECK_NEAR(armSpread.max, 20, 0);
  LOCO_CHECK_NEAR(armSpread.neutral, 0, 0);
  LOCO_CHECK(armSpread.params ==
             std::vector<std::string>({"idleArmAbduction", "armAbduction", "runArmAbduction"}));
  const BasicControlInfo& armForward = controlInfo(BasicControlName::kArmForward);
  LOCO_CHECK_NEAR(armForward.min, -15, 0);
  LOCO_CHECK_NEAR(armForward.max, 15, 0);
  LOCO_CHECK(armForward.params == std::vector<std::string>({"idleArmForward", "armForward"}));
  const BasicControlInfo& lean = controlInfo(BasicControlName::kLean);
  LOCO_CHECK_NEAR(lean.min, -10, 0);
  LOCO_CHECK_NEAR(lean.max, 25, 0);
  LOCO_CHECK(lean.params == std::vector<std::string>({"walkLean", "jogLean", "runLean"}));
  const BasicControlInfo& looseness = controlInfo(BasicControlName::kLooseness);
  LOCO_CHECK_NEAR(looseness.min, 0.5, 0);
  LOCO_CHECK_NEAR(looseness.max, 2, 0);
  LOCO_CHECK(looseness.params ==
             std::vector<std::string>({"pelvisFrequency", "trunkFrequency", "armSwingFrequency",
                                       "forearmFrequency", "handFrequency", "fingerFrequency",
                                       "armInertia", "trunkInertia", "headInertia"}));
  const BasicControlInfo& agility = controlInfo(BasicControlName::kAgility);
  LOCO_CHECK_NEAR(agility.min, 0.4, 0);
  LOCO_CHECK_NEAR(agility.max, 2.5, 0);
  LOCO_CHECK(agility.params ==
             std::vector<std::string>({"acceleration", "deceleration", "turnSpeed",
                                       "turnAcceleration", "speedEasing"}));
  const BasicControlInfo& naturalness = controlInfo(BasicControlName::kNaturalness);
  LOCO_CHECK_NEAR(naturalness.min, 0, 0);
  LOCO_CHECK_NEAR(naturalness.max, 3, 0);
  LOCO_CHECK(naturalness.params == std::vector<std::string>({"variation"}));
  const BasicControlInfo& intensity = controlInfo(BasicControlName::kIntensity);
  LOCO_CHECK_NEAR(intensity.min, 0, 0);
  LOCO_CHECK_NEAR(intensity.max, 1.75, 0);
  LOCO_CHECK_NEAR(intensity.neutral, 1, 0);
  // Union of stepHeight + knees + hipSway + armSwing, in that order (21 params).
  LOCO_CHECK(intensity.params.size() == 21);
  LOCO_CHECK(intensity.params ==
             std::vector<std::string>(
                 {"stepHeight", "jogStepHeight", "runStepHeight", "heelLiftAngle",
                  "runHeelLiftAngle", "heelStrikeAngle", "runHeelStrikeAngle", "stanceKneeBend",
                  "loadingKneeBend", "runCrouch", "lateralShift", "pelvisRotation",
                  "pelvisObliquity", "pelvisTiltSwing", "runBounce", "armSwing", "jogArmSwing",
                  "runArmSwing", "elbowSwingBend", "runElbowSwingBend", "shoulderSwing"}));
  // Spot-check labels.
  LOCO_CHECK(tempo.label.en == "Tempo" && tempo.label.es == "Ritmo");
  LOCO_CHECK(stepHeight.label.en == "Step height" && stepHeight.label.es == "Altura del paso");
  LOCO_CHECK(intensity.label.en == "Intensity" && intensity.label.es == "Intensidad");
}

LOCO_TEST(basic_controls_neutral_changes_nothing) {
  const ProceduralHumanConfig& def = defaultConfig();
  LOCO_CHECK(changedKeys(def, {}).empty());
  LOCO_CHECK(changedKeys(def, neutralBasicControls()).empty());
  // Neither on top of a style preset.
  ProceduralHumanConfig heavy = def;
  applyPatch(heavy, stylePresets().at("heavy"));
  LOCO_CHECK(changedKeys(heavy, {}).empty());
  LOCO_CHECK(changedKeys(heavy, neutralBasicControls()).empty());
  // Missing values are neutral; NaN / infinite values are neutral too.
  LOCO_CHECK(changedKeys(def, {{BasicControlName::kTempo,
                                std::numeric_limits<double>::quiet_NaN()}})
                 .empty());
  LOCO_CHECK(changedKeys(def, {{BasicControlName::kTempo,
                                std::numeric_limits<double>::infinity()}})
                 .empty());
  // neutralBasicControls holds all 13 controls at their neutral value.
  const std::map<BasicControlName, double> neutral = neutralBasicControls();
  LOCO_CHECK(neutral.size() == 13);
  for (const BasicControlInfo& c : basicControls()) {
    LOCO_CHECK_NEAR(neutral.at(c.name), c.neutral, 0);
  }
}

LOCO_TEST(basic_controls_each_moves_exactly_its_params) {
  const ProceduralHumanConfig& base = defaultConfig();
  for (const BasicControlInfo& c : basicControls()) {
    const double value = c.neutral + (c.max - c.neutral) / 2;
    LOCO_CHECK(changedKeys(base, {{c.name, value}}) == sorted(c.params));
  }
}

LOCO_TEST(basic_controls_out_of_range_clamped) {
  const ProceduralHumanConfig& base = defaultConfig();
  for (const BasicControlInfo& c : basicControls()) {
    const ConfigPatch hi = applyBasicControls(base, {{c.name, c.max * 10 + 10}});
    const ConfigPatch atMax = applyBasicControls(base, {{c.name, c.max}});
    LOCO_CHECK(hi.size() == atMax.size());
    for (std::size_t i = 0; i < hi.size(); ++i) {
      LOCO_CHECK(hi[i].first == atMax[i].first);
      LOCO_CHECK(std::get<double>(hi[i].second) == std::get<double>(atMax[i].second));
    }
    const ConfigPatch lo = applyBasicControls(base, {{c.name, c.min - 100}});
    const ConfigPatch atMin = applyBasicControls(base, {{c.name, c.min}});
    LOCO_CHECK(lo.size() == atMin.size());
    for (std::size_t i = 0; i < lo.size(); ++i) {
      LOCO_CHECK(lo[i].first == atMin[i].first);
      LOCO_CHECK(std::get<double>(lo[i].second) == std::get<double>(atMin[i].second));
    }
  }
}

LOCO_TEST(basic_controls_roll_angle_and_intensity) {
  const ProceduralHumanConfig& base = defaultConfig();
  // stepHeight at max (2): foot roll sqrt(2) > 1, angles approach the caps.
  ConfigPatch patch = applyBasicControls(base, {{BasicControlName::kStepHeight, 2}});
  LOCO_CHECK_NEAR(patchValue(patch, "stepHeight"), 0.045 * 2, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "heelLiftAngle"), 70 - (70 - 55) / std::sqrt(2.0), 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "runHeelLiftAngle"), 70 - (70 - 45) / std::sqrt(2.0), 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "heelStrikeAngle"), 35 - (35 - 20) / std::sqrt(2.0), 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "runHeelStrikeAngle"), 35 - (35 - 2) / std::sqrt(2.0), 1e-12);
  // stepHeight at min (0.3): foot roll sqrt(0.3) < 1, angles scale proportionally.
  patch = applyBasicControls(base, {{BasicControlName::kStepHeight, 0.3}});
  LOCO_CHECK_NEAR(patchValue(patch, "heelLiftAngle"), 55 * std::sqrt(0.3), 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "heelStrikeAngle"), 20 * std::sqrt(0.3), 1e-12);
  // intensity 1.75 scales the amplitudes (capped by each control's max).
  patch = applyBasicControls(base, {{BasicControlName::kIntensity, 1.75}});
  LOCO_CHECK_NEAR(patchValue(patch, "stepHeight"), 0.045 * 1.75, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "stanceKneeBend"), 12 * 1.75, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "lateralShift"), std::min(0.25 * 1.75, 1.0), 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "armSwing"), 15 * 1.75, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "heelLiftAngle"), 70 - (70 - 55) / std::sqrt(1.75), 1e-12);
  // tempo / stride arithmetic.
  patch = applyBasicControls(base, {{BasicControlName::kTempo, 1.2},
                                    {BasicControlName::kStride, 1.1}});
  LOCO_CHECK_NEAR(patchValue(patch, "walkSpeed"), 1.4 * 1.2, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "stepFrequency"), (1.9 * 1.2) / 1.1, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "stepLength"), 0.8 * 1.1, 1e-12);
  // armSpread never goes inwards; lean adds degrees.
  patch = applyBasicControls(base, {{BasicControlName::kArmSpread, -5},
                                    {BasicControlName::kLean, 6}});
  LOCO_CHECK_NEAR(patchValue(patch, "idleArmAbduction"), std::max(10.0 - 5, 0.0), 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "armAbduction"), std::max(6.0 - 5, 0.0), 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "walkLean"), 0.0 + 6, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "jogLean"), 10.0 + 6, 1e-12);
  // looseness: frequencies / , inertias * ; agility: speedEasing / .
  patch = applyBasicControls(base, {{BasicControlName::kLooseness, 1.5},
                                    {BasicControlName::kAgility, 1.6}});
  LOCO_CHECK_NEAR(patchValue(patch, "pelvisFrequency"), 2.5 / 1.5, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "armInertia"), 2.0 * 1.5, 1e-12);
  LOCO_CHECK_NEAR(patchValue(patch, "speedEasing"), 0.35 / 1.6, 1e-12);
  // The patch returns only the moved parameters, in TS literal order (57).
  LOCO_CHECK(applyBasicControls(base, {}).size() == 57);
  LOCO_CHECK(applyBasicControls(base, {}).front().first == "walkSpeed");
  LOCO_CHECK(applyBasicControls(base, {}).back().first == "variation");
}

LOCO_TEST(basic_controls_extremes_are_valid_configs) {
  const ProceduralHumanConfig& base = defaultConfig();
  std::vector<BasicControls> extremes;
  for (const BasicControlInfo& c : basicControls()) {
    extremes.push_back({{c.name, c.min}});
    extremes.push_back({{c.name, c.max}});
  }
  extremes.push_back({{BasicControlName::kTempo, 1.3},
                      {BasicControlName::kStride, 1.1},
                      {BasicControlName::kStepHeight, 1.4},
                      {BasicControlName::kArmSwing, 1.5},
                      {BasicControlName::kAgility, 1.6},
                      {BasicControlName::kLean, 6},
                      {BasicControlName::kIntensity, 1.4}});
  extremes.push_back({{BasicControlName::kTempo, 0.7},
                      {BasicControlName::kStride, 0.85},
                      {BasicControlName::kStepHeight, 0.7},
                      {BasicControlName::kHipSway, 0.6},
                      {BasicControlName::kArmSwing, 0.5},
                      {BasicControlName::kLooseness, 1.5},
                      {BasicControlName::kAgility, 0.6},
                      {BasicControlName::kIntensity, 0.7}});
  BasicControls allMin, allMax;
  for (const BasicControlInfo& c : basicControls()) {
    allMin[c.name] = c.min;
    allMax[c.name] = c.max;
  }
  extremes.push_back(allMin);
  extremes.push_back(allMax);
  for (const BasicControls& values : extremes) {
    std::vector<std::string> problems;
    LOCO_CHECK(validateConfig(applyBasicControls(base, values), base, problems));
    if (!problems.empty()) {
      for (const std::string& p : problems) std::fprintf(stderr, "  problem: %s\n", p.c_str());
    }
  }
}

// --- FootDebug ---------------------------------------------------------------

FootGroundState makeFootState(bool grounded, bool toeGrounded, bool usedToe) {
  FootGroundState s;
  s.grounded = grounded;
  s.hit.point.set(0.1, 0.02, 0.3);
  s.hit.normal.set(0, 1, 0);
  s.hit.distance = 0.48;
  s.rayOrigin.set(0.1, 0.5, 0.3);
  s.rayEnd.set(0.1, -0.1, 0.3);
  s.toeGrounded = toeGrounded;
  s.toeHit.point.set(0.12, 0.02, 0.42);
  s.toeHit.normal.set(0, 1, 0);
  s.toeRayOrigin.set(0.12, 0.5, 0.42);
  s.toeRayEnd.set(0.12, -0.1, 0.42);
  s.usedToe = usedToe;
  s.ankleTarget.set(0.1, 0.08, 0.3);
  return s;
}

LOCO_TEST(foot_debug_grounded_toe_used) {
  const FootGroundState s = makeFootState(true, true, true);
  FootDebug dbg(s);
  LOCO_CHECK(dbg.draw.lines.size() == 2);
  LOCO_CHECK(dbg.draw.points.size() == 3);
  LOCO_CHECK(dbg.draw.arrows.size() == 1);
  // Heel ray: origin -> hit point, green.
  checkVecNear(dbg.draw.lines[0].a, Vec3(0.1, 0.5, 0.3), 0);
  checkVecNear(dbg.draw.lines[0].b, Vec3(0.1, 0.02, 0.3), 0);
  LOCO_CHECK(dbg.draw.lines[0].color == 0x7cff7c);
  // Toe ray: origin -> toe hit, blue (the toe was used to tilt the foot).
  checkVecNear(dbg.draw.lines[1].a, Vec3(0.12, 0.5, 0.42), 0);
  checkVecNear(dbg.draw.lines[1].b, Vec3(0.12, 0.02, 0.42), 0);
  LOCO_CHECK(dbg.draw.lines[1].color == 0x40c4ff);
  // Hit markers visible at the hit points; target octahedron at the ankle target.
  LOCO_CHECK(dbg.draw.points[0].visible);
  checkVecNear(dbg.draw.points[0].p, Vec3(0.1, 0.02, 0.3), 0);
  LOCO_CHECK_NEAR(dbg.draw.points[0].size, 0.012, 0);
  LOCO_CHECK(dbg.draw.points[1].visible);
  checkVecNear(dbg.draw.points[1].p, Vec3(0.12, 0.02, 0.42), 0);
  LOCO_CHECK(dbg.draw.points[1].color == 0x40c4ff);
  LOCO_CHECK(dbg.draw.points[2].visible);
  checkVecNear(dbg.draw.points[2].p, Vec3(0.1, 0.08, 0.3), 0);
  LOCO_CHECK_NEAR(dbg.draw.points[2].size, 0.03, 0);
  LOCO_CHECK(dbg.draw.points[2].shape == DebugPointShape::kOctahedron);
  LOCO_CHECK(dbg.draw.points[2].color == 0xff5252);
  // Normal arrow at the hit, pointing up.
  LOCO_CHECK(dbg.draw.arrows[0].visible);
  checkVecNear(dbg.draw.arrows[0].origin, Vec3(0.1, 0.02, 0.3), 0);
  checkVecNear(dbg.draw.arrows[0].direction, Vec3(0, 1, 0), 0);
  LOCO_CHECK_NEAR(dbg.draw.arrows[0].length, 0.15, 0);
  LOCO_CHECK(dbg.draw.arrows[0].color == 0xffeb3b);
  // visible flag propagates to the draw.
  dbg.visible = false;
  dbg.update();
  LOCO_CHECK(!dbg.draw.visible);
}

LOCO_TEST(foot_debug_no_ground) {
  const FootGroundState s = makeFootState(false, false, false);
  FootDebug dbg(s);
  // Rays end at the ray ends, red.
  checkVecNear(dbg.draw.lines[0].b, Vec3(0.1, -0.1, 0.3), 0);
  LOCO_CHECK(dbg.draw.lines[0].color == 0xff5252);
  checkVecNear(dbg.draw.lines[1].b, Vec3(0.12, -0.1, 0.42), 0);
  LOCO_CHECK(dbg.draw.lines[1].color == 0xff5252);
  // Hit markers and normal hidden; the ankle target is still shown.
  LOCO_CHECK(!dbg.draw.points[0].visible);
  LOCO_CHECK(!dbg.draw.points[1].visible);
  LOCO_CHECK(!dbg.draw.arrows[0].visible);
  LOCO_CHECK(dbg.draw.points[2].visible);
  checkVecNear(dbg.draw.points[2].p, Vec3(0.1, 0.08, 0.3), 0);
}

LOCO_TEST(foot_debug_toe_grounded_not_used_is_green) {
  const FootGroundState s = makeFootState(true, true, false);
  FootDebug dbg(s);
  LOCO_CHECK(dbg.draw.lines[1].color == 0x7cff7c);
  LOCO_CHECK(dbg.draw.points[1].color == 0x7cff7c);
  LOCO_CHECK(dbg.draw.points[1].visible);
}

// --- GaitDiagram -------------------------------------------------------------

LOCO_TEST(gait_diagram_idle_default_english) {
  GaitController g(defaultConfig());
  GaitDiagram diagram(g);
  LOCO_CHECK_NEAR(diagram.markerPercent(), 5.5, 1e-9);
  // phase is (0.61 - 0.5) / 2 = 0.05499999999999999, so toFixed(2) is "0.05"
  // (in JS too: ((0.61 - 0.5) / 2).toFixed(2) === "0.05").
  LOCO_CHECK(diagram.labelText() == "Gait: IDLE \u00b7 phase 0.05 \u00b7 0.00 steps/s");
  LOCO_CHECK(diagram.sideName(Side::kLeft) == "Left");
  LOCO_CHECK(diagram.sideName(Side::kRight) == "Right");
  // Left stance 0 -> 61%; right stance wraps (50 -> 111%).
  LOCO_CHECK(diagram.stanceGradient(Side::kLeft) ==
             "linear-gradient(90deg, #2a2d33 0%, #4fc3f7 0%, #4fc3f7 61%, #2a2d33 61%)");
  LOCO_CHECK(diagram.stanceGradient(Side::kRight) ==
             "linear-gradient(90deg, #ffb74d 11%, #2a2d33 11%, #2a2d33 50%, #ffb74d 50%)");
}

LOCO_TEST(gait_diagram_spanish_and_walk) {
  GaitController g(defaultConfig());
  GaitDiagram diagram(g, {Language::kSpanish});
  LOCO_CHECK(diagram.labelText() == "Gait: IDLE \u00b7 fase 0.05 \u00b7 0.00 pasos/s");
  LOCO_CHECK(diagram.sideName(Side::kLeft) == "Izquierdo");
  LOCO_CHECK(diagram.sideName(Side::kRight) == "Derecho");
  g.mode = GaitMode::kWalk;
  g.phase = 0.25;
  g.frequency = 1.0;
  diagram.update();
  LOCO_CHECK_NEAR(diagram.markerPercent(), 25, 0);
  LOCO_CHECK(diagram.labelText() == "Gait: WALK \u00b7 fase 0.25 \u00b7 2.00 pasos/s");
}

LOCO_TEST(gait_diagram_gradients_wrap_and_plain) {
  GaitController g(defaultConfig());
  g.duty = {0.5, 0.5};
  g.offsets = {0.25, 0.75};
  GaitDiagram diagram(g);
  // Left: start 75, end 125 -> wraps at 25.
  LOCO_CHECK(diagram.stanceGradient(Side::kLeft) ==
             "linear-gradient(90deg, #4fc3f7 25%, #2a2d33 25%, #2a2d33 75%, #4fc3f7 75%)");
  // Right: start 25, end 75 -> no wrap.
  LOCO_CHECK(diagram.stanceGradient(Side::kRight) ==
             "linear-gradient(90deg, #2a2d33 25%, #ffb74d 25%, #ffb74d 75%, #2a2d33 75%)");
}

// --- IKDebug -----------------------------------------------------------------

LOCO_TEST(ik_debug_chain_and_handles) {
  SimpleRig sr = buildSimpleRig();
  Node root("Root");
  Node* target = root.add(std::make_unique<Node>("Target"));
  target->position.set(0.2, 0.1, -0.5);
  Node* pole = root.add(std::make_unique<Node>("Pole"));
  pole->position.set(-0.3, 0.5, 0.1);
  IKDebug dbg(sr.rig.left, target, pole, 0x123456);
  LOCO_CHECK(dbg.draw.lines.size() == 3);
  LOCO_CHECK(dbg.draw.points.size() == 2);
  // Target octahedron / pole sphere at the handles' world positions.
  checkVecNear(dbg.draw.points[0].p, Vec3(0.2, 0.1, -0.5), 0);
  LOCO_CHECK_NEAR(dbg.draw.points[0].size, 0.035, 0);
  LOCO_CHECK(dbg.draw.points[0].shape == DebugPointShape::kOctahedron);
  LOCO_CHECK(dbg.draw.points[0].color == 0xff5252);
  checkVecNear(dbg.draw.points[1].p, Vec3(-0.3, 0.5, 0.1), 0);
  LOCO_CHECK_NEAR(dbg.draw.points[1].size, 0.025, 0);
  LOCO_CHECK(dbg.draw.points[1].color == 0xe040fb);
  // Chain hip -> knee -> ankle in the leg color.
  checkVecNear(dbg.draw.lines[0].a, Vec3(-0.09, 0.9, 0), 0);
  checkVecNear(dbg.draw.lines[0].b, Vec3(-0.09, 0.45, 0), 0);
  LOCO_CHECK(dbg.draw.lines[0].color == 0x123456);
  checkVecNear(dbg.draw.lines[1].a, Vec3(-0.09, 0.45, 0), 1e-12);
  checkVecNear(dbg.draw.lines[1].b, Vec3(-0.09, 0.08, 0), 1e-12);
  LOCO_CHECK(dbg.draw.lines[1].color == 0x123456);
  // Knee -> pole, magenta, half opacity.
  checkVecNear(dbg.draw.lines[2].a, Vec3(-0.09, 0.45, 0), 0);
  checkVecNear(dbg.draw.lines[2].b, Vec3(-0.3, 0.5, 0.1), 0);
  LOCO_CHECK(dbg.draw.lines[2].color == 0xe040fb);
  LOCO_CHECK_NEAR(dbg.draw.lines[2].opacity, 0.5, 0);
  // Moving a handle moves the debug output.
  target->position.set(0.3, 0.2, -0.4);
  dbg.update();
  checkVecNear(dbg.draw.points[0].p, Vec3(0.3, 0.2, -0.4), 0);
}

// --- LocomotionDebug ---------------------------------------------------------

LOCO_TEST(locomotion_debug_planted_and_swinging) {
  PlannerFixture f;
  std::array<FootTarget, 2> feet{createFootTarget(Side::kLeft), createFootTarget(Side::kRight)};
  feet[0].phase = FootPhase::kSwing;
  feet[0].swing.landing.set(-0.2, 0.08, 0.4);
  feet[0].swing.start.set(-0.072, 0.08, -0.03);
  feet[0].swing.end.set(-0.2, 0.08, 0.4);
  feet[0].swing.height = 0.1;
  feet[1].swing.landing.set(0.2, 0.08, 0.4);
  BodyState body;
  body.position.set(0, 0.9, 0);
  body.com.set(0.01, 0.95, 0.02);
  body.supportCenter.set(0, 0.08, 0.05);
  body.airborne = false;
  Vec3 velocity(0, 0, -1.4);
  LocomotionDebugSource source{feet, body, velocity, f.planner};
  LocomotionDebug dbg(source);
  // Home rings at the neutral positions.
  LOCO_CHECK(dbg.draw.rings.size() == 2);
  checkVecNear(dbg.draw.rings[0].p, Vec3(-0.072, 0.08, -0.03), 1e-9);
  LOCO_CHECK_NEAR(dbg.draw.rings[0].innerRadius, 0.04, 0);
  LOCO_CHECK_NEAR(dbg.draw.rings[0].outerRadius, 0.055, 0);
  LOCO_CHECK(dbg.draw.rings[0].color == 0x4fc3f7);
  checkVecNear(dbg.draw.rings[1].p, Vec3(0.072, 0.08, -0.03), 1e-9);
  LOCO_CHECK(dbg.draw.rings[1].color == 0xffb74d);
  // Landing: only the swinging foot's is visible.
  LOCO_CHECK(dbg.draw.points.size() == 4);
  LOCO_CHECK(dbg.draw.points[0].visible);
  checkVecNear(dbg.draw.points[0].p, Vec3(-0.2, 0.08, 0.4), 0);
  LOCO_CHECK(!dbg.draw.points[1].visible);
  // CoM projection and support center.
  checkVecNear(dbg.draw.points[2].p, Vec3(0.01, 0.91, 0.02), 0);
  LOCO_CHECK(dbg.draw.points[2].color == 0xffffff);
  checkVecNear(dbg.draw.points[3].p, Vec3(0, 0.09, 0.05), 0);
  LOCO_CHECK(dbg.draw.points[3].color == 0xe040fb);
  LOCO_CHECK(dbg.draw.points[3].shape == DebugPointShape::kOctahedron);
  // 16 arc segments for the swinging foot + the CoM line, in that order.
  LOCO_CHECK(dbg.draw.lines.size() == 17);
  for (int i = 0; i < 16; ++i) {
    Vec3 p0, p1;
    Quat q;
    evaluateSwing(feet[0].swing, static_cast<double>(i) / 16, feet[0].swing.height, p0, q);
    evaluateSwing(feet[0].swing, static_cast<double>(i + 1) / 16, feet[0].swing.height, p1, q);
    checkVecNear(dbg.draw.lines[static_cast<std::size_t>(i)].a, p0, 1e-12);
    checkVecNear(dbg.draw.lines[static_cast<std::size_t>(i)].b, p1, 1e-12);
    LOCO_CHECK(dbg.draw.lines[static_cast<std::size_t>(i)].color == 0x4fc3f7);
  }
  checkVecNear(dbg.draw.lines[16].a, Vec3(0.01, 0.95, 0.02), 0);
  checkVecNear(dbg.draw.lines[16].b, Vec3(0.01, 0.91, 0.02), 0);
  // Velocity arrow: length 0.3 + 1.4 * 0.5, from the midpoint of the homes.
  LOCO_CHECK(dbg.draw.arrows.size() == 1);
  LOCO_CHECK(dbg.draw.arrows[0].visible);
  checkVecNear(dbg.draw.arrows[0].direction, Vec3(0, 0, -1), 0);
  LOCO_CHECK_NEAR(dbg.draw.arrows[0].length, 1.0, 1e-12);
  checkVecNear(dbg.draw.arrows[0].origin, Vec3(0, 0.08, -0.03), 1e-9);
  LOCO_CHECK_NEAR(dbg.draw.arrows[0].headLength, 0.08, 0);
  LOCO_CHECK_NEAR(dbg.draw.arrows[0].headWidth, 0.05, 0);
}

LOCO_TEST(locomotion_debug_airborne_and_stopped) {
  PlannerFixture f;
  std::array<FootTarget, 2> feet{createFootTarget(Side::kLeft), createFootTarget(Side::kRight)};
  feet[0].phase = FootPhase::kSwing;
  feet[0].swing.landing.set(-0.2, 0.08, 0.4);
  feet[1].swing.landing.set(0.2, 0.08, 0.4);
  BodyState body;
  body.position.set(0, 0.9, 0);
  body.com.set(0, 0.95, 0);
  body.supportCenter.set(0, 0.08, 0);
  body.airborne = true;
  Vec3 velocity(0, 0, 0);
  LocomotionDebugSource source{feet, body, velocity, f.planner};
  LocomotionDebug dbg(source);
  // Airborne: both landing markers visible, no swing arc (only the CoM line).
  LOCO_CHECK(dbg.draw.points[0].visible);
  LOCO_CHECK(dbg.draw.points[1].visible);
  checkVecNear(dbg.draw.points[1].p, Vec3(0.2, 0.08, 0.4), 0);
  LOCO_CHECK(dbg.draw.lines.size() == 1);
  // Stopped: the velocity arrow is hidden.
  LOCO_CHECK(!dbg.draw.arrows[0].visible);
}

// --- NavigationDebug ---------------------------------------------------------

struct NavFake {
  bool active = false;
  std::optional<Vec3> target;
  std::vector<Vec3> path;
  std::size_t pathIndex = 0;
  Vec3 position;
  double groundHeight = 0;
};

LOCO_TEST(navigation_debug_inactive_and_straight) {
  NavFake fake;
  NavigationDebugSource source{fake.active, fake.target, fake.path, fake.pathIndex, fake.position,
                               fake.groundHeight};
  NavigationDebug nav(source);
  LOCO_CHECK(!nav.draw.rings[0].visible);
  LOCO_CHECK(nav.draw.lines.empty());
  LOCO_CHECK(nav.maxPoints() == 256);
  LOCO_CHECK(nav.color() == 0x66ff99);

  fake.active = true;
  fake.target = Vec3(0.5, 0, -5);
  fake.position.set(0, 0, 0);
  nav.update();
  LOCO_CHECK(nav.draw.rings[0].visible);
  checkVecNear(nav.draw.rings[0].p, Vec3(0.5, 0.01, -5), 0);
  LOCO_CHECK_NEAR(nav.draw.rings[0].innerRadius, 0.12, 0);
  LOCO_CHECK_NEAR(nav.draw.rings[0].outerRadius, 0.17, 0);
  // No route and no straightLine: no line.
  LOCO_CHECK(nav.draw.lines.empty());

  NavigationDebug straight(source, {0xff0000, true, 256});
  LOCO_CHECK(straight.color() == 0xff0000);
  LOCO_CHECK(straight.draw.rings[0].visible);
  LOCO_CHECK(straight.draw.lines.size() == 1);
  checkVecNear(straight.draw.lines[0].a, Vec3(0, 0.02, 0), 0);
  checkVecNear(straight.draw.lines[0].b, Vec3(0.5, 0.02, -5), 0);
  // visible flag and dispose.
  straight.visible = false;
  straight.update();
  LOCO_CHECK(!straight.draw.visible);
  straight.dispose();
  LOCO_CHECK(straight.draw.lines.empty());
  LOCO_CHECK(straight.draw.rings.empty());
}

LOCO_TEST(navigation_debug_planned_route_and_truncation) {
  NavFake fake;
  fake.active = true;
  fake.target = Vec3(0.5, 0, -5);
  fake.path = {Vec3(0, 0, -2), Vec3(0, 0, -4), Vec3(0.5, 0, -5)};
  fake.pathIndex = 1;
  fake.position.set(0.1, 0, 0.2);
  fake.groundHeight = 0.05;
  NavigationDebugSource source{fake.active, fake.target, fake.path, fake.pathIndex, fake.position,
                               fake.groundHeight};
  NavigationDebug nav(source);
  // From the feet, along what is left of the route (pathIndex 1..2).
  LOCO_CHECK(nav.draw.lines.size() == 2);
  checkVecNear(nav.draw.lines[0].a, Vec3(0.1, 0.07, 0.2), 0);
  checkVecNear(nav.draw.lines[0].b, Vec3(0, 0.02, -4), 0);
  checkVecNear(nav.draw.lines[1].b, Vec3(0.5, 0.02, -5), 0);
  LOCO_CHECK_NEAR(nav.draw.lines[0].opacity, 0.6, 0);

  // maxPoints truncates the route: 2 points (feet + first route point) -> 1 segment.
  NavigationDebug capped(source, {0x66ff99, false, 2});
  LOCO_CHECK(capped.maxPoints() == 2);
  LOCO_CHECK(capped.draw.lines.size() == 1);
  checkVecNear(capped.draw.lines[0].b, Vec3(0, 0.02, -4), 0);
  // maxPoints is clamped to at least 2.
  NavigationDebug tiny(source, {0x66ff99, false, 1});
  LOCO_CHECK(tiny.maxPoints() == 2);
  LOCO_CHECK(tiny.draw.lines.size() == 1);

  // Once the route is consumed (pathIndex past the end) with no straightLine,
  // the line disappears but the ring stays.
  fake.pathIndex = 3;
  nav.update();
  LOCO_CHECK(nav.draw.lines.empty());
  LOCO_CHECK(nav.draw.rings[0].visible);
}

// --- RigDebug ----------------------------------------------------------------

LOCO_TEST(rig_debug_markers_with_toes) {
  SimpleRig sr = buildSimpleRig();
  RigDebug dbg(sr.rig);
  // Hips + 4 markers per leg.
  LOCO_CHECK(dbg.draw.points.size() == 9);
  LOCO_CHECK(dbg.draw.arrows.size() == 1);
  checkVecNear(dbg.draw.points[0].p, Vec3(0, 0.9, 0), 0);
  LOCO_CHECK_NEAR(dbg.draw.points[0].size, 0.02 * 1.3, 0);
  LOCO_CHECK(dbg.draw.points[0].color == 0xffffff);
  // Left leg: thigh, shin (x1.2), foot, toe (x0.7), in the left color.
  checkVecNear(dbg.draw.points[1].p, Vec3(-0.09, 0.9, 0), 0);
  LOCO_CHECK_NEAR(dbg.draw.points[1].size, 0.02, 0);
  checkVecNear(dbg.draw.points[2].p, Vec3(-0.09, 0.45, 0), 0);
  LOCO_CHECK_NEAR(dbg.draw.points[2].size, 0.02 * 1.2, 0);
  checkVecNear(dbg.draw.points[3].p, Vec3(-0.09, 0.08, 0), 1e-12);
  checkVecNear(dbg.draw.points[4].p, Vec3(-0.09, 0.02, 0.12), 1e-12);
  LOCO_CHECK_NEAR(dbg.draw.points[4].size, 0.02 * 0.7, 0);
  for (int i = 1; i <= 4; ++i) LOCO_CHECK(dbg.draw.points[static_cast<std::size_t>(i)].color == 0x4fc3f7);
  // Right leg in the right color.
  checkVecNear(dbg.draw.points[5].p, Vec3(0.09, 0.9, 0), 1e-12);
  checkVecNear(dbg.draw.points[8].p, Vec3(0.09, 0.02, 0.12), 1e-12);
  for (int i = 5; i <= 8; ++i) LOCO_CHECK(dbg.draw.points[static_cast<std::size_t>(i)].color == 0xffb74d);
  // Forward arrow: toes point +Z, from the hips at y = 0.01.
  checkVecNear(dbg.draw.arrows[0].origin, Vec3(0, 0.01, 0), 0);
  checkVecNear(dbg.draw.arrows[0].direction, Vec3(0, 0, 1), 1e-12);
  LOCO_CHECK_NEAR(dbg.draw.arrows[0].length, 0.5, 0);
  LOCO_CHECK(dbg.draw.arrows[0].color == 0x66ff66);
}

LOCO_TEST(rig_debug_no_toes_uses_lateral_forward) {
  SimpleRig sr = buildSimpleRig(false);
  RigDebug dbg(sr.rig, 0.05);
  // No toe markers: hips + 3 per leg.
  LOCO_CHECK(dbg.draw.points.size() == 7);
  LOCO_CHECK_NEAR(dbg.draw.points[0].size, 0.05 * 1.3, 0);
  LOCO_CHECK_NEAR(dbg.draw.points[2].size, 0.05 * 1.2, 0);
  // Without toes, forward comes from the hips: UP x (right - left) = -Z.
  checkVecNear(dbg.draw.arrows[0].direction, Vec3(0, 0, -1), 1e-12);
  checkVecNear(dbg.draw.arrows[0].origin, Vec3(0, 0.01, 0), 0);
  // Moving a bone moves its marker.
  sr.rig.left.foot->position.set(0, -0.37, 0.05);
  dbg.update();
  checkVecNear(dbg.draw.points[3].p, Vec3(-0.09, 0.08, 0.05), 1e-12);
}
