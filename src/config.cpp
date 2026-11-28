// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/config.ts: name-based registry, validation, scaling, resolve.
#include "loco/config.h"

#include <cmath>
#include <sstream>

namespace loco {
namespace {

enum class Category { kPlain, kLength, kSpeed, kAcceleration, kPerAcceleration };

struct Field {
  const char* name;
  double ProceduralHumanConfig::* member;
  Category category;
};

// One entry per double parameter (stepWidth is std::optional<double> and is
// handled separately below). Categories follow LENGTH_PARAMS / SPEED_PARAMS /
// ACCELERATION_PARAMS / PER_ACCELERATION_PARAMS in config.ts.
const Field kFields[] = {
    {"walkSpeed", &ProceduralHumanConfig::walkSpeed, Category::kSpeed},
    {"runSpeed", &ProceduralHumanConfig::runSpeed, Category::kSpeed},
    {"jogSpeed", &ProceduralHumanConfig::jogSpeed, Category::kSpeed},
    {"runStartSpeed", &ProceduralHumanConfig::runStartSpeed, Category::kSpeed},
    {"runTransition", &ProceduralHumanConfig::runTransition, Category::kSpeed},
    {"acceleration", &ProceduralHumanConfig::acceleration, Category::kAcceleration},
    {"deceleration", &ProceduralHumanConfig::deceleration, Category::kAcceleration},
    {"speedEasing", &ProceduralHumanConfig::speedEasing, Category::kPlain},
    {"stepFrequency", &ProceduralHumanConfig::stepFrequency, Category::kPlain},
    {"minStepFrequency", &ProceduralHumanConfig::minStepFrequency, Category::kPlain},
    {"stepLength", &ProceduralHumanConfig::stepLength, Category::kLength},
    {"stepHeight", &ProceduralHumanConfig::stepHeight, Category::kLength},
    {"dutyFactor", &ProceduralHumanConfig::dutyFactor, Category::kPlain},
    {"walkLandingLead", &ProceduralHumanConfig::walkLandingLead, Category::kPlain},
    {"jogStepFrequency", &ProceduralHumanConfig::jogStepFrequency, Category::kPlain},
    {"jogStepLength", &ProceduralHumanConfig::jogStepLength, Category::kLength},
    {"jogDutyFactor", &ProceduralHumanConfig::jogDutyFactor, Category::kPlain},
    {"jogStepHeight", &ProceduralHumanConfig::jogStepHeight, Category::kLength},
    {"jogLean", &ProceduralHumanConfig::jogLean, Category::kPlain},
    {"jogArmSwing", &ProceduralHumanConfig::jogArmSwing, Category::kPlain},
    {"runStepFrequency", &ProceduralHumanConfig::runStepFrequency, Category::kPlain},
    {"runStepLength", &ProceduralHumanConfig::runStepLength, Category::kLength},
    {"runDutyFactor", &ProceduralHumanConfig::runDutyFactor, Category::kPlain},
    {"runStepHeight", &ProceduralHumanConfig::runStepHeight, Category::kLength},
    {"runHeelLiftAngle", &ProceduralHumanConfig::runHeelLiftAngle, Category::kPlain},
    {"runHeelStrikeAngle", &ProceduralHumanConfig::runHeelStrikeAngle, Category::kPlain},
    {"runCrouch", &ProceduralHumanConfig::runCrouch, Category::kLength},
    {"runBounce", &ProceduralHumanConfig::runBounce, Category::kLength},
    {"runLandingLead", &ProceduralHumanConfig::runLandingLead, Category::kPlain},
    {"runLean", &ProceduralHumanConfig::runLean, Category::kPlain},
    {"walkLean", &ProceduralHumanConfig::walkLean, Category::kPlain},
    {"ankleBack", &ProceduralHumanConfig::ankleBack, Category::kLength},
    {"idleArmAbduction", &ProceduralHumanConfig::idleArmAbduction, Category::kPlain},
    {"idleElbowBend", &ProceduralHumanConfig::idleElbowBend, Category::kPlain},
    {"idleArmForward", &ProceduralHumanConfig::idleArmForward, Category::kPlain},
    {"runArmAbduction", &ProceduralHumanConfig::runArmAbduction, Category::kPlain},
    {"runElbowBend", &ProceduralHumanConfig::runElbowBend, Category::kPlain},
    {"runArmSwing", &ProceduralHumanConfig::runArmSwing, Category::kPlain},
    {"runElbowSwingBend", &ProceduralHumanConfig::runElbowSwingBend, Category::kPlain},
    {"runArmInward", &ProceduralHumanConfig::runArmInward, Category::kPlain},
    {"crouchDepth", &ProceduralHumanConfig::crouchDepth, Category::kLength},
    {"crouchHipBack", &ProceduralHumanConfig::crouchHipBack, Category::kLength},
    {"crouchPelvisTilt", &ProceduralHumanConfig::crouchPelvisTilt, Category::kPlain},
    {"crouchLean", &ProceduralHumanConfig::crouchLean, Category::kPlain},
    {"crouchElbowBend", &ProceduralHumanConfig::crouchElbowBend, Category::kPlain},
    {"crouchArmForward", &ProceduralHumanConfig::crouchArmForward, Category::kPlain},
    {"crouchMaxSpeed", &ProceduralHumanConfig::crouchMaxSpeed, Category::kSpeed},
    {"crouchRate", &ProceduralHumanConfig::crouchRate, Category::kPlain},
    {"narrowWidth", &ProceduralHumanConfig::narrowWidth, Category::kLength},
    {"narrowStepWidth", &ProceduralHumanConfig::narrowStepWidth, Category::kLength},
    {"narrowMaxSpeed", &ProceduralHumanConfig::narrowMaxSpeed, Category::kSpeed},
    {"narrowArmAbduction", &ProceduralHumanConfig::narrowArmAbduction, Category::kPlain},
    {"narrowElbowBend", &ProceduralHumanConfig::narrowElbowBend, Category::kPlain},
    {"narrowArmForward", &ProceduralHumanConfig::narrowArmForward, Category::kPlain},
    {"narrowArmSwing", &ProceduralHumanConfig::narrowArmSwing, Category::kPlain},
    {"narrowArmTilt", &ProceduralHumanConfig::narrowArmTilt, Category::kPlain},
    {"narrowTouchRelax", &ProceduralHumanConfig::narrowTouchRelax, Category::kPlain},
    {"narrowGaze", &ProceduralHumanConfig::narrowGaze, Category::kPlain},
    {"narrowRate", &ProceduralHumanConfig::narrowRate, Category::kPlain},
    {"ledgeWidth", &ProceduralHumanConfig::ledgeWidth, Category::kLength},
    {"ledgeStepWidth", &ProceduralHumanConfig::ledgeStepWidth, Category::kLength},
    {"ledgeMaxSpeed", &ProceduralHumanConfig::ledgeMaxSpeed, Category::kSpeed},
    {"ledgeKneeBend", &ProceduralHumanConfig::ledgeKneeBend, Category::kPlain},
    {"ledgeArmAbduction", &ProceduralHumanConfig::ledgeArmAbduction, Category::kPlain},
    {"ledgeArmForward", &ProceduralHumanConfig::ledgeArmForward, Category::kPlain},
    {"ledgeElbowBend", &ProceduralHumanConfig::ledgeElbowBend, Category::kPlain},
    {"ledgeGaze", &ProceduralHumanConfig::ledgeGaze, Category::kPlain},
    {"ledgeRate", &ProceduralHumanConfig::ledgeRate, Category::kPlain},
    {"gravity", &ProceduralHumanConfig::gravity, Category::kAcceleration},
    {"jumpSpeed", &ProceduralHumanConfig::jumpSpeed, Category::kSpeed},
    {"jumpCrouch", &ProceduralHumanConfig::jumpCrouch, Category::kLength},
    {"jumpToeOff", &ProceduralHumanConfig::jumpToeOff, Category::kPlain},
    {"jumpTuck", &ProceduralHumanConfig::jumpTuck, Category::kLength},
    {"jumpLandingPrep", &ProceduralHumanConfig::jumpLandingPrep, Category::kPlain},
    {"landingAbsorb", &ProceduralHumanConfig::landingAbsorb, Category::kPlain},
    {"maxLandingDip", &ProceduralHumanConfig::maxLandingDip, Category::kLength},
    {"landingTime", &ProceduralHumanConfig::landingTime, Category::kPlain},
    {"liftFraction", &ProceduralHumanConfig::liftFraction, Category::kPlain},
    {"plantFraction", &ProceduralHumanConfig::plantFraction, Category::kPlain},
    {"heelLiftAngle", &ProceduralHumanConfig::heelLiftAngle, Category::kPlain},
    {"heelStrikeAngle", &ProceduralHumanConfig::heelStrikeAngle, Category::kPlain},
    {"variation", &ProceduralHumanConfig::variation, Category::kPlain},
    {"standKneeBend", &ProceduralHumanConfig::standKneeBend, Category::kPlain},
    {"stanceKneeBend", &ProceduralHumanConfig::stanceKneeBend, Category::kPlain},
    {"loadingKneeBend", &ProceduralHumanConfig::loadingKneeBend, Category::kPlain},
    {"idleStepThreshold", &ProceduralHumanConfig::idleStepThreshold, Category::kLength},
    {"idleTurnThreshold", &ProceduralHumanConfig::idleTurnThreshold, Category::kPlain},
    {"turnSpeed", &ProceduralHumanConfig::turnSpeed, Category::kPlain},
    {"turnAcceleration", &ProceduralHumanConfig::turnAcceleration, Category::kPlain},
    {"maxLateralAcceleration", &ProceduralHumanConfig::maxLateralAcceleration, Category::kAcceleration},
    {"maxTurnPerStep", &ProceduralHumanConfig::maxTurnPerStep, Category::kPlain},
    {"turnSlowdown", &ProceduralHumanConfig::turnSlowdown, Category::kPlain},
    {"lateralShift", &ProceduralHumanConfig::lateralShift, Category::kPlain},
    {"lateralShiftResponse", &ProceduralHumanConfig::lateralShiftResponse, Category::kPlain},
    {"toeClearance", &ProceduralHumanConfig::toeClearance, Category::kLength},
    {"maxExtraStepHeight", &ProceduralHumanConfig::maxExtraStepHeight, Category::kLength},
    {"maxStepUp", &ProceduralHumanConfig::maxStepUp, Category::kLength},
    {"maxStepDown", &ProceduralHumanConfig::maxStepDown, Category::kLength},
    {"maxSlope", &ProceduralHumanConfig::maxSlope, Category::kPlain},
    {"maxGapStep", &ProceduralHumanConfig::maxGapStep, Category::kLength},
    {"maxGapJump", &ProceduralHumanConfig::maxGapJump, Category::kLength},
    {"maxGapJumpRun", &ProceduralHumanConfig::maxGapJumpRun, Category::kLength},
    {"groundProbeHeight", &ProceduralHumanConfig::groundProbeHeight, Category::kLength},
    {"groundProbeDepth", &ProceduralHumanConfig::groundProbeDepth, Category::kLength},
    {"footProbeHeight", &ProceduralHumanConfig::footProbeHeight, Category::kLength},
    {"footProbeDepth", &ProceduralHumanConfig::footProbeDepth, Category::kLength},
    {"footProbeTolerance", &ProceduralHumanConfig::footProbeTolerance, Category::kLength},
    {"kneePoleDistance", &ProceduralHumanConfig::kneePoleDistance, Category::kLength},
    {"pelvisRotation", &ProceduralHumanConfig::pelvisRotation, Category::kPlain},
    {"pelvisObliquity", &ProceduralHumanConfig::pelvisObliquity, Category::kPlain},
    {"pelvisTilt", &ProceduralHumanConfig::pelvisTilt, Category::kPlain},
    {"pelvisTiltSwing", &ProceduralHumanConfig::pelvisTiltSwing, Category::kPlain},
    {"pelvisFrequency", &ProceduralHumanConfig::pelvisFrequency, Category::kPlain},
    {"pelvisDamping", &ProceduralHumanConfig::pelvisDamping, Category::kPlain},
    {"spineCounterRotation", &ProceduralHumanConfig::spineCounterRotation, Category::kPlain},
    {"chestCounterRotation", &ProceduralHumanConfig::chestCounterRotation, Category::kPlain},
    {"chestRollShare", &ProceduralHumanConfig::chestRollShare, Category::kPlain},
    {"leanPerAcceleration", &ProceduralHumanConfig::leanPerAcceleration, Category::kPerAcceleration},
    {"maxLean", &ProceduralHumanConfig::maxLean, Category::kPlain},
    {"headStabilization", &ProceduralHumanConfig::headStabilization, Category::kPlain},
    {"headTurnLead", &ProceduralHumanConfig::headTurnLead, Category::kPlain},
    {"maxHeadTurn", &ProceduralHumanConfig::maxHeadTurn, Category::kPlain},
    {"chestTurnLead", &ProceduralHumanConfig::chestTurnLead, Category::kPlain},
    {"maxChestTurn", &ProceduralHumanConfig::maxChestTurn, Category::kPlain},
    {"maxTurnLean", &ProceduralHumanConfig::maxTurnLean, Category::kPlain},
    {"trunkFrequency", &ProceduralHumanConfig::trunkFrequency, Category::kPlain},
    {"trunkDamping", &ProceduralHumanConfig::trunkDamping, Category::kPlain},
    {"trunkInertia", &ProceduralHumanConfig::trunkInertia, Category::kPerAcceleration},
    {"shoulderTilt", &ProceduralHumanConfig::shoulderTilt, Category::kPlain},
    {"headInertia", &ProceduralHumanConfig::headInertia, Category::kPerAcceleration},
    {"armAbduction", &ProceduralHumanConfig::armAbduction, Category::kPlain},
    {"armForward", &ProceduralHumanConfig::armForward, Category::kPlain},
    {"elbowBend", &ProceduralHumanConfig::elbowBend, Category::kPlain},
    {"armSwing", &ProceduralHumanConfig::armSwing, Category::kPlain},
    {"elbowSwingBend", &ProceduralHumanConfig::elbowSwingBend, Category::kPlain},
    {"armSwingFrequency", &ProceduralHumanConfig::armSwingFrequency, Category::kPlain},
    {"armSwingDamping", &ProceduralHumanConfig::armSwingDamping, Category::kPlain},
    {"armInertia", &ProceduralHumanConfig::armInertia, Category::kPerAcceleration},
    {"shoulderSwing", &ProceduralHumanConfig::shoulderSwing, Category::kPlain},
    {"shoulderDrop", &ProceduralHumanConfig::shoulderDrop, Category::kPlain},
    {"shoulderForward", &ProceduralHumanConfig::shoulderForward, Category::kLength},
    {"forearmFrequency", &ProceduralHumanConfig::forearmFrequency, Category::kPlain},
    {"handFrequency", &ProceduralHumanConfig::handFrequency, Category::kPlain},
    {"fingerCurl", &ProceduralHumanConfig::fingerCurl, Category::kPlain},
    {"fingerFrequency", &ProceduralHumanConfig::fingerFrequency, Category::kPlain},
    {"touchReachTime", &ProceduralHumanConfig::touchReachTime, Category::kPlain},
    {"touchReleaseTime", &ProceduralHumanConfig::touchReleaseTime, Category::kPlain},
    {"touchHoldTime", &ProceduralHumanConfig::touchHoldTime, Category::kPlain},
    {"touchMaxReach", &ProceduralHumanConfig::touchMaxReach, Category::kPlain},
    {"touchCooldown", &ProceduralHumanConfig::touchCooldown, Category::kPlain},
    {"touchCurveRadius", &ProceduralHumanConfig::touchCurveRadius, Category::kLength},
    {"arriveRadius", &ProceduralHumanConfig::arriveRadius, Category::kLength},
    {"maxWalkTurnAngle", &ProceduralHumanConfig::maxWalkTurnAngle, Category::kPlain},
    {"headingLockRadius", &ProceduralHumanConfig::headingLockRadius, Category::kLength},
    {"stopTolerance", &ProceduralHumanConfig::stopTolerance, Category::kLength},
};

const Field* findField(const std::string& name) {
  for (const Field& f : kFields) {
    if (name == f.name) return &f;
  }
  return nullptr;
}

bool isKnown(const std::string& name) {
  return name == "stepWidth" || findField(name) != nullptr;
}

std::string num(double v) {
  std::ostringstream s;
  s << v;
  return s.str();
}

}  // namespace

void applyPatch(ProceduralHumanConfig& config, const ConfigPatch& patch) {
  for (const auto& [name, value] : patch) {
    if (name == "stepWidth") {
      if (std::holds_alternative<std::nullptr_t>(value)) {
        config.stepWidth.reset();
      } else {
        config.stepWidth = std::get<double>(value);
      }
      continue;
    }
    const Field* f = findField(name);
    if (f != nullptr && std::holds_alternative<double>(value)) {
      config.*(f->member) = std::get<double>(value);
    }
  }
}

bool validateConfig(const ConfigPatch& input, const ProceduralHumanConfig& base,
                    std::vector<std::string>& problems) {
  problems.clear();
  for (const auto& [key, value] : input) {
    if (!isKnown(key)) problems.push_back("unknown parameter \"" + key + "\"");
  }
  for (const auto& [key, value] : input) {
    if (!isKnown(key)) continue;
    if (key == "stepWidth" && std::holds_alternative<std::nullptr_t>(value)) continue;
    if (!std::holds_alternative<double>(value) || !std::isfinite(std::get<double>(value))) {
      problems.push_back("\"" + key + "\" must be a finite number");
    }
  }
  if (!problems.empty()) return false;

  ProceduralHumanConfig merged = base;
  applyPatch(merged, input);
  const auto n = [&merged](const char* key) -> double {
    const Field* f = findField(key);
    return merged.*(f->member);
  };
  const auto checkPositive = [&](const char* key) {
    if (!(n(key) > 0)) problems.push_back(std::string("\"") + key + "\" must be > 0 (got " + num(n(key)) + ")");
  };
  for (const char* key :
       {"walkSpeed", "runSpeed", "jogSpeed", "runStartSpeed", "acceleration", "deceleration", "stepFrequency",
        "minStepFrequency", "jogStepFrequency", "runStepFrequency", "stepLength", "jogStepLength", "runStepLength",
        "turnSpeed", "turnAcceleration", "maxTurnPerStep", "maxLateralAcceleration", "crouchMaxSpeed", "crouchRate",
        "narrowMaxSpeed", "narrowRate", "ledgeMaxSpeed", "ledgeRate", "gravity", "jumpSpeed", "jumpCrouch",
        "landingTime", "touchReachTime", "touchReleaseTime", "armSwingFrequency", "armSwingDamping", "trunkFrequency",
        "trunkDamping", "forearmFrequency", "handFrequency", "fingerFrequency", "pelvisFrequency", "pelvisDamping"}) {
    checkPositive(key);
  }
  for (const char* key : {"dutyFactor", "jogDutyFactor", "runDutyFactor"}) {
    if (!(n(key) > 0 && n(key) < 1))
      problems.push_back(std::string("\"") + key + "\" must be between 0 and 1, exclusive (got " + num(n(key)) + ")");
  }
  for (const char* key : {"liftFraction", "plantFraction"}) {
    if (!(n(key) >= 0 && n(key) < 1))
      problems.push_back(std::string("\"") + key + "\" must be in [0, 1) (got " + num(n(key)) + ")");
  }
  if (n("variation") < 0) problems.push_back("\"variation\" must be >= 0 (got " + num(n("variation")) + ")");
  if (n("turnSlowdown") < 0 || n("turnSlowdown") > 1)
    problems.push_back("\"turnSlowdown\" must be between 0 and 1 (got " + num(n("turnSlowdown")) + ")");
  if (n("chestRollShare") < 0 || n("chestRollShare") > 1)
    problems.push_back("\"chestRollShare\" must be between 0 and 1 (got " + num(n("chestRollShare")) + ")");
  if (n("shoulderTilt") < 0 || n("shoulderTilt") > 1)
    problems.push_back("\"shoulderTilt\" must be between 0 and 1 (got " + num(n("shoulderTilt")) + ")");
  if (n("headInertia") < 0) problems.push_back("\"headInertia\" must be >= 0 (got " + num(n("headInertia")) + ")");
  if (n("narrowTouchRelax") < 0 || n("narrowTouchRelax") > 1)
    problems.push_back("\"narrowTouchRelax\" must be between 0 and 1 (got " + num(n("narrowTouchRelax")) + ")");
  if (n("fingerCurl") < 0) problems.push_back("\"fingerCurl\" must be >= 0 (got " + num(n("fingerCurl")) + ")");
  if (!(n("maxSlope") > 0 && n("maxSlope") <= 90))
    problems.push_back("\"maxSlope\" must be in (0, 90] (got " + num(n("maxSlope")) + ")");
  if (!(n("touchMaxReach") > 0 && n("touchMaxReach") <= 1))
    problems.push_back("\"touchMaxReach\" must be in (0, 1] (got " + num(n("touchMaxReach")) + ")");
  for (const char* key :
       {"narrowWidth", "narrowStepWidth", "narrowArmTilt", "ledgeWidth", "ledgeStepWidth", "maxGapStep", "maxGapJump",
        "maxGapJumpRun"}) {
    if (n(key) < 0) problems.push_back(std::string("\"") + key + "\" must be >= 0 (got " + num(n(key)) + ")");
  }
  for (const char* key : {"touchHoldTime", "touchCooldown", "touchCurveRadius"}) {
    if (n(key) < 0) problems.push_back(std::string("\"") + key + "\" must be >= 0 (got " + num(n(key)) + ")");
  }
  if (n("speedEasing") < 0) problems.push_back("\"speedEasing\" must be >= 0 (got " + num(n("speedEasing")) + ")");
  if (merged.stepWidth.has_value() && merged.stepWidth.value() < 0) {
    problems.push_back("\"stepWidth\" must be >= 0 or null (got " + num(merged.stepWidth.value()) + ")");
  }
  if (n("runSpeed") < n("walkSpeed"))
    problems.push_back("\"runSpeed\" (" + num(n("runSpeed")) + ") cannot be less than \"walkSpeed\" (" +
                        num(n("walkSpeed")) + ")");
  if (n("jogSpeed") < n("runStartSpeed"))
    problems.push_back("\"jogSpeed\" (" + num(n("jogSpeed")) + ") cannot be less than \"runStartSpeed\" (" +
                        num(n("runStartSpeed")) + ")");
  if (n("runStartSpeed") > n("runSpeed"))
    problems.push_back("\"runStartSpeed\" (" + num(n("runStartSpeed")) + ") cannot be greater than \"runSpeed\" (" +
                        num(n("runSpeed")) + ")");
  if (n("minStepFrequency") > n("stepFrequency"))
    problems.push_back("\"minStepFrequency\" (" + num(n("minStepFrequency")) +
                        ") cannot be greater than \"stepFrequency\" (" + num(n("stepFrequency")) + ")");
  return problems.empty();
}

bool resolveConfig(const ConfigPatch& input, ProceduralHumanConfig& out,
                   std::vector<std::string>& problems) {
  if (!validateConfig(input, defaultConfig(), problems)) return false;
  out = defaultConfig();
  applyPatch(out, input);
  return true;
}

ProceduralHumanConfig scaleConfig(const ProceduralHumanConfig& config, double scale, bool geometric) {
  ProceduralHumanConfig out = config;
  for (const Field& f : kFields) {
    if (f.category == Category::kLength) out.*(f.member) *= scale;
    if (geometric) {
      if (f.category == Category::kSpeed || f.category == Category::kAcceleration) out.*(f.member) *= scale;
      if (f.category == Category::kPerAcceleration) out.*(f.member) /= scale;
    }
  }
  if (out.stepWidth.has_value()) out.stepWidth = out.stepWidth.value() * scale;
  return out;
}

}  // namespace loco
