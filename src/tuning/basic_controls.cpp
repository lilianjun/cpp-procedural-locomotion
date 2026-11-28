// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/tuning/basicControls.ts.
#include "loco/tuning/basic_controls.h"

#include <algorithm>
#include <cmath>

namespace loco {
namespace {

/**
 * Maximum angles of the foot (degrees) that the heel at toe-off and the toes at landing approach when the
 * foot roll is increased: with rigid toes, beyond that the toes would dig into the ground.
 */
constexpr double kMaxHeelLift = 70;
constexpr double kMaxHeelStrike = 35;

/**
 * Foot angle scaled by `k`: proportional when reducing it; when increasing it, it approaches `max`
 * without exceeding it.
 */
double rollAngle(double angle, double k, double max) {
  if (k <= 1 || angle >= max) return angle * std::min(k, 1.0);
  return max - (max - angle) / k;
}

const char* kNames[] = {"tempo",     "stride",    "stepHeight", "knees",    "hipSway",
                        "armSwing",  "armSpread", "armForward", "lean",     "looseness",
                        "agility",   "naturalness", "intensity"};

}  // namespace

const char* basicControlName(BasicControlName name) {
  return kNames[static_cast<int>(name)];
}

const std::vector<BasicControlInfo>& basicControls() {
  using N = BasicControlName;
  using K = BasicControlKind;
  static const std::vector<BasicControlInfo> kControls = {
      {N::kTempo, {"Tempo", "Ritmo"},
       {"Faster or slower, with steps of the same size (speeds and steps per second).",
        "Más rápido o más lento, con pasos del mismo tamaño (velocidades y pasos por segundo)."},
       K::kFactor, 0.6, 1.6, 1,
       {"walkSpeed", "runSpeed", "jogSpeed", "runStartSpeed", "runTransition", "crouchMaxSpeed",
        "stepFrequency", "minStepFrequency", "jogStepFrequency", "runStepFrequency"}},
      {N::kStride, {"Stride", "Zancada"},
       {"Longer and slower steps (or shorter and quicker ones) at the same speed.",
        "Pasos más largos y más lentos (o más cortos y rápidos) a la misma velocidad."},
       K::kFactor, 0.7, 1.2, 1,
       {"stepLength", "jogStepLength", "runStepLength", "stepFrequency", "minStepFrequency",
        "jogStepFrequency", "runStepFrequency"}},
      {N::kStepHeight, {"Step height", "Altura del paso"},
       {"How high the feet lift and how much the foot rolls (heel and toes).",
        "Cuánto levanta los pies y cuánto articula el pie (talón y punta)."},
       K::kFactor, 0.3, 2, 1,
       {"stepHeight", "jogStepHeight", "runStepHeight", "heelLiftAngle", "runHeelLiftAngle",
        "heelStrikeAngle", "runHeelStrikeAngle"}},
      {N::kKnees, {"Knee bend", "Flexión de rodillas"},
       {"Springier gait (knees that cushion) or stiffer.",
        "Marcha más elástica (rodillas que amortiguan) o más rígida."},
       K::kFactor, 0, 2, 1, {"stanceKneeBend", "loadingKneeBend", "runCrouch"}},
      {N::kHipSway, {"Hip sway", "Balanceo de cadera"},
       {"How much the pelvis moves and the weight shifts from one foot to the other.",
        "Cuánto se mueven la pelvis y el peso de un pie al otro."},
       K::kFactor, 0, 2.5, 1,
       {"lateralShift", "pelvisRotation", "pelvisObliquity", "pelvisTiltSwing", "runBounce"}},
      {N::kArmSwing, {"Arm swing", "Braceo"},
       {"Amplitude of the arm swing, walking and running.",
        "Amplitud del balanceo de los brazos, caminando y corriendo."},
       K::kFactor, 0, 2.5, 1,
       {"armSwing", "jogArmSwing", "runArmSwing", "elbowSwingBend", "runElbowSwingBend",
        "shoulderSwing"}},
      {N::kArmSpread, {"Arm spread", "Separación de brazos"},
       {"How far the arms hang away from the body, standing, walking and running (degrees added).",
        "Cuánto se separan los brazos del cuerpo, parado, caminando y corriendo (grados que se suman)."},
       K::kDegrees, -5, 20, 0, {"idleArmAbduction", "armAbduction", "runArmAbduction"}},
      {N::kArmForward, {"Arm position", "Posición de brazos"},
       {"Arms further forward (positive) or back (negative), standing and as the centre of the swing "
        "(degrees added).",
        "Brazos más adelante (positivo) o más atrás (negativo), parado y como centro del balanceo "
        "(grados que se suman)."},
       K::kDegrees, -15, 15, 0, {"idleArmForward", "armForward"}},
      {N::kLean, {"Lean", "Inclinación"},
       {"Posture leaning forward (positive) or more upright (negative), in degrees.",
        "Postura hacia delante (positivo) o más erguida (negativo), en grados."},
       K::kDegrees, -10, 25, 0, {"walkLean", "jogLean", "runLean"}},
      {N::kLooseness, {"Looseness", "Soltura"},
       {"Loose body, with inertia and lag (more), or stiff (less).",
        "Cuerpo suelto, con inercia y retraso (más), o rígido (menos)."},
       K::kFactor, 0.5, 2, 1,
       {"pelvisFrequency", "trunkFrequency", "armSwingFrequency", "forearmFrequency",
        "handFrequency", "fingerFrequency", "armInertia", "trunkInertia", "headInertia"}},
      {N::kAgility, {"Agility", "Reactividad"},
       {"Starts, brakes and turns faster (more) or slower (less).",
        "Arranca, frena y gira más rápido (más) o más despacio (menos)."},
       K::kFactor, 0.4, 2.5, 1,
       {"acceleration", "deceleration", "turnSpeed", "turnAcceleration", "speedEasing"}},
      {N::kNaturalness, {"Naturalness", "Naturalidad"},
       {"Variation from one step to the next (0 = all identical).",
        "Variación entre un paso y el siguiente (0 = todos iguales)."},
       K::kFactor, 0, 3, 1, {"variation"}},
      // intensity: the union of the stepHeight, knees, hipSway and armSwing
      // params, in that order (TS: [...new Set(individualControls.filter(...).flatMap(...))]).
      {N::kIntensity, {"Intensity", "Intensidad"},
       {"Overall amplitude of the motion: scales step height, knees, sway and arm swing together.",
        "Amplitud general del movimiento: escala a la vez altura del paso, rodillas, balanceo y "
        "braceo."},
       K::kFactor, 0, 1.75, 1,
       {"stepHeight", "jogStepHeight", "runStepHeight", "heelLiftAngle", "runHeelLiftAngle",
        "heelStrikeAngle", "runHeelStrikeAngle", "stanceKneeBend", "loadingKneeBend", "runCrouch",
        "lateralShift", "pelvisRotation", "pelvisObliquity", "pelvisTiltSwing", "runBounce",
        "armSwing", "jogArmSwing", "runArmSwing", "elbowSwingBend", "runElbowSwingBend",
        "shoulderSwing"}},
  };
  return kControls;
}

const BasicControlInfo& controlInfo(BasicControlName name) {
  for (const BasicControlInfo& c : basicControls()) {
    if (c.name == name) return c;
  }
  // Unreachable: every enumerator is in basicControls().
  return basicControls().front();
}

std::map<BasicControlName, double> neutralBasicControls() {
  std::map<BasicControlName, double> out;
  for (const BasicControlInfo& c : basicControls()) out[c.name] = c.neutral;
  return out;
}

ConfigPatch applyBasicControls(const ProceduralHumanConfig& base, const BasicControls& values) {
  const auto v = [&values](BasicControlName name) -> double {
    const BasicControlInfo& info = controlInfo(name);
    const auto it = values.find(name);
    if (it == values.end() || !std::isfinite(it->second)) return info.neutral;
    return std::min(std::max(it->second, info.min), info.max);
  };
  const double intensity = v(BasicControlName::kIntensity);
  // With the intensity, each amplitude stays within the range of its own control (the tested one).
  const auto amplitude = [&v, intensity](BasicControlName name) -> double {
    return std::min(v(name) * intensity, controlInfo(name).max);
  };
  const double tempo = v(BasicControlName::kTempo);
  const double stride = v(BasicControlName::kStride);
  const double stepHeight = amplitude(BasicControlName::kStepHeight);
  const double footRoll = std::sqrt(stepHeight);
  const double knees = amplitude(BasicControlName::kKnees);
  const double hipSway = amplitude(BasicControlName::kHipSway);
  const double armSwing = amplitude(BasicControlName::kArmSwing);
  const double armSpread = v(BasicControlName::kArmSpread);
  const double armForward = v(BasicControlName::kArmForward);
  const double lean = v(BasicControlName::kLean);
  const double looseness = v(BasicControlName::kLooseness);
  const double agility = v(BasicControlName::kAgility);

  ConfigPatch out;
  const auto add = [&out](const char* key, double value) {
    out.emplace_back(key, ConfigValue(value));
  };
  // Tempo: speeds and frequencies together (same step size). Stride: longer
  // steps with lower frequency (same speed).
  add("walkSpeed", base.walkSpeed * tempo);
  add("runSpeed", base.runSpeed * tempo);
  add("jogSpeed", base.jogSpeed * tempo);
  add("runStartSpeed", base.runStartSpeed * tempo);
  add("runTransition", base.runTransition * tempo);
  add("crouchMaxSpeed", base.crouchMaxSpeed * tempo);
  add("stepFrequency", (base.stepFrequency * tempo) / stride);
  add("minStepFrequency", (base.minStepFrequency * tempo) / stride);
  add("jogStepFrequency", (base.jogStepFrequency * tempo) / stride);
  add("runStepFrequency", (base.runStepFrequency * tempo) / stride);
  add("stepLength", base.stepLength * stride);
  add("jogStepLength", base.jogStepLength * stride);
  add("runStepLength", base.runStepLength * stride);

  add("stepHeight", base.stepHeight * stepHeight);
  add("jogStepHeight", base.jogStepHeight * stepHeight);
  add("runStepHeight", base.runStepHeight * stepHeight);
  // The foot articulates more, but less than the height (sqrt): with the heel
  // very raised at toe-off the toes would point at the ground.
  add("heelLiftAngle", rollAngle(base.heelLiftAngle, footRoll, kMaxHeelLift));
  add("runHeelLiftAngle", rollAngle(base.runHeelLiftAngle, footRoll, kMaxHeelLift));
  add("heelStrikeAngle", rollAngle(base.heelStrikeAngle, footRoll, kMaxHeelStrike));
  add("runHeelStrikeAngle", rollAngle(base.runHeelStrikeAngle, footRoll, kMaxHeelStrike));

  add("stanceKneeBend", base.stanceKneeBend * knees);
  add("loadingKneeBend", base.loadingKneeBend * knees);
  add("runCrouch", base.runCrouch * knees);

  add("lateralShift", std::min(base.lateralShift * hipSway, 1.0));
  add("pelvisRotation", base.pelvisRotation * hipSway);
  add("pelvisObliquity", base.pelvisObliquity * hipSway);
  add("pelvisTiltSwing", base.pelvisTiltSwing * hipSway);
  add("runBounce", base.runBounce * hipSway);

  add("armSwing", base.armSwing * armSwing);
  add("jogArmSwing", base.jogArmSwing * armSwing);
  add("runArmSwing", base.runArmSwing * armSwing);
  add("elbowSwingBend", base.elbowSwingBend * armSwing);
  add("runElbowSwingBend", base.runElbowSwingBend * armSwing);
  add("shoulderSwing", base.shoulderSwing * armSwing);
  // Spread: the same degrees standing, walking and running (never inwards).
  add("idleArmAbduction", std::max(base.idleArmAbduction + armSpread, 0.0));
  add("armAbduction", std::max(base.armAbduction + armSpread, 0.0));
  add("runArmAbduction", std::max(base.runArmAbduction + armSpread, 0.0));
  add("idleArmForward", base.idleArmForward + armForward);
  add("armForward", base.armForward + armForward);

  add("walkLean", base.walkLean + lean);
  add("jogLean", base.jogLean + lean);
  add("runLean", base.runLean + lean);

  // Looseness: slower springs (frequency /) and more inertia (x).
  add("pelvisFrequency", base.pelvisFrequency / looseness);
  add("trunkFrequency", base.trunkFrequency / looseness);
  add("armSwingFrequency", base.armSwingFrequency / looseness);
  add("forearmFrequency", base.forearmFrequency / looseness);
  add("handFrequency", base.handFrequency / looseness);
  add("fingerFrequency", base.fingerFrequency / looseness);
  add("armInertia", base.armInertia * looseness);
  add("trunkInertia", base.trunkInertia * looseness);
  add("headInertia", base.headInertia * looseness);

  add("acceleration", base.acceleration * agility);
  add("deceleration", base.deceleration * agility);
  add("turnSpeed", base.turnSpeed * agility);
  add("turnAcceleration", base.turnAcceleration * agility);
  add("speedEasing", base.speedEasing / agility);

  add("variation", base.variation * v(BasicControlName::kNaturalness));
  return out;
}

}  // namespace loco
