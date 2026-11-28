// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/GaitController.ts.
#include "loco/locomotion/gait_controller.h"

#include <algorithm>
#include <cmath>

namespace loco {
namespace {

constexpr std::array<Side, 2> kSides = {Side::kLeft, Side::kRight};

}  // namespace

void GaitController::reset() {
  mode = GaitMode::kIdle;
  frequency = 0;
  blend = 0;
  pace = 0;
  duty[sideIndex(Side::kLeft)] = config_.dutyFactor;
  duty[sideIndex(Side::kRight)] = config_.dutyFactor;
  phase = (config_.dutyFactor - 0.5) / 2;  // centro del primer doble apoyo
}

double GaitController::runFactor(double speed) const {
  const double runStartSpeed = config_.runStartSpeed;
  const double runTransition = config_.runTransition;
  return smoothstep((speed - runStartSpeed) / std::max(runTransition, 1e-6));
}

double GaitController::paceFactor(double speed) const {
  const double jogSpeed = config_.jogSpeed;
  const double runSpeed = config_.runSpeed;
  if (!(runSpeed > jogSpeed)) return 0;
  return smoothstep((speed - jogSpeed) / (runSpeed - jogSpeed));
}

double GaitController::mix(double walkValue, double runValue) const {
  return walkValue + (runValue - walkValue) * blend;
}

double GaitController::run(double jogValue, double runValue) const { return run(jogValue, runValue, pace); }

double GaitController::run(double jogValue, double runValue, double pace) const {
  return jogValue + (runValue - jogValue) * pace;
}

double GaitController::dutyFor(double blend, double pace) const {
  const double dutyFactor = config_.dutyFactor;
  const double jogDutyFactor = config_.jogDutyFactor;
  const double runDutyFactor = config_.runDutyFactor;
  return dutyFactor + (run(jogDutyFactor, runDutyFactor, pace) - dutyFactor) * blend;
}

double GaitController::dutyAt(double speed) const {
  return dutyFor(runFactor(speed), paceFactor(speed));
}

double GaitController::footPhase(Side side) const { return fract(phase + offsets[sideIndex(side)]); }

bool GaitController::isStance(Side side) const {
  return mode == GaitMode::kIdle || footPhase(side) < duty[sideIndex(side)];
}

double GaitController::liftPhase(Side side) const { return liftAndPlant(side).lift; }

double GaitController::maxLiftShare() const {
  return kWalkMaxLift + (kRunMaxLift - kWalkMaxLift) * blend;
}

GaitController::LiftAndPlant GaitController::liftAndPlant(Side side) const {
  const double b = duty[sideIndex(side)];
  return {
      std::min(config_.liftFraction, b * maxLiftShare()),
      std::min(config_.plantFraction, b * 0.25),
  };
}

FootPhase GaitController::footState(Side side) const {
  if (mode == GaitMode::kIdle) return FootPhase::kPlanted;
  const double p = footPhase(side);
  const double b = duty[sideIndex(side)];
  const LiftAndPlant lp = liftAndPlant(side);
  if (p < lp.plant) return FootPhase::kPlant;
  if (p < b - lp.lift) return FootPhase::kPlanted;
  if (p < b) return FootPhase::kLift;
  return FootPhase::kSwing;
}

double GaitController::swingProgress(Side side) const {
  const double p = footPhase(side);
  const double b = duty[sideIndex(side)];
  return p < b ? 0 : (p - b) / (1 - b);
}

double GaitController::stateProgress(Side side) const {
  const double p = footPhase(side);
  const double b = duty[sideIndex(side)];
  const LiftAndPlant lp = liftAndPlant(side);
  switch (footState(side)) {
    case FootPhase::kPlant:
      return p / lp.plant;
    case FootPhase::kLift:
      return (p - (b - lp.lift)) / lp.lift;
    case FootPhase::kSwing:
      return swingProgress(side);
    default:
      return 0;
  }
}

double GaitController::stepFrequencyFor(double speed, double angularSpeed) const {
  const LocomotionConfig& c = config_;
  const auto walkFrequency = [&c](double v) {
    return std::max(c.minStepFrequency, c.stepFrequency * std::sqrt(std::max(v, 0.0) / c.walkSpeed));
  };
  const double walkF = walkFrequency(speed);
  const double runStart = std::min(c.runStartSpeed, c.runSpeed);
  // Hasta jogSpeed (o runSpeed, si es menor), hacia la cadencia del trote; de ahi a runSpeed, hacia la de la carrera.
  const double jog = std::min(std::max(c.jogSpeed, runStart), c.runSpeed);
  const double kJog = clamp01((speed - runStart) / std::max(jog - runStart, 1e-6));
  const double startF = walkFrequency(runStart);
  const double jogF = startF + (c.jogStepFrequency - startF) * kJog;
  const double pace = paceFactor(speed);
  const double runF = run(jogF, c.runStepFrequency, clamp01((speed - jog) / std::max(c.runSpeed - jog, 1e-6)));
  const double r = runFactor(speed);
  const double f = walkF + (runF - walkF) * r;
  const double maxStep = c.stepLength + (run(c.jogStepLength, c.runStepLength, pace) - c.stepLength) * r;
  // Cada pie da un paso por ciclo (= 2 pasos): gira omega*2/f entre dos apoyos suyos.
  const double turnLimit = (2 * std::abs(angularSpeed)) / ((c.maxTurnPerStep * turnPerStepScale * kPi) / 180);
  return std::max(std::max(f, speed / maxStep), std::max(turnLimit, minFrequency));
}

double GaitController::swingDuration(double speed, double angularSpeed, double duty) const {
  return (1 - duty) / cycleFrequency(speed, angularSpeed);
}

double GaitController::stanceDuration(double speed, double angularSpeed) const {
  return dutyAt(speed) / cycleFrequency(speed, angularSpeed);
}

double GaitController::cycleFrequency(double speed, double angularSpeed) const {
  return (stepFrequencyFor(speed, angularSpeed) / 2) * frequencyScale;
}

double GaitController::supportWeight(Side side) const {
  if (mode == GaitMode::kIdle) return 0.5;
  const Side other = otherSide(side);
  if (!isStance(side)) return 0;
  if (!isStance(other)) return 1;

  const double p = footPhase(side);
  const double q = footPhase(other);
  const bool leading = p < q;  // el que aterrizo mas recientemente
  const Side trailing = leading ? other : side;
  const double doubleSupport = duty[sideIndex(trailing)] - 0.5;
  if (doubleSupport <= 0) return 0.5;
  const double k = smoothstep(std::min((leading ? p : q) / doubleSupport, 1.0));
  return leading ? k : 1 - k;
}

bool GaitController::doubleSupport() const {
  return footPhase(Side::kLeft) < duty[sideIndex(Side::kLeft)] &&
         footPhase(Side::kRight) < duty[sideIndex(Side::kRight)];
}

std::vector<GaitEvent> GaitController::update(double dt, double speed, double angularSpeed) {
  events_.clear();
  blend = runFactor(speed);
  pace = paceFactor(speed);
  if (mode != GaitMode::kWalk) {
    frequency = 0;
    return events_;
  }

  // La cadencia cambia de forma continua: al terminar un giro (que la sube para no girar demasiado
  // por paso) no cae de golpe, lo que daba un tiron a los pies en el aire y a las caderas.
  const double target = cycleFrequency(speed, angularSpeed);
  const double maxChange = kMaxFrequencyRate * dt;
  frequency = frequency > 0 ? frequency + std::min(std::max(target - frequency, -maxChange), maxChange) : target;
  const std::array<double, 2> before = {footPhase(Side::kLeft), footPhase(Side::kRight)};
  phase = fract(phase + frequency * dt);

  for (const Side side : kSides) {
    const double p0 = before[sideIndex(side)];
    const double p1 = footPhase(side);
    const double b = duty[sideIndex(side)];
    if (p0 < b && p1 >= b) events_.push_back({side, GaitEventType::kLiftoff});
    if (p1 < p0) {
      // Dio la vuelta (1 -> 0): aterriza y fija su duty factor para este ciclo.
      events_.push_back({side, GaitEventType::kTouchdown});
      duty[sideIndex(side)] = dutyFor(blend, pace);
    }
  }
  return events_;
}

}  // namespace loco
