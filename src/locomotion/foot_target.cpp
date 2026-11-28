// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/locomotion/FootTarget.ts.
#include "loco/locomotion/foot_target.h"

#include <cmath>

namespace loco {
namespace {

// Running or stepping up: initial (and final) fraction of the swing in which
// the foot rises (or lowers) barely moving forward.
constexpr double kLiftDelay = 0.12;
// Walking: fraction of the swing at which the arc reaches its maximum height.
constexpr double kArcPeak = 0.25;
// Running: fraction of the swing at which the arc reaches its maximum height.
constexpr double kRunArcPeak = 0.38;
// Walking: initial fraction of the swing in which the foot stays extended
// before it starts raising the toes.
constexpr double kToeUpDelay = 0.15;

double mix(double a, double b, double k) { return a + (b - a) * k; }

struct SwingBlend {
  double s, k, turn;
};

SwingBlend swingBlend(const SwingState& swing, double t, double walk, double pace) {
  const bool goingUp = swing.end.y > swing.start.y;
  const double delayed = smoothstep((t - kLiftDelay) / (1 - 2 * kLiftDelay));
  const double delay = kLiftDelay * (1 - pace);
  const double running = smoothstep((t - delay) / (1 - 2 * delay));
  return {
      goingUp ? delayed : mix(running, smoothstep(t), walk),
      goingUp ? smoothstep(t / 0.6)
              : mix(smoothstep((t - 0.4) / 0.6),
                    swing.dropDelay > 0 ? smoothstep((t - swing.dropDelay) / (1 - swing.dropDelay)) : smoothstep(t),
                    walk),
      mix(smoothstep(t / 0.5), smoothstep((t - kToeUpDelay) / (1 - kToeUpDelay)), walk),
  };
}

}  // namespace

FootTarget createFootTarget(Side side) {
  FootTarget target;
  target.side = side;
  return target;
}

void evaluateSwing(const SwingState& swing, double t, double height, Vec3& outPosition, Quat& outRotation,
                   double walk, double pace) {
  const bool goingUp = swing.end.y > swing.start.y;
  const double h10 = t * (1 - t) * (1 - t);
  const double tangent = goingUp ? 0 : walk;
  const SwingBlend blend = swingBlend(swing, t, walk, pace);
  Vec3 end = swing.end;
  Quat endRotation = swing.endRotation;
  if (swing.retargetFrom < 1 && t < 1) {
    const double g = smoothstep((t - swing.retargetFrom) / (1 - swing.retargetFrom));
    end.lerpVectors(swing.previousEnd, swing.end, g);
    endRotation.slerpQuaternions(swing.previousEndRotation, swing.endRotation, g);
  }
  outPosition.lerpVectors(swing.start, end, blend.s).addScaledVector(swing.startTangent, h10 * tangent);
  outPosition.addScaledVector(swing.detour, std::pow(std::sin(kPi * t), 2));
  outPosition.y = swing.start.y + (end.y - swing.start.y) * blend.k + swing.startTangent.y * h10 * tangent +
                  height * swingArc(t, walk);
  outRotation.slerpQuaternions(swing.startRotation, endRotation, blend.turn);
}

Vec3 effectiveSwingEnd(const SwingState& swing, double t, Vec3& out) {
  if (swing.retargetFrom >= 1 || t >= 1) return out.copy(swing.end);
  return out.lerpVectors(swing.previousEnd, swing.end, smoothstep((t - swing.retargetFrom) / (1 - swing.retargetFrom)));
}

double swingArc(double t, double walk) {
  const double peak = kRunArcPeak + (kArcPeak - kRunArcPeak) * walk;
  if (t >= peak) return 1 - smoothstep((t - peak) / (1 - peak));
  return mix(std::sin((kPi / 2) * (t / peak)), smoothstep(t / peak), walk);
}

}  // namespace loco
