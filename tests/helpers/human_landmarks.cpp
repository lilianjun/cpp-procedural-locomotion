// Port of tests/helpers/humanLandmarks.ts.
#include "helpers/human_landmarks.h"

namespace loco::test {

namespace {
Vec3 pos(Node* node) {
  Vec3 v;
  node->getWorldPosition(v);
  return v;
}

// End of the hand: the mean of the finger bases (without the thumb), or
// its first child.
Vec3 handEnd(const ArmBones& arm) {
  std::vector<Vec3> bases;
  if (arm.fingers) {
    for (int f = 1; f < 5; ++f) {  // skip the thumb
      const auto& bones = arm.fingers->fingers[f];
      if (!bones.empty()) bases.push_back(pos(bones[0]));
    }
  }
  if (!bases.empty()) {
    Vec3 sum;
    for (const auto& p : bases) sum.add(p);
    sum.divideScalar(static_cast<double>(bases.size()));
    return sum;
  }
  if (!arm.hand->children.empty()) return pos(arm.hand->children[0].get());
  return pos(arm.hand);
}
}  // namespace

Landmarks humanLandmarks(ProceduralHuman& human) {
  HumanRig& rig = human.rig;
  auto arm = [&](Side side) -> const ArmBones& { return side == Side::kLeft ? *rig.leftArm : *rig.rightArm; };
  Landmarks out;
  out.pelvis = pos(rig.hips);
  out.chest = pos(rig.neck ? rig.neck : (rig.chest ? rig.chest : rig.hips));
  out.head = pos(rig.head ? rig.head : (rig.neck ? rig.neck : rig.hips));
  for (int s = 0; s < 2; ++s) {
    Side side = s == 0 ? Side::kLeft : Side::kRight;
    const LegBones& leg = rig.leg(side);
    out.hip[s] = pos(leg.thigh);
    out.knee[s] = pos(leg.shin);
    out.ankle[s] = pos(leg.foot);
    out.toe[s] = pos(leg.toe ? leg.toe : leg.foot);
    const ArmBones& a = arm(side);
    out.shoulder[s] = pos(a.upperArm);
    out.elbow[s] = pos(a.forearm);
    out.wrist[s] = pos(a.hand);
    out.hand[s] = handEnd(a);
  }
  return out;
}

HumanGaitResult analyzeHumanGait(double speed, const WorldOptions& options, double seconds) {
  World world = createWorld(options);
  ProceduralHuman& human = *world.human;
  human.restPose();
  Landmarks rest = humanLandmarks(human);
  human.reset();
  double dt = 1.0 / 120.0;
  SimulateOptions warmup;
  warmup.dt = [dt](double) { return dt; };
  simulate(world, 4, {{0, [speed](ProceduralHuman& h) { h.setTargetSpeed(speed); }}}, warmup);
  std::vector<Landmarks> frames;
  frames.push_back(humanLandmarks(human));
  SimulateOptions collect;
  collect.dt = [dt](double) { return dt; };
  collect.start = 4;
  collect.onFrame = [&](double) { frames.push_back(humanLandmarks(human)); };
  simulate(world, seconds, {}, collect);
  LandmarkSeries series;
  series.dt = dt;
  series.legLength = human.legLength;
  series.rest = rest;
  series.frames = frames;
  HumanGaitResult result;
  result.series = series;
  result.analysis = analyzeGait(series);
  result.legLength = human.legLength;
  return result;
}

}  // namespace loco::test
