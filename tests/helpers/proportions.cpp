// Port of tests/helpers/proportions.ts.
#include "helpers/proportions.h"

#include "helpers/sim.h"
#include "loco/rig/rig_mapper.h"

namespace loco::test {

const std::vector<ProportionVariant> kProportionVariants = {
    {"piernas largas", Proportions{1.2, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
    {"piernas cortas", Proportions{0.8, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
    {"muslo largo, tibia corta",
     Proportions{std::nullopt, 1.15, 0.87, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
    {"muslo corto, tibia larga",
     Proportions{std::nullopt, 0.87, 1.15, std::nullopt, std::nullopt, std::nullopt, std::nullopt}},
    {"torso largo", Proportions{std::nullopt, std::nullopt, std::nullopt, 1.25, std::nullopt, std::nullopt, std::nullopt}},
    {"torso corto", Proportions{std::nullopt, std::nullopt, std::nullopt, 0.8, std::nullopt, std::nullopt, std::nullopt}},
    {"caderas anchas", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, 1.5, std::nullopt, std::nullopt}},
    {"caderas estrechas", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, 0.6, std::nullopt, std::nullopt}},
    {"brazos largos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 1.2, std::nullopt}},
    {"brazos cortos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 0.8, std::nullopt}},
    {"pies largos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 1.25}},
    {"pies cortos", Proportions{std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, std::nullopt, 0.8}},
    {"piernas cortas, torso largo, caderas anchas",
     Proportions{0.85, std::nullopt, std::nullopt, 1.15, 1.3, std::nullopt, std::nullopt}},
    {"piernas largas, torso corto, caderas estrechas",
     Proportions{1.15, std::nullopt, std::nullopt, 0.85, 0.75, std::nullopt, std::nullopt}},
};

namespace {
double averageAnkleY(const HumanRig& rig) {
  Vec3 v;
  rig.left.foot->getWorldPosition(v);
  double l = v.y;
  rig.right.foot->getWorldPosition(v);
  return (l + v.y) / 2;
}
}  // namespace

void reshape(Node* model, const Proportions& p) {
  model->updateWorldMatrix(true, true);
  RigMappingResult mapped = mapHumanRig(model, mixamoMapping);
  if (!mapped.rig) return;
  HumanRig& rig = *mapped.rig;
  double ankleHeight = averageAnkleY(rig);

  double thigh = (p.legs.value_or(1)) * (p.thigh.value_or(1));
  double shin = (p.legs.value_or(1)) * (p.shin.value_or(1));
  for (Side side : kSides) {
    rig.leg(side).shin->position.multiplyScalar(thigh);
    rig.leg(side).foot->position.multiplyScalar(shin);
  }

  if (p.torso) {
    // Each bone between the hips and the neck (including ones the mapping
    // doesn't name).
    Node* bone = rig.neck ? rig.neck : (rig.chest ? rig.chest : rig.spine);
    while (bone && bone != rig.hips) {
      bone->position.multiplyScalar(*p.torso);
      bone = bone->parent;
    }
  }

  if (p.hips) {
    // Only the lateral component of each thigh's position (in hip space).
    Vec3 lateral = rig.right.thigh->position - rig.left.thigh->position;
    lateral.normalize();
    for (Side side : kSides) {
      Vec3& position = rig.leg(side).thigh->position;
      position.addScaledVector(lateral, position.dot(lateral) * (*p.hips - 1));
    }
  }

  if (p.arms) {
    for (auto* arm : {rig.leftArm ? &*rig.leftArm : nullptr, rig.rightArm ? &*rig.rightArm : nullptr}) {
      if (!arm) continue;
      arm->forearm->position.multiplyScalar(*p.arms);
      arm->hand->position.multiplyScalar(*p.arms);
    }
  }

  model->updateWorldMatrix(true, true);
  if (p.feet) {
    for (Side side : kSides) {
      LegBones& leg = rig.leg(side);
      if (!leg.toe) continue;
      Vec3 ankle;
      leg.foot->getWorldPosition(ankle);
      Vec3 toePos;
      leg.toe->getWorldPosition(toePos);
      Vec3 offset = toePos - ankle;
      Vec3 target = ankle;
      target.x += offset.x * *p.feet;
      target.z += offset.z * *p.feet;
      // y unchanged (offset.y kept: target.y == ankle.y + offset.y).
      target.y += offset.y;
      Vec3 local = target;
      leg.foot->worldToLocal(local);
      leg.toe->position = local;
    }
    model->updateWorldMatrix(true, true);
  }

  // The ankles, at the height they had: the hips rise or fall by what the
  // leg changed.
  Node* hips = rig.hips;
  Vec3 target;
  hips->getWorldPosition(target);
  target.y += ankleHeight - averageAnkleY(rig);
  Vec3 local = target;
  hips->parent->worldToLocal(local);
  hips->position = local;
  model->updateWorldMatrix(true, true);
}

}  // namespace loco::test
