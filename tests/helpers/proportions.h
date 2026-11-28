// Port of tests/helpers/proportions.ts: proportions as factors over the
// test model's, and the 14 variants the tests run.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "loco/rig/node.h"

namespace loco::test {

// Proportions of a skeleton, as factors over the test model's (1 = same).
// Each one lengthens or shortens a segment without touching the others;
// the tests then normalize the model to the reference leg length, so what
// changes is the proportion between parts.
struct Proportions {
  std::optional<double> legs;    // thigh and shin at once
  std::optional<double> thigh;   // thigh (hip -> knee)
  std::optional<double> shin;    // shin (knee -> ankle)
  std::optional<double> torso;   // torso: hips to neck (spine, chest; arms and head rise with it)
  std::optional<double> hips;    // lateral separation of the hip joints
  std::optional<double> arms;    // arm and forearm
  std::optional<double> feet;    // foot length in plan (ankle -> toes), without changing its height
};

struct ProportionVariant {
  std::string name;
  Proportions proportions;
};

// The variants tested: humans of different proportions, not deformed.
extern const std::vector<ProportionVariant> kProportionVariants;

// Returns a function that changes the skeleton's proportions (for
// createWorld({ prepare })). It moves the bones' local positions (the
// length of a bone is its child's position) and then raises or lowers the
// hips so the ankles stay at the height they had: the feet stay planted
// on the ground, at the root's height, as in an exported model.
void reshape(Node* model, const Proportions& p);

}  // namespace loco::test
