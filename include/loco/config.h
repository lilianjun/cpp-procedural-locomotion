// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/config.ts.
#pragma once

#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "loco/locomotion/locomotion_config.h"

namespace loco {

// Port of src/navigation/MoveToController.ts: MoveToConfig (struct only; the
// controller class is in navigation/move_to_controller.h).
struct MoveToConfig {
  double arriveRadius = 0.05;
  double maxWalkTurnAngle = 75;
  double headingLockRadius = 0.4;
  double stopTolerance = 0.1;
};

// ProceduralHumanConfig = LocomotionConfig & MoveToConfig (TS intersection).
struct ProceduralHumanConfig : public LocomotionConfig {
  double arriveRadius = 0.05;
  double maxWalkTurnAngle = 75;
  double headingLockRadius = 0.4;
  double stopTolerance = 0.1;
};

// Default values (calibrated for an adult human of ~1.8 m).
inline const ProceduralHumanConfig& defaultConfig() {
  static const ProceduralHumanConfig kDefault;
  return kDefault;
}

// Leg length (hip -> knee -> ankle, m) of the reference character (1.83 m).
inline constexpr double kReferenceLegLength = 0.8789660528788095;

// Parameters only read when the character is created.
inline constexpr const char* kConstructionOnlyParams[] = {"kneePoleDistance"};

// A partial configuration: (name, value); std::nullptr_t means null (only
// valid for stepWidth). No exceptions anywhere in this port: problems are
// collected in a vector, never thrown (TS throws ConfigError instead).
using ConfigValue = std::variant<double, std::nullptr_t>;
using ConfigPatch = std::vector<std::pair<std::string, ConfigValue>>;

// Validates `input` on top of `base`. Returns false and fills `problems`
// when invalid.
bool validateConfig(const ConfigPatch& input, const ProceduralHumanConfig& base,
                    std::vector<std::string>& problems);
inline bool validateConfig(const ConfigPatch& input, std::vector<std::string>& problems) {
  return validateConfig(input, defaultConfig(), problems);
}

// Applies a (validated) patch onto a configuration.
void applyPatch(ProceduralHumanConfig& config, const ConfigPatch& patch);

// Full configuration: the defaults with the given changes (validated).
// Returns false + problems when invalid.
bool resolveConfig(const ConfigPatch& input, ProceduralHumanConfig& out,
                   std::vector<std::string>& problems);

// Copies `config` with the lengths multiplied by `scale`; with `geometric`,
// also speeds and accelerations (x scale) and leans per acceleration (/ scale).
ProceduralHumanConfig scaleConfig(const ProceduralHumanConfig& config, double scale, bool geometric = false);

}  // namespace loco
