// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/tuning/basicControls.ts.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "loco/config.h"
#include "loco/i18n.h"

namespace loco {

/**
 * Basic controls: a few high-level settings ("tempo", "arm swing"...) that move several parameters of the
 * configuration at once. They are a layer on top of the configuration, like the presets: the locomotion
 * knows nothing about them. `applyBasicControls` turns them into parameters for `setConfig`
 * (here: a `ConfigPatch` to pass to `applyPatch` / `validateConfig`).
 *
 * This is pure data + arithmetic: no UI code (the TS file is the table behind
 * the lab page's controls).
 */
enum class BasicControlName {
  kTempo,
  kStride,
  kStepHeight,
  kKnees,
  kHipSway,
  kArmSwing,
  kArmSpread,
  kArmForward,
  kLean,
  kLooseness,
  kAgility,
  kNaturalness,
  kIntensity,
};

/** Name of a control, as in TS (`'tempo'`, `'stride'`, ...). */
const char* basicControlName(BasicControlName name);

enum class BasicControlKind {
  kFactor,   // multiplies (neutral 1)
  kDegrees,  // adds degrees (neutral 0)
};

struct BasicControlInfo {
  BasicControlName name;
  /** Name for a UI, in English and Spanish. */
  LocalizedText label;
  /** What it does, in one sentence, in English and Spanish. */
  LocalizedText description;
  /** 'factor': multiplies (neutral 1); 'degrees': adds degrees (neutral 0). */
  BasicControlKind kind;
  double min;
  double max;
  /** Value that leaves the configuration as it is. */
  double neutral;
  /** Parameters of the configuration that it moves (config key names). */
  std::vector<std::string> params;
};

/** All the basic controls, in the order in which it makes sense to show them. */
const std::vector<BasicControlInfo>& basicControls();

/** The info of one control (TS file-local `controlInfo`). */
const BasicControlInfo& controlInfo(BasicControlName name);

/** Values of the basic controls; any missing ones, at their neutral value. */
using BasicControls = std::map<BasicControlName, double>;

/** All the controls at their neutral value (they change nothing). */
std::map<BasicControlName, double> neutralBasicControls();

/**
 * Parameters resulting from applying the basic controls on top of `base` (e.g. the default values or
 * those of a preset). Returns only the parameters the controls move, with their final value, in the
 * same order as the TS object literal. Out-of-range values are clamped to the range of the control:
 * the result is always a valid configuration.
 *
 * Careful: applied on top of the current config, it accumulates with whatever was already there; to
 * compute from scratch, apply it on top of `defaultConfig()` (or on top of a preset).
 */
ConfigPatch applyBasicControls(const ProceduralHumanConfig& base, const BasicControls& values);

}  // namespace loco
