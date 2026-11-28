// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/GaitDiagram.ts.
#pragma once

#include <string>

#include "loco/i18n.h"
#include "loco/locomotion/gait_controller.h"
#include "loco/rig/human_rig.h"

namespace loco {

struct GaitDiagramOptions {
  /** Language of the texts (English by default). */
  Language language = Language::kEnglish;
};

/**
 * Diagram of the gait cycle (HTML in TS):
 * one bar per foot; colored stretch = stance, dark = swing.
 * The white line is the current global phase.
 *
 * There is no DOM here, so the diagram is plain data instead: `update()`
 * computes the marker position (percent of the bar), the label text and the
 * per-foot stance gradients (the exact CSS strings the TS code writes into
 * `row.style.background`, so a caller can drop them into a page unchanged).
 * `stanceGradient()` is public here (private in TS) because it is the
 * testable output of the class.
 */
class GaitDiagram {
 public:
  GaitDiagram(const GaitController& gait, const GaitDiagramOptions& options = {});

  void update();

  /** Position of the phase marker, in percent (TS `marker.style.left`). */
  double markerPercent() const { return markerPercent_; }
  /** Label line (TS `label.textContent`). */
  const std::string& labelText() const { return label_; }
  /** Row title of a foot (TS `row.title`). */
  std::string sideName(Side side) const;
  /** CSS gradient with the foot's stance stretch over the global phase 0 -> 1. */
  std::string stanceGradient(Side side) const;

  // Mirrors TS `set visible(value)` (element visibility; no DOM here, so it
  // is just a flag the caller can read).
  bool visible = true;

 private:
  const GaitController& gait_;
  Language language_;
  std::string phaseText_;
  std::string stepsText_;
  std::string leftText_;
  std::string rightText_;
  double markerPercent_ = 0;
  std::string label_;
};

}  // namespace loco
