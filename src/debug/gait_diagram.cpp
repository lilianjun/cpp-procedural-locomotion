// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/debug/GaitDiagram.ts.
#include "loco/debug/gait_diagram.h"

#include <charconv>
#include <cmath>
#include <cstdio>

namespace loco {
namespace {

// Bar colors, as in the TS source.
const char* kColors[] = {"#4fc3f7", "#ffb74d"};  // indexed by sideIndex()
const char* kSwingColor = "#2a2d33";

/** Texts of the diagram in each language. */
struct GaitTexts {
  LocalizedText phase;
  LocalizedText stepsPerSecond;
  LocalizedText left;
  LocalizedText right;
};

const GaitTexts kTexts{{"phase", "fase"},
                       {"steps/s", "pasos/s"},
                       {"Left", "Izquierdo"},
                       {"Right", "Derecho"}};

// JS Number.prototype.toString for a finite double: shortest round-trip
// digits, fixed notation iff -6 < k <= 21 (k = decimal-point position),
// scientific otherwise ("1e-7", "1e+21"). Matches V8/SpiderMonkey output.
std::string jsNumber(double v) {
  if (v == 0) return "0";
  if (std::isnan(v)) return "NaN";
  if (std::isinf(v)) return v > 0 ? "Infinity" : "-Infinity";
  char buf[64];
  const auto res = std::to_chars(buf, buf + sizeof(buf), v, std::chars_format::scientific);
  // res: [-]d[.ddd]e(+|-)XX, shortest digits.
  const std::string s(buf, res.ptr);
  const bool neg = !s.empty() && s[0] == '-';
  const std::size_t ePos = s.find('e');
  const int exp10 = std::stoi(s.substr(ePos + 1));
  std::string digits;
  for (std::size_t i = neg ? 1 : 0; i < ePos; ++i) {
    if (s[i] != '.') digits += s[i];
  }
  const long long n = static_cast<long long>(digits.size());
  const long long k = static_cast<long long>(exp10) + 1;  // digits before the point
  std::string out = neg ? "-" : "";
  if (k > -6 && k <= 21) {
    if (k <= 0) {
      out += "0.";
      out.append(static_cast<std::size_t>(-k), '0');
      out += digits;
    } else if (k >= n) {
      out += digits;
      out.append(static_cast<std::size_t>(k - n), '0');
    } else {
      out += digits.substr(0, static_cast<std::size_t>(k));
      out += '.';
      out += digits.substr(static_cast<std::size_t>(k));
    }
  } else {
    out += digits.substr(0, 1);
    if (n > 1) {
      out += '.';
      out += digits.substr(1);
    }
    out += 'e';
    out += (k - 1 >= 0 ? "+" : "-");
    out += std::to_string(k - 1 >= 0 ? k - 1 : -(k - 1));
  }
  return out;
}

// JS Number.prototype.toFixed(2): rounds half away from zero on the exact
// binary value (what V8/SpiderMonkey do; e.g. (0.055).toFixed(2) === "0.06",
// (2.675).toFixed(2) === "2.67", (-0.125).toFixed(2) === "-0.13").
std::string toFixed2(double v) {
  const double scaled = std::fabs(v) * 100.0;
  const long long r = static_cast<long long>(std::floor(scaled + 0.5));
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%s%lld.%02lld", v < 0 ? "-" : "", r / 100, r % 100);
  return buf;
}

}  // namespace

GaitDiagram::GaitDiagram(const GaitController& gait, const GaitDiagramOptions& options)
    : gait_(gait), language_(options.language) {
  const GaitTexts& t = kTexts;
  phaseText_ = textFor(t.phase, language_);
  stepsText_ = textFor(t.stepsPerSecond, language_);
  leftText_ = textFor(t.left, language_);
  rightText_ = textFor(t.right, language_);
  update();
}

void GaitDiagram::update() {
  const GaitController& g = gait_;
  markerPercent_ = g.phase * 100;
  const std::string mode = g.mode == GaitMode::kWalk ? "WALK" : "IDLE";
  label_ = "Gait: " + mode + " \u00b7 " + phaseText_ + " " + toFixed2(g.phase) + " \u00b7 " +
           toFixed2(g.frequency * 2) + " " + stepsText_;
}

std::string GaitDiagram::sideName(Side side) const {
  return side == Side::kLeft ? leftText_ : rightText_;
}

std::string GaitDiagram::stanceGradient(Side side) const {
  const double b = gait_.duty[sideIndex(side)] * 100;
  const double start = gait_.offsets[sideIndex(side)] == 0
                           ? 0
                           : 100 - gait_.offsets[sideIndex(side)] * 100;
  const double end = start + b;
  const char* c = kColors[sideIndex(side)];
  if (end <= 100) {
    return std::string("linear-gradient(90deg, ") + kSwingColor + " " + jsNumber(start) + "%, " + c +
           " " + jsNumber(start) + "%, " + c + " " + jsNumber(end) + "%, " + kSwingColor + " " +
           jsNumber(end) + "%)";
  }
  const double wrap = end - 100;
  return std::string("linear-gradient(90deg, ") + c + " " + jsNumber(wrap) + "%, " + kSwingColor + " " +
         jsNumber(wrap) + "%, " + kSwingColor + " " + jsNumber(start) + "%, " + c + " " +
         jsNumber(start) + "%)";
}

}  // namespace loco
