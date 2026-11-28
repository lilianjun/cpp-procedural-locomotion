// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Port of src/i18n.ts.
#pragma once

#include <string>

namespace loco {

/** Languages of the UI texts the library provides (basic controls, debugging helpers). */
enum class Language { kEnglish, kSpanish };

/** ISO 639-1 code of a language ("en" / "es"). */
inline const char* languageCode(Language language) { return language == Language::kSpanish ? "es" : "en"; }

/** A text in each language. */
struct LocalizedText {
  std::string en;
  std::string es;
};

/** The text in the requested language. */
inline const std::string& textFor(const LocalizedText& text, Language language) {
  return language == Language::kSpanish ? text.es : text.en;
}

}  // namespace loco
