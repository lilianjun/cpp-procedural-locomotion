// Minimal test harness: no external dependencies (no gtest on this machine).
// Each test file uses LOCO_TEST(name) { ... } with LOCO_CHECK* assertions.
// Build the `loco_tests` binary and run it; pass a substring argument to run
// only the tests whose names contain it. Exit code 0 = all green.
#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace loco::test {

struct TestCase {
  std::string name;
  std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> r;
  return r;
}
inline int& failureCount() {
  static int n = 0;
  return n;
}
inline int& checkCount() {
  static int n = 0;
  return n;
}
inline std::string& currentTest() {
  static std::string s;
  return s;
}

inline void reportFail(const char* expr, const char* file, int line, const std::string& msg = "") {
  ++failureCount();
  std::fprintf(stderr, "FAIL [%s] %s:%d: %s%s\n", currentTest().c_str(), file, line, expr,
               msg.empty() ? "" : (" — " + msg).c_str());
}

inline void check(bool cond, const char* expr, const char* file, int line) {
  ++checkCount();
  if (!cond) reportFail(expr, file, line);
}

inline void checkNear(double actual, double expected, double tol, const char* expr, const char* file, int line) {
  ++checkCount();
  if (!(std::fabs(actual - expected) <= tol)) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), " (expected %.17g, got %.17g, tol %.3g)", expected, actual, tol);
    reportFail(expr, file, line, buf);
  }
}

inline void checkFinite(double v, const char* expr, const char* file, int line) {
  ++checkCount();
  if (!std::isfinite(v)) reportFail(expr, file, line, " (not finite)");
}

inline int registerTest(const char* name, std::function<void()> fn) {
  registry().push_back({name, std::move(fn)});
  return 0;
}

inline int runTests(int argc, char** argv) {
  const char* filter = argc > 1 ? argv[1] : "";
  int ran = 0;
  for (auto& t : registry()) {
    if (filter[0] != '\0' && t.name.find(filter) == std::string::npos) continue;
    currentTest() = t.name;
    ++ran;
    t.fn();
  }
  std::fprintf(stderr, "%d test(s), %d check(s), %d failure(s)\n", ran, checkCount(), failureCount());
  return failureCount() == 0 ? 0 : 1;
}

}  // namespace loco::test

#define LOCO_TEST(name)                                                                                \
  static void loco_test_fn_##name();                                                                     \
  static const int loco_test_reg_##name = ::loco::test::registerTest(#name, &loco_test_fn_##name);       \
  static void loco_test_fn_##name()

#define LOCO_CHECK(cond) ::loco::test::check(static_cast<bool>(cond), #cond, __FILE__, __LINE__)
#define LOCO_CHECK_NEAR(a, b, tol) ::loco::test::checkNear((a), (b), (tol), #a " ~= " #b, __FILE__, __LINE__)
#define LOCO_CHECK_FINITE(v) ::loco::test::checkFinite((v), #v, __FILE__, __LINE__)
