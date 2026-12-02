// Minimal host-test helpers: no framework, one executable per test file.
#pragma once
#include <cmath>
#include <cstdio>

inline bool &check_failed() {
  static bool failed = false;
  return failed;
}

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      std::printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      check_failed() = true;                                               \
    }                                                                      \
  } while (0)

#define CHECK_NEAR(a, b, eps)                                                          \
  do {                                                                                 \
    const double a_ = (a), b_ = (b);                                                   \
    if (!(std::fabs(a_ - b_) <= (eps))) {                                              \
      std::printf("%s:%d: CHECK_NEAR failed: %s = %g, %s = %g\n", __FILE__, __LINE__, \
                  #a, a_, #b, b_);                                                     \
      check_failed() = true;                                                           \
    }                                                                                  \
  } while (0)

inline int check_result() {
  std::printf(check_failed() ? "FAILED\n" : "OK\n");
  return check_failed() ? 1 : 0;
}
