// Tiny in-tree check macros for Wave 0b unit tests.
//
// We deliberately avoid pulling in GoogleTest here because:
//   - vcpkg + system GTest packaging is uneven across the platforms we
//     need Wave 0b to build on (Ubuntu 18.04 ships source-only,
//     vcpkg ships binaries),
//   - Wave 0b tests are simple value checks; fixtures and parameterized
//     tests are not needed yet.
// GTest can be introduced in a later milestone (e.g. M3) when we have an
// actual need for its fixture/mock machinery.
//
// Each test is a standalone executable that returns 0 on success and
// non-zero on the first failure. CTest treats non-zero as failure.

#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace mscal::testing {
inline int& failure_count() noexcept {
  static int n = 0;
  return n;
}
}  // namespace mscal::testing

#define MSCAL_CHECK(expr)                                                      \
  do {                                                                         \
    if (!(expr)) {                                                             \
      std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #expr);   \
      ++::mscal::testing::failure_count();                                     \
    }                                                                          \
  } while (0)

#define MSCAL_CHECK_EQ(a, b)                                                   \
  do {                                                                         \
    auto _a = (a);                                                             \
    auto _b = (b);                                                             \
    if (!(_a == _b)) {                                                         \
      std::fprintf(stderr, "[FAIL] %s:%d: %s == %s\n",                         \
                   __FILE__, __LINE__, #a, #b);                                \
      ++::mscal::testing::failure_count();                                     \
    }                                                                          \
  } while (0)

#define MSCAL_CHECK_NEAR(a, b, eps)                                            \
  do {                                                                         \
    const double _a = static_cast<double>(a);                                  \
    const double _b = static_cast<double>(b);                                  \
    const double _e = static_cast<double>(eps);                                \
    if (std::fabs(_a - _b) > _e) {                                             \
      std::fprintf(stderr,                                                     \
                   "[FAIL] %s:%d: |%s - %s| > %s   (a=%.17g b=%.17g)\n",       \
                   __FILE__, __LINE__, #a, #b, #eps, _a, _b);                  \
      ++::mscal::testing::failure_count();                                     \
    }                                                                          \
  } while (0)

#define MSCAL_TEST_REPORT(name)                                                \
  do {                                                                         \
    const int _fails = ::mscal::testing::failure_count();                      \
    if (_fails == 0) {                                                         \
      std::printf("[PASS] %s\n", (name));                                      \
      return 0;                                                                \
    }                                                                          \
    std::fprintf(stderr, "[FAIL] %s: %d failed checks\n", (name), _fails);     \
    return 1;                                                                  \
  } while (0)
