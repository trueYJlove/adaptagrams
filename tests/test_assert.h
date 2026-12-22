// Minimal standalone test assertion macro for L0 test binaries.
// Contract: CHECK(x) throws std::runtime_error with expression and line number.
// See docs/guide/15_testing_and_benchmarks.md

#ifndef LOCALROUTE_TESTS_TEST_ASSERT_H_
#define LOCALROUTE_TESTS_TEST_ASSERT_H_

#include <stdexcept>
#include <string>

#if defined(__has_feature)
#define LOCALROUTE_HAS_ASAN __has_feature(address_sanitizer)
#define LOCALROUTE_HAS_TSAN __has_feature(thread_sanitizer)
#define LOCALROUTE_HAS_UBSAN __has_feature(undefined_behavior_sanitizer)
#else
#define LOCALROUTE_HAS_ASAN 0
#define LOCALROUTE_HAS_TSAN 0
#define LOCALROUTE_HAS_UBSAN 0
#endif

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__) || \
    LOCALROUTE_HAS_ASAN || LOCALROUTE_HAS_TSAN || LOCALROUTE_HAS_UBSAN
#define LOCALROUTE_SANITIZER_BUILD 1
#else
#define LOCALROUTE_SANITIZER_BUILD 0
#endif

#if (defined(NDEBUG) || defined(__OPTIMIZE__)) && !LOCALROUTE_SANITIZER_BUILD
#define LOCALROUTE_ENABLE_PERF_ASSERT 1
#else
#define LOCALROUTE_ENABLE_PERF_ASSERT 0
#endif

#ifndef CHECK
#define CHECK(x)                                                           \
  do {                                                                     \
    if (!(x)) {                                                            \
      throw std::runtime_error(#x " at line " + std::to_string(__LINE__)); \
    }                                                                      \
  } while (0)
#endif

#endif  // LOCALROUTE_TESTS_TEST_ASSERT_H_
