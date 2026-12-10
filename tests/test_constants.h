// Shared pin IDs, default block dimensions, and tolerances for L0 tests.
// Keeps test fixtures consistent across routing, layered, and electrical
// suites.
// See docs/guide/15_testing_and_benchmarks.md

#ifndef LOCALROUTE_TESTS_TEST_CONSTANTS_H_
#define LOCALROUTE_TESTS_TEST_CONSTANTS_H_

#include "localroute/local_route_solver.h"

namespace localroute::test_constants {

inline constexpr Id kDefaultRightPinId = 1;
inline constexpr Id kDefaultLeftPinId = 2;
inline constexpr double kDefaultBlockWidth = 40.0;
inline constexpr double kDefaultBlockHeight = 40.0;
inline constexpr double kDefaultPairSecondBlockX = 200.0;
inline constexpr double kDefaultOrthoTolerance = 1e-6;

}  // namespace localroute::test_constants

#endif  // LOCALROUTE_TESTS_TEST_CONSTANTS_H_
