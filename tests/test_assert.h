#ifndef LOCALROUTE_TESTS_TEST_ASSERT_H_
#define LOCALROUTE_TESTS_TEST_ASSERT_H_

#include <stdexcept>
#include <string>

#ifndef CHECK
#define CHECK(x)                                                           \
  do {                                                                     \
    if (!(x)) {                                                            \
      throw std::runtime_error(#x " at line " + std::to_string(__LINE__)); \
    }                                                                      \
  } while (0)
#endif

#endif  // LOCALROUTE_TESTS_TEST_ASSERT_H_
