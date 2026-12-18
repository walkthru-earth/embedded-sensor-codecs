#pragma once

// assert() checks nothing under NDEBUG, so the Release tests would pass with
// every check gone. CHECK always runs and aborts with the line and the
// condition.

#include <cstdio>
#include <cstdlib>

#define CHECK(condition)                                                       \
  ((condition) ? static_cast<void>(0)                                          \
               : ::embedded_sensor_codecs_test::fail(#condition, __LINE__))

namespace embedded_sensor_codecs_test {
[[noreturn]] inline void fail(const char *condition, int line) {
  std::fprintf(stderr, "CHECK failed at line %d: %s\n", line, condition);
  std::abort();
}
} // namespace embedded_sensor_codecs_test
