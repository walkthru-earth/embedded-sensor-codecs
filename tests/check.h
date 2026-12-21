#pragma once

// assert() checks nothing under NDEBUG, so the Release tests would pass with
// every check gone. CHECK always runs and aborts with the line and the
// condition.

#include <cstdio>
#include <cstdlib>
#include <expected>

#define CHECK(condition)                                                       \
  ((condition) ? static_cast<void>(0)                                          \
               : ::embedded_sensor_codecs_test::fail(#condition, __LINE__))

namespace embedded_sensor_codecs_test {
[[noreturn]] inline void fail(const char *condition, int line) {
  std::fprintf(stderr, "CHECK failed at line %d: %s\n", line, condition);
  std::abort();
}

// True only when the call failed with exactly this error. Reading .error() on
// a std::expected that holds a value is undefined, so a test never reads it
// without this check.
template <class T, class E>
[[nodiscard]] constexpr bool fails_with(const std::expected<T, E> &result,
                                        E error) {
  return !result.has_value() && result.error() == error;
}
} // namespace embedded_sensor_codecs_test

using embedded_sensor_codecs_test::fails_with;
