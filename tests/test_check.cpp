// The shared helper in check.h. A constant expression may not read .error() on
// a success, so these do not compile if fails_with() loses its guard.

#include "check.h"

#include <cstdint>
#include <expected>

namespace {
enum class Error : std::uint8_t { WriteNack = 2, ReadNack = 3 };
using Value = std::expected<std::uint8_t, Error>;
using Status = std::expected<void, Error>;

// A success is not a failure, even when its value has the bits of the error.
static_assert(!fails_with(Value{std::uint8_t{3}}, Error::ReadNack));
static_assert(!fails_with(Status{}, Error::ReadNack));
// Only the given error counts.
static_assert(fails_with(Value{std::unexpected(Error::ReadNack)},
                         Error::ReadNack));
static_assert(!fails_with(Value{std::unexpected(Error::WriteNack)},
                          Error::ReadNack));
static_assert(fails_with(Status{std::unexpected(Error::ReadNack)},
                         Error::ReadNack));
static_assert(!fails_with(Status{std::unexpected(Error::WriteNack)},
                          Error::ReadNack));
} // namespace

int main() {}
