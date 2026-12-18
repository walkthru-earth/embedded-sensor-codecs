#pragma once

// Parts shared by the Bosch Sensortec environmental sensor headers
// (bme280.h, bme68x.h, bmp3xx.h, bmp5xx.h and bosch_identify.h). One borrowed
// register bus and checked integer arithmetic for the compensation formulas.
// Nothing here talks to a device on its own.

#include "embedded_sensor_codecs/version.h"

#include <cstdint>
#include <limits>
#include <span>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `read`
// writes the register address `reg` and then reads `data.size()` bytes with
// a repeated start. `write` writes `reg` and then `data`. Both return false on
// any NACK or bus error, and `read` also returns false when it got fewer
// bytes than asked. `data` is then ignored. The caller owns the I2C
// controller, the device handle, bus locking and speed. `write` is optional.
// Only calls that change the device use it.
struct BoschIo {
  void *context = nullptr;
  bool (*read)(void *context, std::uint8_t address, std::uint8_t reg,
               std::span<std::uint8_t> data) = nullptr;
  bool (*write)(void *context, std::uint8_t address, std::uint8_t reg,
                std::span<const std::uint8_t> data) = nullptr;
};

namespace bosch_detail {

// 64-bit arithmetic that records overflow instead of wrapping. The Bosch
// integer formulas are written for 32-bit and 64-bit types and fit them for
// real calibration words and readings. A corrupt calibration read or a
// garbage ADC word can push a product past the type. In C++ a signed
// overflow is undefined behavior, so every product, sum and left shift goes
// through here. Wherever the datasheet code fits its own types, these give
// the same result, because the wider type changes nothing when nothing
// overflows. A right shift of a negative value is arithmetic since C++20,
// which is what the datasheet code assumes. After the first failure every
// call returns 0 and `ok()` stays false, so the caller drops the result.
class Checked {
public:
  [[nodiscard]] constexpr std::int64_t mul(std::int64_t a,
                                           std::int64_t b) noexcept {
    std::int64_t result = 0;
    if (!ok_ || __builtin_mul_overflow(a, b, &result))
      return fail();
    return result;
  }
  [[nodiscard]] constexpr std::int64_t add(std::int64_t a,
                                           std::int64_t b) noexcept {
    std::int64_t result = 0;
    if (!ok_ || __builtin_add_overflow(a, b, &result))
      return fail();
    return result;
  }
  [[nodiscard]] constexpr std::int64_t sub(std::int64_t a,
                                           std::int64_t b) noexcept {
    std::int64_t result = 0;
    if (!ok_ || __builtin_sub_overflow(a, b, &result))
      return fail();
    return result;
  }
  // a << n written as a product, so an overflow is caught, not wrapped.
  [[nodiscard]] constexpr std::int64_t shl(std::int64_t a,
                                           unsigned n) noexcept {
    if (n > 62)
      return fail();
    return mul(a, std::int64_t{1} << n);
  }
  [[nodiscard]] constexpr std::int64_t shr(std::int64_t a,
                                           unsigned n) noexcept {
    if (!ok_ || n > 63)
      return fail();
    return a >> n;
  }
  // Truncating division as in C. A zero divisor fails.
  [[nodiscard]] constexpr std::int64_t div(std::int64_t a,
                                           std::int64_t b) noexcept {
    if (!ok_ || b == 0 ||
        (a == std::numeric_limits<std::int64_t>::min() && b == -1))
      return fail();
    return a / b;
  }
  [[nodiscard]] constexpr bool ok() const noexcept { return ok_; }
  // Marks the result unusable when a value leaves the range the datasheet
  // code assumes, for example before a narrowing cast.
  constexpr void require(bool condition) noexcept {
    if (!condition)
      ok_ = false;
  }

private:
  constexpr std::int64_t fail() noexcept {
    ok_ = false;
    return 0;
  }
  bool ok_ = true;
};

[[nodiscard]] constexpr std::uint16_t u16_le(std::uint8_t lsb,
                                             std::uint8_t msb) noexcept {
  return static_cast<std::uint16_t>(lsb | (msb << 8));
}
[[nodiscard]] constexpr std::int16_t s16_le(std::uint8_t lsb,
                                            std::uint8_t msb) noexcept {
  return static_cast<std::int16_t>(u16_le(lsb, msb));
}
[[nodiscard]] constexpr std::int8_t s8(std::uint8_t byte) noexcept {
  return static_cast<std::int8_t>(byte);
}

} // namespace bosch_detail
} // namespace embedded_sensor_codecs
