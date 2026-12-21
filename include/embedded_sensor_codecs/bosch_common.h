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

// Project rule for the four Bosch pressure sensor headers (bme280.h,
// bme68x.h, bmp3xx.h and bmp5xx.h). decode() reports a compensated
// temperature or pressure only inside the operating range of the part
// widened by 5 °C and 50 hPa, and sets `out_of_range` on the values when it
// drops one. The key features list on the first page and the operating
// conditions table of each datasheet give -40 to 85 °C for every part, 300 to
// 1100 hPa for the BMP280, BME280, BME680 and BME688, and 300 to 1250 hPa
// (30 to 125 kPa) for the BMP388, BMP390, BMP581 and BMP585. A reading
// outside them, a negative pressure for example, comes from a corrupt
// calibration word, a garbage ADC word or a failing part. The Bosch BME280
// and BMP3 Sensor APIs clamp such a result to the range instead (bme280.c
// lines 1253 and 1289 at commit c90d419, bmp3.c lines 2451 and 2506 at commit
// db4cf8e), which returns a plausible number for a fault, and the BME68x and
// BMP5 APIs do not check it. This library refuses it. Humidity is not judged
// by this rule and stays clamped to 0 to 100 %RH. The margin keeps a part
// that reads a little past its rated range, which the datasheets do not
// forbid.
inline constexpr std::int32_t kBoschMinTemperatureCentiC = -4500;
inline constexpr std::int32_t kBoschMaxTemperatureCentiC = 9000;
// For the parts rated to 1100 hPa and to 1250 hPa.
inline constexpr std::int32_t kBoschMinPressurePa = 25000;
inline constexpr std::int32_t kBoschMaxPressurePa1100 = 115000;
inline constexpr std::int32_t kBoschMaxPressurePa1250 = 130000;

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

// A trimming word that a blank NVM or a stuck bus gives. The reference
// words this is applied to (BMx280 and BME68x par_t1 and par_p1, BMP3xx
// par_t1 and par_t2) are far from both ends on every real part, and a 0 in
// par_p1 makes the pressure formula divide by zero. This is a project
// heuristic, the datasheets give no valid ranges for the words.
[[nodiscard]] constexpr bool stuck_word(std::uint16_t word) noexcept {
  return word == 0x0000 || word == 0xFFFF;
}

// Every byte of a block reads 0x00 or every byte reads 0xFF.
[[nodiscard]] constexpr bool
blank_block(std::span<const std::uint8_t> block) noexcept {
  bool zeros = true;
  bool ones = true;
  for (const auto byte : block) {
    zeros = zeros && byte == 0x00;
    ones = ones && byte == 0xFF;
  }
  return zeros || ones;
}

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
