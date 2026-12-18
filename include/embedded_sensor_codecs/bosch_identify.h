#pragma once

// Tells which Bosch Sensortec environmental sensor answers at one I2C
// address, with reads only. Header only and bus agnostic. Written from the
// datasheets the family headers cite. No Bosch driver code is copied.
//
// Chip id registers and values
//
//   family  part    address      register  value  source
//   BMx280  BMP280  0x76, 0x77   0xD0      0x58   BMP280 4.3.1
//   BMx280  BME280  0x76, 0x77   0xD0      0x60   BME280 5.4.1
//   BME68x  BME680  0x76, 0x77   0xD0      0x61   BME680 5.3.1.6
//   BME68x  BME688  0x76, 0x77   0xD0      0x61   BME688 5.3.2.2
//   BMP3xx  BMP388  0x76, 0x77   0x00      0x50   BMP388 4.3.1
//   BMP3xx  BMP390  0x76, 0x77   0x00      0x60   BMP390 4.3.1
//   BMP5xx  BMP581  0x46, 0x47   0x01      0x50   BMP581 7.1
//   BMP5xx  BMP585  0x46, 0x47   0x01      0x51   BMP585 8.1
//
// The BME680 and the BME688 share 0x61 at 0xD0. variant_id at 0xF0 splits
// them, see bme68x.h. The BMP5xx parts sit at other addresses and need one
// read. At 0x76 and 0x77 one read is not enough. Three families share the
// addresses and keep their id in two different registers. 0x60 is the BME280
// id at 0xD0 and the BMP390 id at 0x00. The BMx280 and BME68x datasheets
// give no value for 0x00. On the BME68x 0x00 is res_heat_val, a trim byte
// that can hold any value (BME680 3.3.5). The BMP3xx datasheets give no
// value for 0xD0. Reserved registers have no guaranteed value (BMP280 4.1,
// BME280 5.1, BME680 5.1, BME688 5.1). So identify_bosch() reads both 0xD0
// and 0x00 and accepts a family only when the other id register does not
// also name a family. Otherwise it returns Ambiguous with both bytes, and
// the caller picks the family header that matches the board. Whether a real
// part ever reads 0x50, 0x58, 0x60 or 0x61 at the other family's register
// has not been checked on hardware.
//
// What the reads do to other devices at the same address
//
// Every register read writes the register number first. A TI TCA9548A I2C
// switch can sit at 0x76 or 0x77 (TCA9548A SCPS207H, May 2012, revised
// September 2024, 7.5.2 table 7-1, A2 A1 A0 = HHL or HHH). It stores the last byte it
// receives as its channel select register (7.5.4), and the selection takes
// effect at the next stop condition. A read of 0xD0 selects channels 4, 6
// and 7, and a read of 0x00 deselects every channel, the power-up state
// (7.4.2). identify_bosch() therefore reads 0xD0 first and 0x00 second, so a
// TCA9548A is left with no channel selected. Between the two reads, devices
// at the same address on channels 4, 6 and 7 are on the bus and may answer
// the 0x00 read together with the switch. A TCA9548A answers a read with its
// control register (7.5.3.2, figure 7-5), so it reads 0xD0 at 0xD0 and gives
// UnknownChipId. Other parts at 0x76 and 0x77, for example the TE MS5611,
// and other parts at 0x46 and 0x47 were not surveyed.

#include "embedded_sensor_codecs/bme280.h"
#include "embedded_sensor_codecs/bme68x.h"
#include "embedded_sensor_codecs/bmp3xx.h"
#include "embedded_sensor_codecs/bmp5xx.h"
#include "embedded_sensor_codecs/bosch_common.h"

#include <array>
#include <cstdint>
#include <expected>
#include <optional>
#include <string_view>

namespace embedded_sensor_codecs {

// Explicit values, 0 is never used.
enum class BoschFamily : std::uint8_t {
  Bme280 = 1, // BMP280 and BME280, bme280.h
  Bme68x = 2, // BME680 and BME688, bme68x.h
  Bmp3xx = 3, // BMP388 and BMP390, bmp3xx.h
  Bmp5xx = 4, // BMP581 and BMP585, bmp5xx.h
};

[[nodiscard]] constexpr std::string_view
bosch_family_name(BoschFamily family) noexcept {
  switch (family) {
  case BoschFamily::Bme280:
    return "bme280";
  case BoschFamily::Bme68x:
    return "bme68x";
  case BoschFamily::Bmp3xx:
    return "bmp3xx";
  case BoschFamily::Bmp5xx:
    return "bmp5xx";
  }
  return "unknown";
}

// Explicit values, 0 is never used.
enum class BoschVariant : std::uint8_t {
  Bmp280 = 1,
  Bme280 = 2,
  Bme680 = 3,
  Bme688 = 4,
  Bmp388 = 5,
  Bmp390 = 6,
  Bmp581 = 7,
  Bmp585 = 8,
};

[[nodiscard]] constexpr std::string_view
bosch_variant_name(BoschVariant variant) noexcept {
  switch (variant) {
  case BoschVariant::Bmp280:
    return "bmp280";
  case BoschVariant::Bme280:
    return "bme280";
  case BoschVariant::Bme680:
    return "bme680";
  case BoschVariant::Bme688:
    return "bme688";
  case BoschVariant::Bmp388:
    return "bmp388";
  case BoschVariant::Bmp390:
    return "bmp390";
  case BoschVariant::Bmp581:
    return "bmp581";
  case BoschVariant::Bmp585:
    return "bmp585";
  }
  return "unknown";
}

// Why identify_bosch() found no single part.
enum class [[nodiscard]] BoschIdentifyError : std::uint8_t {
  IoUnset = 1,        // no read callback, no bus traffic at all
  ReadFailed = 2,     // a read got a NACK, a bus error or too few bytes
  UnknownChipId = 3,  // no id register holds a known value
  Ambiguous = 4,      // 0xD0 and 0x00 both hold a known id
  UnknownVariant = 5, // 0xD0 is 0x61 and 0xF0 is neither 0x00 nor 0x01
  InvalidAddress = 6, // not 0x46, 0x47, 0x76 or 0x77, no bus traffic at all
};

[[nodiscard]] constexpr const char *
bosch_identify_error_name(BoschIdentifyError error) noexcept {
  switch (error) {
  case BoschIdentifyError::IoUnset:
    return "io-unset";
  case BoschIdentifyError::ReadFailed:
    return "read-failed";
  case BoschIdentifyError::UnknownChipId:
    return "unknown-chip-id";
  case BoschIdentifyError::Ambiguous:
    return "ambiguous";
  case BoschIdentifyError::UnknownVariant:
    return "unknown-variant";
  case BoschIdentifyError::InvalidAddress:
    return "invalid-address";
  }
  return "unknown";
}

struct BoschIdentity {
  BoschFamily family = BoschFamily::Bme280;
  BoschVariant variant = BoschVariant::Bmp280;
  std::uint8_t address = 0;
  std::uint8_t chip_id = 0; // the id register of the family
  std::optional<std::uint8_t> variant_id; // BME68x 0xF0 only
};

// What identify_bosch() read, for logs and for a caller that resolves
// Ambiguous by board knowledge. An empty field was not read.
struct BoschIdBytes {
  std::optional<std::uint8_t> reg_d0;
  std::optional<std::uint8_t> reg_00;
  std::optional<std::uint8_t> reg_01; // BMP5xx
  std::optional<std::uint8_t> reg_f0; // BME68x
};

struct BoschIdentifyResult {
  std::expected<BoschIdentity, BoschIdentifyError> identity =
      std::unexpected(BoschIdentifyError::IoUnset);
  BoschIdBytes bytes{};
};

// The family and variant one id byte pair names, with no bus access. `d0`
// is 0xD0, `r00` is 0x00 and `f0` is 0xF0 (read only when `d0` is 0x61).
// The rule of the comment at the top of this file.
[[nodiscard]] constexpr std::expected<BoschIdentity, BoschIdentifyError>
classify_bosch(std::uint8_t address, std::uint8_t d0, std::uint8_t r00,
               std::optional<std::uint8_t> f0) noexcept {
  const auto bmx280 = Bme280::variant_from_chip_id(d0);
  const bool bme68x = d0 == Bme68x::kChipId;
  const auto bmp3xx = Bmp3xx::variant_from_chip_id(r00);
  if ((bmx280 || bme68x) && bmp3xx)
    return std::unexpected(BoschIdentifyError::Ambiguous);
  if (bmx280)
    return BoschIdentity{
        .family = BoschFamily::Bme280,
        .variant = *bmx280 == Bme280Variant::Bme280 ? BoschVariant::Bme280
                                                    : BoschVariant::Bmp280,
        .address = address,
        .chip_id = d0,
        .variant_id = std::nullopt};
  if (bme68x) {
    if (!f0)
      return std::unexpected(BoschIdentifyError::UnknownVariant);
    const auto variant = Bme68x::variant_from_id(*f0);
    if (!variant)
      return std::unexpected(BoschIdentifyError::UnknownVariant);
    return BoschIdentity{
        .family = BoschFamily::Bme68x,
        .variant = *variant == Bme68xVariant::Bme688 ? BoschVariant::Bme688
                                                     : BoschVariant::Bme680,
        .address = address,
        .chip_id = d0,
        .variant_id = f0};
  }
  if (bmp3xx)
    return BoschIdentity{
        .family = BoschFamily::Bmp3xx,
        .variant = *bmp3xx == Bmp3xxVariant::Bmp390 ? BoschVariant::Bmp390
                                                    : BoschVariant::Bmp388,
        .address = address,
        .chip_id = r00,
        .variant_id = std::nullopt};
  return std::unexpected(BoschIdentifyError::UnknownChipId);
}

// Reads only, nothing is written. At 0x46 and 0x47 one read of 0x01. At
// 0x76 and 0x77 a read of 0xD0, then 0x00, then 0xF0 only when 0xD0 is 0x61
// and 0x00 names no BMP3xx. Every byte read comes back in `bytes`, also on
// failure.
[[nodiscard]] inline BoschIdentifyResult
identify_bosch(const BoschIo &io, std::uint8_t address) noexcept {
  BoschIdentifyResult result;
  const bool bmp5xx_address =
      address == Bmp5xx::kAddresses[0] || address == Bmp5xx::kAddresses[1];
  const bool shared_address =
      address == Bme280::kAddresses[0] || address == Bme280::kAddresses[1];
  if (!bmp5xx_address && !shared_address) {
    result.identity = std::unexpected(BoschIdentifyError::InvalidAddress);
    return result;
  }
  if (io.read == nullptr) {
    result.identity = std::unexpected(BoschIdentifyError::IoUnset);
    return result;
  }
  const auto read_one = [&](std::uint8_t reg) -> std::optional<std::uint8_t> {
    std::array<std::uint8_t, 1> value{};
    if (!io.read(io.context, address, reg, value))
      return std::nullopt;
    return value[0];
  };
  if (bmp5xx_address) {
    result.bytes.reg_01 = read_one(Bmp5xx::kRegChipId);
    if (!result.bytes.reg_01) {
      result.identity = std::unexpected(BoschIdentifyError::ReadFailed);
      return result;
    }
    const auto variant = Bmp5xx::variant_from_chip_id(*result.bytes.reg_01);
    if (!variant) {
      result.identity = std::unexpected(BoschIdentifyError::UnknownChipId);
      return result;
    }
    result.identity = BoschIdentity{
        .family = BoschFamily::Bmp5xx,
        .variant = *variant == Bmp5xxVariant::Bmp585 ? BoschVariant::Bmp585
                                                     : BoschVariant::Bmp581,
        .address = address,
        .chip_id = *result.bytes.reg_01,
        .variant_id = std::nullopt};
    return result;
  }
  result.bytes.reg_d0 = read_one(Bme280::kRegChipId);
  if (!result.bytes.reg_d0) {
    result.identity = std::unexpected(BoschIdentifyError::ReadFailed);
    return result;
  }
  result.bytes.reg_00 = read_one(Bmp3xx::kRegChipId);
  if (!result.bytes.reg_00) {
    result.identity = std::unexpected(BoschIdentifyError::ReadFailed);
    return result;
  }
  if (*result.bytes.reg_d0 == Bme68x::kChipId &&
      !Bmp3xx::variant_from_chip_id(*result.bytes.reg_00)) {
    result.bytes.reg_f0 = read_one(Bme68x::kRegVariantId);
    if (!result.bytes.reg_f0) {
      result.identity = std::unexpected(BoschIdentifyError::ReadFailed);
      return result;
    }
  }
  result.identity = classify_bosch(address, *result.bytes.reg_d0,
                                   *result.bytes.reg_00, result.bytes.reg_f0);
  return result;
}

} // namespace embedded_sensor_codecs
