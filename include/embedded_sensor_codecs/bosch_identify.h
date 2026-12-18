#pragma once

// Tells which Bosch Sensortec environmental sensor answers at one I2C
// address. It only reads registers, and no Bosch part takes a setting from
// it. Every register read still writes the register number first, and what
// that byte does to other devices at the address is below. Header only and
// bus agnostic. Written from the datasheets the family headers cite. No
// Bosch driver code is copied.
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
// Revision registers, read only. The BMP390 REV_ID at 0x01 reads 0x01 at
// reset (BMP390 4.3.2) and is reported, not checked. The BMP5xx REV_ID at
// 0x02 reads 0x32 (BMP581 7.2, BMP585 8.2) and must match. A later silicon
// revision gives UnknownRevision with its REV_ID in bytes.reg_02. A board
// that knows it carries a BMP5xx there names the part from its own
// configuration and constructs Bmp5xx directly, see bmp5xx.h. The BMP388,
// BMx280 and BME68x datasheets list no revision register.
//
// The BME680 and the BME688 share 0x61 at 0xD0. variant_id at 0xF0 splits
// them, see bme68x.h. The BMP5xx parts sit at other addresses and are
// named by CHIP_ID and REV_ID. At 0x76 and 0x77 one read is not enough.
// Three families share the addresses and keep their id in two different
// registers. 0x60 is the BME280 id at 0xD0 and the BMP390 id at 0x00. The
// BMx280 and BME68x datasheets give no value for 0x00. On the BME68x 0x00 is
// res_heat_val, a trim byte that can hold any value (BME680 3.3.5). The
// BMP3xx datasheets give no value for 0xD0. Reserved registers have no
// guaranteed value (BMP280 4.1, BME280 5.1, BME680 5.1, BME688 5.1). So
// identify_bosch() reads both 0xD0 and 0x00 and accepts a family only when
// the other id register does not also name a family. Otherwise it returns
// Ambiguous with both bytes, and the caller picks the family header that
// matches the board. This rule is a project heuristic, the datasheets do not
// give one. Whether a real part ever reads 0x50, 0x58, 0x60 or 0x61 at the
// other family's register has not been checked on hardware.
//
// res_heat_val is a factory trim, so a BME68x whose 0x00 happens to read
// 0x50 or 0x60 gives Ambiguous every time. No read-only register settles
// it, because the BMP3xx datasheets give no value for 0xD0 or 0xF0 either,
// so a BMP3xx could in principle read 0x61 and a valid variant_id there. A
// board with such a part names the family and calls Bme68x::identify().
//
// What the reads do to other devices at the same address
//
// I2C switches. A TI TCA9548A can sit at 0x76 or 0x77 (TCA9548A SCPS207H,
// May 2012, revised September 2024, 7.5.2 table 7-1, A2 A1 A0 = HHL or
// HHH). It stores the last byte it receives as its channel mask (7.5.4), and
// the selection takes effect at the next stop condition. It answers a read
// with that register (7.5.3.2, figure 7-5). 7.5.4 also asks for a stop right
// after the control byte, and a register read sends a repeated start there.
// The datasheet does not say what the switch does then. The reads change
// the switch as follows.
//
//   identify_bosch()     0xD0 then 0x00   every channel off at the end
//   Bme280::identify()   0xD0             channels 4, 6 and 7 on together
//   Bme68x::identify()   0xD0             channels 4, 6 and 7 on together
//   Bmp3xx::identify()   0x00             every channel off at the end
//
// A switch reads back 0xD0 at 0xD0 and 0x00 at 0x00, which names no part, so
// the 0xF0 and REV_ID reads never run there and identify gives
// UnknownChipId. Every channel off is the power-up state (7.4.2), but on a
// running board it means the board's selection is lost, and every device
// behind the switch is gone until the board selects its channel again.
// Channels 4, 6 and 7 on together join three downstream segments, and parts
// with the same address on them collide. Between the two reads of
// identify_bosch(), parts at the same address behind channels 4, 6 and 7 are
// on the bus and may answer the 0x00 read together with the switch. Other
// switches and multiplexers in 0x70 to 0x77, such as the NXP PCA9548A and
// PCA9547 and the TI TCA9546A, were not surveyed, but those that take a
// written byte as their control register behave the same way.
//
// **Never probe 0x76 or 0x77 where the board may have a TCA9548A or a
// compatible switch at that address, unless the board selects its channel
// again afterwards.**
//
// SHT4x at 0x46. identify_bosch() and Bmp5xx::identify() write 0x01 and
// then 0x02 as register pointers. Every Sensirion SHT4x ordered with the C
// address option uses 0x46 (SHT4x datasheet version 7.3, June 2026, table
// 11), and table 12 lists the SHT40-CD1B as one. Neither byte is an SHT4x
// command (table 8). An SHT4x hands out a finished result
// once and deletes it after the first acknowledged read header (SHT4x 4.1),
// so the CHIP_ID read can take the first byte of a waiting result, which is
// then lost. That byte is the temperature MSB, 0x50 or 0x51 between about
// 9.7 and 11.0 °C. The REV_ID read must also return 0x32 before a part is
// named, and on an SHT4x it most likely gets a NACK because the result is
// gone, which gives ReadFailed. What an SHT4x does with an unlisted command
// is not in its datasheet. **Never probe 0x46 on a board that may carry an
// SHT4x there, such as the SHT40-CD1B.** `sht4x.h` and identify_0x46() in
// `climate_identify.h` are the SHT4x side, and that file says what its
// probe does to a BMP5xx.
//
// Other parts at 0x76 and 0x77, for example the TE MS5611, and other parts
// at 0x46 and 0x47 were not surveyed.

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
  IoUnset = 1,         // no read callback, no bus traffic at all
  ReadFailed = 2,      // a read got a NACK, a bus error or too few bytes
  UnknownChipId = 3,   // no id register holds a known value
  Ambiguous = 4,       // 0xD0 and 0x00 both hold a known id
  UnknownVariant = 5,  // 0xD0 is 0x61 and 0xF0 is neither 0x00 nor 0x01
  InvalidAddress = 6,  // not 0x46, 0x47, 0x76 or 0x77, no bus traffic at all
  UnknownRevision = 7, // BMP5xx CHIP_ID matched and REV_ID is not 0x32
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
  case BoschIdentifyError::UnknownRevision:
    return "unknown-revision";
  }
  return "unknown";
}

struct BoschIdentity {
  BoschFamily family = BoschFamily::Bme280;
  BoschVariant variant = BoschVariant::Bmp280;
  std::uint8_t address = 0;
  std::uint8_t chip_id = 0; // the id register of the family
  std::optional<std::uint8_t> variant_id; // BME68x 0xF0 only
  // BMP390 REV_ID at 0x01, empty when that read failed, and BMP5xx REV_ID
  // at 0x02. Empty on parts without a revision register.
  std::optional<std::uint8_t> rev_id;
};

// What identify_bosch() read, for logs and for a caller that resolves
// Ambiguous by board knowledge. An empty field was not read.
struct BoschIdBytes {
  std::optional<std::uint8_t> reg_d0;
  std::optional<std::uint8_t> reg_00;
  std::optional<std::uint8_t> reg_01; // BMP5xx CHIP_ID or BMP390 REV_ID
  std::optional<std::uint8_t> reg_02; // BMP5xx REV_ID
  std::optional<std::uint8_t> reg_f0; // BME68x
};

struct BoschIdentifyResult {
  std::expected<BoschIdentity, BoschIdentifyError> identity =
      std::unexpected(BoschIdentifyError::IoUnset);
  BoschIdBytes bytes{};
};

// The family and variant one id byte pair names, with no bus access. `d0`
// is 0xD0, `r00` is 0x00 and `f0` is 0xF0 (read only when `d0` is 0x61).
// The rule of the comment at the top of this file, a project heuristic.
[[nodiscard]] constexpr std::expected<BoschIdentity, BoschIdentifyError>
classify_bosch(std::uint8_t address, std::uint8_t d0, std::uint8_t r00,
               std::optional<std::uint8_t> f0) noexcept {
  const auto bmx280 = Bme280::variant_from_chip_id(d0);
  const bool bme68x = d0 == Bme68x::kChipId;
  const auto bmp3xx = Bmp3xx::variant_from_chip_id(r00);
  if ((bmx280 || bme68x) && bmp3xx)
    return std::unexpected(BoschIdentifyError::Ambiguous);
  if (bmx280)
    return BoschIdentity{.family = BoschFamily::Bme280,
                         .variant = *bmx280 == Bme280Variant::Bme280
                                        ? BoschVariant::Bme280
                                        : BoschVariant::Bmp280,
                         .address = address,
                         .chip_id = d0,
                         .variant_id = std::nullopt,
                         .rev_id = std::nullopt};
  if (bme68x) {
    if (!f0)
      return std::unexpected(BoschIdentifyError::UnknownVariant);
    const auto variant = Bme68x::variant_from_id(*f0);
    if (!variant)
      return std::unexpected(BoschIdentifyError::UnknownVariant);
    return BoschIdentity{.family = BoschFamily::Bme68x,
                         .variant = *variant == Bme68xVariant::Bme688
                                        ? BoschVariant::Bme688
                                        : BoschVariant::Bme680,
                         .address = address,
                         .chip_id = d0,
                         .variant_id = f0,
                         .rev_id = std::nullopt};
  }
  if (bmp3xx)
    return BoschIdentity{.family = BoschFamily::Bmp3xx,
                         .variant = *bmp3xx == Bmp3xxVariant::Bmp390
                                        ? BoschVariant::Bmp390
                                        : BoschVariant::Bmp388,
                         .address = address,
                         .chip_id = r00,
                         .variant_id = std::nullopt,
                         .rev_id = std::nullopt};
  return std::unexpected(BoschIdentifyError::UnknownChipId);
}

// At 0x46 and 0x47 a read of 0x01, then of 0x02 only when 0x01 names a
// part. At 0x76 and 0x77 a read of 0xD0, then 0x00, then 0xF0 only when 0xD0
// is 0x61 and 0x00 names no BMP3xx, or 0x01 only on a BMP390. Every byte
// read comes back in `bytes`, also on failure. Each read writes its register
// number first. The top of this file says what that does to an I2C switch
// at 0x76 or 0x77 and to an SHT4x at 0x46, and when not to call this.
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
    result.bytes.reg_02 = read_one(Bmp5xx::kRegRevId);
    if (!result.bytes.reg_02) {
      result.identity = std::unexpected(BoschIdentifyError::ReadFailed);
      return result;
    }
    if (*result.bytes.reg_02 != Bmp5xx::kRevId) {
      result.identity = std::unexpected(BoschIdentifyError::UnknownRevision);
      return result;
    }
    result.identity = BoschIdentity{.family = BoschFamily::Bmp5xx,
                                    .variant = *variant == Bmp5xxVariant::Bmp585
                                                   ? BoschVariant::Bmp585
                                                   : BoschVariant::Bmp581,
                                    .address = address,
                                    .chip_id = *result.bytes.reg_01,
                                    .variant_id = std::nullopt,
                                    .rev_id = result.bytes.reg_02};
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
  // A switch never gets here, it reads back 0x00 at 0x00.
  if (result.identity && result.identity->variant == BoschVariant::Bmp390) {
    result.bytes.reg_01 =
        Bmp3xx::read_rev_id(io, address, Bmp3xxVariant::Bmp390);
    result.identity->rev_id = result.bytes.reg_01;
  }
  return result;
}

} // namespace embedded_sensor_codecs
