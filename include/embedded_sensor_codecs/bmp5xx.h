#pragma once

// Bosch Sensortec BMP581 and BMP585 over I2C, header only and bus agnostic.
// The two parts share one register map. Written from the BMP581 datasheet
// BST-BMP581-DS004-13 (revision 1.13, April 2025) and the BMP585 datasheet
// BST-BMP585-DS003-02 (revision 1.2, March 2024). No Bosch driver code is
// copied.
//
// Addresses (BMP581 5.6, BMP585 5.6). 0x46 with SDO to GND, 0x47 with SDO to
// VDDIO, not the 0x76 and 0x77 of the other Bosch parts. CHIP_ID at 0x01
// reads 0x50 on the BMP581 and 0x51 on the BMP585 (BMP581 7.1, BMP585 8.1).
// REV_ID at 0x02 reads 0x32 on both (BMP581 7.2, BMP585 8.2). The chip
// compensates on its own, so there is no calibration to read. Temperature
// is a signed 24-bit word in 1/2^16 °C and pressure a signed 24-bit word in
// 1/2^6 Pa (BMP581 7.11 to 7.16).
//
// DSP_IIR (0x31) is described with a conflict. The BMP581 text puts both
// set_iir_t and set_iir_p at bit offset 0, and the BMP581 and BMP585 R/W rows
// mark only bits 2:0 writable. The BMP585 text puts set_iir_p at bit offset
// 3 and both name bits 7:6 reserved. This header follows the BMP585 text,
// set_iir_t in bits 2:0 and set_iir_p in bits 5:3. Not confirmed on a part.
//
// Measurement time. BMP581 table 4 gives tconv_p and tconv_t per
// oversampling setting with a tolerance of 5 %. The datasheet does not say
// how they add up. Table 9 lists 498 Hz in continuous mode at x1 and x1,
// which matches tconv_p + tconv_t of 2.0 ms, so this header adds them. The
// sum is a project heuristic, not a datasheet formula.
//
// IIR filter. DSP_IIR sets the filters, and DSP_CONFIG (0x30) chooses
// whether the data registers show filtered values. Its reset value 0x03
// leaves shdw_sel_iir_t (bit 3) and shdw_sel_iir_p (bit 5) at 0, "value
// selected before IIR filter" (BMP581 7.27, BMP585 8.27, BMP581 4.5).
// configure() therefore sets the shadow select bit of every filter that is
// not Bypass, so read() returns filtered data, and keeps the other bits. A
// filter other than Bypass also keeps the part out of deep standby (BMP581
// 4.3.2).
//
// Other devices at 0x46 and 0x47. identify() writes 0x01 and then 0x02 as
// register pointers. Every Sensirion SHT4x ordered with the C address
// option sits at 0x46 (SHT4x datasheet version 7.3, June 2026, table 11),
// and table 12 lists the SHT40-CD1B as one. `sht4x.h` and identify_0x46()
// in `climate_identify.h` are the SHT4x side. Neither byte is an SHT4x
// command (table 8), and the datasheet does not say what the sensor
// does with an unlisted command. An SHT4x hands out a finished result once
// and deletes it after the first acknowledged read header, and it NACKs a
// read header while it measures (SHT4x 4.1). So identify() can take the
// first byte of a waiting SHT4x result, which is then lost. That byte is the
// temperature MSB, 0x50 or 0x51 between about 9.7 and 11.0 °C, the BMP5xx
// chip ids. The REV_ID read must then return 0x32 before a part is named.
// On an SHT4x the second read header most likely gets a NACK, because the
// result is gone, which gives ReadFailed. That too is unlisted behavior.
// **Never call identify() at 0x46 on a board that may carry an SHT4x
// there, such as the SHT40-CD1B.**
// Name the part from the board instead. Other parts at 0x46 and 0x47 were
// not surveyed.

#include "embedded_sensor_codecs/bosch_common.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace embedded_sensor_codecs {

// Explicit values, 0 is never used.
enum class Bmp5xxVariant : std::uint8_t {
  Bmp581 = 1,
  Bmp585 = 2,
};

[[nodiscard]] constexpr std::string_view
bmp5xx_variant_name(Bmp5xxVariant variant) noexcept {
  switch (variant) {
  case Bmp5xxVariant::Bmp581:
    return "bmp581";
  case Bmp5xxVariant::Bmp585:
    return "bmp585";
  }
  return "unknown";
}

// Why a BMP581 or BMP585 call failed. Success is the value side of
// std::expected.
enum class [[nodiscard]] Bmp5xxError : std::uint8_t {
  IoUnset = 1,         // no read callback, no bus traffic at all
  ReadFailed = 2,      // a read got a NACK, a bus error or too few bytes
  WriteUnset = 3,      // no write callback, nothing was written
  WriteFailed = 4,     // a write got a NACK or a bus error
  UnknownChipId = 5,   // 0x01 holds neither 0x50 nor 0x51, 0 while booting
  InvalidAddress = 6,  // not 0x46 or 0x47, no bus traffic at all
  OdrTooFast = 7,      // the ODR is above table 7 for these OSR settings
  NotStandby = 8,      // configure() found the part measuring
  UnknownRevision = 9, // CHIP_ID matched and REV_ID at 0x02 is not 0x32
};

[[nodiscard]] constexpr const char *
bmp5xx_error_name(Bmp5xxError error) noexcept {
  switch (error) {
  case Bmp5xxError::IoUnset:
    return "io-unset";
  case Bmp5xxError::ReadFailed:
    return "read-failed";
  case Bmp5xxError::WriteUnset:
    return "write-unset";
  case Bmp5xxError::WriteFailed:
    return "write-failed";
  case Bmp5xxError::UnknownChipId:
    return "unknown-chip-id";
  case Bmp5xxError::InvalidAddress:
    return "invalid-address";
  case Bmp5xxError::OdrTooFast:
    return "odr-too-fast";
  case Bmp5xxError::NotStandby:
    return "not-standby";
  case Bmp5xxError::UnknownRevision:
    return "unknown-revision";
  }
  return "unknown";
}

struct Bmp5xxIdentity {
  Bmp5xxVariant variant = Bmp5xxVariant::Bmp581;
  std::uint8_t address = 0;
  std::uint8_t chip_id = 0; // register 0x01
  // REV_ID at 0x02. identify() fills it and requires 0x32. Empty when the
  // identity was built without identify().
  std::optional<std::uint8_t> rev_id;
};

// What one variant can do. Both measure temperature alone or temperature and
// pressure, never pressure alone (BMP581 4.4.1).
struct Bmp5xxCapabilities {
  Bmp5xxVariant variant = Bmp5xxVariant::Bmp581;
  std::uint8_t chip_id = 0;
  bool temperature_only = true;
  bool pressure_only = false;
};

inline constexpr std::array<Bmp5xxCapabilities, 2> kBmp5xxCapabilities{{
    {.variant = Bmp5xxVariant::Bmp581,
     .chip_id = 0x50,
     .temperature_only = true,
     .pressure_only = false},
    {.variant = Bmp5xxVariant::Bmp585,
     .chip_id = 0x51,
     .temperature_only = true,
     .pressure_only = false},
}};

// osr_t and osr_p codes (BMP581 7.33).
enum class Bmp5xxOversampling : std::uint8_t {
  X1 = 0,
  X2 = 1,
  X4 = 2,
  X8 = 3,
  X16 = 4,
  X32 = 5,
  X64 = 6,
  X128 = 7,
};

// set_iir_t and set_iir_p codes and their coefficients (BMP581 7.28).
enum class Bmp5xxFilter : std::uint8_t {
  Bypass = 0,
  Coefficient1 = 1,
  Coefficient3 = 2,
  Coefficient7 = 3,
  Coefficient15 = 4,
  Coefficient31 = 5,
  Coefficient63 = 6,
  Coefficient127 = 7,
};

// odr codes of ODR_CONFIG, named after the nominal rate (BMP581 7.34). The
// exact rates are in kBmp5xxOdrMilliHertz.
enum class Bmp5xxOdr : std::uint8_t {
  Hz240 = 0x00,
  Hz218p5 = 0x01,
  Hz199p1 = 0x02,
  Hz179p2 = 0x03,
  Hz160 = 0x04,
  Hz149p3 = 0x05,
  Hz140 = 0x06,
  Hz129p9 = 0x07,
  Hz120 = 0x08,
  Hz110p2 = 0x09,
  Hz100p3 = 0x0A,
  Hz89p6 = 0x0B,
  Hz80 = 0x0C,
  Hz70 = 0x0D,
  Hz60 = 0x0E,
  Hz50p1 = 0x0F,
  Hz45 = 0x10,
  Hz40 = 0x11,
  Hz35 = 0x12,
  Hz30 = 0x13,
  Hz25 = 0x14,
  Hz20 = 0x15,
  Hz15 = 0x16,
  Hz10 = 0x17,
  Hz5 = 0x18,
  Hz4 = 0x19,
  Hz3 = 0x1A,
  Hz2 = 0x1B,
  Hz1 = 0x1C,
  Hz0p5 = 0x1D,
  Hz0p25 = 0x1E,
  Hz0p125 = 0x1F,
};

// The rate of every odr code in mHz, BMP581 7.34 rounded to 1 mHz.
inline constexpr std::array<std::uint32_t, 32> kBmp5xxOdrMilliHertz{
    240000, 218537, 199111, 179200, 160000, 149333, 140000, 129855,
    120000, 110164, 100299, 89600,  80000,  70000,  60000,  50056,
    45025,  40000,  35000,  30000,  25005,  20000,  15000,  10000,
    5000,   4000,   3000,   2000,   1000,   500,    250,    125};

// pwr_mode of ODR_CONFIG (BMP581 7.34). Every mode change passes through
// standby (BMP581 4.3), see Bmp5xx::standby() and Bmp5xx::configure().
enum class Bmp5xxMode : std::uint8_t {
  Standby = 0,
  Normal = 1,
  Forced = 2,
  Continuous = 3,
};

// Measurement settings. The defaults are the "lowest power" row of BMP581
// table 9. `odr` matters only in normal mode. With `deep_standby` the part
// may enter deep standby between normal mode samples when BMP581 4.3.2
// allows it, which needs an ODR below 5 Hz and both filters at Bypass. Off
// writes deep_dis = 1. A filter other than Bypass also sets its shadow
// select bit in DSP_CONFIG, see the top of this file.
struct Bmp5xxConfig {
  bool pressure_enabled = true;
  Bmp5xxOversampling pressure = Bmp5xxOversampling::X1;
  Bmp5xxOversampling temperature = Bmp5xxOversampling::X1;
  Bmp5xxFilter pressure_filter = Bmp5xxFilter::Bypass;
  Bmp5xxFilter temperature_filter = Bmp5xxFilter::Bypass;
  Bmp5xxOdr odr = Bmp5xxOdr::Hz1;
  bool deep_standby = false;
};

// The control bytes for one config and mode.
struct Bmp5xxRegisters {
  std::uint8_t dsp_iir = 0;    // 0x31, set_iir_p[5:3] set_iir_t[2:0]
  std::uint8_t osr_config = 0; // 0x36, press_en[6] osr_p[5:3] osr_t[2:0]
  std::uint8_t odr_config = 0; // 0x37, deep_dis[7] odr[6:2] pwr_mode[1:0]
};

// Typical and maximum conversion time, see the top of this file.
struct Bmp5xxMeasurementTime {
  std::uint32_t typical_us = 0;
  std::uint32_t max_us = 0;
};

// One burst from 0x1D to 0x22. The 24-bit words are little-endian and
// signed. Both read 0x7F7F7F after reset until the first measurement (BMP581
// 7.11 to 7.16). In standby they keep the last values (BMP581 4.3.1), so a
// pressure read with press_en 0 is old data.
struct Bmp5xxRaw {
  std::int32_t temperature = 0;
  std::int32_t pressure = 0;
};

// One decoded measurement. A value is empty while its register still holds
// the reset value 0x7F7F7F. That value decodes to 127.5 °C and 1305.6 hPa,
// outside the operating range of -40 to 85 °C and 30 to 125 kPa (BMP581 1),
// so no real reading is lost. Treating it as "no data" is a project choice,
// the datasheet only gives it as the reset value. Any other value outside the
// range in bosch_common.h is empty too and sets `out_of_range`. That
// includes every negative pressure, for example 0x800000, which the
// datasheet does not define as a marker and which decodes to -1310.72 hPa.
// The two channels are compensated on the chip and are judged on their own.
struct Bmp5xxValues {
  Bmp5xxRaw raw{};
  std::optional<float> temperature_c;
  std::optional<float> pressure_hpa;
  bool out_of_range = false;
};

// STATUS (0x28) and INT_STATUS (0x27) for the post power-up check of BMP581
// 4.3.9. INT_STATUS clears on read.
struct Bmp5xxPowerUpStatus {
  std::uint8_t status = 0;
  std::uint8_t int_status = 0;

  [[nodiscard]] constexpr bool nvm_ready() const noexcept {
    return (status & 0x02) != 0;
  }
  [[nodiscard]] constexpr bool nvm_error() const noexcept {
    return (status & 0x04) != 0;
  }
  [[nodiscard]] constexpr bool por() const noexcept {
    return (int_status & 0x10) != 0;
  }
  // Every check of BMP581 4.3.9 after the chip id check.
  [[nodiscard]] constexpr bool ok() const noexcept {
    return nvm_ready() && !nvm_error() && int_status == 0x10;
  }
};

class Bmp5xx {
public:
  static constexpr std::array<std::uint8_t, 2> kAddresses{0x46, 0x47};
  static constexpr std::uint8_t kRegChipId = 0x01;
  static constexpr std::uint8_t kRegRevId = 0x02;
  static constexpr std::uint8_t kRegData = 0x1D; // to 0x22
  static constexpr std::uint8_t kRegIntStatus = 0x27; // clear on read
  static constexpr std::uint8_t kRegStatus = 0x28;
  static constexpr std::uint8_t kRegDspConfig = 0x30;
  static constexpr std::uint8_t kRegDspIir = 0x31;
  static constexpr std::uint8_t kRegOsrConfig = 0x36;
  static constexpr std::uint8_t kRegOdrConfig = 0x37;
  static constexpr std::uint8_t kRegOsrEff = 0x38;
  static constexpr std::uint8_t kRegCmd = 0x7E;
  static constexpr std::uint8_t kCmdSoftReset = 0xB6;
  static constexpr std::uint8_t kChipIdBmp581 = 0x50;
  static constexpr std::uint8_t kChipIdBmp585 = 0x51;
  static constexpr std::uint8_t kRevId = 0x32; // BMP581 7.2, BMP585 8.2
  // DSP_CONFIG bits (BMP581 7.27). 1 shows the filtered value in the data
  // registers.
  static constexpr std::uint8_t kShadowSelectIirT = 0x08; // shdw_sel_iir_t
  static constexpr std::uint8_t kShadowSelectIirP = 0x20; // shdw_sel_iir_p
  static constexpr std::int32_t kResetValue = 0x7F7F7F;
  // What decode() reports, the operating range of -40 to 85 °C and 30 to
  // 125 kPa (BMP581 and BMP585 key features) widened by the margin in
  // bosch_common.h, in the raw units, 1/2^16 °C and 1/2^6 Pa.
  static constexpr std::int32_t kMinRawTemperature =
      kBoschMinTemperatureCentiC * 65536 / 100;
  static constexpr std::int32_t kMaxRawTemperature =
      kBoschMaxTemperatureCentiC * 65536 / 100;
  static constexpr std::int32_t kMinRawPressure = kBoschMinPressurePa * 64;
  static constexpr std::int32_t kMaxRawPressure = kBoschMaxPressurePa1250 * 64;
  // BMP581 table 4. Times after power-up, wake up and changes.
  static constexpr std::uint32_t kPowerUpMs = 2;          // t_powup
  static constexpr std::uint32_t kStartupMs = 3;          // tstartup
  static constexpr std::uint32_t kStartupDeepMs = 4;      // tstartup_deep
  static constexpr std::uint32_t kReconfigureMs = 3;      // treconf
  static constexpr std::uint32_t kReconfigureDeepMs = 4;  // treconf_deep
  static constexpr std::uint32_t kToStandbyUs = 2500;     // tstandby
  static constexpr std::uint32_t kSoftResetMs = 2;        // tsoft_res
  // tconv_p and tconv_t per OSR code in us, typical, +-5 %.
  static constexpr std::array<std::uint32_t, 8> kConversionPressureUs{
      1000, 1700, 2900, 5400, 10400, 20400, 40400, 80400};
  static constexpr std::array<std::uint32_t, 8> kConversionTemperatureUs{
      1000, 1100, 1500, 2100, 3300, 5800, 10800, 20800};
  // BMP581 table 7, the highest normal mode ODR in Hz, by osr_p code then
  // osr_t code, with pressure enabled. Table 8 is the temperature only row.
  // The tables give whole Hz, the nominal rate of an odr code, see
  // odr_allowed().
  static constexpr std::array<std::array<std::uint16_t, 8>, 8> kMaxOdrHz{{
      {240, 240, 240, 240, 200, 130, 80, 40},
      {240, 240, 240, 220, 180, 120, 70, 40},
      {220, 220, 200, 180, 140, 100, 70, 40},
      {140, 140, 130, 120, 100, 80, 50, 35},
      {80, 80, 80, 70, 70, 50, 45, 30},
      {45, 45, 40, 40, 40, 35, 30, 20},
      {20, 20, 20, 20, 20, 20, 15, 15},
      {10, 10, 10, 10, 10, 10, 10, 5},
  }};
  static constexpr std::array<std::uint16_t, 8> kMaxOdrTemperatureOnlyHz{
      240, 240, 240, 240, 200, 130, 80, 40};

  constexpr Bmp5xx(const BoschIo &io, const Bmp5xxIdentity &identity) noexcept
      : io_(io), identity_(identity) {}

  [[nodiscard]] constexpr const Bmp5xxIdentity &identity() const noexcept {
    return identity_;
  }

  // A read of CHIP_ID at 0x01, and then of REV_ID at 0x02 only when CHIP_ID
  // names a part. Both must match before a part is named. Each read first
  // writes its register number, and a BMP5xx takes no setting from that.
  // What the two pointer bytes do to an SHT4x at 0x46 is at the top of this
  // file. Never call this at 0x46 on a board that may carry one.
  // CHIP_ID is 0 until the part has booted (BMP581 4.3.9), which reads as
  // UnknownChipId.
  //
  // UnknownRevision. Both datasheets list REV_ID 0x32 only, so a genuine
  // part from a later silicon revision gives UnknownRevision until this
  // header learns its value. The error carries no byte, this call drops the
  // REV_ID it read. identify_bosch() keeps it in BoschIdBytes::reg_02. A
  // board that knows it carries a BMP581 or BMP585 at that address names
  // the part from its own configuration and constructs Bmp5xx directly with
  // its variant, address and chip id and `.rev_id = {}`. Name every member,
  // GCC's -Wmissing-field-initializers warns about one left out.
  [[nodiscard]] static std::expected<Bmp5xxIdentity, Bmp5xxError>
  identify(const BoschIo &io, std::uint8_t address) noexcept {
    if (address != kAddresses[0] && address != kAddresses[1])
      return std::unexpected(Bmp5xxError::InvalidAddress);
    if (io.read == nullptr)
      return std::unexpected(Bmp5xxError::IoUnset);
    std::array<std::uint8_t, 1> id{};
    if (!io.read(io.context, address, kRegChipId, id))
      return std::unexpected(Bmp5xxError::ReadFailed);
    const auto variant = variant_from_chip_id(id[0]);
    if (!variant)
      return std::unexpected(Bmp5xxError::UnknownChipId);
    std::array<std::uint8_t, 1> rev{};
    if (!io.read(io.context, address, kRegRevId, rev))
      return std::unexpected(Bmp5xxError::ReadFailed);
    if (rev[0] != kRevId)
      return std::unexpected(Bmp5xxError::UnknownRevision);
    return Bmp5xxIdentity{.variant = *variant,
                          .address = address,
                          .chip_id = id[0],
                          .rev_id = rev[0]};
  }

  [[nodiscard]] static constexpr std::optional<Bmp5xxVariant>
  variant_from_chip_id(std::uint8_t chip_id) noexcept {
    for (const auto &capability : kBmp5xxCapabilities)
      if (capability.chip_id == chip_id)
        return capability.variant;
    return std::nullopt;
  }

  // Reads STATUS and then INT_STATUS, which clears it. Call once after power
  // up or a soft reset.
  [[nodiscard]] std::expected<Bmp5xxPowerUpStatus, Bmp5xxError>
  read_power_up_status() const noexcept {
    std::array<std::uint8_t, 1> status{};
    std::array<std::uint8_t, 1> int_status{};
    if (const auto error = read_block(kRegStatus, status))
      return std::unexpected(*error);
    if (const auto error = read_block(kRegIntStatus, int_status))
      return std::unexpected(*error);
    return Bmp5xxPowerUpStatus{.status = status[0], .int_status = int_status[0]};
  }

  // One burst from 0x1D to 0x22.
  [[nodiscard]] std::expected<Bmp5xxRaw, Bmp5xxError> read_raw() const noexcept {
    std::array<std::uint8_t, 6> data{};
    if (const auto error = read_block(kRegData, data))
      return std::unexpected(*error);
    return parse_raw(data);
  }

  [[nodiscard]] std::expected<Bmp5xxValues, Bmp5xxError> read() const noexcept {
    const auto raw = read_raw();
    if (!raw)
      return std::unexpected(raw.error());
    return decode(*raw);
  }

  // OSR_EFF (0x38). Bit 7 odr_is_valid, osr_p_eff in bits 5:3 and osr_t_eff
  // in bits 2:0 (BMP581 7.35).
  [[nodiscard]] std::expected<std::uint8_t, Bmp5xxError>
  read_effective_osr() const noexcept {
    std::array<std::uint8_t, 1> value{};
    if (const auto error = read_block(kRegOsrEff, value))
      return std::unexpected(*error);
    return value[0];
  }

  // Writes pwr_mode = standby and keeps odr and deep_dis of `config`. The
  // switch takes up to kToStandbyUs (BMP581 4.3.7). Wait that long, or poll
  // read_mode(), before configure().
  [[nodiscard]] std::expected<void, Bmp5xxError>
  standby(const Bmp5xxConfig &config) const noexcept {
    if (const auto error =
            write_byte(kRegOdrConfig,
                       encode(config, Bmp5xxMode::Standby).odr_config))
      return std::unexpected(*error);
    return {};
  }

  // The mode the part is in now. A read of pwr_mode returns the actual mode
  // (BMP581 7.34).
  [[nodiscard]] std::expected<Bmp5xxMode, Bmp5xxError>
  read_mode() const noexcept {
    std::array<std::uint8_t, 1> value{};
    if (const auto error = read_block(kRegOdrConfig, value))
      return std::unexpected(*error);
    return static_cast<Bmp5xxMode>(value[0] & 0x03);
  }

  // Reads pwr_mode and refuses with NotStandby unless the part is in
  // standby, because the IIR fields take writes only in standby and a write
  // in another mode is lost (BMP581 4.3.8). DSP_CONFIG cannot be written
  // during a conversion either (BMP581 7.27). Then reads DSP_CONFIG and
  // writes it back with the shadow select bits of dsp_config(), keeping its
  // other bits. Then writes DSP_IIR, OSR_CONFIG and last ODR_CONFIG with the
  // mode, since BMP581 4.3.7 recommends setting the measurement
  // configuration before switching the mode. Normal mode is refused when the
  // ODR is above BMP581 table 7 or 8. After startup or a soft reset the part
  // is in deep standby, which reads as standby.
  [[nodiscard]] std::expected<void, Bmp5xxError>
  configure(const Bmp5xxConfig &config, Bmp5xxMode mode) const noexcept {
    if (mode == Bmp5xxMode::Normal && !odr_allowed(config))
      return std::unexpected(Bmp5xxError::OdrTooFast);
    if (io_.write == nullptr)
      return std::unexpected(Bmp5xxError::WriteUnset);
    const auto current = read_mode();
    if (!current)
      return std::unexpected(current.error());
    if (*current != Bmp5xxMode::Standby)
      return std::unexpected(Bmp5xxError::NotStandby);
    std::array<std::uint8_t, 1> dsp{};
    if (const auto error = read_block(kRegDspConfig, dsp))
      return std::unexpected(*error);
    const auto target = encode(config, mode);
    const std::array<std::pair<std::uint8_t, std::uint8_t>, 4> writes{{
        {kRegDspConfig, dsp_config(dsp[0], config)},
        {kRegDspIir, target.dsp_iir},
        {kRegOsrConfig, target.osr_config},
        {kRegOdrConfig, target.odr_config},
    }};
    for (const auto &[reg, value] : writes)
      if (const auto error = write_byte(reg, value))
        return std::unexpected(*error);
    return {};
  }

  // Writes 0xB6 to CMD (BMP581 4.3.10 and 7.36). Wait kSoftResetMs, then
  // call read_power_up_status().
  [[nodiscard]] std::expected<void, Bmp5xxError> soft_reset() const noexcept {
    if (const auto error = write_byte(kRegCmd, kCmdSoftReset))
      return std::unexpected(*error);
    return {};
  }

  [[nodiscard]] static constexpr Bmp5xxRegisters
  encode(const Bmp5xxConfig &config, Bmp5xxMode mode) noexcept {
    const auto code = [](auto value, unsigned mask) {
      return static_cast<std::uint8_t>(std::to_underlying(value) & mask);
    };
    return {
        .dsp_iir = static_cast<std::uint8_t>(
            (code(config.pressure_filter, 0x07) << 3) |
            code(config.temperature_filter, 0x07)),
        .osr_config = static_cast<std::uint8_t>(
            (config.pressure_enabled ? 0x40 : 0) |
            (code(config.pressure, 0x07) << 3) | code(config.temperature, 0x07)),
        .odr_config = static_cast<std::uint8_t>(
            (config.deep_standby ? 0 : 0x80) | (code(config.odr, 0x1F) << 2) |
            code(mode, 0x03)),
    };
  }

  // DSP_CONFIG from its current value. Sets shdw_sel_iir_t and
  // shdw_sel_iir_p for each filter that is not Bypass, clears them for a
  // Bypass filter, and keeps every other bit (BMP581 7.27).
  [[nodiscard]] static constexpr std::uint8_t
  dsp_config(std::uint8_t current, const Bmp5xxConfig &config) noexcept {
    std::uint8_t value = static_cast<std::uint8_t>(
        current & ~(kShadowSelectIirT | kShadowSelectIirP));
    if (config.temperature_filter != Bmp5xxFilter::Bypass)
      value = static_cast<std::uint8_t>(value | kShadowSelectIirT);
    if (config.pressure_filter != Bmp5xxFilter::Bypass)
      value = static_cast<std::uint8_t>(value | kShadowSelectIirP);
    return value;
  }

  // tconv_t plus tconv_p when pressure is on, and 5 % more for the maximum.
  // The sum is a project heuristic, see the top of this file.
  [[nodiscard]] static constexpr Bmp5xxMeasurementTime
  measurement_time(const Bmp5xxConfig &config) noexcept {
    std::uint32_t time =
        kConversionTemperatureUs[std::to_underlying(config.temperature) & 7];
    if (config.pressure_enabled)
      time += kConversionPressureUs[std::to_underlying(config.pressure) & 7];
    return {.typical_us = time, .max_us = time + (time * 5 + 99) / 100};
  }

  // Tables 7 and 8 give the highest ODR in whole Hz, and the odr codes have
  // exact rates such as 45.025 Hz or 100.299 Hz (BMP581 7.34). This compares
  // the code's rate rounded to the nearest Hz, its nominal rate, against the
  // table. So 45.025 Hz passes a 45 Hz limit and 50.056 Hz a 50 Hz limit.
  // Reading the tables as nominal rates is a project interpretation.
  [[nodiscard]] static constexpr bool
  odr_allowed(const Bmp5xxConfig &config) noexcept {
    const auto t = std::to_underlying(config.temperature) & 7;
    const auto p = std::to_underlying(config.pressure) & 7;
    const std::uint32_t max_hz = config.pressure_enabled
                                     ? kMaxOdrHz[p][t]
                                     : kMaxOdrTemperatureOnlyHz[t];
    const std::uint32_t nominal_hz =
        (kBmp5xxOdrMilliHertz[std::to_underlying(config.odr) & 0x1F] + 500) /
        1000;
    return nominal_hz <= max_hz;
  }

  // `data` is the burst from 0x1D. Temperature XLSB, LSB, MSB, then
  // pressure XLSB, LSB, MSB.
  [[nodiscard]] static constexpr Bmp5xxRaw
  parse_raw(std::span<const std::uint8_t, 6> data) noexcept {
    const auto signed24 = [&](std::size_t at) {
      const std::uint32_t word = static_cast<std::uint32_t>(data[at]) |
                                 (static_cast<std::uint32_t>(data[at + 1]) << 8) |
                                 (static_cast<std::uint32_t>(data[at + 2]) << 16);
      // Sign extend bit 23 with arithmetic, never by shifting into the sign.
      return static_cast<std::int32_t>(word) -
             ((word & 0x800000u) != 0 ? 0x1000000 : 0);
    };
    return {.temperature = signed24(0), .pressure = signed24(3)};
  }

  [[nodiscard]] static constexpr Bmp5xxValues
  decode(const Bmp5xxRaw &raw) noexcept {
    Bmp5xxValues values;
    values.raw = raw;
    if (raw.temperature != kResetValue) {
      if (raw.temperature < kMinRawTemperature ||
          raw.temperature > kMaxRawTemperature)
        values.out_of_range = true;
      else
        values.temperature_c = static_cast<float>(raw.temperature) / 65536.0f;
    }
    if (raw.pressure != kResetValue) {
      if (raw.pressure < kMinRawPressure || raw.pressure > kMaxRawPressure)
        values.out_of_range = true;
      else
        values.pressure_hpa = static_cast<float>(raw.pressure) / 6400.0f;
    }
    return values;
  }

private:
  [[nodiscard]] std::optional<Bmp5xxError>
  read_block(std::uint8_t reg, std::span<std::uint8_t> data) const noexcept {
    if (io_.read == nullptr)
      return Bmp5xxError::IoUnset;
    if (!io_.read(io_.context, identity_.address, reg, data))
      return Bmp5xxError::ReadFailed;
    return std::nullopt;
  }

  [[nodiscard]] std::optional<Bmp5xxError>
  write_byte(std::uint8_t reg, std::uint8_t value) const noexcept {
    if (io_.write == nullptr)
      return Bmp5xxError::WriteUnset;
    const std::array<std::uint8_t, 1> data{value};
    if (!io_.write(io_.context, identity_.address, reg, data))
      return Bmp5xxError::WriteFailed;
    return std::nullopt;
  }

  BoschIo io_;
  Bmp5xxIdentity identity_;
};

// identify() uses the capability table, so the named chip ids must match it.
static_assert(kBmp5xxCapabilities[0].chip_id == Bmp5xx::kChipIdBmp581 &&
              kBmp5xxCapabilities[1].chip_id == Bmp5xx::kChipIdBmp585);

} // namespace embedded_sensor_codecs
