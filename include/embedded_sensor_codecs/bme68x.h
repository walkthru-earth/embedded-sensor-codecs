#pragma once

// Bosch Sensortec BME680 and BME688 over I2C, header only and bus agnostic.
// Written from the BME680 datasheet BST-BME680-DS001-09 (revision 1.9,
// February 2024) and the BME688 datasheet BST-BME688-DS000-03 (revision 1.3,
// February 2024). No Bosch driver code is copied.
//
// This header reports temperature, pressure, humidity and the compensated gas
// resistance in ohms, and nothing more. It does not implement or imitate the
// closed source Bosch BSEC library and reports no air quality index. A gas
// resistance is not an air quality reading.
//
// Addresses (BME680 6.2, BME688 6.2). 0x76 with SDO to GND, 0x77 with SDO to
// VDDIO. Both parts read 0x61 from chip_id at 0xD0 (BME680 5.3.1.6, BME688
// 5.3.2.2). The BME688 adds variant_id at 0xF0, which reads 0x01 (BME688
// 5.3.2.1 and table 22). The BME680 datasheet does not list 0xF0. The Bosch
// BME68x Sensor API v4.4.8 (bme68x_defs.h) names 0x00 the "gas low" variant
// and 0x01 the "gas high" variant, and uses the BME680 gas formula for every
// value but 0x01. So 0x00 is taken as a BME680 here, and any other value is
// an error. Early BME688 engineering samples have no variant_id flashed
// (BME688 7.5, marking), so they can read as a BME680.
//
// The variants differ in three places, kept in one descriptor per variant.
// The gas words sit at 0x2A and 0x2B on the BME680 and at 0x2C and 0x2D on
// the BME688. run_gas is bit 4 of ctrl_gas_1 on the BME680 and bit 5 on the
// BME688 (BME680 5.3.3.6, BME688 5.3.4.7). The gas resistance formulas differ
// (BME680 3.4.1, BME688 3.7).
//
// Compensation. Both datasheets publish an integer and a double precision
// floating point version of every formula (BME680 3.3.1 to 3.4.1, BME688 3.6
// and 3.7). This header implements the integer versions, because the
// ESP32-S3 has a single precision FPU only. The 32-bit products run in
// checked 64-bit (bosch_common.h). That also fixes the pressure term var3,
// whose 32-bit product overflows near 110 kPa with a typical par_p10 of 30,
// which would be undefined behavior in the datasheet code. The BME688
// humidity listing prints a stray "hum_comp = (var3 + var6) >> 12" line
// before the real last line, which is ignored. The heater code follows the
// datasheet integer formula, "(amb_temp * par_g3) / 10", while the Bosch
// Sensor API divides by 1000 (bme68x.c line 1002 at commit 80ea120). Over
// random calibrations with typical trimming words the two integer forms
// differed by at most 1 code. Both weigh the ambient term far less than the
// datasheet floating point formula does. Against that formula the integer
// code differed by up to 7 codes, about 22 °C of target, with par_g3 from 10
// to 25 and ambients from -40 to 85 °C, by up to 48 codes over the full
// int8 range of the heater words, and by at most 1 code at an ambient of
// 0 °C (measured against the datasheet formulas in a scratch harness, not
// shipped). A target above kHeaterMaxTargetC is refused, where the Bosch
// Sensor API caps it to 400 °C (bme68x.c lines 997 to 999).
//
// Neither datasheet gives a formula for the TPH conversion time. Poll
// new_data in meas_status_0 (BME680 3.4) or wait for the heater duration
// plus a margin of the caller's choice. Only forced mode is encoded. The
// BME688 parallel mode and heater sequences longer than one step are not.
//
// Signedness. The datasheets give the signedness of res_heat_val and of
// range_switching_error only. The par_* types here come from the bme68x_calib
// struct of the Bosch BME68x Sensor API v4.4.8, which is not a datasheet.

#include "embedded_sensor_codecs/bosch_common.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace embedded_sensor_codecs {

// Explicit values, 0 is never used.
enum class Bme68xVariant : std::uint8_t {
  Bme680 = 1,
  Bme688 = 2,
};

[[nodiscard]] constexpr std::string_view
bme68x_variant_name(Bme68xVariant variant) noexcept {
  switch (variant) {
  case Bme68xVariant::Bme680:
    return "bme680";
  case Bme68xVariant::Bme688:
    return "bme688";
  }
  return "unknown";
}

// Why a BME680 or BME688 call failed. Success is the value side of
// std::expected.
enum class [[nodiscard]] Bme68xError : std::uint8_t {
  IoUnset = 1,        // no read callback, no bus traffic at all
  ReadFailed = 2,     // a read got a NACK, a bus error or too few bytes
  WriteUnset = 3,     // no write callback, nothing was written
  WriteFailed = 4,    // a write got a NACK or a bus error
  UnknownChipId = 5,  // 0xD0 is not 0x61
  UnknownVariant = 6, // 0xF0 is neither 0x00 nor 0x01, never guessed
  InvalidAddress = 7, // not 0x76 or 0x77, no bus traffic at all
  InvalidHeater = 8,  // heater duration out of 1..4032 ms or no register code
  InvalidField = 9,   // field index the variant does not have
  // par_t1 or par_p1 reads 0x0000 or 0xFFFF, a blank NVM or a stuck bus,
  // see stuck_word() in bosch_common.h.
  InvalidCalibration = 10,
  HeaterTargetTooHigh = 11, // heater target above Bme68x::kHeaterMaxTargetC
};

[[nodiscard]] constexpr const char *
bme68x_error_name(Bme68xError error) noexcept {
  switch (error) {
  case Bme68xError::IoUnset:
    return "io-unset";
  case Bme68xError::ReadFailed:
    return "read-failed";
  case Bme68xError::WriteUnset:
    return "write-unset";
  case Bme68xError::WriteFailed:
    return "write-failed";
  case Bme68xError::UnknownChipId:
    return "unknown-chip-id";
  case Bme68xError::UnknownVariant:
    return "unknown-variant";
  case Bme68xError::InvalidAddress:
    return "invalid-address";
  case Bme68xError::InvalidHeater:
    return "invalid-heater";
  case Bme68xError::InvalidField:
    return "invalid-field";
  case Bme68xError::InvalidCalibration:
    return "invalid-calibration";
  case Bme68xError::HeaterTargetTooHigh:
    return "heater-target-too-high";
  }
  return "unknown";
}

struct Bme68xIdentity {
  Bme68xVariant variant = Bme68xVariant::Bme680;
  std::uint8_t address = 0;
  std::uint8_t chip_id = 0;    // register 0xD0
  std::uint8_t variant_id = 0; // register 0xF0
};

// What one variant can do and where its layouts differ.
struct Bme68xCapabilities {
  Bme68xVariant variant = Bme68xVariant::Bme680;
  std::uint8_t variant_id = 0;
  std::uint8_t data_fields = 1;      // result fields, 3 on the BME688
  std::uint8_t gas_offset = 0;       // gas_r_msb from the start of a field
  std::uint8_t run_gas_bit = 0;      // in ctrl_gas_1
  bool parallel_mode = false;        // mode 10, not encoded here
  bool range_switching_error = true; // used by the gas formula
};

inline constexpr std::array<Bme68xCapabilities, 2> kBme68xCapabilities{{
    {.variant = Bme68xVariant::Bme680,
     .variant_id = 0x00,
     .data_fields = 1,
     .gas_offset = 0x2A - 0x1D,
     .run_gas_bit = 4,
     .parallel_mode = false,
     .range_switching_error = true},
    {.variant = Bme68xVariant::Bme688,
     .variant_id = 0x01,
     .data_fields = 3,
     .gas_offset = 0x2C - 0x1D,
     .run_gas_bit = 5,
     .parallel_mode = true,
     .range_switching_error = false},
}};

[[nodiscard]] constexpr const Bme68xCapabilities &
bme68x_capabilities(Bme68xVariant variant) noexcept {
  return variant == Bme68xVariant::Bme688 ? kBme68xCapabilities[1]
                                          : kBme68xCapabilities[0];
}

// osrs_t, osrs_p and osrs_h codes (BME680 5.3.2.1 to 5.3.2.3, BME688 5.3.3.1
// to 5.3.3.3). Codes above 5 are x16 too. A skipped temperature or pressure
// reads 0x80000 and a skipped humidity 0x8000, which decode() turns into an
// empty value. The sources disagree on the temperature and pressure value.
// The osrs_t and osrs_p tables print "Skipped (output set to 0x8000)" (BME680
// 5.3.2.2 and 5.3.2.3, BME688 5.3.3.2 and 5.3.3.3), while the IIR filter
// text of both datasheets (BME680 3.3.4) and the filter register text (BME680
// 5.3.2.4, BME688 5.3.3.4) give 0x80000. The 20-bit words take 0x80000, the
// value the BMx280 datasheets give for the same 20-bit registers, so the
// tables are taken as a misprint.
enum class Bme68xOversampling : std::uint8_t {
  Skipped = 0,
  X1 = 1,
  X2 = 2,
  X4 = 3,
  X8 = 4,
  X16 = 5,
};

// IIR filter codes and their coefficients (BME680 5.3.2.4, BME688 5.3.3.4).
enum class Bme68xFilter : std::uint8_t {
  Off = 0,
  Coefficient1 = 1,
  Coefficient3 = 2,
  Coefficient7 = 3,
  Coefficient15 = 4,
  Coefficient31 = 5,
  Coefficient63 = 6,
  Coefficient127 = 7,
};

// One heater step. The datasheets give 200 to 400 °C as typical and say 20
// to 30 ms are usually needed to reach the target (BME680 3.3.5).
struct Bme68xHeater {
  std::uint16_t target_c = 300;
  std::uint16_t duration_ms = 100;
};

// Forced mode settings. The defaults are the quick start example of BME680
// 3.2.1 and BME688 3.5, x2 temperature, x16 pressure, x1 humidity and
// 300 °C for 100 ms. An empty heater means no gas conversion.
struct Bme68xConfig {
  Bme68xOversampling temperature = Bme68xOversampling::X2;
  Bme68xOversampling pressure = Bme68xOversampling::X16;
  Bme68xOversampling humidity = Bme68xOversampling::X1;
  Bme68xFilter filter = Bme68xFilter::Off;
  std::optional<Bme68xHeater> heater = Bme68xHeater{};
};

// The control bytes configure_forced() writes for one config.
struct Bme68xRegisters {
  std::uint8_t ctrl_hum = 0;   // 0x72, osrs_h[2:0]
  std::uint8_t ctrl_meas = 0;  // 0x74, osrs_t[7:5] osrs_p[4:2] mode[1:0]
  std::uint8_t config = 0;     // 0x75, filter[4:2]
  std::uint8_t ctrl_gas_1 = 0; // 0x71, run_gas and nb_conv 0
  std::uint8_t gas_wait_0 = 0; // 0x64
  std::uint8_t res_heat_0 = 0; // 0x5A
};

// Calibration words. Register addresses from BME680 tables 11 to 15 and
// BME688 3.6. Types from the Bosch Sensor API, see the top of this file.
struct Bme68xCalibration {
  std::uint16_t t1 = 0;
  std::int16_t t2 = 0;
  std::int8_t t3 = 0;
  std::uint16_t p1 = 0;
  std::int16_t p2 = 0;
  std::int8_t p3 = 0;
  std::int16_t p4 = 0;
  std::int16_t p5 = 0;
  std::int8_t p6 = 0;
  std::int8_t p7 = 0;
  std::int16_t p8 = 0;
  std::int16_t p9 = 0;
  std::uint8_t p10 = 0;
  std::uint16_t h1 = 0; // 12-bit
  std::uint16_t h2 = 0; // 12-bit
  std::int8_t h3 = 0;
  std::int8_t h4 = 0;
  std::int8_t h5 = 0;
  std::uint8_t h6 = 0;
  std::int8_t h7 = 0;
  std::int8_t g1 = 0;
  std::int16_t g2 = 0;
  std::int8_t g3 = 0;
  std::uint8_t res_heat_range = 0;      // 0x02 bits 5:4
  std::int8_t res_heat_val = 0;         // 0x00, signed
  std::int8_t range_switching_error = 0; // 0x04 bits 7:4, signed 4-bit
};

// One result field as read. meas_status is the first byte of the field.
struct Bme68xRaw {
  std::uint8_t meas_status = 0;
  std::uint32_t pressure = 0;    // 20-bit
  std::uint32_t temperature = 0; // 20-bit
  std::uint16_t humidity = 0;
  std::uint16_t gas_adc = 0;     // 10-bit
  std::uint8_t gas_range = 0;    // 4-bit
  bool gas_valid = false;        // gas_valid_r, a real gas conversion
  bool heater_stable = false;    // heat_stab_r, the target was reached

  [[nodiscard]] constexpr bool new_data() const noexcept {
    return (meas_status & 0x80) != 0;
  }
  [[nodiscard]] constexpr bool gas_measuring() const noexcept {
    return (meas_status & 0x40) != 0;
  }
  [[nodiscard]] constexpr bool measuring() const noexcept {
    return (meas_status & 0x20) != 0;
  }
  [[nodiscard]] constexpr std::uint8_t gas_meas_index() const noexcept {
    return meas_status & 0x0F;
  }
};

struct Bme68xTemperature {
  std::int32_t centi_c = 0; // 0.01 °C
  std::int32_t t_fine = 0;
};

// One decoded measurement. Every value is empty when its channel was
// skipped or its formula overflowed on a corrupt calibration word. A
// temperature or pressure outside the range in bosch_common.h is empty too
// and sets `out_of_range`. Pressure and humidity need a temperature, so a
// temperature out of range empties both. The gas
// resistance is empty unless both gas_valid and heater_stable are set. BME680
// 3.4 says to check both, and an unstable heater gives a resistance at an
// unknown temperature. Humidity is clamped to 0 to 100 %RH. The BME68x
// datasheets print no clamp, so that is a project choice that matches the
// BME280 datasheet. The raw field is kept for diagnostics.
struct Bme68xValues {
  Bme68xRaw raw{};
  std::optional<float> temperature_c;
  std::optional<float> pressure_hpa;
  std::optional<float> relative_humidity_percent;
  std::optional<std::uint32_t> gas_resistance_ohm;
  bool out_of_range = false;
};

class Bme68x {
public:
  static constexpr std::array<std::uint8_t, 2> kAddresses{0x76, 0x77};
  static constexpr std::uint8_t kRegCalibration2 = 0x00; // to 0x04
  static constexpr std::size_t kCalibration2Size = 5;
  static constexpr std::uint8_t kRegField0 = 0x1D;
  static constexpr std::uint8_t kFieldStride = 0x11; // 0x1D, 0x2E, 0x3F
  static constexpr std::size_t kFieldSize = 17;
  static constexpr std::uint8_t kRegResHeat0 = 0x5A;
  static constexpr std::uint8_t kRegGasWait0 = 0x64;
  static constexpr std::uint8_t kRegCtrlGas1 = 0x71;
  static constexpr std::uint8_t kRegCtrlHum = 0x72;
  static constexpr std::uint8_t kRegCtrlMeas = 0x74;
  static constexpr std::uint8_t kRegConfig = 0x75;
  static constexpr std::uint8_t kRegCalibration0 = 0x8A; // to 0xA0
  static constexpr std::size_t kCalibration0Size = 23;
  static constexpr std::uint8_t kRegChipId = 0xD0;
  static constexpr std::uint8_t kRegReset = 0xE0;
  static constexpr std::uint8_t kRegCalibration1 = 0xE1; // to 0xEE
  static constexpr std::size_t kCalibration1Size = 14;
  static constexpr std::uint8_t kRegVariantId = 0xF0;
  static constexpr std::uint8_t kResetWord = 0xB6;
  static constexpr std::uint8_t kChipId = 0x61;
  static constexpr std::uint8_t kModeSleep = 0x00;
  static constexpr std::uint8_t kModeForced = 0x01;
  static constexpr std::uint32_t kSkippedPressureTemperature = 0x80000;
  static constexpr std::uint16_t kSkippedHumidity = 0x8000;
  // Time to first communication after power-up (BME680 1.1 table 1, BME688
  // 1.1 table 1). A soft reset has the same effect as a power-on reset
  // (BME680 5.3.1.5), so wait this long after soft_reset() too.
  static constexpr std::uint32_t kStartupMs = 2;
  // Heater-on time range of gas_wait_x (BME680 5.3.3.3, BME688 5.3.4.3).
  static constexpr std::uint16_t kHeaterMinMs = 1;
  static constexpr std::uint16_t kHeaterMaxMs = 4032;
  // Usual time for the heater to reach its target (BME680 3.3.5).
  static constexpr std::uint32_t kHeaterTypicalSettleMinMs = 20;
  static constexpr std::uint32_t kHeaterTypicalSettleMaxMs = 30;
  // Highest heater target accepted. BME680 3.3.5 gives 200 to 400 °C as the
  // typical targets, and the Bosch Sensor API caps any higher target to
  // 400 °C (bme68x.c lines 997 to 999 at commit 80ea120).
  static constexpr std::uint16_t kHeaterMaxTargetC = 400;
  // What decode() reports, the operating range of -40 to 85 °C and 300 to
  // 1100 hPa (key features and operating conditions of both datasheets)
  // widened by the margin in bosch_common.h.
  static constexpr std::int32_t kMinTemperatureCentiC =
      kBoschMinTemperatureCentiC;
  static constexpr std::int32_t kMaxTemperatureCentiC =
      kBoschMaxTemperatureCentiC;
  static constexpr std::int32_t kMinPressurePa = kBoschMinPressurePa;
  static constexpr std::int32_t kMaxPressurePa = kBoschMaxPressurePa1100;

  constexpr Bme68x(const BoschIo &io, const Bme68xIdentity &identity) noexcept
      : io_(io), identity_(identity) {}

  [[nodiscard]] constexpr const Bme68xIdentity &identity() const noexcept {
    return identity_;
  }

  // Reads 0xD0, then 0xF0 only when 0xD0 is 0x61. Each read first writes
  // its register number. A BME68x takes no setting from that, but every
  // other device at the address receives the byte. A TI TCA9548A I2C switch
  // at 0x76 or 0x77 stores it as its channel mask and reads it back, so it
  // answers 0xD0, the 0xF0 read never runs, and it is left with channels 4,
  // 6 and 7 selected together. **Never call this at an address that may
  // hold an I2C switch, unless the board selects its channel again
  // afterwards.** bosch_identify.h has the details and tells this family
  // apart from the BMx280 and the BMP3xx.
  [[nodiscard]] static std::expected<Bme68xIdentity, Bme68xError>
  identify(const BoschIo &io, std::uint8_t address) noexcept {
    if (address != kAddresses[0] && address != kAddresses[1])
      return std::unexpected(Bme68xError::InvalidAddress);
    if (io.read == nullptr)
      return std::unexpected(Bme68xError::IoUnset);
    std::array<std::uint8_t, 1> chip_id{};
    if (!io.read(io.context, address, kRegChipId, chip_id))
      return std::unexpected(Bme68xError::ReadFailed);
    if (chip_id[0] != kChipId)
      return std::unexpected(Bme68xError::UnknownChipId);
    std::array<std::uint8_t, 1> variant_id{};
    if (!io.read(io.context, address, kRegVariantId, variant_id))
      return std::unexpected(Bme68xError::ReadFailed);
    const auto variant = variant_from_id(variant_id[0]);
    if (!variant)
      return std::unexpected(Bme68xError::UnknownVariant);
    return Bme68xIdentity{.variant = *variant,
                          .address = address,
                          .chip_id = chip_id[0],
                          .variant_id = variant_id[0]};
  }

  [[nodiscard]] static constexpr std::optional<Bme68xVariant>
  variant_from_id(std::uint8_t variant_id) noexcept {
    for (const auto &capability : kBme68xCapabilities)
      if (capability.variant_id == variant_id)
        return capability.variant;
    return std::nullopt;
  }

  // Reads 0x8A to 0xA0, 0xE1 to 0xEE and 0x00 to 0x04. The words never
  // change, read them once.
  [[nodiscard]] std::expected<Bme68xCalibration, Bme68xError>
  read_calibration() const noexcept {
    std::array<std::uint8_t, kCalibration0Size> block0{};
    std::array<std::uint8_t, kCalibration1Size> block1{};
    std::array<std::uint8_t, kCalibration2Size> block2{};
    if (const auto error = read_block(kRegCalibration0, block0))
      return std::unexpected(*error);
    if (const auto error = read_block(kRegCalibration1, block1))
      return std::unexpected(*error);
    if (const auto error = read_block(kRegCalibration2, block2))
      return std::unexpected(*error);
    return parse_calibration(block0, block1, block2);
  }

  // One burst read of one result field. Field 0 is the only one in forced
  // mode. The BME688 fills fields 1 and 2 in parallel mode.
  [[nodiscard]] std::expected<Bme68xRaw, Bme68xError>
  read_raw(std::uint8_t field = 0) const noexcept {
    if (field >= bme68x_capabilities(identity_.variant).data_fields)
      return std::unexpected(Bme68xError::InvalidField);
    std::array<std::uint8_t, kFieldSize> data{};
    const auto reg = static_cast<std::uint8_t>(kRegField0 + field * kFieldStride);
    if (const auto error = read_block(reg, data))
      return std::unexpected(*error);
    return parse_raw(identity_.variant, data);
  }

  [[nodiscard]] std::expected<Bme68xValues, Bme68xError>
  read(const Bme68xCalibration &calibration,
       std::uint8_t field = 0) const noexcept {
    const auto raw = read_raw(field);
    if (!raw)
      return std::unexpected(raw.error());
    return decode(identity_.variant, calibration, *raw);
  }

  // Starts one forced mode measurement. The order follows BME680 3.2.1 and
  // 3.2.2. ctrl_hum is written before ctrl_meas, because a ctrl_hum change
  // takes effect only after a ctrl_meas write (BME680 5.3.2.1). ctrl_meas is
  // written in sleep mode first and with the forced mode bits last.
  // `ambient_c` feeds the heater formula (BME680 3.3.5), use the last
  // temperature or a fixed guess. Poll new_data before read().
  [[nodiscard]] std::expected<void, Bme68xError>
  configure_forced(const Bme68xConfig &config,
                   const Bme68xCalibration &calibration,
                   std::int8_t ambient_c) const noexcept {
    const auto registers =
        encode_forced(identity_.variant, config, calibration, ambient_c);
    if (!registers)
      return std::unexpected(registers.error());
    const auto sleep_meas =
        static_cast<std::uint8_t>(registers->ctrl_meas & ~0x03);
    const std::array<std::pair<std::uint8_t, std::uint8_t>, 7> writes{{
        {kRegCtrlHum, registers->ctrl_hum},
        {kRegCtrlMeas, sleep_meas},
        {kRegConfig, registers->config},
        {kRegGasWait0, registers->gas_wait_0},
        {kRegResHeat0, registers->res_heat_0},
        {kRegCtrlGas1, registers->ctrl_gas_1},
        {kRegCtrlMeas, registers->ctrl_meas},
    }};
    for (const auto &[reg, value] : writes)
      if (const auto error = write_byte(reg, value))
        return std::unexpected(*error);
    return {};
  }

  // Writes 0xB6 to 0xE0. Wait kStartupMs before the next access.
  [[nodiscard]] std::expected<void, Bme68xError> soft_reset() const noexcept {
    if (const auto error = write_byte(kRegReset, kResetWord))
      return std::unexpected(*error);
    return {};
  }

  // The register bytes for one forced measurement. A heater target above
  // kHeaterMaxTargetC is refused with HeaterTargetTooHigh. A heater whose
  // duration has no gas_wait code or whose target has no res_heat code is
  // refused with InvalidHeater.
  [[nodiscard]] static constexpr std::expected<Bme68xRegisters, Bme68xError>
  encode_forced(Bme68xVariant variant, const Bme68xConfig &config,
                const Bme68xCalibration &calibration,
                std::int8_t ambient_c) noexcept {
    const auto code = [](auto value) {
      return static_cast<std::uint8_t>(std::to_underlying(value) & 0x07);
    };
    Bme68xRegisters registers{
        .ctrl_hum = code(config.humidity),
        .ctrl_meas = static_cast<std::uint8_t>((code(config.temperature) << 5) |
                                               (code(config.pressure) << 2) |
                                               kModeForced),
        .config = static_cast<std::uint8_t>(code(config.filter) << 2),
        .ctrl_gas_1 = 0,
        .gas_wait_0 = 0,
        .res_heat_0 = 0,
    };
    if (config.heater) {
      if (config.heater->target_c > kHeaterMaxTargetC)
        return std::unexpected(Bme68xError::HeaterTargetTooHigh);
      const auto wait = encode_gas_wait(config.heater->duration_ms);
      const auto heat = heater_resistance_code(
          calibration, config.heater->target_c, ambient_c);
      if (!wait || !heat)
        return std::unexpected(Bme68xError::InvalidHeater);
      registers.gas_wait_0 = *wait;
      registers.res_heat_0 = *heat;
      registers.ctrl_gas_1 = static_cast<std::uint8_t>(
          1u << bme68x_capabilities(variant).run_gas_bit);
    }
    return registers;
  }

  // gas_wait_x code (BME680 5.3.3.3, BME688 5.3.4.3). Bits 5:0 count 1 ms
  // steps and bits 7:6 multiply them by 1, 4, 16 or 64. The smallest factor
  // that fits is used and the count is rounded down, so the heater never
  // runs longer than asked. 100 ms gives 0x59 as in BME680 3.2.1.
  [[nodiscard]] static constexpr std::optional<std::uint8_t>
  encode_gas_wait(std::uint16_t duration_ms) noexcept {
    if (duration_ms < kHeaterMinMs || duration_ms > kHeaterMaxMs)
      return std::nullopt;
    std::uint8_t factor_code = 0;
    std::uint16_t steps = duration_ms;
    while (steps > 0x3F) {
      steps = static_cast<std::uint16_t>(steps / 4);
      ++factor_code;
    }
    return static_cast<std::uint8_t>((factor_code << 6) | steps);
  }

  // Heater-on time a gas_wait_x code stands for, in ms.
  [[nodiscard]] static constexpr std::uint32_t
  gas_wait_ms(std::uint8_t code) noexcept {
    return static_cast<std::uint32_t>(code & 0x3F) << (2 * (code >> 6));
  }

  // res_heat_x from BME680 3.3.5 and BME688 3.6, integer version. Empty
  // above kHeaterMaxTargetC and when the result does not fit the 8-bit
  // register, where the datasheet cast would wrap.
  [[nodiscard]] static constexpr std::optional<std::uint8_t>
  heater_resistance_code(const Bme68xCalibration &c, std::uint16_t target_c,
                         std::int8_t ambient_c) noexcept {
    if (target_c > kHeaterMaxTargetC)
      return std::nullopt;
    bosch_detail::Checked k;
    const auto var1 = k.shl(k.div(k.mul(ambient_c, c.g3), 10), 8);
    const auto var2 = k.mul(
        k.add(c.g1, 784),
        k.div(k.add(k.div(k.mul(k.mul(k.add(c.g2, 154009), target_c), 5), 100),
                    3276800),
              10));
    const auto var3 = k.add(var1, k.shr(var2, 1));
    const auto var4 = k.div(var3, k.add(c.res_heat_range, 4));
    const auto var5 = k.add(k.mul(131, c.res_heat_val), 65536);
    const auto x100 = k.mul(k.sub(k.div(var4, var5), 250), 34);
    const auto code = k.div(k.add(x100, 50), 100);
    k.require(code >= 0 && code <= 0xFF);
    if (!k.ok())
      return std::nullopt;
    return static_cast<std::uint8_t>(code);
  }

  // `block0` is 0x8A to 0xA0, `block1` is 0xE1 to 0xEE and `block2` is 0x00
  // to 0x04. InvalidCalibration when par_t1 (in `block1`) or par_p1 (in
  // `block0`) reads 0x0000 or 0xFFFF, which also covers a blank `block0` or
  // `block1`. `block2` holds words that may be 0 on a real part and is not
  // checked.
  [[nodiscard]] static constexpr std::expected<Bme68xCalibration, Bme68xError>
  parse_calibration(std::span<const std::uint8_t, kCalibration0Size> block0,
                    std::span<const std::uint8_t, kCalibration1Size> block1,
                    std::span<const std::uint8_t, kCalibration2Size> block2)
      noexcept {
    using bosch_detail::s16_le;
    using bosch_detail::s8;
    using bosch_detail::u16_le;
    // Index = address - 0x8A, 0xE1 or 0x00.
    const Bme68xCalibration c{
        .t1 = u16_le(block1[8], block1[9]),
        .t2 = s16_le(block0[0], block0[1]),
        .t3 = s8(block0[2]),
        .p1 = u16_le(block0[4], block0[5]),
        .p2 = s16_le(block0[6], block0[7]),
        .p3 = s8(block0[8]),
        .p4 = s16_le(block0[10], block0[11]),
        .p5 = s16_le(block0[12], block0[13]),
        .p6 = s8(block0[15]),
        .p7 = s8(block0[14]),
        .p8 = s16_le(block0[18], block0[19]),
        .p9 = s16_le(block0[20], block0[21]),
        .p10 = block0[22],
        // par_h1 is 0xE3 bits 11:4 and 0xE2 bits 3:0. par_h2 is 0xE1 bits
        // 11:4 and 0xE2 bits 7:4 (BME680 table 13).
        .h1 = static_cast<std::uint16_t>((block1[2] << 4) | (block1[1] & 0x0F)),
        .h2 = static_cast<std::uint16_t>((block1[0] << 4) | (block1[1] >> 4)),
        .h3 = s8(block1[3]),
        .h4 = s8(block1[4]),
        .h5 = s8(block1[5]),
        .h6 = block1[6],
        .h7 = s8(block1[7]),
        .g1 = s8(block1[12]),
        .g2 = s16_le(block1[10], block1[11]),
        .g3 = s8(block1[13]),
        .res_heat_range = static_cast<std::uint8_t>((block2[2] >> 4) & 0x03),
        .res_heat_val = s8(block2[0]),
        .range_switching_error =
            static_cast<std::int8_t>(s8(block2[4] & 0xF0) / 16),
    };
    if (bosch_detail::stuck_word(c.t1) || bosch_detail::stuck_word(c.p1))
      return std::unexpected(Bme68xError::InvalidCalibration);
    return c;
  }

  // `data` is one 17-byte field from 0x1D, 0x2E or 0x3F.
  [[nodiscard]] static constexpr Bme68xRaw
  parse_raw(Bme68xVariant variant,
            std::span<const std::uint8_t, kFieldSize> data) noexcept {
    const auto word20 = [&](std::size_t at) {
      return (static_cast<std::uint32_t>(data[at]) << 12) |
             (static_cast<std::uint32_t>(data[at + 1]) << 4) |
             (static_cast<std::uint32_t>(data[at + 2]) >> 4);
    };
    const std::size_t gas = bme68x_capabilities(variant).gas_offset;
    const std::uint8_t gas_lsb = data[gas + 1];
    return {
        .meas_status = data[0],
        .pressure = word20(2),
        .temperature = word20(5),
        .humidity = static_cast<std::uint16_t>((data[8] << 8) | data[9]),
        .gas_adc = static_cast<std::uint16_t>((data[gas] << 2) | (gas_lsb >> 6)),
        .gas_range = static_cast<std::uint8_t>(gas_lsb & 0x0F),
        .gas_valid = (gas_lsb & 0x20) != 0,
        .heater_stable = (gas_lsb & 0x10) != 0,
    };
  }

  // BME680 3.3.1 and BME688 3.6, integer version.
  [[nodiscard]] static constexpr std::optional<Bme68xTemperature>
  compensate_temperature(const Bme68xCalibration &c,
                         std::uint32_t temp_adc) noexcept {
    if (temp_adc == kSkippedPressureTemperature)
      return std::nullopt;
    bosch_detail::Checked k;
    const auto var1 = k.sub(std::int64_t{temp_adc} >> 3, k.shl(c.t1, 1));
    const auto var2 = k.shr(k.mul(var1, c.t2), 11);
    const auto var3 = k.shr(
        k.mul(k.shr(k.mul(var1 >> 1, var1 >> 1), 12), k.shl(c.t3, 4)), 14);
    const auto t_fine = k.add(var2, var3);
    const auto temp = k.shr(k.add(k.mul(t_fine, 5), 128), 8);
    k.require(t_fine >= std::numeric_limits<std::int32_t>::min() &&
              t_fine <= std::numeric_limits<std::int32_t>::max());
    if (!k.ok())
      return std::nullopt;
    return Bme68xTemperature{.centi_c = static_cast<std::int32_t>(temp),
                             .t_fine = static_cast<std::int32_t>(t_fine)};
  }

  // BME680 3.3.2 and BME688 3.6, integer version, in Pa. The datasheet
  // converts one product to uint32 and divides as uint32. That is kept, and
  // a value that would leave the uint32 range gives empty.
  [[nodiscard]] static constexpr std::optional<std::uint32_t>
  compensate_pressure_pa(const Bme68xCalibration &c, std::int32_t t_fine,
                         std::uint32_t press_adc) noexcept {
    if (press_adc == kSkippedPressureTemperature)
      return std::nullopt;
    constexpr std::int64_t kU32Max = std::numeric_limits<std::uint32_t>::max();
    bosch_detail::Checked k;
    auto var1 = k.sub(std::int64_t{t_fine} >> 1, 64000);
    auto var2 = k.shr(
        k.mul(k.shr(k.mul(k.shr(var1, 2), k.shr(var1, 2)), 11), c.p6), 2);
    var2 = k.add(var2, k.shl(k.mul(var1, c.p5), 1));
    var2 = k.add(k.shr(var2, 2), k.shl(c.p4, 16));
    var1 = k.add(
        k.shr(k.mul(k.shr(k.mul(k.shr(var1, 2), k.shr(var1, 2)), 13),
                    k.shl(c.p3, 5)),
              3),
        k.shr(k.mul(c.p2, var1), 1));
    var1 = k.shr(var1, 18);
    var1 = k.shr(k.mul(k.add(32768, var1), c.p1), 15);
    k.require(var1 > 0 && var1 <= kU32Max);
    auto press = k.sub(1048576, press_adc);
    press = k.mul(k.sub(press, k.shr(var2, 12)), 3125);
    k.require(press >= 0 && press <= kU32Max);
    if (press >= (std::int64_t{1} << 30))
      press = k.shl(k.div(press, var1), 1);
    else
      press = k.div(k.shl(press, 1), var1);
    k.require(press >= 0 && press <= kU32Max);
    var1 = k.shr(
        k.mul(c.p9, k.shr(k.mul(k.shr(press, 3), k.shr(press, 3)), 13)), 12);
    var2 = k.shr(k.mul(k.shr(press, 2), c.p8), 13);
    const auto var3 = k.shr(
        k.mul(k.mul(k.mul(k.shr(press, 8), k.shr(press, 8)), k.shr(press, 8)),
              c.p10),
        17);
    press = k.add(
        press,
        k.shr(k.add(k.add(k.add(var1, var2), var3), k.shl(c.p7, 7)), 4));
    k.require(press >= 0 && press <= kU32Max);
    if (!k.ok())
      return std::nullopt;
    return static_cast<std::uint32_t>(press);
  }

  // BME680 3.3.3 and BME688 3.6, integer version, in thousandths of a %RH.
  // `centi_c` is the integer temperature output. Not clamped here.
  [[nodiscard]] static constexpr std::optional<std::int32_t>
  compensate_humidity_milli_percent(const Bme68xCalibration &c,
                                    std::int32_t centi_c,
                                    std::uint16_t hum_adc) noexcept {
    if (hum_adc == kSkippedHumidity)
      return std::nullopt;
    bosch_detail::Checked k;
    const std::int64_t t = centi_c;
    const auto var1 =
        k.sub(k.sub(hum_adc, k.shl(c.h1, 4)), k.shr(k.div(k.mul(t, c.h3), 100), 1));
    const auto var2 = k.shr(
        k.mul(c.h2,
              k.add(k.add(k.div(k.mul(t, c.h4), 100),
                          k.div(k.shr(k.mul(t, k.div(k.mul(t, c.h5), 100)), 6),
                                100)),
                    std::int64_t{1} << 14)),
        10);
    const auto var3 = k.mul(var1, var2);
    const auto var4 =
        k.shr(k.add(k.shl(c.h6, 7), k.div(k.mul(t, c.h7), 100)), 4);
    const auto var5 = k.shr(k.mul(k.shr(var3, 14), k.shr(var3, 14)), 10);
    const auto var6 = k.shr(k.mul(var4, var5), 1);
    const auto hum = k.shr(k.mul(k.shr(k.add(var3, var6), 10), 1000), 12);
    k.require(hum >= std::numeric_limits<std::int32_t>::min() &&
              hum <= std::numeric_limits<std::int32_t>::max());
    if (!k.ok())
      return std::nullopt;
    return static_cast<std::int32_t>(hum);
  }

  // BME680 3.4.1, integer version, with the table 16 constants.
  [[nodiscard]] static constexpr std::optional<std::uint32_t>
  bme680_gas_resistance_ohm(std::int8_t range_switching_error,
                            std::uint16_t gas_adc,
                            std::uint8_t gas_range) noexcept {
    static constexpr std::array<std::int64_t, 16> kArray1{
        2147483647, 2147483647, 2147483647, 2147483647,
        2147483647, 2126008810, 2147483647, 2130303777,
        2147483647, 2147483647, 2143188679, 2136746228,
        2147483647, 2126008810, 2147483647, 2147483647};
    static constexpr std::array<std::int64_t, 16> kArray2{
        4096000000, 2048000000, 1024000000, 512000000, 255744255, 127110228,
        64000000,   32258064,   16016016,   8000000,   4000000,   2000000,
        1000000,    500000,     250000,     125000};
    bosch_detail::Checked k;
    const auto var1 = k.shr(
        k.mul(k.add(1340, k.mul(5, range_switching_error)), kArray1[gas_range & 0x0F]),
        16);
    const auto var2 = k.add(
        k.sub(k.shl(gas_adc & 0x3FF, 15), std::int64_t{1} << 24), var1);
    const auto gas = k.div(
        k.add(k.shr(k.mul(kArray2[gas_range & 0x0F], var1), 9), k.shr(var2, 1)),
        var2);
    k.require(gas >= 0 && gas <= std::numeric_limits<std::int32_t>::max());
    if (!k.ok())
      return std::nullopt;
    return static_cast<std::uint32_t>(gas);
  }

  // BME688 3.7, integer version. var2 is never below 2560, so this cannot
  // divide by zero or overflow.
  [[nodiscard]] static constexpr std::uint32_t
  bme688_gas_resistance_ohm(std::uint16_t gas_adc,
                            std::uint8_t gas_range) noexcept {
    const std::uint32_t var1 = std::uint32_t{262144} >> (gas_range & 0x0F);
    const std::int32_t var2 =
        4096 + (static_cast<std::int32_t>(gas_adc & 0x3FF) - 512) * 3;
    const std::uint32_t calc =
        (std::uint32_t{10000} * var1) / static_cast<std::uint32_t>(var2);
    return calc * 100;
  }

  [[nodiscard]] static constexpr Bme68xValues
  decode(Bme68xVariant variant, const Bme68xCalibration &calibration,
         const Bme68xRaw &raw) noexcept {
    Bme68xValues values;
    values.raw = raw;
    if (raw.gas_valid && raw.heater_stable)
      values.gas_resistance_ohm =
          variant == Bme68xVariant::Bme688
              ? std::optional<std::uint32_t>{bme688_gas_resistance_ohm(
                    raw.gas_adc, raw.gas_range)}
              : bme680_gas_resistance_ohm(calibration.range_switching_error,
                                          raw.gas_adc, raw.gas_range);
    const auto temperature =
        compensate_temperature(calibration, raw.temperature);
    if (!temperature)
      return values;
    if (temperature->centi_c < kMinTemperatureCentiC ||
        temperature->centi_c > kMaxTemperatureCentiC) {
      values.out_of_range = true;
      return values;
    }
    values.temperature_c = static_cast<float>(temperature->centi_c) / 100.0f;
    if (const auto pressure = compensate_pressure_pa(
            calibration, temperature->t_fine, raw.pressure)) {
      if (*pressure < std::uint32_t{kMinPressurePa} ||
          *pressure > std::uint32_t{kMaxPressurePa})
        values.out_of_range = true;
      else
        values.pressure_hpa = static_cast<float>(*pressure) / 100.0f;
    }
    if (const auto humidity = compensate_humidity_milli_percent(
            calibration, temperature->centi_c, raw.humidity)) {
      const auto clamped = *humidity < 0 ? 0 : *humidity > 100000 ? 100000 : *humidity;
      values.relative_humidity_percent = static_cast<float>(clamped) / 1000.0f;
    }
    return values;
  }

private:
  [[nodiscard]] std::optional<Bme68xError>
  read_block(std::uint8_t reg, std::span<std::uint8_t> data) const noexcept {
    if (io_.read == nullptr)
      return Bme68xError::IoUnset;
    if (!io_.read(io_.context, identity_.address, reg, data))
      return Bme68xError::ReadFailed;
    return std::nullopt;
  }

  [[nodiscard]] std::optional<Bme68xError>
  write_byte(std::uint8_t reg, std::uint8_t value) const noexcept {
    if (io_.write == nullptr)
      return Bme68xError::WriteUnset;
    const std::array<std::uint8_t, 1> data{value};
    if (!io_.write(io_.context, identity_.address, reg, data))
      return Bme68xError::WriteFailed;
    return std::nullopt;
  }

  BoschIo io_;
  Bme68xIdentity identity_;
};

} // namespace embedded_sensor_codecs
