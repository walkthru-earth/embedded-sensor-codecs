#pragma once

// Sensirion SCD4x CO2 sensors (SCD40, SCD41, SCD43) over I2C, header only
// and bus agnostic. Written from the SCD4x datasheet, version 1.7 (April
// 2025), sections 1 to 3. No Sensirion driver code is copied.
//
// Interface (datasheet 2.3, 2.4 and 3.2). Address 0x62, standard and fast
// mode up to 400 kHz. The datasheet does not mention clock stretching.
//
// Framing (datasheet 3.3, 3.4 and 3.12). A command is a 16-bit id sent MSB
// first with no CRC. Every data word is two bytes, MSB first, followed by a
// CRC-8 (sensirion_crc.h). For a read the controller writes the command,
// waits its execution time, then reads N words of 3 bytes. No other command
// may be sent during a command's execution time, so the driver waits it out
// after every command. measure_single_shot() therefore blocks for 5 s.
//
// Modes (datasheet 3.6). While a periodic mode runs, only read_measurement,
// get_data_ready_status, stop_periodic_measurement, set_ambient_pressure and
// get_ambient_pressure may be sent. Every other call here, identify()
// included, needs the idle state. The datasheet does not say how the sensor
// answers a command it refuses in a periodic mode.
//
// Warm boot. The sensor keeps its mode while it stays powered, so after an
// OTA, watchdog or panic reboot of the MCU it may still be measuring. An
// SCD41 or SCD43 may also be asleep after power_down (3.11.3). Table 9 does
// not allow get_serial_number or get_sensor_variant in either state, and a
// refused command most likely NACKs, which looks like an empty address. So
// at every boot a board calls prepare_after_warm_boot() and then
// identify().
//
// Command gating. Table 9 lists measure_single_shot,
// measure_single_shot_rht_only, power_down, wake_up and the ASC period
// commands under "Single shot measurement mode (SCD41 & SCD43)", and section
// 3.11 is headed "SCD41 & SCD43 only". The datasheet does not say what an
// SCD40 does with them. So the driver keeps the variant that identify() or
// assume_variant() found and returns Scd4xError::NotSupported with no bus
// traffic for a single shot command the variant does not list. Before any
// identification the variant is not known, so the single shot commands are
// refused too, as Sen6x::read_values() is. Every other command here is
// listed for all three members and is never gated. prepare_after_warm_boot()
// is meant to run before identify(), so it may send wake_up then, and skips
// it once an SCD40 is known.

#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `write`
// sends `data` after the address header and `read` fills all of `data`. Both
// return false on any NACK or bus error, and `read` also returns false when
// it got fewer bytes than asked. `delay_ms` blocks the calling task.
struct Scd4xIo {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

// Why an SCD4x call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Scd4xError : std::uint8_t {
  IoUnset = 1,    // a callback is missing, no bus traffic at all
  WriteNack = 2,  // the command write failed, sensor busy, asleep or absent
  ReadNack = 3,   // the read failed or came back short. read_measurement
                  // also NACKs when no new data is in the buffer (3.6.2)
  Crc = 4,        // a received word failed its CRC-8
  OutOfRange = 5, // an argument outside the datasheet range, no bus traffic
  // get_sensor_variant answered with bits 15 to 12 that datasheet 3.10.6
  // does not list
  UnknownVariant = 6,
  // The serial number read worked but get_sensor_variant failed on the bus.
  // The part answers like an SCD4x, but which member it is stays unknown
  VariantUnavailable = 7,
  // perform_forced_recalibration answered 0xFFFF, the FRC failed because
  // the sensor was not operated before the command (3.8.1)
  FrcFailed = 8,
  // The identified or assumed variant does not list the command (table 9),
  // or no variant is known yet. No bus traffic
  NotSupported = 9,
};

[[nodiscard]] constexpr const char *
scd4x_error_name(Scd4xError error) noexcept {
  switch (error) {
  case Scd4xError::IoUnset:
    return "io-unset";
  case Scd4xError::WriteNack:
    return "write-nack";
  case Scd4xError::ReadNack:
    return "read-nack";
  case Scd4xError::Crc:
    return "crc";
  case Scd4xError::OutOfRange:
    return "out-of-range";
  case Scd4xError::UnknownVariant:
    return "unknown-variant";
  case Scd4xError::VariantUnavailable:
    return "variant-unavailable";
  case Scd4xError::FrcFailed:
    return "frc-failed";
  case Scd4xError::NotSupported:
    return "not-supported";
  }
  return "unknown";
}

// The family member. The numbers never change once released. 0 is never
// used, the OpenSensor firmware keeps it for unknown.
enum class Scd4xVariant : std::uint8_t {
  Scd40 = 1,
  Scd41 = 2,
  Scd43 = 3,
};

// What a member measures and offers, datasheet page 1 and table 1.
struct Scd4xCapabilities {
  bool co2_ppm = false;
  bool temperature_c = false;
  bool relative_humidity_percent = false;
  // The table 9 group "Single shot measurement mode (SCD41 & SCD43)",
  // section 3.11. The driver sends measure_single_shot,
  // measure_single_shot_rht_only and wake_up from it
  bool single_shot = false;
  // Upper end of the CO2 range with a specified accuracy, table 1. The
  // output range is 0 to 40000 ppm for every member.
  std::uint16_t specified_max_ppm = 0;
};

// One row of the variant table. `id_bits` is bits 15 to 12 of the
// get_sensor_variant word, datasheet 3.10.6 table 31.
struct Scd4xVariantInfo {
  Scd4xVariant variant = Scd4xVariant::Scd40;
  std::string_view name;
  std::uint8_t id_bits = 0;
  Scd4xCapabilities capabilities;
};

// The member, its 48-bit serial number (3.10.2) and the raw variant word.
// The datasheet defines no firmware version command, so there is none here.
struct Scd4xIdentity {
  Scd4xVariant variant = Scd4xVariant::Scd40;
  std::uint64_t serial_number = 0;
  std::uint16_t variant_word = 0;
};

// read_measurement, datasheet 3.6.2. The datasheet defines no invalid value,
// so a field is empty only when the reading carries no such quantity, which
// is CO2 after measure_single_shot_rht_only (3.11.2 says it reads 0 ppm
// there). The raw words are kept for provenance.
struct Scd4xValues {
  std::array<std::uint16_t, 3> raw{};
  std::optional<std::uint16_t> co2_ppm;
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

// One command id and its execution time from datasheet table 9, in
// milliseconds. 0 where the table says not applicable.
struct Scd4xCommand {
  std::uint16_t id = 0;
  std::uint16_t execution_ms = 0;
};

class Scd4x {
public:
  // Datasheet 3.2 table 8. One fixed address for every member.
  static constexpr std::array<std::uint8_t, 1> kAddresses{0x62};
  static constexpr std::uint8_t kAddress = kAddresses[0];
  // Datasheet 2.4 table 7.
  static constexpr std::uint32_t kMaxI2cHz = 400000;

  // Datasheet 2.4 table 7. Power up to idle state, at most 30 ms.
  static constexpr std::uint32_t kPowerUpMs = 30;
  // Datasheet 3.6.1. A new reading every 5 s in periodic mode.
  static constexpr std::uint32_t kPeriodicIntervalMs = 5000;
  // Datasheet 3.9. About 30 s in low power periodic mode.
  static constexpr std::uint32_t kLowPowerIntervalMs = 30000;
  // Datasheet 3.11. The fastest single shot interval is 5 s.
  static constexpr std::uint32_t kMinSingleShotIntervalMs = 5000;
  // Datasheet table 1. CO2 response time, tau 63%, typical, 60 s. The
  // datasheet gives no warm-up time and version 1.7 dropped the advice to
  // discard the first single shot after a power cycle (revision history).
  static constexpr std::uint32_t kCo2ResponseTimeS = 60;
  // Datasheet 3.8.1. Run the sensor at least 3 minutes in the operating
  // mode before a forced recalibration.
  static constexpr std::uint32_t kFrcRunInS = 180;

  // Datasheet table 9 and sections 3.6 to 3.11.
  static constexpr Scd4xCommand kStartPeriodicMeasurement{0x21B1, 0};
  static constexpr Scd4xCommand kReadMeasurement{0xEC05, 1};
  static constexpr Scd4xCommand kStopPeriodicMeasurement{0x3F86, 500};
  static constexpr Scd4xCommand kSetSensorAltitude{0x2427, 1};
  static constexpr Scd4xCommand kSetAmbientPressure{0xE000, 1};
  static constexpr Scd4xCommand kPerformForcedRecalibration{0x362F, 400};
  static constexpr Scd4xCommand kSetAutomaticSelfCalibrationEnabled{0x2416, 1};
  static constexpr Scd4xCommand kGetAutomaticSelfCalibrationEnabled{0x2313, 1};
  static constexpr Scd4xCommand kStartLowPowerPeriodicMeasurement{0x21AC, 0};
  static constexpr Scd4xCommand kGetDataReadyStatus{0xE4B8, 1};
  static constexpr Scd4xCommand kGetSerialNumber{0x3682, 1};
  static constexpr Scd4xCommand kGetSensorVariant{0x202F, 1};
  static constexpr Scd4xCommand kMeasureSingleShot{0x219D, 5000};
  static constexpr Scd4xCommand kMeasureSingleShotRhtOnly{0x2196, 50};
  // SCD41 and SCD43 only. Not acknowledged by the sensor (3.11.4).
  static constexpr Scd4xCommand kWakeUp{0x36F6, 30};

  // Valid inputs, datasheet 3.7.3 and 3.7.5. Pressure in hPa, which is the
  // word the sensor takes (Pa / 100).
  static constexpr std::uint16_t kMaxAltitudeM = 3000;
  static constexpr std::uint16_t kMinAmbientPressureHpa = 700;
  static constexpr std::uint16_t kMaxAmbientPressureHpa = 1200;
  // Datasheet 3.8.1. An FRC answer of 0xFFFF means it failed.
  static constexpr std::uint16_t kFrcFailedWord = 0xFFFF;
  // Datasheet 3.9.2. Data is ready when any of the low 11 bits is set.
  static constexpr std::uint16_t kDataReadyMask = 0x07FF;

  // Datasheet 3.10.6 table 31 and table 1.
  static constexpr std::array<Scd4xVariantInfo, 3> kVariants{{
      {.variant = Scd4xVariant::Scd40,
       .name = "scd40",
       .id_bits = 0b0000,
       .capabilities = {.co2_ppm = true,
                        .temperature_c = true,
                        .relative_humidity_percent = true,
                        .single_shot = false,
                        .specified_max_ppm = 2000}},
      {.variant = Scd4xVariant::Scd41,
       .name = "scd41",
       .id_bits = 0b0001,
       .capabilities = {.co2_ppm = true,
                        .temperature_c = true,
                        .relative_humidity_percent = true,
                        .single_shot = true,
                        .specified_max_ppm = 5000}},
      {.variant = Scd4xVariant::Scd43,
       .name = "scd43",
       .id_bits = 0b0101,
       .capabilities = {.co2_ppm = true,
                        .temperature_c = true,
                        .relative_humidity_percent = true,
                        .single_shot = true,
                        .specified_max_ppm = 5000}},
  }};

  explicit constexpr Scd4x(const Scd4xIo &io) noexcept : io_(io) {}

  // Brings a sensor left in any state by an earlier boot to the idle state,
  // so identify() can run. Call it once at boot, before identify().
  //   1. wake_up, 0x36F6, then 30 ms (3.11.4). Skipped when `wake_up` is
  //      false, and when identify() or assume_variant() found a variant
  //      without the single shot group, an SCD40. It is listed for the
  //      SCD41 and SCD43 only, and the sensor never acknowledges it, so its
  //      result is ignored. Sent to an SCD40 of unknown variant, or to a
  //      sensor that is measuring, it is outside table 9 and its outcome is
  //      not documented. A board that knows its sensor never sleeps, an
  //      SCD40 for example, may pass false.
  //   2. stop_periodic_measurement, 0x3F86, then 500 ms (3.6.3). Table 9
  //      allows it while measuring. A NACK here is ignored too, because an
  //      idle sensor may refuse it and the datasheet does not say.
  // Neither write changes a setting, only the mode, so identify() stays
  // read only. A NACK is never read as absence here. Presence is decided
  // by identify() afterwards. Fails only with IoUnset. The 530 ms of waits
  // block the calling task. At 0x62 an MCP4725 takes both writes as Fast
  // Mode writes that power its output down, see identify().
  [[nodiscard]] std::expected<void, Scd4xError>
  prepare_after_warm_boot(bool wake_up = true) noexcept {
    if (!io_ready())
      return std::unexpected(Scd4xError::IoUnset);
    if (wake_up && (variant_ == kNoVariant || single_shot_listed())) {
      (void)io_.write(io_.context, kAddress, encode_command(kWakeUp.id));
      wait(kWakeUp);
    }
    (void)io_.write(io_.context, kAddress,
                    encode_command(kStopPeriodicMeasurement.id));
    wait(kStopPeriodicMeasurement);
    return {};
  }

  // Reads only and touches no setting. Two transactions, idle state only.
  // A sensor still measuring or asleep from an earlier boot NACKs here like
  // an empty address, so call prepare_after_warm_boot() first.
  //   1. get_serial_number, 0x3682, then 9 bytes (3.10.2).
  //   2. get_sensor_variant, 0x202F, then 3 bytes (3.10.6).
  // get_sensor_variant first appears in datasheet version 1.6 (September
  // 2024, revision history). The datasheet names no firmware version that
  // brings it and has no command to read the firmware version, so which
  // sensors answer it is not known here. When step 2 fails on the bus after
  // step 1 worked, identify() returns VariantUnavailable and never guesses
  // a member. An older sensor that answers with a word whose bits 15 to 12
  // happen to match a listed member cannot be told apart.
  //
  // Other parts at 0x62. The Microchip MCP4725 DAC answers at 0x60 to 0x67
  // (datasheet DS22039D section 7, A2 and A1 set at the factory, A0 by
  // pin). Both writes here are 2 data bytes with the top two bits 0, which
  // the MCP4725 takes as a Fast Mode write (section 6.1.1, table 6-2). It
  // updates its DAC register at the 3rd byte (figure 6-1 note 2). 0x36 0x82
  // sets power-down bits 11, output off with 500 kOhm to ground (table
  // 5-2), and 0x20 0x2F sets 10, 100 kOhm. The EEPROM is not touched, so a
  // power cycle restores it. Never call identify() where an MCP4725 may
  // sit at 0x62. No other part was checked.
  //
  // Every identify() first forgets the earlier variant. On success the
  // driver keeps the new one and gates the single shot commands by it. A
  // failed identify(), VariantUnavailable included, leaves no variant, so
  // the single shot commands return NotSupported.
  [[nodiscard]] std::expected<Scd4xIdentity, Scd4xError> identify() noexcept {
    variant_ = kNoVariant;
    const auto serial = read_words<3>(kGetSerialNumber);
    if (!serial)
      return std::unexpected(serial.error());
    const auto variant = read_words<1>(kGetSensorVariant);
    if (!variant) {
      if (variant.error() == Scd4xError::WriteNack ||
          variant.error() == Scd4xError::ReadNack)
        return std::unexpected(Scd4xError::VariantUnavailable);
      return std::unexpected(variant.error());
    }
    const auto member = decode_variant((*variant)[0]);
    if (!member)
      return std::unexpected(member.error());
    variant_ = *member;
    return Scd4xIdentity{.variant = *member,
                         .serial_number = decode_serial(*serial),
                         .variant_word = (*variant)[0]};
  }

  // For a board that knows its member without identify(), for example a
  // sensor whose firmware does not answer get_sensor_variant. Gates the
  // commands as identify() would. A number outside Scd4xVariant returns
  // OutOfRange and changes nothing. No bus traffic.
  [[nodiscard]] std::expected<void, Scd4xError>
  assume_variant(Scd4xVariant variant) noexcept {
    if (scd4x_info(variant) == nullptr)
      return std::unexpected(Scd4xError::OutOfRange);
    variant_ = variant;
    return {};
  }

  // The variant identify() or assume_variant() found, empty when none did.
  [[nodiscard]] constexpr std::optional<Scd4xVariant> variant() const noexcept {
    if (variant_ == kNoVariant)
      return std::nullopt;
    return variant_;
  }

  // Idle state only. A new reading every kPeriodicIntervalMs (3.6.1).
  [[nodiscard]] std::expected<void, Scd4xError>
  start_periodic_measurement() noexcept {
    return send(kStartPeriodicMeasurement);
  }

  // Idle state only. A new reading about every kLowPowerIntervalMs (3.9.1).
  [[nodiscard]] std::expected<void, Scd4xError>
  start_low_power_periodic_measurement() noexcept {
    return send(kStartLowPowerPeriodicMeasurement);
  }

  // Back to idle state. Waits the 500 ms before the next command (3.6.3).
  [[nodiscard]] std::expected<void, Scd4xError>
  stop_periodic_measurement() noexcept {
    return send(kStopPeriodicMeasurement);
  }

  // Any mode. True when a reading waits in the buffer (3.9.2).
  [[nodiscard]] std::expected<bool, Scd4xError> data_ready() noexcept {
    const auto words = read_words<1>(kGetDataReadyStatus);
    if (!words)
      return std::unexpected(words.error());
    return ((*words)[0] & kDataReadyMask) != 0;
  }

  // Any mode. Reading empties the buffer, and an empty buffer NACKs, so call
  // data_ready() first (3.6.2). After measure_single_shot_rht_only() use
  // read_rht_only_measurement() instead.
  [[nodiscard]] std::expected<Scd4xValues, Scd4xError>
  read_measurement() noexcept {
    const auto words = read_words<3>(kReadMeasurement);
    if (!words)
      return std::unexpected(words.error());
    return decode_measurement(*words);
  }

  // The same read, with CO2 left empty, for measure_single_shot_rht_only.
  [[nodiscard]] std::expected<Scd4xValues, Scd4xError>
  read_rht_only_measurement() noexcept {
    const auto words = read_words<3>(kReadMeasurement);
    if (!words)
      return std::unexpected(words.error());
    return decode_rht_only(*words);
  }

  // SCD41 and SCD43 only, idle state. Blocks the 5000 ms execution time,
  // then read_measurement() gives the result (3.11.1). NotSupported with no
  // bus traffic for an SCD40 or before identify() or assume_variant(), see
  // the top of this file.
  [[nodiscard]] std::expected<void, Scd4xError> measure_single_shot() noexcept {
    return send_single_shot(kMeasureSingleShot);
  }

  // SCD41 and SCD43 only, idle state. Blocks 50 ms (3.11.2). Gated as
  // measure_single_shot().
  [[nodiscard]] std::expected<void, Scd4xError>
  measure_single_shot_rht_only() noexcept {
    return send_single_shot(kMeasureSingleShotRhtOnly);
  }

  // Any mode. Overrides any altitude compensation. Volatile, 3.7.5 says it
  // is meant to be sent again whenever the pressure changes.
  [[nodiscard]] std::expected<void, Scd4xError>
  set_ambient_pressure_hpa(std::uint16_t hpa) noexcept {
    return send_encoded(encode_set_ambient_pressure_hpa(hpa),
                        kSetAmbientPressure);
  }

  // Idle state only. 0 to 3000 m. Volatile until persist_settings, which
  // this driver does not send (3.7.3).
  [[nodiscard]] std::expected<void, Scd4xError>
  set_sensor_altitude_m(std::uint16_t metres) noexcept {
    return send_encoded(encode_set_sensor_altitude_m(metres),
                        kSetSensorAltitude);
  }

  // Idle state only. On by default. Volatile until persist_settings (3.8.2).
  [[nodiscard]] std::expected<void, Scd4xError>
  set_automatic_self_calibration(bool enabled) noexcept {
    return send_encoded(encode_set_automatic_self_calibration(enabled),
                        kSetAutomaticSelfCalibrationEnabled);
  }

  // Idle state only (3.8.3).
  [[nodiscard]] std::expected<bool, Scd4xError>
  automatic_self_calibration() noexcept {
    const auto words = read_words<1>(kGetAutomaticSelfCalibrationEnabled);
    if (!words)
      return std::unexpected(words.error());
    return (*words)[0] != 0;
  }

  // Idle state only, after at least kFrcRunInS of operation and a 500 ms
  // stop (3.8.1). Returns the correction in ppm, or FrcFailed.
  [[nodiscard]] std::expected<std::int32_t, Scd4xError>
  perform_forced_recalibration(std::uint16_t target_ppm) noexcept {
    if (!io_ready())
      return std::unexpected(Scd4xError::IoUnset);
    if (!io_.write(io_.context, kAddress,
                   encode_perform_forced_recalibration(target_ppm)))
      return std::unexpected(Scd4xError::WriteNack);
    wait(kPerformForcedRecalibration);
    const auto words = read_reply<1>();
    if (!words)
      return std::unexpected(words.error());
    return decode_frc_correction((*words)[0]);
  }

  // Bits 15 to 12 of the get_sensor_variant word, datasheet 3.10.6. Bits 11
  // to 0 may differ between sensors and are ignored.
  [[nodiscard]] static constexpr std::expected<Scd4xVariant, Scd4xError>
  decode_variant(std::uint16_t word) noexcept {
    const auto bits = static_cast<std::uint8_t>(word >> 12);
    for (const auto &info : kVariants)
      if (info.id_bits == bits)
        return info.variant;
    return std::unexpected(Scd4xError::UnknownVariant);
  }

  // word[0] << 32 | word[1] << 16 | word[2], datasheet 3.10.2.
  [[nodiscard]] static constexpr std::uint64_t
  decode_serial(const std::array<std::uint16_t, 3> &words) noexcept {
    return (static_cast<std::uint64_t>(words[0]) << 32) |
           (static_cast<std::uint64_t>(words[1]) << 16) | words[2];
  }

  // Datasheet 3.6.2. CO2 in ppm, T = -45 + 175 * word / (2^16 - 1),
  // RH = 100 * word / (2^16 - 1).
  [[nodiscard]] static constexpr Scd4xValues
  decode_measurement(const std::array<std::uint16_t, 3> &words) noexcept {
    Scd4xValues values = decode_rht_only(words);
    values.co2_ppm = words[0];
    return values;
  }

  [[nodiscard]] static constexpr Scd4xValues
  decode_rht_only(const std::array<std::uint16_t, 3> &words) noexcept {
    return Scd4xValues{
        .raw = words,
        .co2_ppm = std::nullopt,
        .temperature_c =
            -45.0f + 175.0f * static_cast<float>(words[1]) / 65535.0f,
        .relative_humidity_percent =
            100.0f * static_cast<float>(words[2]) / 65535.0f,
    };
  }

  // Datasheet 3.8.1. correction = word - 0x8000, 0xFFFF means failed.
  [[nodiscard]] static constexpr std::expected<std::int32_t, Scd4xError>
  decode_frc_correction(std::uint16_t word) noexcept {
    if (word == kFrcFailedWord)
      return std::unexpected(Scd4xError::FrcFailed);
    return static_cast<std::int32_t>(word) - 0x8000;
  }

  // The two command bytes, MSB first, datasheet 3.3.
  [[nodiscard]] static constexpr std::array<std::uint8_t, 2>
  encode_command(std::uint16_t command) noexcept {
    return {static_cast<std::uint8_t>(command >> 8),
            static_cast<std::uint8_t>(command & 0xFFu)};
  }

  // A write with one data word, the command then the word MSB first with
  // its CRC, datasheet 3.3 and 3.4.
  [[nodiscard]] static constexpr std::array<std::uint8_t, 5>
  encode_write(std::uint16_t command, std::uint16_t word) noexcept {
    const std::array<std::uint8_t, 2> data{
        static_cast<std::uint8_t>(word >> 8),
        static_cast<std::uint8_t>(word & 0xFFu)};
    return {static_cast<std::uint8_t>(command >> 8),
            static_cast<std::uint8_t>(command & 0xFFu), data[0], data[1],
            sensirion_crc8(data)};
  }

  // set_ambient_pressure, 0xE000, 700 to 1200 hPa, datasheet 3.7.5.
  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd4xError>
  encode_set_ambient_pressure_hpa(std::uint16_t hpa) noexcept {
    if (hpa < kMinAmbientPressureHpa || hpa > kMaxAmbientPressureHpa)
      return std::unexpected(Scd4xError::OutOfRange);
    return encode_write(kSetAmbientPressure.id, hpa);
  }

  // set_sensor_altitude, 0x2427, 0 to 3000 m, datasheet 3.7.3.
  [[nodiscard]] static constexpr std::expected<std::array<std::uint8_t, 5>,
                                               Scd4xError>
  encode_set_sensor_altitude_m(std::uint16_t metres) noexcept {
    if (metres > kMaxAltitudeM)
      return std::unexpected(Scd4xError::OutOfRange);
    return encode_write(kSetSensorAltitude.id, metres);
  }

  // set_automatic_self_calibration_enabled, 0x2416, datasheet 3.8.2.
  [[nodiscard]] static constexpr std::array<std::uint8_t, 5>
  encode_set_automatic_self_calibration(bool enabled) noexcept {
    return encode_write(kSetAutomaticSelfCalibrationEnabled.id,
                        enabled ? 1 : 0);
  }

  // perform_forced_recalibration, 0x362F, target in ppm, datasheet 3.8.1.
  // The datasheet gives no range for the target.
  [[nodiscard]] static constexpr std::array<std::uint8_t, 5>
  encode_perform_forced_recalibration(std::uint16_t target_ppm) noexcept {
    return encode_write(kPerformForcedRecalibration.id, target_ppm);
  }

  // One received word, its MSB, LSB and CRC.
  [[nodiscard]] static constexpr std::expected<std::uint16_t, Scd4xError>
  decode_word(std::span<const std::uint8_t, 3> bytes) noexcept {
    const std::array<std::uint8_t, 2> data{bytes[0], bytes[1]};
    if (sensirion_crc8(data) != bytes[2])
      return std::unexpected(Scd4xError::Crc);
    return static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
  }

  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Scd4xError>
  decode_words(std::span<const std::uint8_t, N * 3> bytes) noexcept {
    std::array<std::uint16_t, N> words{};
    for (std::size_t i = 0; i < N; ++i) {
      const auto word = decode_word(
          std::span<const std::uint8_t, 3>(bytes.subspan(i * 3, 3)));
      if (!word)
        return std::unexpected(word.error());
      words[i] = *word;
    }
    return words;
  }

private:
  // Not a member. Never stored in a released enum value, 0 stays unknown.
  static constexpr Scd4xVariant kNoVariant = static_cast<Scd4xVariant>(0);

  [[nodiscard]] static constexpr const Scd4xVariantInfo *
  scd4x_info(Scd4xVariant variant) noexcept {
    for (const auto &info : kVariants)
      if (info.variant == variant)
        return &info;
    return nullptr;
  }

  // True when the known variant lists the single shot group. False before
  // any identification.
  [[nodiscard]] constexpr bool single_shot_listed() const noexcept {
    const Scd4xVariantInfo *info = scd4x_info(variant_);
    return info != nullptr && info->capabilities.single_shot;
  }

  [[nodiscard]] std::expected<void, Scd4xError>
  send_single_shot(Scd4xCommand command) noexcept {
    if (!io_ready())
      return std::unexpected(Scd4xError::IoUnset);
    if (!single_shot_listed())
      return std::unexpected(Scd4xError::NotSupported);
    return send(command);
  }

  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  void wait(Scd4xCommand command) noexcept {
    if (command.execution_ms != 0)
      io_.delay_ms(io_.context, command.execution_ms);
  }

  // Writes the command and waits its execution time.
  [[nodiscard]] std::expected<void, Scd4xError>
  send(Scd4xCommand command) noexcept {
    if (!io_ready())
      return std::unexpected(Scd4xError::IoUnset);
    if (!io_.write(io_.context, kAddress, encode_command(command.id)))
      return std::unexpected(Scd4xError::WriteNack);
    wait(command);
    return {};
  }

  // Writes an encoded command with data and waits its execution time.
  [[nodiscard]] std::expected<void, Scd4xError> send_encoded(
      const std::expected<std::array<std::uint8_t, 5>, Scd4xError> &bytes,
      Scd4xCommand command) noexcept {
    if (!io_ready())
      return std::unexpected(Scd4xError::IoUnset);
    if (!bytes)
      return std::unexpected(bytes.error());
    if (!io_.write(io_.context, kAddress, *bytes))
      return std::unexpected(Scd4xError::WriteNack);
    wait(command);
    return {};
  }

  template <std::size_t N>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Scd4xError>
  read_reply() noexcept {
    std::array<std::uint8_t, N * 3> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Scd4xError::ReadNack);
    return decode_words<N>(std::span<const std::uint8_t, N * 3>(bytes));
  }

  // Writes the command, waits its execution time, reads N words.
  template <std::size_t N>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Scd4xError>
  read_words(Scd4xCommand command) noexcept {
    if (const auto sent = send(command); !sent)
      return std::unexpected(sent.error());
    return read_reply<N>();
  }

  Scd4xIo io_;
  // A plain field rather than std::optional, as in Sen6x, so GCC 16 at -O3
  // with ASan raises no -Wmaybe-uninitialized.
  Scd4xVariant variant_ = kNoVariant;
};

// The member's name, "scd40", "scd41" or "scd43". "unknown" for a number
// outside the enum.
[[nodiscard]] constexpr std::string_view
scd4x_variant_name(Scd4xVariant variant) noexcept {
  for (const auto &info : Scd4x::kVariants)
    if (info.variant == variant)
      return info.name;
  return "unknown";
}

// What a member measures. All false for a number outside the enum.
[[nodiscard]] constexpr Scd4xCapabilities
scd4x_capabilities(Scd4xVariant variant) noexcept {
  for (const auto &info : Scd4x::kVariants)
    if (info.variant == variant)
      return info.capabilities;
  return {};
}

} // namespace embedded_sensor_codecs
