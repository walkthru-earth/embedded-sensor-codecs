#pragma once

// Sensirion SPS30 particulate matter sensor over I2C, header only and bus
// agnostic. Written from the SPS30 datasheet, version 2.0 (June 2023),
// sections 4 and 6 and tables 1 and 2. No Sensirion driver code is copied.
//
// Interface (datasheet 6). Address 0x69, standard mode up to 100 kbit/s, no
// clock stretching. The SEL pin must be pulled to GND before or when the
// sensor powers up, or it starts in UART mode. That wiring is the caller's.
//
// Framing (datasheet 6.1 and 6.2). A command is a 16-bit pointer sent MSB
// first with no CRC. Every data word is two bytes, MSB first, followed by a
// CRC-8 (sensirion_crc.h). The controller writes the pointer, waits the
// execution time of table 8, then reads N words of 3 bytes. Table 8 gives no
// execution time for the read commands apart from 0x8004, and 6.1 says their
// data is ready as soon as the pointer is set, so this driver waits 0 ms
// there. Read Auto Cleaning Interval waits the 5 ms table 8 gives for
// firmware 1.0.
//
// Only the IEEE754 float output format (0x03, datasheet 4.3) is started and
// decoded. The unsigned 16-bit format needs firmware 2.0 and has another
// layout, so it would get its own decode, never a shared one.
//
// Firmware gating (table 8, column "min. required Firmware"). Sleep, Wake-up
// and Clear Device Status Register need firmware 2.0, Read Device Status
// Register needs 2.2. The datasheet does not say what older firmware does
// with them. Once version() or identify() has read the firmware version, the
// driver keeps it and returns Sps30Error::NotSupported with no bus traffic
// for a command below its version. Without a stored version these four calls
// are not gated, as in 1.1.0, the way Sen6x leaves its 1.1.0 calls ungated
// before identify(). Every identify() first forgets the stored version, so a
// failed identify() leaves them ungated again.

#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <bit>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `write`
// sends `data` after the address header and `read` fills all of `data`. Both
// return false on any NACK or bus error, and `read` also returns false when
// it got fewer bytes than asked. `delay_ms` blocks the calling task.
struct Sps30Io {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

// Why an SPS30 call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Sps30Error : std::uint8_t {
  IoUnset = 1,   // a callback is missing, no bus traffic at all
  WriteNack = 2, // the pointer write failed, sensor busy, asleep or absent
  ReadNack = 3,  // the response read failed or came back short
  Crc = 4,       // a received word failed its CRC-8
  BadText = 5,   // a string reply holds a byte outside printable ASCII
  // The product type read cleanly but is not "00080000". identify() never
  // guesses.
  UnknownProduct = 6,
  // The stored firmware version is below the one table 8 gives for this
  // command. Nothing was sent.
  NotSupported = 7,
};

[[nodiscard]] constexpr const char *
sps30_error_name(Sps30Error error) noexcept {
  switch (error) {
  case Sps30Error::IoUnset:
    return "io-unset";
  case Sps30Error::WriteNack:
    return "write-nack";
  case Sps30Error::ReadNack:
    return "read-nack";
  case Sps30Error::Crc:
    return "crc";
  case Sps30Error::BadText:
    return "bad-text";
  case Sps30Error::UnknownProduct:
    return "unknown-product";
  case Sps30Error::NotSupported:
    return "not-supported";
  }
  return "unknown";
}

// The SPS30 has one member. The number is stored by consumers and never
// changes. 0 is never used, the firmware keeps it for unknown.
enum class Sps30Variant : std::uint8_t {
  Sps30 = 1,
};

[[nodiscard]] constexpr std::string_view
sps30_variant_name(Sps30Variant variant) noexcept {
  switch (variant) {
  case Sps30Variant::Sps30:
    return "SPS30";
  }
  return "unknown";
}

// Which quantities the variant fills, datasheet 4.3. Every field of
// Sps30Values in the float format.
struct Sps30Capabilities {
  bool pm_mass = false;   // PM1, PM2.5, PM4, PM10 in ug/m3
  bool pm_number = false; // PM0.5 to PM10 in #/cm3
  bool typical_particle_size = false;

  constexpr bool operator==(const Sps30Capabilities &) const = default;
};

[[nodiscard]] constexpr Sps30Capabilities
sps30_capabilities(Sps30Variant variant) noexcept {
  switch (variant) {
  case Sps30Variant::Sps30:
    return {.pm_mass = true, .pm_number = true, .typical_particle_size = true};
  }
  return {};
}

// Firmware version, 0xD100, datasheet 6.3.10. Compares major first, then
// minor.
struct Sps30Version {
  std::uint8_t major = 0;
  std::uint8_t minor = 0;

  constexpr auto operator<=>(const Sps30Version &) const = default;
};

// One pointer address, its execution time from datasheet table 8 in
// milliseconds, 0 where the table gives none, and the firmware table 8
// requires. {0, 0} means no gate, for the rows table 8 marks V1.0, the first
// firmware, and for Read Product Type, where it gives none.
struct Sps30Command {
  std::uint16_t id = 0;
  std::uint16_t execution_ms = 0;
  Sps30Version min_firmware{};
};

// Measured values in the float format, 0x0300, datasheet 4.3. Each quantity
// is empty when its float is not finite (NaN or an infinity). The datasheet
// defines no such value, so an empty field means a corrupt or unexpected
// word, never a reading. The raw big-endian bit patterns are kept for
// diagnostics, in datasheet order.
struct Sps30Values {
  std::array<std::uint32_t, 10> raw{};
  std::optional<float> pm1_ug_m3;     // mass concentration PM1.0
  std::optional<float> pm25_ug_m3;    // mass concentration PM2.5
  std::optional<float> pm4_ug_m3;     // mass concentration PM4.0
  std::optional<float> pm10_ug_m3;    // mass concentration PM10
  std::optional<float> pm0p5_per_cm3; // number concentration PM0.5
  std::optional<float> pm1_per_cm3;   // number concentration PM1.0
  std::optional<float> pm2p5_per_cm3; // number concentration PM2.5
  std::optional<float> pm4_per_cm3;   // number concentration PM4.0
  std::optional<float> pm10_per_cm3;  // number concentration PM10
  std::optional<float> typical_particle_size_um;
};

// Device status register, datasheet 4.4. Every other bit is reserved, can
// read 0 or 1 and must be ignored, so the accessors test only these three.
struct Sps30Status {
  std::uint32_t raw = 0;

  // Fan speed out of range twice in a row. Not checked in the first 3 s
  // after a start or during fan cleaning. Clears itself once the speed is
  // back.
  static constexpr std::uint32_t kFanSpeedWarning = 1u << 21;
  // Laser current out of range twice in a row. Clears itself once the
  // current is back within limits.
  static constexpr std::uint32_t kLaserError = 1u << 5;
  // Fan switched on but 0 RPM twice in a row. Never clears itself.
  static constexpr std::uint32_t kFanError = 1u << 4;
  static constexpr std::uint32_t kErrors = kLaserError | kFanError;
  static constexpr std::uint32_t kDefined = kFanSpeedWarning | kErrors;

  [[nodiscard]] constexpr bool fan_speed_warning() const noexcept {
    return (raw & kFanSpeedWarning) != 0;
  }
  [[nodiscard]] constexpr bool laser_error() const noexcept {
    return (raw & kLaserError) != 0;
  }
  [[nodiscard]] constexpr bool fan_error() const noexcept {
    return (raw & kFanError) != 0;
  }
  // True when the laser or the fan error bit is set.
  [[nodiscard]] constexpr bool error() const noexcept {
    return (raw & kErrors) != 0;
  }
};

// A string reply (product type or serial number), up to 32 printable ASCII
// characters. `chars` is always NUL terminated.
struct Sps30Text {
  std::array<char, 33> chars{};
  std::size_t size = 0;
  [[nodiscard]] constexpr std::string_view view() const noexcept {
    return {chars.data(), size};
  }
  [[nodiscard]] constexpr const char *c_str() const noexcept {
    return chars.data();
  }
};

// What identify() learns.
struct Sps30Identity {
  Sps30Variant variant = Sps30Variant::Sps30;
  Sps30Text serial;
  Sps30Version version;
};

class Sps30 {
public:
  // Datasheet 6.
  static constexpr std::uint8_t kAddress = 0x69;
  static constexpr std::array<std::uint8_t, 1> kAddresses{kAddress};
  static constexpr std::array<Sps30Variant, 1> kVariants{Sps30Variant::Sps30};
  static constexpr std::uint32_t kMaxI2cHz = 100000;

  // Datasheet 4.1, 5.3.3 and 6.3.4. A new reading every second while
  // measuring.
  static constexpr std::uint32_t kMeasurementIntervalMs = 1000;
  // Table 2. Supply current may reach 80 mA in the first 200 ms of
  // measurement mode while the fan starts.
  static constexpr std::uint32_t kFanStartMs = 200;
  // Datasheet 4.4 bit 21. The fan speed is not checked in the first 3 s
  // after a start.
  static constexpr std::uint32_t kFanSpeedCheckDelayMs = 3000;
  // Datasheet 4.2. Fan cleaning runs the fan at full speed for 10 s, and the
  // values are not updated while it runs.
  static constexpr std::uint32_t kFanCleaningMs = 10000;
  // Datasheet 4.2. Default auto cleaning interval, 168 h, tolerance 3%. 0
  // turns auto cleaning off. The value is kept in non-volatile memory, but
  // the time counter restarts at 0 on every power up.
  static constexpr std::uint32_t kDefaultAutoCleaningIntervalS = 604800;
  // Datasheet 6.3.6. The wake-up command must follow the wake pulse within
  // 100 ms, or the sensor goes back to sleep.
  static constexpr std::uint32_t kWakeWindowMs = 100;
  // Table 1, typical start-up time after a start until the number
  // concentration is stable, by concentration range.
  static constexpr std::uint32_t kStartupHighS = 8;    // 200 to 3000 #/cm3
  static constexpr std::uint32_t kStartupMediumS = 16; // 100 to 200 #/cm3
  static constexpr std::uint32_t kStartupLowS = 30;    // 50 to 100 #/cm3
  // The datasheet gives no time from power up to the first I2C command.

  // Measurement output format byte of Start Measurement, datasheet 6.3.1.
  static constexpr std::uint8_t kOutputFormatFloat = 0x03;
  // Product type string, datasheet 6.3.9.
  static constexpr std::string_view kProductType = "00080000";

  // Datasheet table 8, with its minimum firmware where that is above V1.0.
  static constexpr Sps30Command kStartMeasurement{0x0010, 20, {}};
  static constexpr Sps30Command kStopMeasurement{0x0104, 20, {}};
  static constexpr Sps30Command kReadDataReady{0x0202, 0, {}};
  static constexpr Sps30Command kReadMeasuredValues{0x0300, 0, {}};
  static constexpr Sps30Command kSleep{0x1001, 5, {2, 0}};
  static constexpr Sps30Command kWakeUp{0x1103, 5, {2, 0}};
  static constexpr Sps30Command kStartFanCleaning{0x5607, 5, {}};
  // Firmware 1.0 needs up to 5 ms before the read, firmware 2.2 none.
  static constexpr Sps30Command kReadAutoCleaningInterval{0x8004, 5, {}};
  static constexpr Sps30Command kWriteAutoCleaningInterval{0x8004, 20, {}};
  static constexpr Sps30Command kReadProductType{0xD002, 0, {}};
  static constexpr Sps30Command kReadSerialNumber{0xD033, 0, {}};
  static constexpr Sps30Command kReadVersion{0xD100, 0, {}};
  static constexpr Sps30Command kReadDeviceStatus{0xD206, 0, {2, 2}};
  static constexpr Sps30Command kClearDeviceStatus{0xD210, 5, {2, 0}};
  static constexpr Sps30Command kDeviceReset{0xD304, 100, {}};

  explicit constexpr Sps30(const Sps30Io &io) noexcept : io_(io) {}

  // Reads only, three transactions, no configuration touched. Product type
  // (0xD002) must be "00080000", the identifier datasheet 6.3.9 recommends.
  // Then the serial number (0xD033) and the firmware version (0xD100). Any
  // other clean product type is UnknownProduct, and nothing more is read.
  // It first forgets the stored firmware version, and on success it stores
  // the one it read, which then gates the commands table 8 ties to a
  // firmware (see the top of this file).
  //
  // Sleep turns the SPS30 I2C interface off, datasheet 6.3.5, so a sleeping
  // SPS30 fails identify(), most likely with WriteNack. identify() does not
  // wake it, call wake_up() first if your firmware put it to sleep.
  //
  // The SEN5x shares address 0x69. 0xD002 is not in the SEN5x datasheet
  // table 12, and neither datasheet says how a sensor reacts to a command
  // id it does not know. A SEN5x may NACK it or answer with other data,
  // never "00080000" as far as its datasheet tells. 0xD033 and 0xD100 exist
  // on both. A register device at 0x69, such as a BMI270 with SDO high
  // (BMI270 datasheet revision 1.6, 6.5), takes the first command byte as a
  // register address and the next byte as data to write there (6.5.1). Its
  // register map ends at 0x7E and marks 0x50 and 0x51 reserved (5.2). It
  // does not say whether bit 7 of an I2C register address is ignored, nor
  // what a write to 0xD0, 0xD1 or those reserved registers does.
  // sensirion_0x69.h lists what the datasheet says and does not say. Run
  // identify() only on a bus where nothing but an SPS30 or a SEN5x sits at
  // 0x69.
  [[nodiscard]] std::expected<Sps30Identity, Sps30Error> identify() noexcept {
    firmware_known_ = false;
    firmware_ = {};
    const auto type = product_type();
    if (!type)
      return std::unexpected(type.error());
    if (type->view() != kProductType)
      return std::unexpected(Sps30Error::UnknownProduct);
    const auto serial = serial_number();
    if (!serial)
      return std::unexpected(serial.error());
    const auto firmware = version();
    if (!firmware)
      return std::unexpected(firmware.error());
    return Sps30Identity{.variant = Sps30Variant::Sps30,
                         .serial = *serial,
                         .version = *firmware};
  }

  // Idle mode only, firmware 1.0. Starts measurement with the float output
  // format. The first reading follows about kMeasurementIntervalMs later.
  [[nodiscard]] std::expected<void, Sps30Error> start_measurement() noexcept {
    return send_words(kStartMeasurement,
                      std::array<std::uint16_t, 1>{
                          static_cast<std::uint16_t>(kOutputFormatFloat << 8)});
  }

  // Measurement mode only, firmware 1.0. Back to idle mode.
  [[nodiscard]] std::expected<void, Sps30Error> stop_measurement() noexcept {
    return send(kStopMeasurement);
  }

  // Firmware 1.0. True when new measured values are ready, datasheet 6.3.3.
  // Reading the values clears the flag.
  [[nodiscard]] std::expected<bool, Sps30Error> data_ready() noexcept {
    const auto words = read_words<1>(kReadDataReady);
    if (!words)
      return std::unexpected(words.error());
    return ((*words)[0] & 0x00FFu) != 0;
  }

  // Firmware 1.0. The latest measured values, whether or not the data ready
  // flag is set, datasheet 6.3.4.
  [[nodiscard]] std::expected<Sps30Values, Sps30Error>
  read_measured_values() noexcept {
    const auto words = read_words<20>(kReadMeasuredValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_measured_values(*words);
  }

  // Idle mode only, firmware 2.0. The I2C interface turns off until
  // wake_up(), datasheet 6.3.5. NotSupported below a stored 2.0.
  [[nodiscard]] std::expected<void, Sps30Error> sleep() noexcept {
    return send(kSleep);
  }

  // Firmware 2.0. Sleep mode to idle mode, datasheet 6.3.6. One callback
  // call is one whole transaction, so the driver cannot send the bare start
  // and stop condition that makes the wake pulse. It uses the other sequence
  // the datasheet allows, the wake-up command twice in succession. The
  // sensor ignores the first one apart from turning its interface on, and
  // its interface is off then, so the first write may NACK and its result is
  // ignored on purpose. If the sensor was already awake, the first write is
  // a real command. The datasheet does not say whether the sensor ACKs while
  // it executes one, so the driver waits the 5 ms execution time before the
  // second write. That stays well inside kWakeWindowMs. The second write
  // must be acknowledged. Your write callback must return within that window.
  // NotSupported below a stored 2.0, before either write.
  [[nodiscard]] std::expected<void, Sps30Error> wake_up() noexcept {
    if (const auto ok = check(kWakeUp); !ok)
      return ok;
    const auto bytes = encode_pointer(kWakeUp.id);
    static_cast<void>(io_.write(io_.context, kAddress, bytes));
    wait(kWakeUp);
    return send(kWakeUp);
  }

  // Measurement mode only, firmware 1.0. The fan runs at full speed for
  // kFanCleaningMs, datasheet 4.2.
  [[nodiscard]] std::expected<void, Sps30Error> start_fan_cleaning() noexcept {
    return send(kStartFanCleaning);
  }

  // Firmware 1.0. Auto cleaning interval in seconds, datasheet 6.3.8.
  [[nodiscard]] std::expected<std::uint32_t, Sps30Error>
  read_auto_cleaning_interval() noexcept {
    const auto words = read_words<2>(kReadAutoCleaningInterval);
    if (!words)
      return std::unexpected(words.error());
    return join(*words);
  }

  // Firmware 1.0. Seconds between automatic fan cleanings, 0 turns it off.
  // Stored in non-volatile memory, datasheet 4.2. Below firmware 2.2 a read
  // still returns the old value until the next start or reset, datasheet
  // 6.3.8.
  [[nodiscard]] std::expected<void, Sps30Error>
  write_auto_cleaning_interval(std::uint32_t seconds) noexcept {
    return send_words(kWriteAutoCleaningInterval,
                      std::array<std::uint16_t, 2>{
                          static_cast<std::uint16_t>(seconds >> 16),
                          static_cast<std::uint16_t>(seconds & 0xFFFFu)});
  }

  // The 8 characters "00080000" with no NUL, datasheet 6.3.9 and table 8.
  [[nodiscard]] std::expected<Sps30Text, Sps30Error> product_type() noexcept {
    const auto words = read_words<4>(kReadProductType);
    if (!words)
      return std::unexpected(words.error());
    return decode_text(*words);
  }

  // Firmware 1.0. Up to 32 characters in 16 words, datasheet 6.3.9.
  [[nodiscard]] std::expected<Sps30Text, Sps30Error> serial_number() noexcept {
    const auto words = read_words<16>(kReadSerialNumber);
    if (!words)
      return std::unexpected(words.error());
    return decode_text(*words);
  }

  // Firmware 1.0, datasheet 6.3.10. Also stores the version for the
  // firmware gates.
  [[nodiscard]] std::expected<Sps30Version, Sps30Error> version() noexcept {
    const auto words = read_words<1>(kReadVersion);
    if (!words)
      return std::unexpected(words.error());
    const auto word = (*words)[0];
    const Sps30Version read{.major = static_cast<std::uint8_t>(word >> 8),
                            .minor = static_cast<std::uint8_t>(word)};
    firmware_ = read;
    firmware_known_ = true;
    return read;
  }

  // The version the last successful version() read, since the last
  // identify(). Empty when none did.
  [[nodiscard]] constexpr std::optional<Sps30Version>
  firmware() const noexcept {
    if (!firmware_known_)
      return std::nullopt;
    return firmware_;
  }

  // True when the driver would send `command`. False only when a stored
  // firmware version is below the one table 8 gives for it.
  [[nodiscard]] constexpr bool supports(Sps30Command command) const noexcept {
    return !firmware_known_ || firmware_ >= command.min_firmware;
  }

  // Firmware 2.2, datasheet 6.3.11. NotSupported below a stored 2.2.
  [[nodiscard]] std::expected<Sps30Status, Sps30Error>
  read_device_status() noexcept {
    const auto words = read_words<2>(kReadDeviceStatus);
    if (!words)
      return std::unexpected(words.error());
    return Sps30Status{.raw = join(*words)};
  }

  // Firmware 2.0, datasheet 6.3.12. NotSupported below a stored 2.0.
  [[nodiscard]] std::expected<void, Sps30Error> clear_device_status() noexcept {
    return send(kClearDeviceStatus);
  }

  // Firmware 1.0. Same state as after a power reset, datasheet 6.3.13. From
  // sleep mode, call wake_up() first.
  [[nodiscard]] std::expected<void, Sps30Error> device_reset() noexcept {
    return send(kDeviceReset);
  }

  // The two pointer bytes, MSB first, datasheet 6.1.
  [[nodiscard]] static constexpr std::array<std::uint8_t, 2>
  encode_pointer(std::uint16_t command) noexcept {
    return {static_cast<std::uint8_t>(command >> 8),
            static_cast<std::uint8_t>(command & 0xFFu)};
  }

  // The bytes of a write with data, the pointer then each word MSB first
  // with its CRC, datasheet 6.1.
  template <std::size_t N>
  [[nodiscard]] static constexpr std::array<std::uint8_t, 2 + N * 3>
  encode_write(std::uint16_t command,
               const std::array<std::uint16_t, N> &words) noexcept {
    std::array<std::uint8_t, 2 + N * 3> bytes{};
    const auto pointer = encode_pointer(command);
    bytes[0] = pointer[0];
    bytes[1] = pointer[1];
    for (std::size_t i = 0; i < N; ++i) {
      const std::array<std::uint8_t, 2> word{
          static_cast<std::uint8_t>(words[i] >> 8),
          static_cast<std::uint8_t>(words[i] & 0xFFu)};
      bytes[2 + i * 3] = word[0];
      bytes[3 + i * 3] = word[1];
      bytes[4 + i * 3] = sensirion_crc8(word);
    }
    return bytes;
  }

  // One received word, its MSB, LSB and CRC.
  [[nodiscard]] static constexpr std::expected<std::uint16_t, Sps30Error>
  decode_word(std::span<const std::uint8_t, 3> bytes) noexcept {
    const std::array<std::uint8_t, 2> data{bytes[0], bytes[1]};
    if (sensirion_crc8(data) != bytes[2])
      return std::unexpected(Sps30Error::Crc);
    return static_cast<std::uint16_t>((bytes[0] << 8) | bytes[1]);
  }

  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Sps30Error>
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

  // Ten big-endian IEEE754 floats in 20 words, datasheet 4.3. Two words
  // make one float, the first word holds the most significant half.
  [[nodiscard]] static constexpr Sps30Values
  decode_measured_values(const std::array<std::uint16_t, 20> &words) noexcept {
    Sps30Values values{};
    for (std::size_t i = 0; i < values.raw.size(); ++i)
      values.raw[i] =
          join(std::array<std::uint16_t, 2>{words[i * 2], words[i * 2 + 1]});
    values.pm1_ug_m3 = finite(values.raw[0]);
    values.pm25_ug_m3 = finite(values.raw[1]);
    values.pm4_ug_m3 = finite(values.raw[2]);
    values.pm10_ug_m3 = finite(values.raw[3]);
    values.pm0p5_per_cm3 = finite(values.raw[4]);
    values.pm1_per_cm3 = finite(values.raw[5]);
    values.pm2p5_per_cm3 = finite(values.raw[6]);
    values.pm4_per_cm3 = finite(values.raw[7]);
    values.pm10_per_cm3 = finite(values.raw[8]);
    values.typical_particle_size_um = finite(values.raw[9]);
    return values;
  }

  // Two characters per word, MSB first. The string ends at the first NUL or
  // after the last word.
  template <std::size_t N>
    requires(N * 2 <= 32)
  [[nodiscard]] static constexpr std::expected<Sps30Text, Sps30Error>
  decode_text(const std::array<std::uint16_t, N> &words) noexcept {
    Sps30Text text;
    for (const std::uint16_t word : words) {
      for (const std::uint8_t byte : {static_cast<std::uint8_t>(word >> 8),
                                      static_cast<std::uint8_t>(word)}) {
        if (byte == 0)
          return text;
        if (byte < 0x20 || byte > 0x7E)
          return std::unexpected(Sps30Error::BadText);
        text.chars[text.size++] = static_cast<char>(byte);
      }
    }
    return text;
  }

private:
  static_assert(std::numeric_limits<float>::is_iec559,
                "the SPS30 float format is IEEE754 binary32");

  // A big-endian 32-bit value from two words, most significant word first.
  [[nodiscard]] static constexpr std::uint32_t
  join(const std::array<std::uint16_t, 2> &words) noexcept {
    return (static_cast<std::uint32_t>(words[0]) << 16) | words[1];
  }

  // Empty for NaN and the infinities, whose exponent bits are all ones.
  [[nodiscard]] static constexpr std::optional<float>
  finite(std::uint32_t bits) noexcept {
    if (((bits >> 23) & 0xFFu) == 0xFFu)
      return std::nullopt;
    return std::bit_cast<float>(bits);
  }

  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  void wait(Sps30Command command) noexcept {
    if (command.execution_ms != 0)
      io_.delay_ms(io_.context, command.execution_ms);
  }

  // Nothing reaches the bus for a command the stored firmware is too old for.
  [[nodiscard]] std::expected<void, Sps30Error>
  check(Sps30Command command) const noexcept {
    if (!io_ready())
      return std::unexpected(Sps30Error::IoUnset);
    if (!supports(command))
      return std::unexpected(Sps30Error::NotSupported);
    return {};
  }

  // Writes the pointer and waits its execution time.
  [[nodiscard]] std::expected<void, Sps30Error>
  send(Sps30Command command) noexcept {
    if (const auto ok = check(command); !ok)
      return ok;
    if (!io_.write(io_.context, kAddress, encode_pointer(command.id)))
      return std::unexpected(Sps30Error::WriteNack);
    wait(command);
    return {};
  }

  // Writes the pointer with N data words and waits its execution time.
  template <std::size_t N>
  [[nodiscard]] std::expected<void, Sps30Error>
  send_words(Sps30Command command,
             const std::array<std::uint16_t, N> &words) noexcept {
    if (const auto ok = check(command); !ok)
      return ok;
    if (!io_.write(io_.context, kAddress, encode_write(command.id, words)))
      return std::unexpected(Sps30Error::WriteNack);
    wait(command);
    return {};
  }

  // Writes the pointer, waits its execution time, reads N words.
  template <std::size_t N>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Sps30Error>
  read_words(Sps30Command command) noexcept {
    if (const auto sent = send(command); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, N * 3> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Sps30Error::ReadNack);
    return decode_words<N>(std::span<const std::uint8_t, N * 3>(bytes));
  }

  Sps30Io io_;
  // The stored firmware version. Plain value-initialized fields, as in
  // Sen6x.
  bool firmware_known_ = false;
  Sps30Version firmware_{};
};

} // namespace embedded_sensor_codecs
