#pragma once

// ScioSense ENS160 digital metal oxide multi-gas sensor over I2C, header
// only and bus agnostic. Written from the ENS160 datasheet version 1.3
// (SC-001224-DS-9, 2023-03-29), sections 5 to 16. No ScioSense driver code
// is copied.
//
// The ENS160 computes the UBA air quality index, TVOC and eCO2 on chip
// (datasheet 5), with humidity and temperature compensation from inputs the
// host writes (8.2). Raw resistance values of two sensing elements are in
// the general purpose read registers (7).
//
// Interface (datasheet 14). CSn high selects I2C. MISO/ADDR low at power up
// gives address 0x52, high gives 0x53. Standard, fast and fast mode plus, up
// to 1 MHz. One register address byte, then data with auto increment on
// read and write (14.1.1). Multi-byte registers are little endian (16.1).
// The optional I2C bus features general call, software reset and the I2C
// Device ID read are not supported (14.1.1). The part number is in the
// PART_ID register instead.
//
// DATA_MISR (0x38, 16.2.14) is not used. The sample code in the datasheet
// tests `misr&0x80==0`, which C parses as `misr & (0x80 == 0)`, so the
// intended polynomial step cannot be read from it with certainty.

#include "embedded_sensor_codecs/version.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `read`
// writes `reg` and reads `data.size()` bytes, `write` writes `reg` and then
// `data`. Both return false on any NACK or bus error, and `data` is then
// ignored. The caller owns the I2C controller, the device handle, bus locking
// and speed.
struct Ens160Io {
  void *context = nullptr;
  bool (*read)(void *context, std::uint8_t address, std::uint8_t reg,
               std::span<std::uint8_t> data) = nullptr;
  bool (*write)(void *context, std::uint8_t address, std::uint8_t reg,
                std::span<const std::uint8_t> data) = nullptr;
};

// Family members. The numbers are stored by consumers and never change. 0 is
// reserved for unknown and is never a member.
enum class Ens160Variant : std::uint8_t {
  Ens160 = 1,
};

[[nodiscard]] constexpr std::string_view
ens160_variant_name(Ens160Variant variant) noexcept {
  switch (variant) {
  case Ens160Variant::Ens160:
    return "ens160";
  }
  return "unknown";
}

// Why an ENS160 call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Ens160Error : std::uint8_t {
  IoUnset = 1,     // the callback the call needs is missing, no bus traffic
  ReadFailed = 2,  // a register read failed
  WriteFailed = 3, // a register write failed
  // PART_ID is not 0x0160. Another part answered at the address.
  UnknownPartId = 4,
  BadAddress = 5, // the driver was built with an address not in kAddresses
  OutOfRange = 6, // an argument outside the accepted range, no bus traffic
  // NEWGPR is clear, so the general purpose read registers hold no new
  // answer yet (16.2.7).
  NotReady = 7,
};

[[nodiscard]] constexpr const char *
ens160_error_name(Ens160Error error) noexcept {
  switch (error) {
  case Ens160Error::IoUnset:
    return "io-unset";
  case Ens160Error::ReadFailed:
    return "read-failed";
  case Ens160Error::WriteFailed:
    return "write-failed";
  case Ens160Error::UnknownPartId:
    return "unknown-part-id";
  case Ens160Error::BadAddress:
    return "bad-address";
  case Ens160Error::OutOfRange:
    return "out-of-range";
  case Ens160Error::NotReady:
    return "not-ready";
  }
  return "unknown";
}

// OPMODE values, datasheet table 18.
enum class Ens160Opmode : std::uint8_t {
  DeepSleep = 0x00, // low power standby, limited, responds to an OPMODE write
  Idle = 0x01,      // default after power up, takes COMMAND
  Standard = 0x02,  // gas sensing
  Reset = 0xF0,
};

// DEVICE_STATUS validity flag, datasheet table 10 and table 26.
enum class Ens160Validity : std::uint8_t {
  Normal = 0,
  WarmUp = 1,         // the first 3 minutes after power on
  InitialStartUp = 2, // the first hour of operation in the sensor's life
  InvalidOutput = 3,  // signals out of range, no valid output
};

// DEVICE_STATUS, 0x20, datasheet table 26.
struct Ens160Status {
  std::uint8_t raw = 0;

  static constexpr std::uint8_t kStatas = 0x80; // an OPMODE is running
  static constexpr std::uint8_t kStater = 0x40; // an error was detected
  static constexpr std::uint8_t kValidityMask = 0x0C;
  static constexpr std::uint8_t kNewdat = 0x02; // new DATA_x, cleared on read
  static constexpr std::uint8_t kNewgpr = 0x01; // new GPR_READx, cleared on read

  [[nodiscard]] constexpr bool running() const noexcept {
    return (raw & kStatas) != 0;
  }
  // For example an invalid operating mode. The meaning depends on the
  // operation (16.2.7).
  [[nodiscard]] constexpr bool error() const noexcept {
    return (raw & kStater) != 0;
  }
  [[nodiscard]] constexpr Ens160Validity validity() const noexcept {
    return static_cast<Ens160Validity>((raw & kValidityMask) >> 2);
  }
  [[nodiscard]] constexpr bool new_data() const noexcept {
    return (raw & kNewdat) != 0;
  }
  [[nodiscard]] constexpr bool new_gpr() const noexcept {
    return (raw & kNewgpr) != 0;
  }
};

// Which fields a member fills.
struct Ens160Capabilities {
  bool aqi_uba_index = false;
  bool tvoc_ppb = false;
  bool eco2_ppm = false;
  bool raw_resistance_ohm = false;     // Ens160RawResistance
  bool compensation_readback = false;  // Ens160CompensationUsed
};

[[nodiscard]] constexpr Ens160Capabilities
ens160_capabilities(Ens160Variant variant) noexcept {
  switch (variant) {
  case Ens160Variant::Ens160:
    return {.aqi_uba_index = true,
            .tvoc_ppb = true,
            .eco2_ppm = true,
            .raw_resistance_ohm = true,
            .compensation_readback = true};
  }
  return {};
}

// DEVICE_STATUS to DATA_ECO2 in one read, 0x20 to 0x25, datasheet table 16.
// Every field is empty when the validity flag says invalid output (table
// 10). The AQI is also empty when its 3 bits hold a value outside 1 to 5
// (table 27). Warm-up and initial start-up keep the values. The status says
// which phase it is, and whether to use them is caller policy. DATA_TVOC is
// also DATA_ETOH, the ethanol calibrated value in ppb (16.2.11). Ranges are
// TVOC 0 to 65000 ppb and eCO2 400 to 65000 ppm (table 4).
struct Ens160Values {
  // DEVICE_STATUS, DATA_AQI, DATA_TVOC LSB and MSB, DATA_ECO2 LSB and MSB.
  std::array<std::uint8_t, 6> raw{};
  Ens160Status status;
  std::optional<std::uint8_t> aqi_uba_index; // 1 to 5
  std::optional<std::uint16_t> tvoc_ppb;
  std::optional<std::uint16_t> eco2_ppm;
};

// DATA_T and DATA_RH, 0x30 to 0x33, the temperature and humidity the chip
// uses, from TEMP_IN and RH_IN when the host wrote them (16.2.12, 16.2.13).
struct Ens160CompensationUsed {
  std::array<std::uint8_t, 4> raw{};
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent;
};

// GPR_READ0 to GPR_READ7, 0x48 to 0x4F, in standard mode. R1raw is bytes 0
// and 1, R4raw bytes 6 and 7, little endian (datasheet 7, table 8). The
// humidity compensation does not apply to them (8.2).
struct Ens160RawResistance {
  std::array<std::uint8_t, 8> raw{};
  std::uint16_t r1_raw = 0;
  std::uint16_t r4_raw = 0;
};

// Resistance in ohm from a raw value, R = 2 ^ (raw / 2048) (datasheet 7).
// Not constexpr, std::exp2 is not constexpr in C++23.
[[nodiscard]] inline float ens160_resistance_ohm(std::uint16_t raw) noexcept {
  return std::exp2(static_cast<float>(raw) / 2048.0f);
}

// Firmware version from ENS160_COMMAND_GET_APPVER, datasheet table 21.
struct Ens160Version {
  std::uint8_t major = 0;
  std::uint8_t minor = 0;
  std::uint8_t release = 0;
};

// What identify() found. The ENS160 has no serial number register. Its
// firmware version needs a COMMAND write, so identify() leaves it out, see
// request_firmware_version().
struct Ens160Identity {
  Ens160Variant variant = Ens160Variant::Ens160;
  std::uint16_t part_id = 0;
};

// TEMP_IN then RH_IN, 0x13 to 0x16, in the byte order they are written.
// TEMP_IN is Kelvin * 64 and RH_IN is %RH * 512, both rounded to the nearest
// step (tables 23 and 25). T must be -40 to 85 C and RH 0 to 100 %. The
// temperature bound is the operating ambient temperature of table 2. The
// humidity bound is the whole RH scale, wider than the 5 to 95 % operating
// range, so a dry or saturated reading is still passed on. Both fit the
// 16-bit registers. 25 C gives 0x4A8A and 50 %RH 0x6400, the
// examples of 16.2.5 and 16.2.6.
[[nodiscard]] constexpr std::expected<std::array<std::uint8_t, 4>, Ens160Error>
ens160_compensation(float temperature_c,
                    float relative_humidity_percent) noexcept {
  // Written so that NaN fails both tests.
  if (!(temperature_c >= -40.0f && temperature_c <= 85.0f) ||
      !(relative_humidity_percent >= 0.0f &&
        relative_humidity_percent <= 100.0f))
    return std::unexpected(Ens160Error::OutOfRange);
  const auto t = static_cast<std::uint16_t>(
      (static_cast<double>(temperature_c) + 273.15) * 64.0 + 0.5);
  const auto rh = static_cast<std::uint16_t>(
      static_cast<double>(relative_humidity_percent) * 512.0 + 0.5);
  return std::array<std::uint8_t, 4>{
      static_cast<std::uint8_t>(t & 0xFFu), static_cast<std::uint8_t>(t >> 8),
      static_cast<std::uint8_t>(rh & 0xFFu),
      static_cast<std::uint8_t>(rh >> 8)};
}

class Ens160 {
public:
  // Datasheet 14.1.1. 0x52 with MISO/ADDR low, 0x53 with it high.
  static constexpr std::array<std::uint8_t, 2> kAddresses{0x52, 0x53};
  static constexpr std::uint32_t kMaxI2cHz = 1000000;
  // PART_ID, table 17.
  static constexpr std::uint16_t kPartId = 0x0160;

  // Registers, table 16.
  static constexpr std::uint8_t kRegPartId = 0x00;
  static constexpr std::uint8_t kRegOpmode = 0x10;
  static constexpr std::uint8_t kRegConfig = 0x11;
  static constexpr std::uint8_t kRegCommand = 0x12;
  static constexpr std::uint8_t kRegTempIn = 0x13;
  static constexpr std::uint8_t kRegRhIn = 0x15;
  static constexpr std::uint8_t kRegDeviceStatus = 0x20;
  static constexpr std::uint8_t kRegDataAqi = 0x21;
  static constexpr std::uint8_t kRegDataTvoc = 0x22;
  static constexpr std::uint8_t kRegDataEco2 = 0x24;
  static constexpr std::uint8_t kRegDataT = 0x30;
  static constexpr std::uint8_t kRegDataRh = 0x32;
  static constexpr std::uint8_t kRegDataMisr = 0x38;
  static constexpr std::uint8_t kRegGprWrite = 0x40;
  static constexpr std::uint8_t kRegGprRead = 0x48;

  // COMMAND values, table 20. Actioned in idle mode only (16.2.4).
  static constexpr std::uint8_t kCommandNop = 0x00;
  static constexpr std::uint8_t kCommandGetAppVer = 0x0E;
  static constexpr std::uint8_t kCommandClearGpr = 0xCC;

  // Table 9 and 10.2. Up to 3 minutes of warm-up after every power on or
  // idle period before readings are reasonable.
  static constexpr std::uint32_t kWarmUpS = 180;
  // Table 9 and 10.1. Up to 1 hour of initial start-up after the first
  // power on in the sensor's life. The chip stores that it finished only
  // after 24 h of continuous operation, and repeats it after a power loss
  // before that (table 10, footnote 24).
  static constexpr std::uint32_t kInitialStartUpS = 3600;
  static constexpr std::uint32_t kInitialStartUpStoredS = 24u * 3600u;
  // Table 9. Immediate response, T63, 1 s.
  static constexpr std::uint32_t kResponseT63Ms = 1000;
  // The datasheet gives no time from power up to the first I2C command, no
  // execution time for an OPMODE change or a COMMAND, and no update
  // interval for the DATA registers. Poll new_data() and new_gpr().

  // `address` must be one of kAddresses, or every call returns BadAddress
  // with no bus traffic.
  explicit constexpr Ens160(const Ens160Io &io,
                            std::uint8_t address = kAddresses[0]) noexcept
      : io_(io), address_(address) {}

  // Reads PART_ID only and touches no setting. First one byte at 0x00, the
  // PART_ID LSB. Anything but 0x60 returns UnknownPartId at once, so a part
  // that is not an ENS160 sees only that one-byte read. Only after 0x60 does
  // it read one byte at 0x01, the MSB, and want 0x01. In deep sleep the chip
  // has limited functionality and is documented only to respond to an
  // OPMODE write (16.2.2), so whether PART_ID reads there is not stated.
  //
  // Other devices at 0x52 and 0x53. An ADXL343 or ADXL345 accelerometer at
  // 0x53 answers the first read with its read only DEVID, 0xE5, so its
  // register 0x01 is never read. ADXL345 datasheet Rev. G, table 19, marks
  // 0x01 to 0x1C "Reserved, do not access", which is why PART_ID is not read
  // in one two-byte transaction with auto increment. Serial EEPROMs and
  // FRAMs at 0x50 to 0x57, such as the MB85RC series, take the 0x00 byte as
  // all or part of a memory address and return one memory byte. No data
  // byte follows, so nothing is written, but that was not checked against
  // their datasheets. The LTR390 UV sensor at 0x53, the Wii Nunchuck at 0x52
  // and seesaw boards at 0x50 to 0x53 were not checked.
  [[nodiscard]] std::expected<Ens160Identity, Ens160Error> identify() noexcept {
    std::array<std::uint8_t, 2> bytes{};
    if (const auto ok = read_reg(kRegPartId, std::span{bytes}.first<1>()); !ok)
      return std::unexpected(ok.error());
    if (bytes[0] != static_cast<std::uint8_t>(kPartId & 0xFFu))
      return std::unexpected(Ens160Error::UnknownPartId);
    if (const auto ok = read_reg(kRegPartId + 1, std::span{bytes}.last<1>());
        !ok)
      return std::unexpected(ok.error());
    const std::uint16_t part = decode_part_id(bytes);
    if (part != kPartId)
      return std::unexpected(Ens160Error::UnknownPartId);
    return Ens160Identity{.variant = Ens160Variant::Ens160, .part_id = part};
  }

  // Any current mode ends and the new one starts (16.2.2).
  [[nodiscard]] std::expected<void, Ens160Error>
  set_opmode(Ens160Opmode mode) noexcept {
    return write_reg(kRegOpmode, std::array<std::uint8_t, 1>{
                                     static_cast<std::uint8_t>(mode)});
  }

  [[nodiscard]] std::expected<std::uint8_t, Ens160Error> opmode() noexcept {
    std::array<std::uint8_t, 1> byte{};
    if (const auto ok = read_reg(kRegOpmode, byte); !ok)
      return std::unexpected(ok.error());
    return byte[0];
  }

  // Writes TEMP_IN and RH_IN in one transaction, LSB before MSB as 16.2.5
  // and 16.2.6 require. Build `bytes` with ens160_compensation().
  [[nodiscard]] std::expected<void, Ens160Error>
  write_compensation(const std::array<std::uint8_t, 4> &bytes) noexcept {
    return write_reg(kRegTempIn, bytes);
  }

  [[nodiscard]] std::expected<Ens160Status, Ens160Error> status() noexcept {
    std::array<std::uint8_t, 1> byte{};
    if (const auto ok = read_reg(kRegDeviceStatus, byte); !ok)
      return std::unexpected(ok.error());
    return Ens160Status{.raw = byte[0]};
  }

  // DEVICE_STATUS to DATA_ECO2 in one read. Reading clears NEWDAT.
  [[nodiscard]] std::expected<Ens160Values, Ens160Error> read_values() noexcept {
    std::array<std::uint8_t, 6> bytes{};
    if (const auto ok = read_reg(kRegDeviceStatus, bytes); !ok)
      return std::unexpected(ok.error());
    return decode_values(bytes);
  }

  [[nodiscard]] std::expected<Ens160CompensationUsed, Ens160Error>
  read_compensation_used() noexcept {
    std::array<std::uint8_t, 4> bytes{};
    if (const auto ok = read_reg(kRegDataT, bytes); !ok)
      return std::unexpected(ok.error());
    return decode_compensation_used(bytes);
  }

  // GPR_READ0 to 7 in standard mode. Reading clears NEWGPR.
  [[nodiscard]] std::expected<Ens160RawResistance, Ens160Error>
  read_raw_resistance() noexcept {
    std::array<std::uint8_t, 8> bytes{};
    if (const auto ok = read_reg(kRegGprRead, bytes); !ok)
      return std::unexpected(ok.error());
    return decode_raw_resistance(bytes);
  }

  // Writes ENS160_COMMAND_GET_APPVER. Idle mode only (16.2.4). The answer
  // lands in GPR_READ4 to 6 and NEWGPR is set (16.2.4.1). Then call
  // read_firmware_version().
  [[nodiscard]] std::expected<void, Ens160Error>
  request_firmware_version() noexcept {
    return write_reg(kRegCommand,
                     std::array<std::uint8_t, 1>{kCommandGetAppVer});
  }

  // NotReady while NEWGPR is clear. Otherwise reads GPR_READ4 to 6.
  [[nodiscard]] std::expected<Ens160Version, Ens160Error>
  read_firmware_version() noexcept {
    const auto current = status();
    if (!current)
      return std::unexpected(current.error());
    if (!current->new_gpr())
      return std::unexpected(Ens160Error::NotReady);
    std::array<std::uint8_t, 3> bytes{};
    if (const auto ok = read_reg(kRegGprRead + 4, bytes); !ok)
      return std::unexpected(ok.error());
    return Ens160Version{
        .major = bytes[0], .minor = bytes[1], .release = bytes[2]};
  }

  // Writes ENS160_COMMAND_CLRGPR, idle mode only (16.2.4.2).
  [[nodiscard]] std::expected<void, Ens160Error> clear_gpr() noexcept {
    return write_reg(kRegCommand,
                     std::array<std::uint8_t, 1>{kCommandClearGpr});
  }

  // PART_ID, little endian (16.1, table 17).
  [[nodiscard]] static constexpr std::uint16_t
  decode_part_id(std::span<const std::uint8_t, 2> bytes) noexcept {
    return static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8));
  }

  [[nodiscard]] static constexpr Ens160Values
  decode_values(std::span<const std::uint8_t, 6> bytes) noexcept {
    Ens160Values values{};
    std::copy(bytes.begin(), bytes.end(), values.raw.begin());
    values.status = Ens160Status{.raw = bytes[0]};
    if (values.status.validity() == Ens160Validity::InvalidOutput)
      return values;
    const std::uint8_t aqi = bytes[1] & 0x07u;
    if (aqi >= 1 && aqi <= 5)
      values.aqi_uba_index = aqi;
    values.tvoc_ppb = static_cast<std::uint16_t>(bytes[2] | (bytes[3] << 8));
    values.eco2_ppm = static_cast<std::uint16_t>(bytes[4] | (bytes[5] << 8));
    return values;
  }

  // DATA_T / 64 - 273.15 in C and DATA_RH / 512 in %RH (16.2.12, 16.2.13).
  [[nodiscard]] static constexpr Ens160CompensationUsed
  decode_compensation_used(std::span<const std::uint8_t, 4> bytes) noexcept {
    const auto t = static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8));
    const auto rh = static_cast<std::uint16_t>(bytes[2] | (bytes[3] << 8));
    return Ens160CompensationUsed{
        .raw = {bytes[0], bytes[1], bytes[2], bytes[3]},
        .temperature_c = static_cast<float>(static_cast<double>(t) / 64.0 -
                                            273.15),
        .relative_humidity_percent =
            static_cast<float>(static_cast<double>(rh) / 512.0)};
  }

  [[nodiscard]] static constexpr Ens160RawResistance
  decode_raw_resistance(std::span<const std::uint8_t, 8> bytes) noexcept {
    Ens160RawResistance result{};
    std::copy(bytes.begin(), bytes.end(), result.raw.begin());
    result.r1_raw = static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8));
    result.r4_raw = static_cast<std::uint16_t>(bytes[6] | (bytes[7] << 8));
    return result;
  }

private:
  [[nodiscard]] constexpr bool address_valid() const noexcept {
    return address_ == kAddresses[0] || address_ == kAddresses[1];
  }

  [[nodiscard]] std::expected<void, Ens160Error>
  read_reg(std::uint8_t reg, std::span<std::uint8_t> data) noexcept {
    if (!address_valid())
      return std::unexpected(Ens160Error::BadAddress);
    if (io_.read == nullptr)
      return std::unexpected(Ens160Error::IoUnset);
    if (!io_.read(io_.context, address_, reg, data))
      return std::unexpected(Ens160Error::ReadFailed);
    return {};
  }

  [[nodiscard]] std::expected<void, Ens160Error>
  write_reg(std::uint8_t reg, std::span<const std::uint8_t> data) noexcept {
    if (!address_valid())
      return std::unexpected(Ens160Error::BadAddress);
    if (io_.write == nullptr)
      return std::unexpected(Ens160Error::IoUnset);
    if (!io_.write(io_.context, address_, reg, data))
      return std::unexpected(Ens160Error::WriteFailed);
    return {};
  }

  Ens160Io io_;
  std::uint8_t address_;
};

} // namespace embedded_sensor_codecs
