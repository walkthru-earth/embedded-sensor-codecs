#pragma once

// Tells apart the temperature and humidity sensors that share an I2C
// address, using only documented reads and the fewest transactions. Each
// helper returns the family with its identity, or an error when nothing
// answers or the answer fits no family. It never names a member the part
// cannot name itself.
//
//   0x44, 0x45  SHT3x (both) or SHT4x (A and B parts)
//   0x46        SHT4x (C parts), the only climate family there
//   0x40        SHT2x, HTU21D, Si7013, Si7020, Si7021 or HDC1080
//   0x38        AHT10, AHT20, AHT21. No helper, aht2x.h says why.
//
// Every helper sends commands on the bus, and any other device at that
// address receives them too. Run a helper only when the board says nothing
// else sits at that address. The library cannot know, so the board keeps
// its own list of reserved addresses and skips them. Examples of other parts
// at these addresses are a TI INA219 power monitor at any of 0x40 to 0x4F
// (SBOS448G table 1), the ES7210 audio codec at 0x40 on one board, and a
// Bosch BMP581 or BMP585 pressure sensor at 0x46 (bmp5xx.h).
// What each transaction does to the documented neighbours is written at each
// helper.
//
// A family that cannot be identified, such as AHT10, AHT20 and AHT21, has no
// helper. The board must declare it explicitly with its variant.

#include "embedded_sensor_codecs/climate_common.h"
#include "embedded_sensor_codecs/hdc1080.h"
#include "embedded_sensor_codecs/sht2x.h"
#include "embedded_sensor_codecs/sht3x.h"
#include "embedded_sensor_codecs/sht4x.h"
#include "embedded_sensor_codecs/version.h"

#include <cstdint>
#include <expected>
#include <optional>
#include <string_view>

namespace embedded_sensor_codecs {

// Released values never change. 0 is never used.
enum class ClimateFamily : std::uint8_t {
  Sht3x = 1,
  Sht4x = 2,
  Sht2x = 3, // SHT2x, HTU21D or Si70xx, Sht2xIdentity::variant says which
  Hdc1080 = 4,
};

[[nodiscard]] constexpr std::string_view
climate_family_name(ClimateFamily family) noexcept {
  switch (family) {
  case ClimateFamily::Sht3x:
    return "SHT3x";
  case ClimateFamily::Sht4x:
    return "SHT4x";
  case ClimateFamily::Sht2x:
    return "SHT2x";
  case ClimateFamily::Hdc1080:
    return "HDC1080";
  }
  return "unknown";
}

enum class [[nodiscard]] ClimateIdentifyError : std::uint8_t {
  IoUnset = 1,      // a callback is missing, no bus traffic at all
  NoDevice = 2,     // every first write was NACKed
  Unrecognized = 3, // something answered, but fits no family here
};

[[nodiscard]] constexpr const char *
climate_identify_error_name(ClimateIdentifyError error) noexcept {
  switch (error) {
  case ClimateIdentifyError::IoUnset:
    return "io-unset";
  case ClimateIdentifyError::NoDevice:
    return "no-device";
  case ClimateIdentifyError::Unrecognized:
    return "unrecognized";
  }
  return "unknown";
}

// Exactly one optional is set, the one `family` names.
struct ClimateIdentity {
  ClimateFamily family = ClimateFamily::Sht3x;
  std::uint8_t address = 0;
  std::optional<Sht3xIdentity> sht3x;
  std::optional<Sht4xIdentity> sht4x;
  std::optional<Sht2xIdentity> sht2x;
  std::optional<Hdc1080Identity> hdc1080;
};

namespace climate_identify_detail {

// Every member named, so no compiler warns about a missing initializer.
[[nodiscard]] constexpr ClimateIdentity found(ClimateFamily family,
                                              std::uint8_t address) noexcept {
  return {.family = family,
          .address = address,
          .sht3x = std::nullopt,
          .sht4x = std::nullopt,
          .sht2x = std::nullopt,
          .hdc1080 = std::nullopt};
}

[[nodiscard]] inline std::expected<ClimateIdentity, ClimateIdentifyError>
sht_pair(const ClimateIo &io, std::uint8_t address) noexcept {
  if (!climate_io_ready(io))
    return std::unexpected(ClimateIdentifyError::IoUnset);
  const auto sht3x = Sht3x::identify(io, address);
  if (sht3x) {
    auto identity =
        climate_identify_detail::found(ClimateFamily::Sht3x, address);
    identity.sht3x = *sht3x;
    return identity;
  }
  const auto sht4x = Sht4x::identify(io, address);
  if (sht4x) {
    auto identity =
        climate_identify_detail::found(ClimateFamily::Sht4x, address);
    identity.sht4x = *sht4x;
    return identity;
  }
  if (sht3x.error() == Sht3xError::WriteNack &&
      sht4x.error() == Sht4xError::WriteNack)
    return std::unexpected(ClimateIdentifyError::NoDevice);
  return std::unexpected(ClimateIdentifyError::Unrecognized);
}

} // namespace climate_identify_detail

// SHT3x or SHT4x at 0x44 or 0x45.
//   1. Sht3x::identify. Write 0x36 0x82 (SHT3x serial number without clock
//      stretching, SHT3x eID application note table 1), read 6, twice.
//   2. Only if step 1 failed, Sht4x::identify. Write 0x89 (SHT4x serial
//      number, SHT4x datasheet 7.3 table 8), read 6, twice.
// Either order sends one family bytes it does not list. 0x36 is not in the
// SHT4x command table, and 0x89 alone is not a complete SHT3x command,
// since every SHT3x command in its datasheet and eID note has 16 bits and
// none starts with 0x89. The SHT3x goes first because it holds more state
// (periodic mode and heater, datasheet 4.5 and 4.10), so it gets 0x89 only
// after its own read has failed. Neither datasheet says how the part
// reacts to the other's bytes. Both commands
// only read, so the worst outcome is a failed read, which the CRC and the
// second read catch. An SHT3x in periodic mode refuses step 1 and the
// helper reports Unrecognized. Send Sht3x::kBreak first if the board may
// have left it measuring. Run it only when the board says the address is
// free of other devices. An INA219 at these addresses takes 0x36 or 0x89
// as a pointer to no register and receives no full register write (SBOS448G
// 8.5.6). A part present on the bus costs 4 to 8 transactions, an empty
// address 2.
[[nodiscard]] inline std::expected<ClimateIdentity, ClimateIdentifyError>
identify_0x44(const ClimateIo &io) noexcept {
  return climate_identify_detail::sht_pair(io, 0x44);
}

[[nodiscard]] inline std::expected<ClimateIdentity, ClimateIdentifyError>
identify_0x45(const ClimateIo &io) noexcept {
  return climate_identify_detail::sht_pair(io, 0x45);
}

// Only the SHT4x C parts use 0x46 among the climate families (SHT4x
// datasheet 7.3 tables 11 and 12). A Bosch BMP581 or BMP585 with SDO low
// uses 0x46 too (BMP581 5.6, BMP585 5.6). Sht4x::identify() writes 0x89,
// which reaches a BMP58x as register pointer 0x09, because it ignores the
// MSB of a register address (BMP581 5.6.1, BMP585 5.6.1). 0x09 is an
// unlisted register between REV_ID 0x02 and CHIP_STATUS 0x11, and a lone
// address byte writes nothing. The 6-byte read that follows returns
// registers 0x09 to 0x0E (address increment, BMP581 5.4), which are
// unlisted and have no documented read side effect. A reply must pass
// every CRC and read the same twice, so the SHT4x checks should reject
// those bytes and give Unrecognized. Never run this on a board that may
// carry a BMP5xx at 0x46. bosch_identify.h says what the BMP5xx probe does
// to an SHT4x here.
[[nodiscard]] inline std::expected<ClimateIdentity, ClimateIdentifyError>
identify_0x46(const ClimateIo &io) noexcept {
  if (!climate_io_ready(io))
    return std::unexpected(ClimateIdentifyError::IoUnset);
  const auto sht4x = Sht4x::identify(io, 0x46);
  if (sht4x) {
    auto identity = climate_identify_detail::found(ClimateFamily::Sht4x, 0x46);
    identity.sht4x = *sht4x;
    return identity;
  }
  if (sht4x.error() == Sht4xError::WriteNack)
    return std::unexpected(ClimateIdentifyError::NoDevice);
  return std::unexpected(ClimateIdentifyError::Unrecognized);
}

// SHT2x family or HDC1080 at 0x40.
//   1. Sht2x::identify. Write 0xFC 0xC9 (second electronic id access, SHT2x
//      eID note and Si7021-A20 5.3), read 6, then 0xFA 0x0F and read 8, and
//      on a Si70xx id byte also 0x84 0xB8 and read 1.
//   2. Only if a write in step 1 was NACKed, Hdc1080::identify. Pointer
//      0xFF, read 2, and only on 0x1050 the manufacturer and serial
//      registers.
// On an HDC1080 step 1 is a write of one data byte to the read-only serial
// register 0xFC. The HDC1080 datasheet 8.5.1.2 says it NACKs that byte, so
// nothing is written and step 2 follows. The SHT2x family never sees step
// 2 unless a step 1 write failed, so it never gets 0xFE, its soft reset.
// An INA219 takes 0xFC as a pointer to no register and receives one data
// byte, not the two a register write needs (SBOS448G 8.5.6). Its datasheet
// does not say whether it ACKs that byte or what a read from that pointer
// returns. If it NACKs, step 2 runs and ends as Unrecognized unless the
// INA219 returns 0x1050 and then 0x5449. If it ACKs, step 1 accepts the
// replies only when they pass every CRC and are not all 0x00, which
// Sht2x::identify() refuses as ZeroId. The tests show that zeros, ones and
// other bytes that fail a CRC end as Unrecognized. They cannot show what a
// real INA219 returns, so that outcome is likely but not proven.
//
// Run it only when the board says 0x40 is free of other devices. A part
// with writable registers at 0x40 would take step 1 as a write of 0xC9 to
// its register 0xFC. The ES7210 audio codec is one example.
//
// An SHT2x or Si70xx costs 4 to 6 transactions, an HDC1080 11, an empty
// address 2.
[[nodiscard]] inline std::expected<ClimateIdentity, ClimateIdentifyError>
identify_0x40(const ClimateIo &io) noexcept {
  if (!climate_io_ready(io))
    return std::unexpected(ClimateIdentifyError::IoUnset);
  const auto sht2x = Sht2x::identify(io);
  if (sht2x) {
    auto identity = climate_identify_detail::found(ClimateFamily::Sht2x, 0x40);
    identity.sht2x = *sht2x;
    return identity;
  }
  if (sht2x.error() != Sht2xError::WriteNack)
    return std::unexpected(ClimateIdentifyError::Unrecognized);
  const auto hdc = Hdc1080::identify(io);
  if (hdc) {
    auto identity =
        climate_identify_detail::found(ClimateFamily::Hdc1080, 0x40);
    identity.hdc1080 = *hdc;
    return identity;
  }
  if (hdc.error() == Hdc1080Error::WriteNack)
    return std::unexpected(ClimateIdentifyError::NoDevice);
  return std::unexpected(ClimateIdentifyError::Unrecognized);
}

} // namespace embedded_sensor_codecs
