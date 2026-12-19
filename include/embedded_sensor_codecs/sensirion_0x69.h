#pragma once

// Which Sensirion particulate sensor answers at I2C address 0x69, an SPS30 or
// a member of the SEN5x family. Both use 0x69 (SPS30 datasheet version 2.0
// section 6, SEN5x datasheet version 2 section 6), so a bus holds only one of
// them. Header only, written from those two datasheets.
//
// What each datasheet offers.
//  - SEN5x table 12 has Read Product Name, 0xD014, which answers "SEN50",
//    "SEN54" or "SEN55" (6.1.14). It has no 0xD002.
//  - SPS30 table 8 has Read Product Type, 0xD002, which always answers
//    "00080000" and is the identifier the datasheet recommends (6.3.9). It
//    has no 0xD014.
//  - Both have 0xD033 (serial), 0xD100 (firmware version), 0xD206 (status),
//    0x0202 (data ready) and 0x8004 (auto cleaning interval). None of them
//    tells the two apart. Their replies have the same size and form on both.
//
// So no command that both datasheets define can tell an SPS30 from a SEN5x.
// Any sequence that does sends one command to a sensor whose datasheet does
// not list it, whenever the sensor present is not the one asked first.
// Neither datasheet, nor the Sensirion drivers, says how the sensor reacts
// on I2C to a command id it does not know. It may NACK the write, NACK the
// read, or answer with other data. This helper does not rely on any of
// those. It accepts a family only when a whole reply passes every CRC and
// holds a product string of that family.
//
// The sequence, at most two command writes and two reads, all reads only.
// `first` picks which family is asked first, SEN5x by default.
//  - SEN5x step. Write 0xD014, wait 50 ms (sen5x.h, Sen5x::kReadProductName),
//    read 16 words. A clean "SEN50", "SEN54" or "SEN55" is that member. A
//    clean name of the SEN5x form that no source publishes is the SEN5x
//    family with no member. Nothing else counts.
//  - SPS30 step. Write 0xD002, no wait (SPS30 table 8 gives none), read 4
//    words. A clean "00080000" is an SPS30.
//  - When neither step matched, NoAnswer if neither command write was
//    acknowledged, otherwise Unrecognized.
//
// A board whose sensor is known sets `first` to that family. When it is
// right, only commands that sensor's datasheet lists go on the bus. When it
// is wrong, or when the board does not know, the sensor present gets one
// command its datasheet does not list. The SEN5x default is a project
// heuristic. Its one reply names the member, and the SPS30 has one member
// only.
//
// What the sequence does to other devices. A sleeping SPS30 has its I2C
// interface off (SPS30 datasheet 6.3.5), so it reads as NoAnswer. A register
// device at 0x69 takes the first command byte as a register address and the
// second byte as data to write there. One such device is the BMI270 with SDO
// high (BMI270 datasheet revision 1.6, March 2026, section 6.5), the IMU on
// the M5Stack CoreS3 internal bus. Both commands here start with 0xD0. The
// identify() calls of sen5x.h and sps30.h also send 0xD033 and 0xD100.
//
// What the BMI270 datasheet says. In an I2C write the byte after the slave
// address is the register address and the next byte is written there
// (6.5.1). A read that follows starts at the address of the latest write and
// increments (6.5.2), except that FIFO_DATA and INIT_DATA (0x5E) hold the
// address (5.1). The register map ends at CMD 0x7E (5.2). It marks 0x50 and
// 0x51 reserved, with no name and no reset value.
//
// What it does not say. Section 6.5 does not say whether the BMI270 ignores
// bit 7 of an I2C register address, as the BMP58x datasheets say of theirs
// (BMP581 5.6.1). Its SPI address has 7 bits, with bit 7 as the read or
// write flag (6.4), but that is another protocol. So 0xD0 may reach no
// register, or the reserved 0x50. In that second case the 12 byte SPS30
// reply would read 0x50 to 0x5B, and the 48 byte SEN5x reply would run on
// to INIT_DATA and stay there. The datasheet does not say what a write to
// 0xD0 or 0x50 does, nor what reading a reserved register or INIT_DATA does.
// So call this only on a bus where nothing but an SPS30 or a SEN5x can sit
// at 0x69.
//
// After a family is known, pass the member to the Sen5x constructor, or call
// Sen5x::identify() or Sps30::identify() for the serial number and firmware
// version. That reads the product string once more, which keeps the family
// drivers independent.

#include "embedded_sensor_codecs/sen5x.h"
#include "embedded_sensor_codecs/sps30.h"
#include "embedded_sensor_codecs/version.h"

#include <cstdint>
#include <expected>
#include <optional>
#include <string_view>

namespace embedded_sensor_codecs {

// Which family answered. The numbers never change. 0 is never used.
enum class Sensirion0x69Family : std::uint8_t {
  Sen5x = 1,
  Sps30 = 2,
};

[[nodiscard]] constexpr std::string_view
sensirion_0x69_family_name(Sensirion0x69Family family) noexcept {
  switch (family) {
  case Sensirion0x69Family::Sen5x:
    return "sen5x";
  case Sensirion0x69Family::Sps30:
    return "sps30";
  }
  return "unknown";
}

// The family and its member. Only the variant of `family` can be set. For an
// SPS30 it always is. For a SEN5x it is empty when the name is of the SEN5x
// form but no source publishes it, an unknown member of a known family.
struct Sensirion0x69Answer {
  Sensirion0x69Family family{};
  std::optional<Sen5xVariant> sen5x;
  std::optional<Sps30Variant> sps30;
};

enum class [[nodiscard]] Sensirion0x69Error : std::uint8_t {
  IoUnset = 1,  // a callback is missing, no bus traffic at all
  NoAnswer = 2, // neither command write was acknowledged
  // Something acknowledged, but no reply held a product string of either
  // family with good CRCs.
  Unrecognized = 3,
};

[[nodiscard]] constexpr const char *
sensirion_0x69_error_name(Sensirion0x69Error error) noexcept {
  switch (error) {
  case Sensirion0x69Error::IoUnset:
    return "io-unset";
  case Sensirion0x69Error::NoAnswer:
    return "no-answer";
  case Sensirion0x69Error::Unrecognized:
    return "unrecognized";
  }
  return "unknown";
}

// The same callbacks under the other driver's type.
[[nodiscard]] constexpr Sps30Io to_sps30_io(const Sen5xIo &io) noexcept {
  return {.context = io.context,
          .write = io.write,
          .read = io.read,
          .delay_ms = io.delay_ms};
}
[[nodiscard]] constexpr Sen5xIo to_sen5x_io(const Sps30Io &io) noexcept {
  return {.context = io.context,
          .write = io.write,
          .read = io.read,
          .delay_ms = io.delay_ms};
}

// The SEN5x step on a product name that read cleanly. Empty to go on.
[[nodiscard]] constexpr std::optional<Sensirion0x69Answer>
classify_sen5x_product_name(std::string_view name) noexcept {
  const auto variant = sen5x_variant_from_name(name);
  if (!variant && !sen5x_is_family_name(name))
    return std::nullopt;
  return Sensirion0x69Answer{.family = Sensirion0x69Family::Sen5x,
                             .sen5x = variant,
                             .sps30 = std::nullopt};
}

// The SPS30 step on a product type that read cleanly. Empty to go on.
[[nodiscard]] constexpr std::optional<Sensirion0x69Answer>
classify_sps30_product_type(std::string_view type) noexcept {
  if (type != Sps30::kProductType)
    return std::nullopt;
  return Sensirion0x69Answer{.family = Sensirion0x69Family::Sps30,
                             .sen5x = std::nullopt,
                             .sps30 = Sps30Variant::Sps30};
}

// What one step learned. `acked` is true when the command write was
// acknowledged.
struct Sensirion0x69Step {
  std::optional<Sensirion0x69Answer> answer;
  bool acked = false;
};

[[nodiscard]] inline Sensirion0x69Step
sensirion_0x69_sen5x_step(const Sen5xIo &io) noexcept {
  Sen5x sen5x(io);
  const auto name = sen5x.product_name();
  if (!name)
    return {.answer = std::nullopt,
            .acked = name.error() != Sen5xError::WriteNack};
  return {.answer = classify_sen5x_product_name(name->view()), .acked = true};
}

[[nodiscard]] inline Sensirion0x69Step
sensirion_0x69_sps30_step(const Sen5xIo &io) noexcept {
  Sps30 sps30(to_sps30_io(io));
  const auto type = sps30.product_type();
  if (!type)
    return {.answer = std::nullopt,
            .acked = type.error() != Sps30Error::WriteNack};
  return {.answer = classify_sps30_product_type(type->view()), .acked = true};
}

// Runs the sequence above. Reads only, touches no configuration. A `first`
// outside the enum asks the SEN5x first.
[[nodiscard]] inline std::expected<Sensirion0x69Answer, Sensirion0x69Error>
identify_sensirion_0x69(
    const Sen5xIo &io,
    Sensirion0x69Family first = Sensirion0x69Family::Sen5x) noexcept {
  if (io.write == nullptr || io.read == nullptr || io.delay_ms == nullptr)
    return std::unexpected(Sensirion0x69Error::IoUnset);

  const bool sps30_first = first == Sensirion0x69Family::Sps30;
  const auto one = sps30_first ? sensirion_0x69_sps30_step(io)
                               : sensirion_0x69_sen5x_step(io);
  if (one.answer)
    return *one.answer;
  const auto two = sps30_first ? sensirion_0x69_sen5x_step(io)
                               : sensirion_0x69_sps30_step(io);
  if (two.answer)
    return *two.answer;
  if (!one.acked && !two.acked)
    return std::unexpected(Sensirion0x69Error::NoAnswer);
  return std::unexpected(Sensirion0x69Error::Unrecognized);
}

[[nodiscard]] inline std::expected<Sensirion0x69Answer, Sensirion0x69Error>
identify_sensirion_0x69(
    const Sps30Io &io,
    Sensirion0x69Family first = Sensirion0x69Family::Sen5x) noexcept {
  return identify_sensirion_0x69(to_sen5x_io(io), first);
}

} // namespace embedded_sensor_codecs
