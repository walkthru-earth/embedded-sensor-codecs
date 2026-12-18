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
//  - Both have 0xD033 (serial), 0xD100 (firmware version) and 0xD206
//    (status). None of those three tells the two apart. The SEN5x version
//    reply has a reserved second byte, the SPS30 one a minor version.
//
// Neither datasheet says how the sensor reacts on I2C to a command id it does
// not know. It may NACK the write, NACK the read, or answer with other data.
// This helper does not rely on any of those. It accepts a family only when a
// whole reply passes every CRC and holds that family's exact product string.
//
// The sequence, at most two command writes and two reads, all reads only.
//  1. Write 0xD014, wait 20 ms (SEN5x table 12), read 16 words. A clean
//     "SEN50", "SEN54" or "SEN55" is that SEN5x member, done in one
//     transaction pair. Clean text that starts with "SEN5" but is none of the
//     three is UnknownSen5xProduct, and nothing more is sent.
//  2. Anything else, write 0xD002, no wait (SPS30 table 8 gives none), read 4
//     words. A clean "00080000" is an SPS30.
//  3. Otherwise NoAnswer when neither command write was acknowledged, and
//     Unrecognized when something acknowledged but neither string matched.
//
// SEN5x goes first because its one reply names the member, and the SPS30 has
// one member only. That order is a project choice. Both orders cost at most
// two command writes.
//
// What the sequence does to other devices. A sleeping SPS30 has its I2C
// interface off (SPS30 datasheet 6.3.5), so it reads as NoAnswer. A register
// device at 0x69 takes the first command byte, 0xD0, as a register address
// and the second byte as data to write there. One such device is the BMI270
// with SDO high (BMI270 datasheet 1.6, section 6.5), the IMU on the M5Stack
// CoreS3 internal bus. Its register map ends at 0x7E, and its datasheet does
// not say what a write to 0xD0 does. So call this only on a bus where
// nothing but an SPS30 or a SEN5x can sit at 0x69.
//
// After a family is known, call Sen5x::identify() or Sps30::identify() for
// the serial number and firmware version. That reads the product string once
// more, which keeps the family drivers independent.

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

// The family and its member. Exactly one of the two variants is set, the one
// that matches `family`.
struct Sensirion0x69Answer {
  Sensirion0x69Family family{};
  std::optional<Sen5xVariant> sen5x;
  std::optional<Sps30Variant> sps30;
};

enum class [[nodiscard]] Sensirion0x69Error : std::uint8_t {
  IoUnset = 1,  // a callback is missing, no bus traffic at all
  NoAnswer = 2, // neither command write was acknowledged
  // Something acknowledged, but no reply held a known product string with
  // good CRCs.
  Unrecognized = 3,
  // The product name starts with "SEN5" but is not SEN50, SEN54 or SEN55.
  UnknownSen5xProduct = 4,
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
  case Sensirion0x69Error::UnknownSen5xProduct:
    return "unknown-sen5x-product";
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

// Step 1 of the sequence on a product name that read cleanly. A SEN5x
// answer, UnknownSen5xProduct, or empty to go on to step 2.
[[nodiscard]] constexpr std::optional<
    std::expected<Sensirion0x69Answer, Sensirion0x69Error>>
classify_sen5x_product_name(std::string_view name) noexcept {
  if (const auto variant = sen5x_variant_from_name(name))
    return Sensirion0x69Answer{.family = Sensirion0x69Family::Sen5x,
                               .sen5x = *variant,
                               .sps30 = std::nullopt};
  if (name.starts_with("SEN5"))
    return std::unexpected(Sensirion0x69Error::UnknownSen5xProduct);
  return std::nullopt;
}

// Step 2 of the sequence on a product type that read cleanly.
[[nodiscard]] constexpr std::optional<Sensirion0x69Answer>
classify_sps30_product_type(std::string_view type) noexcept {
  if (type != Sps30::kProductType)
    return std::nullopt;
  return Sensirion0x69Answer{.family = Sensirion0x69Family::Sps30,
                             .sen5x = std::nullopt,
                             .sps30 = Sps30Variant::Sps30};
}

// Runs the sequence above. Reads only, touches no configuration.
[[nodiscard]] inline std::expected<Sensirion0x69Answer, Sensirion0x69Error>
identify_sensirion_0x69(const Sen5xIo &io) noexcept {
  if (io.write == nullptr || io.read == nullptr || io.delay_ms == nullptr)
    return std::unexpected(Sensirion0x69Error::IoUnset);

  Sen5x sen5x(io);
  const auto name = sen5x.product_name();
  if (name) {
    if (const auto answer = classify_sen5x_product_name(name->view()))
      return *answer;
  }

  Sps30 sps30(to_sps30_io(io));
  const auto type = sps30.product_type();
  if (type) {
    if (const auto answer = classify_sps30_product_type(type->view()))
      return *answer;
  }

  const bool sen5x_acked = name || name.error() != Sen5xError::WriteNack;
  const bool sps30_acked = type || type.error() != Sps30Error::WriteNack;
  if (!sen5x_acked && !sps30_acked)
    return std::unexpected(Sensirion0x69Error::NoAnswer);
  return std::unexpected(Sensirion0x69Error::Unrecognized);
}

[[nodiscard]] inline std::expected<Sensirion0x69Answer, Sensirion0x69Error>
identify_sensirion_0x69(const Sps30Io &io) noexcept {
  return identify_sensirion_0x69(to_sen5x_io(io));
}

} // namespace embedded_sensor_codecs
