#pragma once

// Plans and runs a scan of one I2C bus for every family this library can
// identify, with no guessing. Header only, board neutral and bus agnostic.
// Written for this library from the family headers. Every fact about a
// device comes from the datasheet the family header cites there.
//
// Why a planner. Each identify() is safe only where the board knows what
// else sits at that address. The bytes it writes reach any device there,
// and some devices take them as register writes or as switch settings.
// kScanTable lists every (address, family) pair this library knows, the
// helper that probes it, what that helper puts on the bus and the hazard
// classes that make it unsafe. plan_scan() turns a board description into
// an ordered list of steps and a list of skipped pairs with a typed reason.
// run_scan() runs the steps through one borrowed I2cScanIo.
//
// The rules.
//  - A hazard is assumed present unless the board says it is absent, so
//    every risky probe is opt-in. Declaring a hazard class absent means no
//    device of that class sits at any address the planner may probe. A
//    device of that class at a reserved address does not count, so a board
//    with a TCA9548A at 0x70 reserves 0x70 and may declare I2cSwitch absent.
//  - A reserved address is never touched.
//  - An excluded family is never probed for, and since it may still be on
//    the bus, neither is any other family at its addresses.
//  - A family whose reads cannot name it, MAX17048 (VERSION is not a part
//    id) and AHT10, AHT20, AHT21 (one status byte), is never probed for.
//    The board declares it, the AHT with its variant.
//  - A declared part settles its address. The planner runs only that
//    family's own identify there, or its confirm read when it has one, and
//    skips every other family at that address. Two devices cannot share an
//    address on one bus, so the hazards at that address do not apply.
//  - Warm-boot prepare helpers write to the device, so each is opt-in.
//  - A step finds at most one part. Once a part is found at an address,
//    later steps there are not run.
//
// What the planner does not know. Any part not in kScanTable. The hazard
// classes below are the neighbours the family headers checked. A board
// with a part that is in neither must reserve that part's address. The
// planner never proves that an address is free.

#include "embedded_sensor_codecs/aht2x.h"
#include "embedded_sensor_codecs/bme280.h"
#include "embedded_sensor_codecs/bme68x.h"
#include "embedded_sensor_codecs/bmp3xx.h"
#include "embedded_sensor_codecs/bmp5xx.h"
#include "embedded_sensor_codecs/bosch_common.h"
#include "embedded_sensor_codecs/bosch_identify.h"
#include "embedded_sensor_codecs/climate_common.h"
#include "embedded_sensor_codecs/climate_identify.h"
#include "embedded_sensor_codecs/ens160.h"
#include "embedded_sensor_codecs/hdc1080.h"
#include "embedded_sensor_codecs/ltr553.h"
#include "embedded_sensor_codecs/max17048.h"
#include "embedded_sensor_codecs/scd30.h"
#include "embedded_sensor_codecs/scd4x.h"
#include "embedded_sensor_codecs/sen5x.h"
#include "embedded_sensor_codecs/sen6x.h"
#include "embedded_sensor_codecs/sensirion_0x69.h"
#include "embedded_sensor_codecs/sfa30.h"
#include "embedded_sensor_codecs/sgp4x.h"
#include "embedded_sensor_codecs/sht2x.h"
#include "embedded_sensor_codecs/sht3x.h"
#include "embedded_sensor_codecs/sht4x.h"
#include "embedded_sensor_codecs/sps30.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <initializer_list>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

namespace embedded_sensor_codecs {

// The I2C families the planner knows. The numbers never change once
// released. 0 is never used. Ordered by first address.
enum class ScanFamily : std::uint8_t {
  // LTR-553, or an LTR-559 that reads the same id bytes at 0x23. No read
  // tells them apart, so the report never says which one (ltr553.h).
  Ltr553 = 1,
  Max17048 = 2,
  Aht2x = 3,
  Sht2x = 4, // SHT2x, HTU21D and Si70xx, sht2x.h
  Hdc1080 = 5,
  Sht3x = 6,
  Sht4x = 7,
  Bmp5xx = 8,
  Ens160 = 9,
  Sgp4x = 10,
  Sfa30 = 11,
  Scd30 = 12,
  Scd4x = 13,
  Sen5x = 14,
  Sps30 = 15,
  Sen6x = 16,
  Bme280 = 17, // BMP280 and BME280, bme280.h
  Bme68x = 18,
  Bmp3xx = 19,
};

// The highest ScanFamily value. scan_checked_table() fails the build when
// it disagrees with scan_family_name().
inline constexpr std::uint8_t kScanFamilyCount = 19;

[[nodiscard]] constexpr std::string_view
scan_family_name(ScanFamily family) noexcept {
  switch (family) {
  case ScanFamily::Ltr553:
    return "ltr553";
  case ScanFamily::Max17048:
    return "max17048";
  case ScanFamily::Aht2x:
    return "aht2x";
  case ScanFamily::Sht2x:
    return "sht2x";
  case ScanFamily::Hdc1080:
    return "hdc1080";
  case ScanFamily::Sht3x:
    return "sht3x";
  case ScanFamily::Sht4x:
    return "sht4x";
  case ScanFamily::Bmp5xx:
    return "bmp5xx";
  case ScanFamily::Ens160:
    return "ens160";
  case ScanFamily::Sgp4x:
    return "sgp4x";
  case ScanFamily::Sfa30:
    return "sfa30";
  case ScanFamily::Scd30:
    return "scd30";
  case ScanFamily::Scd4x:
    return "scd4x";
  case ScanFamily::Sen5x:
    return "sen5x";
  case ScanFamily::Sps30:
    return "sps30";
  case ScanFamily::Sen6x:
    return "sen6x";
  case ScanFamily::Bme280:
    return "bme280";
  case ScanFamily::Bme68x:
    return "bme68x";
  case ScanFamily::Bmp3xx:
    return "bmp3xx";
  }
  return "unknown";
}

// Devices that a probe can harm or confuse when they share its address.
// Each comes from the family header named. The numbers never change once
// released. 0 is never used.
enum class ScanHazard : std::uint8_t {
  // A TI TCA9548A or a compatible switch at 0x70 to 0x77. It stores the
  // last byte written as its channel mask (bosch_identify.h, TCA9548A
  // SCPS207H 7.5.4). Blocks the Bosch probe at 0x76 and 0x77.
  I2cSwitch = 1,
  // An ST LPS22HB, LPS25HB or other LPS barometer at 0x5C or 0x5D. The
  // SFA30 marking command reaches an unlisted register, and their datasheets
  // say a reserved register write may cause permanent damage (sfa30.h).
  StLpsBarometer = 2,
  // An SHT4x with the C address option at 0x46. The BMP5xx id reads can
  // take the first byte of a waiting result, which is then lost
  // (bosch_identify.h, SHT4x 4.1). Blocks the BMP5xx probe at 0x46.
  Sht4xAt0x46 = 3,
  // A BMP581 or BMP585 with SDO low at 0x46. The SHT4x serial command 0x89
  // reaches it as register pointer 0x09 (climate_identify.h). Blocks the
  // SHT4x probe at 0x46.
  Bmp5xxAt0x46 = 4,
  // An IMU with a register map. A QMI8658A at 0x6B (sen6x.h) or a BMI270 at
  // 0x69 (sensirion_0x69.h). A Sensirion command write reaches it as a
  // register address of 0xD0 or 0xD1 and one data byte. Neither datasheet
  // says what that write does. A BMI270 at 0x68 (SDO low) is no hazard here,
  // because no family in this library uses 0x68.
  Imu = 5,
  // A register addressed part with a writable register 0xFC at 0x40 or
  // 0x41, such as the ES7210 audio codec. The SHT2x id command 0xFC 0xC9
  // writes 0xC9 to that register (sht2x.h, climate_identify.h).
  RegisterCodec = 6,
  // A Microchip MCP4725 DAC at 0x60 to 0x67. The SCD4x id writes power its
  // output down until a power cycle (scd4x.h). The SCD30 probe at 0x61 was
  // checked and does not harm it (scd30.h).
  Mcp4725Dac = 7,
  // An Awinic AW9523B GPIO expander strapped to 0x59. The SGP4x serial
  // command writes its reserved register 0x36 (sgp4x.h).
  GpioExpander = 8,
  // A part that a family header names at a probed address but did not
  // check against that probe. Nothing says the probe harms it, and nothing
  // says it does not.
  //  - An MPR121 or GT911 touch controller at 0x5D (sfa30.h).
  //  - A serial EEPROM or FRAM, an LTR390, a Wii Nunchuck or a seesaw
  //    board at 0x52 or 0x53 (ens160.h). The ENS160 probe writes one
  //    pointer byte and no memory cell.
  //  - A ROHM BH1750 light sensor, or a PCF8574 or MCP23017 GPIO expander,
  //    at 0x23 (ltr553.h). The LTR553 probe writes the pointer byte 0x86.
  //  - A TE MS5611 at 0x76 or 0x77 (bosch_identify.h).
  //  - Any other part at 0x47, which bosch_identify.h did not survey.
  // A part nobody named is not here at all. A board with one reserves its
  // address, see the top of this file.
  UncheckedNeighbour = 9,
  // A part with 8 bit registers at an address where a probe writes a byte
  // after the first one. Such a part keeps the first byte as its register
  // pointer and writes the next byte to that register. The part checked is
  // the NXP PCA9685 PWM LED controller (product data sheet Rev. 4, 16 April
  // 2015). Its address is 1 A5 A4 A3 A2 A1 A0, so any of 0x40 to 0x7F
  // (7.1.1, figure 4), and the first byte after the address goes to its
  // Control register as the pointer (7.2). By table 4 the SHT3x, SGP4x and
  // SCD4x id command 0x36 0x82 writes 0x82 to LED12_ON_L, the SCD4x 0x20
  // 0x2F writes LED6_OFF_L, the SHT2x 0xFC 0xC9 and 0xFA 0x0F write
  // ALL_LED_OFF_L and ALL_LED_ON_L, which drive every output, the SCD4x
  // warm boot writes LED12_ON_L and LED14_ON_H, and the SEN6x warm boot
  // stop 0x01 0x04 writes MODE2. Table 4 marks registers 70 to 249 reserved
  // and says they are not acknowledged, so the 0xD0 and 0xD1 commands at
  // 0x5D, 0x61, 0x69 and 0x6B should stop there. Another 8 bit register
  // part may take any pointer, so every row whose probe writes a byte after
  // the pointer carries this hazard. The SHT4x rows at 0x44 and 0x45 carry
  // it because they share the ShtPair helper with the SHT3x. A probe that
  // writes only a register pointer and then reads, as the LTR553, Bosch and
  // ENS160 reads and the one byte SHT4x command at 0x46 do, changes no
  // register on such a part (7.2), so those rows do not carry it. A part
  // with 16 bit registers, such as an INA219, needs a longer write to change
  // a register (climate_identify.h) and is not in this class.
  ByteRegisterPart = 10,
};

inline constexpr std::uint8_t kScanHazardCount = 10;

[[nodiscard]] constexpr std::string_view
scan_hazard_name(ScanHazard hazard) noexcept {
  switch (hazard) {
  case ScanHazard::I2cSwitch:
    return "i2c-switch";
  case ScanHazard::StLpsBarometer:
    return "st-lps-barometer";
  case ScanHazard::Sht4xAt0x46:
    return "sht4x-at-0x46";
  case ScanHazard::Bmp5xxAt0x46:
    return "bmp5xx-at-0x46";
  case ScanHazard::Imu:
    return "imu";
  case ScanHazard::RegisterCodec:
    return "register-codec";
  case ScanHazard::Mcp4725Dac:
    return "mcp4725-dac";
  case ScanHazard::GpioExpander:
    return "gpio-expander";
  case ScanHazard::UncheckedNeighbour:
    return "unchecked-neighbour";
  case ScanHazard::ByteRegisterPart:
    return "byte-register-part";
  }
  return "unknown";
}

// A set of hazard classes, one bit per value.
class ScanHazardSet {
public:
  constexpr ScanHazardSet() noexcept = default;
  constexpr ScanHazardSet(std::initializer_list<ScanHazard> hazards) noexcept {
    for (const auto hazard : hazards)
      bits_ |= bit(hazard);
  }
  [[nodiscard]] constexpr bool has(ScanHazard hazard) const noexcept {
    return (bits_ & bit(hazard)) != 0;
  }
  [[nodiscard]] constexpr bool empty() const noexcept { return bits_ == 0; }
  [[nodiscard]] constexpr std::uint32_t bits() const noexcept { return bits_; }
  // The lowest numbered hazard in this set and not in `absent`.
  [[nodiscard]] constexpr std::optional<ScanHazard>
  first_not_in(ScanHazardSet absent) const noexcept {
    for (std::uint8_t value = 1; value <= kScanHazardCount; ++value) {
      const auto hazard = static_cast<ScanHazard>(value);
      if (has(hazard) && !absent.has(hazard))
        return hazard;
    }
    return std::nullopt;
  }
  friend constexpr bool operator==(ScanHazardSet, ScanHazardSet) = default;

private:
  [[nodiscard]] static constexpr std::uint32_t bit(ScanHazard hazard) noexcept {
    const auto value = std::to_underlying(hazard);
    return value >= 1 && value <= 32 ? std::uint32_t{1} << (value - 1) : 0;
  }
  std::uint32_t bits_ = 0;
};

// A set of families, one bit per value.
class ScanFamilySet {
public:
  constexpr ScanFamilySet() noexcept = default;
  constexpr ScanFamilySet(std::initializer_list<ScanFamily> families) noexcept {
    for (const auto family : families)
      add(family);
  }
  constexpr void add(ScanFamily family) noexcept { bits_ |= bit(family); }
  [[nodiscard]] constexpr bool has(ScanFamily family) const noexcept {
    return (bits_ & bit(family)) != 0;
  }
  [[nodiscard]] constexpr bool empty() const noexcept { return bits_ == 0; }
  [[nodiscard]] constexpr std::uint32_t bits() const noexcept { return bits_; }
  friend constexpr bool operator==(ScanFamilySet, ScanFamilySet) = default;

private:
  [[nodiscard]] static constexpr std::uint32_t bit(ScanFamily family) noexcept {
    const auto value = std::to_underlying(family);
    return value >= 1 && value <= 32 ? std::uint32_t{1} << (value - 1) : 0;
  }
  std::uint32_t bits_ = 0;
};

// What a probe puts on the bus, from the least to the most intrusive. The
// numbers never change once released. 0 is never used.
enum class ScanBusAction : std::uint8_t {
  None = 1,         // no traffic, a declared part without a confirm read
  PlainRead = 2,    // a read with no byte written first
  RegisterRead = 3, // one register pointer byte written, then a read
  CommandRead = 4,  // a 1 or 2 byte command written, then a read
  ModeWrite = 5,    // a write that changes the device mode
};

[[nodiscard]] constexpr std::string_view
scan_bus_action_name(ScanBusAction action) noexcept {
  switch (action) {
  case ScanBusAction::None:
    return "none";
  case ScanBusAction::PlainRead:
    return "plain-read";
  case ScanBusAction::RegisterRead:
    return "register-read";
  case ScanBusAction::CommandRead:
    return "command-read";
  case ScanBusAction::ModeWrite:
    return "mode-write";
  }
  return "unknown";
}

// The helper a step calls. The numbers never change once released. 0 is
// never used.
enum class ScanProbe : std::uint8_t {
  None = 1,            // no helper, the `group` of a row probed alone
  Max17048Version = 2, // Max17048::read_version(), a declared confirm only
  Aht2xStatus = 3,     // Aht2x::identify(), a declared confirm only
  Climate0x40 = 4,     // identify_0x40(), SHT2x family then HDC1080
  Sht2x = 5,           // Sht2x::identify()
  Hdc1080 = 6,         // Hdc1080::identify()
  ShtPair = 7,         // identify_0x44() or identify_0x45(), SHT3x then SHT4x
  Sht3x = 8,           // Sht3x::identify()
  Sht4x = 9,           // Sht4x::identify()
  Bosch = 10,          // identify_bosch()
  Ens160 = 11,         // Ens160::identify()
  Sgp4x = 12,          // Sgp4x::identify()
  Sfa30 = 13,          // Sfa30::identify()
  Scd30 = 14,          // Scd30::identify()
  Scd4x = 15,          // Scd4x::identify()
  Sensirion0x69 = 16,  // identify_sensirion_0x69(), SEN5x or SPS30
  Sen5x = 17,          // the SEN5x step of sensirion_0x69.h, then identify()
  Sps30 = 18,          // the SPS30 step of sensirion_0x69.h, then identify()
  Sen6x = 19,          // Sen6x::identify()
  Ltr553 = 20,         // Ltr553::identify()
};

[[nodiscard]] constexpr std::string_view
scan_probe_name(ScanProbe probe) noexcept {
  switch (probe) {
  case ScanProbe::None:
    return "none";
  case ScanProbe::Max17048Version:
    return "max17048-version";
  case ScanProbe::Aht2xStatus:
    return "aht2x-status";
  case ScanProbe::Climate0x40:
    return "climate-0x40";
  case ScanProbe::Sht2x:
    return "sht2x";
  case ScanProbe::Hdc1080:
    return "hdc1080";
  case ScanProbe::ShtPair:
    return "sht-pair";
  case ScanProbe::Sht3x:
    return "sht3x";
  case ScanProbe::Sht4x:
    return "sht4x";
  case ScanProbe::Bosch:
    return "bosch";
  case ScanProbe::Ens160:
    return "ens160";
  case ScanProbe::Sgp4x:
    return "sgp4x";
  case ScanProbe::Sfa30:
    return "sfa30";
  case ScanProbe::Scd30:
    return "scd30";
  case ScanProbe::Scd4x:
    return "scd4x";
  case ScanProbe::Sensirion0x69:
    return "sensirion-0x69";
  case ScanProbe::Sen5x:
    return "sen5x";
  case ScanProbe::Sps30:
    return "sps30";
  case ScanProbe::Sen6x:
    return "sen6x";
  case ScanProbe::Ltr553:
    return "ltr553";
  }
  return "unknown";
}

// The most intrusive thing each helper puts on the bus, from its family
// header. A warm-boot prepare is a ModeWrite on top, see ScanWarmBoot.
[[nodiscard]] constexpr ScanBusAction
scan_probe_action(ScanProbe probe) noexcept {
  switch (probe) {
  case ScanProbe::None:
    return ScanBusAction::None;
  case ScanProbe::Aht2xStatus:
    return ScanBusAction::PlainRead; // one status read, aht2x.h
  case ScanProbe::Max17048Version:   // register 0x08
  case ScanProbe::Ltr553:            // 0x86, then 0x87 only after 0x92
  case ScanProbe::Hdc1080:           // pointer 0xFF, then 0xFE, 0xFB to 0xFD
  case ScanProbe::Bosch:             // 0xD0 and 0x00, or 0x01 and 0x02
  case ScanProbe::Ens160:            // 0x00, then 0x01 only after 0x60
    return ScanBusAction::RegisterRead;
  case ScanProbe::Climate0x40: // 0xFC 0xC9 first
  case ScanProbe::Sht2x:       // 0xFC 0xC9, 0xFA 0x0F, maybe 0x84 0xB8
  case ScanProbe::ShtPair:     // 0x36 0x82, then 0x89
  case ScanProbe::Sht3x:       // 0x36 0x82
  case ScanProbe::Sht4x:       // 0x89
  case ScanProbe::Sgp4x:       // 0x36 0x82
  case ScanProbe::Sfa30:       // 0xD0 0x60
  case ScanProbe::Scd30:       // 0xD1 0x00
  case ScanProbe::Scd4x:       // 0x36 0x82, 0x20 0x2F
  case ScanProbe::Sensirion0x69:
  case ScanProbe::Sen5x:
  case ScanProbe::Sps30:
  case ScanProbe::Sen6x: // 0xD0 0x02 and other 0xD0 commands
    return ScanBusAction::CommandRead;
  }
  return ScanBusAction::ModeWrite;
}

// One (address, family) pair. `solo` is the helper when this family is the
// only one probed at the address. `group` is the helper that tells this
// family from the others at the address when more than one is probed, None
// when there is no such helper. `identifiable` is false for a family that
// no read can name. It is probed only when the board declares it, by its
// confirm read in `solo`. Every row has a `solo` helper.
struct ScanRow {
  std::uint8_t address = 0;
  ScanFamily family = ScanFamily::Ltr553;
  ScanProbe solo = ScanProbe::None;
  ScanProbe group = ScanProbe::None;
  ScanHazardSet hazards{};
  bool identifiable = true;
};

// Every address a family can use, from its own header.
[[nodiscard]] constexpr std::span<const std::uint8_t>
scan_family_addresses(ScanFamily family) noexcept {
  switch (family) {
  case ScanFamily::Ltr553:
    return Ltr553::kAddresses;
  case ScanFamily::Max17048:
    return Max17048::kAddresses;
  case ScanFamily::Aht2x:
    return Aht2x::kAddresses;
  case ScanFamily::Sht2x:
    return Sht2x::kAddresses;
  case ScanFamily::Hdc1080:
    return Hdc1080::kAddresses;
  case ScanFamily::Sht3x:
    return Sht3x::kAddresses;
  case ScanFamily::Sht4x:
    return Sht4x::kAddresses;
  case ScanFamily::Bmp5xx:
    return Bmp5xx::kAddresses;
  case ScanFamily::Ens160:
    return Ens160::kAddresses;
  case ScanFamily::Sgp4x:
    return Sgp4x::kAddresses;
  case ScanFamily::Sfa30:
    return Sfa30::kAddresses;
  case ScanFamily::Scd30:
    return Scd30::kAddresses;
  case ScanFamily::Scd4x:
    return Scd4x::kAddresses;
  case ScanFamily::Sen5x:
    return Sen5x::kAddresses;
  case ScanFamily::Sps30:
    return Sps30::kAddresses;
  case ScanFamily::Sen6x:
    return Sen6x::kAddresses;
  case ScanFamily::Bme280:
    return Bme280::kAddresses;
  case ScanFamily::Bme68x:
    return Bme68x::kAddresses;
  case ScanFamily::Bmp3xx:
    return Bmp3xx::kAddresses;
  }
  return {};
}

// True when `variant` is a value of the family's variant enum. MAX17048
// and LTR553 have no variant enum, so only 0 fits them. 0 is never a
// variant.
[[nodiscard]] constexpr bool scan_variant_valid(ScanFamily family,
                                                std::uint8_t variant) noexcept {
  if (variant == 0)
    return false;
  constexpr std::string_view kUnknown = "unknown";
  switch (family) {
  case ScanFamily::Ltr553:
  case ScanFamily::Max17048:
    return false;
  case ScanFamily::Aht2x:
    return aht2x_variant_name(static_cast<Aht2xVariant>(variant)) != kUnknown;
  case ScanFamily::Sht2x:
    return sht2x_variant_name(static_cast<Sht2xVariant>(variant)) != kUnknown;
  case ScanFamily::Hdc1080:
    return hdc1080_variant_name(static_cast<Hdc1080Variant>(variant)) !=
           kUnknown;
  case ScanFamily::Sht3x:
    return sht3x_variant_name(static_cast<Sht3xVariant>(variant)) != kUnknown;
  case ScanFamily::Sht4x:
    return sht4x_variant_name(static_cast<Sht4xVariant>(variant)) != kUnknown;
  case ScanFamily::Bmp5xx:
    return bmp5xx_variant_name(static_cast<Bmp5xxVariant>(variant)) != kUnknown;
  case ScanFamily::Ens160:
    return ens160_variant_name(static_cast<Ens160Variant>(variant)) != kUnknown;
  case ScanFamily::Sgp4x:
    return sgp4x_variant_name(static_cast<Sgp4xVariant>(variant)) != kUnknown;
  case ScanFamily::Sfa30:
    return sfa30_variant_name(static_cast<Sfa30Variant>(variant)) != kUnknown;
  case ScanFamily::Scd30:
    return scd30_variant_name(static_cast<Scd30Variant>(variant)) != kUnknown;
  case ScanFamily::Scd4x:
    return scd4x_variant_name(static_cast<Scd4xVariant>(variant)) != kUnknown;
  case ScanFamily::Sen5x:
    return sen5x_variant_name(static_cast<Sen5xVariant>(variant)) != kUnknown;
  case ScanFamily::Sps30:
    return sps30_variant_name(static_cast<Sps30Variant>(variant)) != kUnknown;
  case ScanFamily::Sen6x:
    return sen6x_variant_name(static_cast<Sen6xVariant>(variant)) != kUnknown;
  case ScanFamily::Bme280:
    return bme280_variant_name(static_cast<Bme280Variant>(variant)) != kUnknown;
  case ScanFamily::Bme68x:
    return bme68x_variant_name(static_cast<Bme68xVariant>(variant)) != kUnknown;
  case ScanFamily::Bmp3xx:
    return bmp3xx_variant_name(static_cast<Bmp3xxVariant>(variant)) != kUnknown;
  }
  return false;
}

// The member value an identify() returns when the part names only its
// family (sht4x.h, sht3x.h, sht2x.h, hdc1080.h). A board may name the member
// in its place.
[[nodiscard]] constexpr bool
scan_variant_generic(ScanFamily family, std::uint8_t variant) noexcept {
  switch (family) {
  case ScanFamily::Sht4x:
    return variant == std::to_underlying(Sht4xVariant::Sht4x);
  case ScanFamily::Sht3x:
    return variant == std::to_underlying(Sht3xVariant::Sht3x);
  case ScanFamily::Sht2x:
    return variant == std::to_underlying(Sht2xVariant::Sht2xCompatible);
  case ScanFamily::Hdc1080:
    return variant == std::to_underlying(Hdc1080Variant::Hdc1080Compatible);
  default:
    return false;
  }
}

namespace scan_detail {

// Never defined and never constexpr. scan_checked_table() calls one only
// for a broken table, which ends constant evaluation, so the build stops
// with the name in the diagnostic.
void scan_table_address_out_of_range();
void scan_table_rows_out_of_order();
void scan_table_row_outside_family();
void scan_table_family_address_missing();
void scan_table_group_hazards_differ();
void scan_table_family_count_wrong();
void scan_table_probe_wrong();
void scan_table_group_wrong();

[[nodiscard]] constexpr bool contains(std::span<const std::uint8_t> addresses,
                                      std::uint8_t address) noexcept {
  for (const auto known : addresses)
    if (known == address)
      return true;
  return false;
}

// Which family a solo probe may name. None names no family, so a row
// with no solo helper is refused. A group probe names more than one family
// and is checked elsewhere.
[[nodiscard]] constexpr bool solo_fits(ScanProbe probe,
                                       ScanFamily family) noexcept {
  switch (probe) {
  case ScanProbe::None:
    return false;
  case ScanProbe::Ltr553:
    return family == ScanFamily::Ltr553;
  case ScanProbe::Max17048Version:
    return family == ScanFamily::Max17048;
  case ScanProbe::Aht2xStatus:
    return family == ScanFamily::Aht2x;
  case ScanProbe::Sht2x:
    return family == ScanFamily::Sht2x;
  case ScanProbe::Hdc1080:
    return family == ScanFamily::Hdc1080;
  case ScanProbe::Sht3x:
    return family == ScanFamily::Sht3x;
  case ScanProbe::Sht4x:
    return family == ScanFamily::Sht4x;
  case ScanProbe::Bosch:
    return family == ScanFamily::Bme280 || family == ScanFamily::Bme68x ||
           family == ScanFamily::Bmp3xx || family == ScanFamily::Bmp5xx;
  case ScanProbe::Ens160:
    return family == ScanFamily::Ens160;
  case ScanProbe::Sgp4x:
    return family == ScanFamily::Sgp4x;
  case ScanProbe::Sfa30:
    return family == ScanFamily::Sfa30;
  case ScanProbe::Scd30:
    return family == ScanFamily::Scd30;
  case ScanProbe::Scd4x:
    return family == ScanFamily::Scd4x;
  case ScanProbe::Sen5x:
    return family == ScanFamily::Sen5x;
  case ScanProbe::Sps30:
    return family == ScanFamily::Sps30;
  case ScanProbe::Sen6x:
    return family == ScanFamily::Sen6x;
  case ScanProbe::Climate0x40:
  case ScanProbe::ShtPair:
  case ScanProbe::Sensirion0x69:
    return false;
  }
  return false;
}

// Where a group helper may run and which families it tells apart. Each
// group helper talks to fixed addresses, run_probe() sends a ShtPair step
// that is not at 0x44 to 0x45. None is no group helper and fits any row.
[[nodiscard]] constexpr bool group_fits(ScanProbe probe, std::uint8_t address,
                                        ScanFamily family) noexcept {
  switch (probe) {
  case ScanProbe::None:
    return true;
  case ScanProbe::Climate0x40:
    return address == 0x40 &&
           (family == ScanFamily::Sht2x || family == ScanFamily::Hdc1080);
  case ScanProbe::ShtPair:
    return (address == 0x44 || address == 0x45) &&
           (family == ScanFamily::Sht3x || family == ScanFamily::Sht4x);
  case ScanProbe::Sensirion0x69:
    return address == 0x69 &&
           (family == ScanFamily::Sen5x || family == ScanFamily::Sps30);
  case ScanProbe::Bosch:
    return (address == 0x76 || address == 0x77) &&
           (family == ScanFamily::Bme280 || family == ScanFamily::Bme68x ||
            family == ScanFamily::Bmp3xx);
  default:
    return false;
  }
}

} // namespace scan_detail

// Checks a candidate table at build time. Every row must sit at an address
// its family header lists, every address a family header lists must have a
// row, rows must be sorted by address and family with no repeat, rows that
// share a group helper at one address must share their hazards (the group
// helper probes them together), and the family count must match
// scan_family_name(). A broken table stops the build with the name of the
// failed check.
template <std::size_t N>
[[nodiscard]] consteval std::array<ScanRow, N>
scan_checked_table(std::array<ScanRow, N> rows) {
  for (std::uint8_t value = 1; value <= kScanFamilyCount; ++value)
    if (scan_family_name(static_cast<ScanFamily>(value)) == "unknown")
      scan_detail::scan_table_family_count_wrong();
  if (scan_family_name(static_cast<ScanFamily>(kScanFamilyCount + 1)) !=
      "unknown")
    scan_detail::scan_table_family_count_wrong();
  for (std::size_t i = 0; i < N; ++i) {
    const auto &row = rows[i];
    if (row.address > 0x7F)
      scan_detail::scan_table_address_out_of_range();
    if (i > 0) {
      const auto &before = rows[i - 1];
      if (before.address > row.address ||
          (before.address == row.address &&
           std::to_underlying(before.family) >= std::to_underlying(row.family)))
        scan_detail::scan_table_rows_out_of_order();
    }
    if (!scan_detail::contains(scan_family_addresses(row.family), row.address))
      scan_detail::scan_table_row_outside_family();
    if (!scan_detail::solo_fits(row.solo, row.family) ||
        (!row.identifiable && row.group != ScanProbe::None))
      scan_detail::scan_table_probe_wrong();
    if (!scan_detail::group_fits(row.group, row.address, row.family))
      scan_detail::scan_table_group_wrong();
    for (std::size_t j = 0; j < N; ++j)
      if (j != i && rows[j].address == row.address &&
          row.group != ScanProbe::None && rows[j].group == row.group &&
          !(rows[j].hazards == row.hazards))
        scan_detail::scan_table_group_hazards_differ();
  }
  for (std::uint8_t value = 1; value <= kScanFamilyCount; ++value) {
    const auto family = static_cast<ScanFamily>(value);
    for (const auto address : scan_family_addresses(family)) {
      bool found = false;
      for (const auto &row : rows)
        found = found || (row.family == family && row.address == address);
      if (!found)
        scan_detail::scan_table_family_address_missing();
    }
  }
  return rows;
}

// Every (address, family) pair, sorted by address. The hazards of each
// row come from the comment at the family's identify() and at the helper in
// `group`, see ScanHazard.
inline constexpr auto kScanTable = scan_checked_table(std::array<ScanRow, 28>{{
    // LTR553 at 0x23. PART_ID then MANUFAC_ID, read only (ltr553.h). An
    // LTR-559 reads the same bytes, so a match names the LTR-553 or LTR-559
    // pair and never which one.
    {.address = 0x23,
     .family = ScanFamily::Ltr553,
     .solo = ScanProbe::Ltr553,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    // MAX17048 at 0x36. Its VERSION register does not name the part and the
    // datasheet gives no id register, so no read tells it from another
    // part at 0x36. Declared only, then confirmed by one VERSION read.
    {.address = 0x36,
     .family = ScanFamily::Max17048,
     .solo = ScanProbe::Max17048Version,
     .group = ScanProbe::None,
     .hazards = {},
     .identifiable = false},
    // AHT at 0x38. Nothing read-only names it, aht2x.h. Declared only, then
    // confirmed by one status read.
    {.address = 0x38,
     .family = ScanFamily::Aht2x,
     .solo = ScanProbe::Aht2xStatus,
     .group = ScanProbe::None,
     .hazards = {},
     .identifiable = false},
    // An INA219 at 0x40 to 0x4F gets no full register write from these
    // probes (climate_identify.h), so it is no hazard here.
    {.address = 0x40,
     .family = ScanFamily::Sht2x,
     .solo = ScanProbe::Sht2x,
     .group = ScanProbe::Climate0x40,
     .hazards = {ScanHazard::RegisterCodec, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x40,
     .family = ScanFamily::Hdc1080,
     .solo = ScanProbe::Hdc1080,
     .group = ScanProbe::Climate0x40,
     .hazards = {ScanHazard::RegisterCodec, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    // A Si7013 with AD0 high, sht2x.h.
    {.address = 0x41,
     .family = ScanFamily::Sht2x,
     .solo = ScanProbe::Sht2x,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::RegisterCodec, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x44,
     .family = ScanFamily::Sht3x,
     .solo = ScanProbe::Sht3x,
     .group = ScanProbe::ShtPair,
     .hazards = {ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x44,
     .family = ScanFamily::Sht4x,
     .solo = ScanProbe::Sht4x,
     .group = ScanProbe::ShtPair,
     .hazards = {ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x45,
     .family = ScanFamily::Sht3x,
     .solo = ScanProbe::Sht3x,
     .group = ScanProbe::ShtPair,
     .hazards = {ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x45,
     .family = ScanFamily::Sht4x,
     .solo = ScanProbe::Sht4x,
     .group = ScanProbe::ShtPair,
     .hazards = {ScanHazard::ByteRegisterPart},
     .identifiable = true},
    // At 0x46 each probe disturbs the other family, so each one runs only
    // when the board rules the other out. No group helper exists.
    {.address = 0x46,
     .family = ScanFamily::Sht4x,
     .solo = ScanProbe::Sht4x,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::Bmp5xxAt0x46},
     .identifiable = true},
    {.address = 0x46,
     .family = ScanFamily::Bmp5xx,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::Sht4xAt0x46},
     .identifiable = true},
    // bosch_identify.h did not survey other parts at 0x47. The probe only
    // reads registers 0x01 and 0x02.
    {.address = 0x47,
     .family = ScanFamily::Bmp5xx,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    // An ADXL345 at 0x53 is no hazard. Its DEVID at 0x00 reads 0xE5, so the
    // probe stops before its forbidden register 0x01 (ens160.h).
    {.address = 0x52,
     .family = ScanFamily::Ens160,
     .solo = ScanProbe::Ens160,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    {.address = 0x53,
     .family = ScanFamily::Ens160,
     .solo = ScanProbe::Ens160,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    // The SGP40 and SGP41 give no product id, so a serial with good CRCs
    // names the family with the member unknown, sgp4x.h.
    {.address = 0x59,
     .family = ScanFamily::Sgp4x,
     .solo = ScanProbe::Sgp4x,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::GpioExpander, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x5D,
     .family = ScanFamily::Sfa30,
     .solo = ScanProbe::Sfa30,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::StLpsBarometer, ScanHazard::UncheckedNeighbour,
                 ScanHazard::ByteRegisterPart},
     .identifiable = true},
    // An MCP4725 ignores the SCD30 command byte 0xD1, scd30.h.
    {.address = 0x61,
     .family = ScanFamily::Scd30,
     .solo = ScanProbe::Scd30,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x62,
     .family = ScanFamily::Scd4x,
     .solo = ScanProbe::Scd4x,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::Mcp4725Dac, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x69,
     .family = ScanFamily::Sen5x,
     .solo = ScanProbe::Sen5x,
     .group = ScanProbe::Sensirion0x69,
     .hazards = {ScanHazard::Imu, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x69,
     .family = ScanFamily::Sps30,
     .solo = ScanProbe::Sps30,
     .group = ScanProbe::Sensirion0x69,
     .hazards = {ScanHazard::Imu, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    {.address = 0x6B,
     .family = ScanFamily::Sen6x,
     .solo = ScanProbe::Sen6x,
     .group = ScanProbe::None,
     .hazards = {ScanHazard::Imu, ScanHazard::ByteRegisterPart},
     .identifiable = true},
    // identify_bosch() tells the three families apart from 0xD0 and 0x00.
    // The TE MS5611 at 0x76 and 0x77 was not surveyed (bosch_identify.h).
    {.address = 0x76,
     .family = ScanFamily::Bme280,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::Bosch,
     .hazards = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    {.address = 0x76,
     .family = ScanFamily::Bme68x,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::Bosch,
     .hazards = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    {.address = 0x76,
     .family = ScanFamily::Bmp3xx,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::Bosch,
     .hazards = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    {.address = 0x77,
     .family = ScanFamily::Bme280,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::Bosch,
     .hazards = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    {.address = 0x77,
     .family = ScanFamily::Bme68x,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::Bosch,
     .hazards = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour},
     .identifiable = true},
    {.address = 0x77,
     .family = ScanFamily::Bmp3xx,
     .solo = ScanProbe::Bosch,
     .group = ScanProbe::Bosch,
     .hazards = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour},
     .identifiable = true},
}});

inline constexpr std::size_t kScanRowCount = kScanTable.size();

// How many distinct addresses the table holds, so the most parts one scan
// can find.
inline constexpr std::size_t kScanAddressCount = [] {
  std::size_t count = 0;
  for (std::size_t i = 0; i < kScanTable.size(); ++i)
    if (i == 0 || kScanTable[i].address != kScanTable[i - 1].address)
      ++count;
  return count;
}();

// A part the board says sits at `address`. `variant` is a value of the
// family's variant enum, or 0 when the board does not name the member. The
// AHT family needs it, its driver cannot run without one.
struct ScanDeclared {
  std::uint8_t address = 0;
  ScanFamily family = ScanFamily::Ltr553;
  std::uint8_t variant = 0;
};

// Which family to ask first at a shared address. Only a group helper with
// a choice of order takes it, today identify_sensirion_0x69() at 0x69.
struct ScanPreference {
  std::uint8_t address = 0;
  ScanFamily first = ScanFamily::Sen5x;
};

// Warm-boot prepare helpers. Each writes to the device and is off unless
// the board turns it on. They run only where the planner probes that
// family anyway.
//  - scd4x runs Scd4x::prepare_after_warm_boot(scd4x_wake_up), wake up and
//    stop periodic measurement with 530 ms of waits (scd4x.h). Without it a
//    sensor left measuring by an earlier boot most likely NACKs
//    identify(), which looks like an empty address (scd4x.h).
//  - sen6x runs Sen6x::stop_after_warm_reboot(), Stop Measurement and a
//    1400 ms wait (sen6x.h). It needs I2cScanIo::millis. The clock is read
//    right before the stop and kept in ScanReport::sen6x_stopped_ms. On a
//    SEN63C, a SEN69C or an unknown variant the board's own driver must not
//    start measuring before Sen6x::kCo2ConditioningMs after it (sen6x.h 4.8.1),
//    because its own Sen6x instance did not see the stop.
// A sleeping SPS30 has its I2C interface off and reads as NoAnswer
// (sps30.h). The planner never wakes it, call Sps30::wake_up() first. An
// SHT3x left in periodic mode refuses the serial read (sht3x.h). The
// planner never sends it a break.
struct ScanWarmBoot {
  bool scd4x = false;
  bool scd4x_wake_up = true;
  bool sen6x = false;
};

// What the board knows about its bus. Every span must outlive the call.
struct ScanBoard {
  std::span<const std::uint8_t> reserved{}; // never touched
  ScanHazardSet absent{};                   // hazards the board rules out
  // Families never probed for. An excluded family may still be on the
  // bus, so every other family at its addresses is skipped too, because
  // their probes would reach it. A declaration at an address wins over that.
  ScanFamilySet excluded{};
  std::span<const ScanDeclared> declared{};
  std::span<const ScanPreference> preferences{};
  ScanWarmBoot warm_boot{};
};

// Why plan_scan() refused a board.
enum class [[nodiscard]] ScanPlanError : std::uint8_t {
  AddressOutOfRange = 1,     // a reserved, declared or preferred address
                             // above 0x7F
  DeclaredOutsideFamily = 2, // not an address of that family, or no family
  DeclaredTwice = 3,         // two declarations at one address
  DeclaredReserved = 4,      // a declared address is also reserved
  DeclaredExcluded = 5,      // a declared family is also excluded
  // Not a value of the family's variant enum, or a member that cannot sit
  // at the declared address, such as an SHT21 at 0x41 (sht2x.h).
  VariantInvalid = 6,
  VariantRequired = 7,   // the AHT family without its variant
  PreferenceInvalid = 8, // no choice of order at that address for it
};

[[nodiscard]] constexpr const char *
scan_plan_error_name(ScanPlanError error) noexcept {
  switch (error) {
  case ScanPlanError::AddressOutOfRange:
    return "address-out-of-range";
  case ScanPlanError::DeclaredOutsideFamily:
    return "declared-outside-family";
  case ScanPlanError::DeclaredTwice:
    return "declared-twice";
  case ScanPlanError::DeclaredReserved:
    return "declared-reserved";
  case ScanPlanError::DeclaredExcluded:
    return "declared-excluded";
  case ScanPlanError::VariantInvalid:
    return "variant-invalid";
  case ScanPlanError::VariantRequired:
    return "variant-required";
  case ScanPlanError::PreferenceInvalid:
    return "preference-invalid";
  }
  return "unknown";
}

// Why a pair of kScanTable was not probed. The numbers never change once
// released. 0 is never used.
enum class ScanSkipReason : std::uint8_t {
  Reserved = 1,        // the board owns the address
  HazardPossible = 2,  // ScanSkip::hazard may sit there
  NotIdentifiable = 3, // no read names this family, declare it
  Declared = 4,        // the board declared another family there
  // The board excluded this family, or another family at this address.
  NotAllowedByBoard = 5,
};

[[nodiscard]] constexpr std::string_view
scan_skip_reason_name(ScanSkipReason reason) noexcept {
  switch (reason) {
  case ScanSkipReason::Reserved:
    return "reserved";
  case ScanSkipReason::HazardPossible:
    return "hazard-possible";
  case ScanSkipReason::NotIdentifiable:
    return "not-identifiable";
  case ScanSkipReason::Declared:
    return "declared";
  case ScanSkipReason::NotAllowedByBoard:
    return "not-allowed-by-board";
  }
  return "unknown";
}

struct ScanSkip {
  std::uint8_t address = 0;
  ScanFamily family = ScanFamily::Ltr553;
  ScanSkipReason reason = ScanSkipReason::Reserved;
  // The lowest numbered hazard not ruled out, for HazardPossible only.
  std::optional<ScanHazard> hazard{};
};

// One step of a plan, one helper call at one address.
struct ScanStep {
  std::uint8_t address = 0;
  ScanProbe probe = ScanProbe::None;
  ScanBusAction action = ScanBusAction::None;
  ScanFamilySet families{}; // the rows this step covers
  // Sensirion0x69 only, the family asked first.
  std::optional<ScanFamily> first{};
  // Set when the board declared the part. `declared_variant` is 0 when the
  // board did not name the member.
  std::optional<ScanFamily> declared{};
  std::uint8_t declared_variant = 0;
  // Run the warm-boot prepare of ScanWarmBoot before this step, and for
  // an SCD4x whether it sends wake_up first.
  bool prepare = false;
  bool prepare_wake_up = true;
};

// The ordered steps and every skipped pair, in table order.
struct ScanPlan {
  std::array<ScanStep, kScanRowCount> steps{};
  std::size_t step_count = 0;
  std::array<ScanSkip, kScanRowCount> skips{};
  std::size_t skip_count = 0;

  [[nodiscard]] constexpr std::span<const ScanStep> step_list() const noexcept {
    return std::span<const ScanStep>(steps).first(step_count);
  }
  [[nodiscard]] constexpr std::span<const ScanSkip> skip_list() const noexcept {
    return std::span<const ScanSkip>(skips).first(skip_count);
  }
  // The skip of one pair, empty when it was not skipped.
  [[nodiscard]] constexpr std::optional<ScanSkip>
  skip_of(std::uint8_t address, ScanFamily family) const noexcept {
    for (const auto &skip : skip_list())
      if (skip.address == address && skip.family == family)
        return skip;
    return std::nullopt;
  }
};

namespace scan_detail {

[[nodiscard]] constexpr std::optional<ScanDeclared>
declared_at(std::span<const ScanDeclared> declared,
            std::uint8_t address) noexcept {
  for (const auto &entry : declared)
    if (entry.address == address)
      return entry;
  return std::nullopt;
}

[[nodiscard]] constexpr bool family_at(ScanFamily family,
                                       std::uint8_t address) noexcept {
  for (const auto &row : kScanTable)
    if (row.family == family && row.address == address)
      return true;
  return false;
}

// A declared member must be able to use the declared address. Only the
// SHT2x family ties an address to a member, 0x41 is a Si7013 with AD0 high
// (sht2x.h). A declaration lifts the hazards of its address, so a wrong
// member there would let a write through that the board did not mean.
[[nodiscard]] constexpr bool
scan_variant_fits_address(ScanFamily family, std::uint8_t variant,
                          std::uint8_t address) noexcept {
  if (family != ScanFamily::Sht2x)
    return true;
  return Sht2x::valid_address(address, static_cast<Sht2xVariant>(variant));
}

[[nodiscard]] constexpr std::expected<void, ScanPlanError>
check_board(const ScanBoard &board) noexcept {
  for (const auto address : board.reserved)
    if (address > 0x7F)
      return std::unexpected(ScanPlanError::AddressOutOfRange);
  for (std::size_t i = 0; i < board.declared.size(); ++i) {
    const auto &entry = board.declared[i];
    if (entry.address > 0x7F)
      return std::unexpected(ScanPlanError::AddressOutOfRange);
    if (!family_at(entry.family, entry.address))
      return std::unexpected(ScanPlanError::DeclaredOutsideFamily);
    for (std::size_t j = 0; j < i; ++j)
      if (board.declared[j].address == entry.address)
        return std::unexpected(ScanPlanError::DeclaredTwice);
    if (contains(board.reserved, entry.address))
      return std::unexpected(ScanPlanError::DeclaredReserved);
    if (board.excluded.has(entry.family))
      return std::unexpected(ScanPlanError::DeclaredExcluded);
    if (entry.variant != 0 &&
        (!scan_variant_valid(entry.family, entry.variant) ||
         !scan_variant_fits_address(entry.family, entry.variant,
                                    entry.address)))
      return std::unexpected(ScanPlanError::VariantInvalid);
    if (entry.variant == 0 && entry.family == ScanFamily::Aht2x)
      return std::unexpected(ScanPlanError::VariantRequired);
  }
  for (const auto &preference : board.preferences) {
    if (preference.address > 0x7F)
      return std::unexpected(ScanPlanError::AddressOutOfRange);
    bool fits = false;
    for (const auto &row : kScanTable)
      fits = fits || (row.address == preference.address &&
                      row.family == preference.first &&
                      row.group == ScanProbe::Sensirion0x69);
    if (!fits)
      return std::unexpected(ScanPlanError::PreferenceInvalid);
  }
  return {};
}

// Step order, smallest first. Steps at different addresses run in address
// order. No probe at one address changes a device at another, with one
// exception. A probe at 0x76 or 0x77 changes the channels of an I2C switch
// there, and that probe runs only when the board ruled such a switch out.
// Inside one address two rules apply.
// Rule 1. Less intrusive bus actions go first (ScanBusAction order). A
// read leaves a device as it was, a register pointer write moves only a
// pointer, and a command write may start work on a device that does not
// list it. When a less intrusive probe finds its part, the more intrusive
// one never runs (run_scan() stops at a found part). At 0x46 this puts the
// BMP5xx register reads before the SHT4x command 0x89. Both run only when
// the board ruled out Sht4xAt0x46 and Bmp5xxAt0x46, which says neither part
// sits at 0x46. So the order is sound either way, and it matters only for
// a board whose promise is wrong. A board with a part at 0x46 declares it,
// and then only that family's probe runs there.
// Rule 2. Then by probe number, so a plan is the same on every build.
[[nodiscard]] constexpr bool step_before(const ScanStep &a,
                                         const ScanStep &b) noexcept {
  if (a.address != b.address)
    return a.address < b.address;
  if (a.action != b.action)
    return std::to_underlying(a.action) < std::to_underlying(b.action);
  return std::to_underlying(a.probe) < std::to_underlying(b.probe);
}

// True when a family the board excluded has a row at `address`.
[[nodiscard]] constexpr bool excluded_at(ScanFamilySet excluded,
                                         std::uint8_t address) noexcept {
  for (const auto &row : kScanTable)
    if (row.address == address && excluded.has(row.family))
      return true;
  return false;
}

[[nodiscard]] constexpr bool prepares(const ScanBoard &board,
                                      ScanProbe probe) noexcept {
  return (probe == ScanProbe::Scd4x && board.warm_boot.scd4x) ||
         (probe == ScanProbe::Sen6x && board.warm_boot.sen6x);
}

} // namespace scan_detail

// Builds the plan for a board. Usable in a constant expression, so a board
// can check its plan with static_assert. Each pair of kScanTable gets the
// first reason that applies, in this order. Reserved, Declared (another
// family declared there), NotAllowedByBoard (the family is excluded, or,
// when nothing is declared there, another family at its address is),
// NotIdentifiable (not declared), HazardPossible (not declared). The pairs left
// become steps. Several pairs at one address that share a group helper become
// one step of that helper. A pair alone at its address uses its solo helper.
[[nodiscard]] constexpr std::expected<ScanPlan, ScanPlanError>
plan_scan(const ScanBoard &board) noexcept {
  if (const auto checked = scan_detail::check_board(board); !checked)
    return std::unexpected(checked.error());
  ScanPlan plan;
  std::array<bool, kScanRowCount> eligible{};
  for (std::size_t i = 0; i < kScanRowCount; ++i) {
    const auto &row = kScanTable[i];
    const auto declared = scan_detail::declared_at(board.declared, row.address);
    ScanSkip skip{.address = row.address,
                  .family = row.family,
                  .reason = ScanSkipReason::Reserved,
                  .hazard = std::nullopt};
    if (scan_detail::contains(board.reserved, row.address)) {
      skip.reason = ScanSkipReason::Reserved;
    } else if (declared && declared->family != row.family) {
      skip.reason = ScanSkipReason::Declared;
    } else if (board.excluded.has(row.family)) {
      skip.reason = ScanSkipReason::NotAllowedByBoard;
    } else if (declared) {
      eligible[i] = true;
      continue;
    } else if (scan_detail::excluded_at(board.excluded, row.address)) {
      skip.reason = ScanSkipReason::NotAllowedByBoard;
    } else if (!row.identifiable) {
      skip.reason = ScanSkipReason::NotIdentifiable;
    } else if (const auto hazard = row.hazards.first_not_in(board.absent);
               hazard) {
      skip.reason = ScanSkipReason::HazardPossible;
      skip.hazard = hazard;
    } else {
      eligible[i] = true;
      continue;
    }
    plan.skips[plan.skip_count++] = skip;
  }

  for (std::size_t i = 0; i < kScanRowCount; ++i) {
    if (!eligible[i])
      continue;
    const auto &row = kScanTable[i];
    std::size_t sharing = 0;
    for (std::size_t j = 0; j < kScanRowCount; ++j)
      if (eligible[j] && kScanTable[j].address == row.address &&
          row.group != ScanProbe::None && kScanTable[j].group == row.group)
        ++sharing;
    const ScanProbe probe = sharing >= 2 ? row.group : row.solo;
    // One step per (address, helper). A later row of the same group joins
    // the step the first row made.
    bool joined = false;
    for (std::size_t s = 0; s < plan.step_count; ++s) {
      auto &step = plan.steps[s];
      if (step.address == row.address && step.probe == probe) {
        step.families.add(row.family);
        joined = true;
      }
    }
    if (joined)
      continue;
    const auto declared = scan_detail::declared_at(board.declared, row.address);
    ScanStep step{.address = row.address,
                  .probe = probe,
                  .action = scan_probe_action(probe),
                  .families = {row.family},
                  .first = std::nullopt,
                  .declared = std::nullopt,
                  .declared_variant = 0,
                  .prepare = scan_detail::prepares(board, probe),
                  .prepare_wake_up = board.warm_boot.scd4x_wake_up};
    if (declared) {
      step.declared = declared->family;
      step.declared_variant = declared->variant;
    }
    if (probe == ScanProbe::Sensirion0x69) {
      step.first = ScanFamily::Sen5x;
      for (const auto &preference : board.preferences)
        if (preference.address == row.address)
          step.first = preference.first;
    }
    plan.steps[plan.step_count++] = step;
  }

  // Insertion sort, the plan is small and this stays constexpr.
  for (std::size_t i = 1; i < plan.step_count; ++i) {
    const ScanStep moving = plan.steps[i];
    std::size_t j = i;
    while (j > 0 && scan_detail::step_before(moving, plan.steps[j - 1])) {
      plan.steps[j] = plan.steps[j - 1];
      --j;
    }
    plan.steps[j] = moving;
  }
  return plan;
}

// The bus for run_scan(). One callback call is one whole I2C transaction to
// a 7-bit address, and each returns false on any NACK or bus error. `read`
// also fails when it got fewer bytes than asked.
//  - `write` sends `data` after the address header, then a stop.
//  - `read` fills `data`, then a stop.
//  - `write_read` sends `out`, then a repeated start, then fills `in`. The
//    Bosch, ENS160 and MAX17048 register reads use it. The climate and
//    Sensirion families use `write` and `read`.
//  - `delay_ms` blocks the calling task.
//  - `probe`, optional, sends the address header with the write bit and
//    nothing else, then a stop, and returns true on an ACK. That is the
//    SMBus Quick Command (SMBus specification 3.3, 6.5.1), which some
//    SMBus devices take as a command to turn a function on or off. Leave
//    it empty when the bus may hold such a device. With it, an address
//    whose header gets a NACK skips its identify steps. A warm-boot
//    prepare runs before the probe, so an address with a prepare still gets
//    that traffic.
//  - `millis`, a monotonic millisecond clock. Required when the plan stops
//    a SEN6x after a warm boot, unused otherwise.
// A Sensirion SCD30 stretches the clock up to 150 ms (scd30.h). Set the
// controller timeout for that before a scan that may reach 0x61.
struct I2cScanIo {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  bool (*write_read)(void *context, std::uint8_t address,
                     std::span<const std::uint8_t> out,
                     std::span<std::uint8_t> in) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
  bool (*probe)(void *context, std::uint8_t address) = nullptr;
  std::uint32_t (*millis)(void *context) = nullptr;
};

enum class [[nodiscard]] ScanRunError : std::uint8_t {
  IoUnset = 1, // write, read, write_read or delay_ms missing, no bus traffic
  // The plan stops a SEN6x after a warm boot and `millis` is missing, no
  // bus traffic. The stop time is a real clock reading, never 0.
  ClockUnset = 2,
};

[[nodiscard]] constexpr const char *
scan_run_error_name(ScanRunError error) noexcept {
  switch (error) {
  case ScanRunError::IoUnset:
    return "io-unset";
  case ScanRunError::ClockUnset:
    return "clock-unset";
  }
  return "unknown";
}

// What one step learned. The numbers never change once released. 0 is
// never used.
enum class ScanOutcome : std::uint8_t {
  Found = 1,     // a part was identified, its member may be unknown
  Confirmed = 2, // a declared part answered its confirm read
  // The device names another family or member than the board declared.
  // The found entry holds what the device said.
  Conflict = 3,
  // No transaction of the step succeeded, most often an empty address.
  NoAnswer = 4,
  // Something answered, but no reply fits a family of the step, or a later
  // transaction failed. The helper's error stays in the detail.
  Unrecognized = 5,
  // The Bosch id registers name two families, bosch_identify.h. The board
  // can declare the family to settle it.
  Ambiguous = 6,
  Resolved = 7, // not run, an earlier step found the part at this address
};

[[nodiscard]] constexpr std::string_view
scan_outcome_name(ScanOutcome outcome) noexcept {
  switch (outcome) {
  case ScanOutcome::Found:
    return "found";
  case ScanOutcome::Confirmed:
    return "confirmed";
  case ScanOutcome::Conflict:
    return "conflict";
  case ScanOutcome::NoAnswer:
    return "no-answer";
  case ScanOutcome::Unrecognized:
    return "unrecognized";
  case ScanOutcome::Ambiguous:
    return "ambiguous";
  case ScanOutcome::Resolved:
    return "resolved";
  }
  return "unknown";
}

// Up to 32 printable characters, NUL terminated, as the Sensirion text
// replies give them.
struct ScanText {
  std::array<char, 33> chars{};
  std::size_t size = 0;
  [[nodiscard]] constexpr std::string_view view() const noexcept {
    return {chars.data(), size};
  }
  [[nodiscard]] constexpr const char *c_str() const noexcept {
    return chars.data();
  }
};

struct ScanVersion {
  std::uint8_t major = 0;
  std::uint8_t minor = 0;
  friend constexpr bool operator==(const ScanVersion &,
                                   const ScanVersion &) = default;
};

// One part on the bus. Each optional is set only when the family's
// identity carries it and its read worked.
struct ScanFound {
  std::uint8_t address = 0;
  ScanFamily family = ScanFamily::Ltr553;
  // The value of the family's variant enum, 0 for a family member whose
  // variant is not known. Never a guess. MAX17048 and LTR553 have no
  // variant enum and are always 0.
  std::uint8_t variant = 0;
  // True when the part or its member came from the board declaration
  // rather than from the device.
  bool declared = false;
  // SGP4x, SCD4x, SHT3x, SHT4x, SHT2x family and HDC1080 serial numbers.
  std::optional<std::uint64_t> serial{};
  // SEN6x, SEN5x and SPS30 serial numbers, and the SFA30 device marking.
  std::optional<ScanText> serial_text{};
  // SEN6x, SEN5x, SPS30 and SCD30 firmware, and a Si70xx firmware revision
  // as 1.0 or 2.0 (sht2x.h).
  std::optional<ScanVersion> firmware{};
  // The id word the part gave. The Bosch chip id, the ENS160 PART_ID, the
  // SCD4x variant word, the HDC1080 device id, the LTR553 PART_ID or the
  // MAX17048 VERSION.
  std::optional<std::uint16_t> id{};
  // The Bosch REV_ID, the raw Si70xx firmware revision byte, or the LTR553
  // revision, bits 3:0 of PART_ID.
  std::optional<std::uint8_t> revision{};
};

struct ScanStepResult {
  std::uint8_t address = 0;
  ScanProbe probe = ScanProbe::None;
  ScanOutcome outcome = ScanOutcome::NoAnswer;
  // The raw value of the error the step's helper returned, 0 when it
  // returned none. Which enum it belongs to follows from `probe`
  // (Climate0x40 and ShtPair give ClimateIdentifyError, Bosch gives
  // BoschIdentifyError, Sensirion0x69 gives Sensirion0x69Error, the others
  // the error of their family).
  std::uint8_t detail = 0;
};

struct ScanReport {
  std::array<ScanFound, kScanAddressCount> found{};
  std::size_t found_count = 0;
  std::array<ScanStepResult, kScanRowCount> steps{};
  std::size_t step_count = 0;
  // The I2cScanIo::millis reading taken right before a SEN6x warm-boot
  // stop, see ScanWarmBoot.
  std::optional<std::uint32_t> sen6x_stopped_ms{};

  [[nodiscard]] constexpr std::span<const ScanFound>
  found_list() const noexcept {
    return std::span<const ScanFound>(found).first(found_count);
  }
  [[nodiscard]] constexpr std::span<const ScanStepResult>
  step_list() const noexcept {
    return std::span<const ScanStepResult>(steps).first(step_count);
  }
  [[nodiscard]] constexpr std::optional<ScanFound>
  found_at(std::uint8_t address) const noexcept {
    for (const auto &entry : found_list())
      if (entry.address == address)
        return entry;
    return std::nullopt;
  }
};

namespace scan_detail {

// The same callbacks under each family's own Io type. The Sensirion and
// climate Io structs share the shape of I2cScanIo's first three callbacks.
template <typename Io>
[[nodiscard]] constexpr Io command_io(const I2cScanIo &io) noexcept {
  return Io{.context = io.context,
            .write = io.write,
            .read = io.read,
            .delay_ms = io.delay_ms};
}

// A register read is the register number written, then a repeated start
// and the read.
inline bool register_read(void *context, std::uint8_t address, std::uint8_t reg,
                          std::span<std::uint8_t> data) noexcept {
  const auto &io = *static_cast<const I2cScanIo *>(context);
  const std::array<std::uint8_t, 1> pointer{reg};
  return io.write_read(io.context, address, pointer, data);
}

// Read only views. The planner never writes a register, so `write` stays
// empty and a driver call that writes fails with IoUnset. The context is
// the caller's I2cScanIo, which outlives the run_scan() call that made
// the view. register_read() only reads it.
[[nodiscard]] inline BoschIo bosch_io(const I2cScanIo &io) noexcept {
  return {.context = const_cast<I2cScanIo *>(&io),
          .read = register_read,
          .write = nullptr};
}
[[nodiscard]] inline Ens160Io ens160_io(const I2cScanIo &io) noexcept {
  return {.context = const_cast<I2cScanIo *>(&io),
          .read = register_read,
          .write = nullptr};
}
[[nodiscard]] inline Max17048Io max17048_io(const I2cScanIo &io) noexcept {
  return {.context = const_cast<I2cScanIo *>(&io),
          .read = register_read,
          .write = nullptr};
}

// The LTR553 id read of the scan. It runs Ltr553::identify(), so the
// check lives in one place, through a read only view that also keeps the
// PART_ID byte it read. A revision other than 0x2 is then reported with
// its byte, the way identify_bosch() keeps the BMP5xx REV_ID. The bus
// traffic is exactly that of identify().
struct Ltr553ScanId {
  std::expected<Ltr553Identity, Ltr553Error> identity =
      std::unexpected(Ltr553Error::IoUnset);
  std::optional<std::uint8_t> part_id; // 0x86, empty when not read
};

struct Ltr553ReadView {
  const I2cScanIo *io = nullptr;
  std::optional<std::uint8_t> part_id;
};

inline bool ltr553_view_read(void *context, std::uint8_t address,
                             std::uint8_t reg,
                             std::span<std::uint8_t> data) noexcept {
  auto &view = *static_cast<Ltr553ReadView *>(context);
  if (!register_read(const_cast<I2cScanIo *>(view.io), address, reg, data))
    return false;
  if (reg == Ltr553::kRegPartId && !data.empty())
    view.part_id = data[0];
  return true;
}

[[nodiscard]] inline Ltr553ScanId
identify_ltr553(const I2cScanIo &io) noexcept {
  Ltr553ReadView view{.io = &io, .part_id = std::nullopt};
  const Ltr553 light(Ltr553Io{.context = &view,
                              .read = ltr553_view_read,
                              .write = nullptr,
                              .delay_ms = nullptr,
                              .millis = nullptr});
  return {.identity = light.identify(), .part_id = view.part_id};
}

template <typename Text>
[[nodiscard]] constexpr ScanText to_text(const Text &text) noexcept {
  ScanText out;
  const auto view = text.view();
  for (std::size_t i = 0; i < view.size() && i < 32; ++i)
    out.chars[i] = view[i];
  out.size = view.size() < 32 ? view.size() : 32;
  return out;
}

[[nodiscard]] constexpr ScanFound found(std::uint8_t address, ScanFamily family,
                                        std::uint8_t variant) noexcept {
  return {.address = address,
          .family = family,
          .variant = variant,
          .declared = false,
          .serial = std::nullopt,
          .serial_text = std::nullopt,
          .firmware = std::nullopt,
          .id = std::nullopt,
          .revision = std::nullopt};
}

// What one helper call gave. `part` is set for Found, Confirmed and
// Conflict.
struct StepAnswer {
  ScanOutcome outcome = ScanOutcome::NoAnswer;
  std::uint8_t detail = 0;
  std::optional<ScanFound> part{};
  // The part's own id rules out filling in the declared member. It named
  // its family and a member or revision the header does not know, or, for
  // an SHT2x, its Si70xx id byte is not the declared Si70xx member's. A
  // declared member never replaces the variant then.
  bool member_unknown = false;
};

template <typename Error>
[[nodiscard]] constexpr StepAnswer failed(ScanOutcome outcome,
                                          Error error) noexcept {
  return {.outcome = outcome,
          .detail = std::to_underlying(error),
          .part = std::nullopt};
}

[[nodiscard]] constexpr StepAnswer found_answer(ScanFound part) noexcept {
  return {.outcome = ScanOutcome::Found, .detail = 0, .part = part};
}

[[nodiscard]] inline ScanFound from_sht3x(const Sht3xIdentity &id) noexcept {
  auto part =
      found(id.address, ScanFamily::Sht3x, std::to_underlying(id.variant));
  part.serial = id.serial;
  return part;
}
[[nodiscard]] inline ScanFound from_sht4x(const Sht4xIdentity &id) noexcept {
  auto part =
      found(id.address, ScanFamily::Sht4x, std::to_underlying(id.variant));
  part.serial = id.serial;
  return part;
}
[[nodiscard]] inline ScanFound from_sht2x(std::uint8_t address,
                                          const Sht2xIdentity &id) noexcept {
  auto part = found(address, ScanFamily::Sht2x, std::to_underlying(id.variant));
  part.serial = id.serial;
  if (id.firmware_revision) {
    part.revision = id.firmware_revision;
    // Si7021-A20 5.4, 0xFF is firmware 1.0 and 0x20 is 2.0.
    part.firmware = *id.firmware_revision == 0x20
                        ? ScanVersion{.major = 2, .minor = 0}
                        : ScanVersion{.major = 1, .minor = 0};
  }
  return part;
}
[[nodiscard]] inline ScanFound
from_hdc1080(const Hdc1080Identity &id) noexcept {
  auto part = found(Hdc1080::kAddress, ScanFamily::Hdc1080,
                    std::to_underlying(id.variant));
  part.serial = id.serial;
  part.id = id.device_id;
  return part;
}

// A Si70xx names itself in SNB_3, the first byte of the second id access
// (Si7021-A20 5.3). Sht2x::identify() reports Sht2xCompatible for any other
// byte, and for a Si70xx byte when the firmware revision read fails. The
// identity keeps SNB_3 in bits 15 to 8 of the serial (Sht2x::serial_from_id).
// A declared Si7013, Si7020 or Si7021 fills in that answer only when SNB_3
// is its own id. Another byte is the part saying it is not that member.
[[nodiscard]] constexpr bool sht2x_rules_out(const Sht2xIdentity &id,
                                             std::uint8_t declared) noexcept {
  if (id.variant != Sht2xVariant::Sht2xCompatible)
    return false;
  const auto snb3 = static_cast<std::uint8_t>((id.serial >> 8) & 0xFFu);
  switch (static_cast<Sht2xVariant>(declared)) {
  case Sht2xVariant::Si7013:
    return snb3 != Sht2x::kIdSi7013;
  case Sht2xVariant::Si7020:
    return snb3 != Sht2x::kIdSi7020;
  case Sht2xVariant::Si7021:
    return snb3 != Sht2x::kIdSi7021;
  default:
    return false;
  }
}

[[nodiscard]] inline StepAnswer from_climate(
    std::expected<ClimateIdentity, ClimateIdentifyError> got) noexcept {
  if (!got)
    return failed(got.error() == ClimateIdentifyError::NoDevice
                      ? ScanOutcome::NoAnswer
                      : ScanOutcome::Unrecognized,
                  got.error());
  if (got->sht3x)
    return found_answer(from_sht3x(*got->sht3x));
  if (got->sht4x)
    return found_answer(from_sht4x(*got->sht4x));
  if (got->sht2x)
    return found_answer(from_sht2x(got->address, *got->sht2x));
  if (got->hdc1080)
    return found_answer(from_hdc1080(*got->hdc1080));
  return failed(ScanOutcome::Unrecognized, ClimateIdentifyError::Unrecognized);
}

[[nodiscard]] constexpr std::pair<ScanFamily, std::uint8_t>
from_bosch_variant(BoschVariant variant) noexcept {
  switch (variant) {
  case BoschVariant::Bmp280:
    return {ScanFamily::Bme280, std::to_underlying(Bme280Variant::Bmp280)};
  case BoschVariant::Bme280:
    return {ScanFamily::Bme280, std::to_underlying(Bme280Variant::Bme280)};
  case BoschVariant::Bme680:
    return {ScanFamily::Bme68x, std::to_underlying(Bme68xVariant::Bme680)};
  case BoschVariant::Bme688:
    return {ScanFamily::Bme68x, std::to_underlying(Bme68xVariant::Bme688)};
  case BoschVariant::Bmp388:
    return {ScanFamily::Bmp3xx, std::to_underlying(Bmp3xxVariant::Bmp388)};
  case BoschVariant::Bmp390:
    return {ScanFamily::Bmp3xx, std::to_underlying(Bmp3xxVariant::Bmp390)};
  case BoschVariant::Bmp581:
    return {ScanFamily::Bmp5xx, std::to_underlying(Bmp5xxVariant::Bmp581)};
  case BoschVariant::Bmp585:
    return {ScanFamily::Bmp5xx, std::to_underlying(Bmp5xxVariant::Bmp585)};
  }
  return {ScanFamily::Bme280, 0};
}

// The answer of the declared Bosch family's own identify(), which reads
// only that family's id registers. A BME68x whose chip id the helper read
// as 0x61 and whose variant_id names no member is that family with variant
// 0 and UnknownVariant in the detail. A failed or other chip id names
// nothing. Empty when the helper names no part of the family.
[[nodiscard]] inline std::optional<StepAnswer>
bosch_family_part(const BoschIo &bosch, std::uint8_t address,
                  ScanFamily family) noexcept {
  const auto make = [&](std::uint8_t variant, std::uint8_t chip_id) {
    auto part = found(address, family, variant);
    part.id = chip_id;
    return part;
  };
  switch (family) {
  case ScanFamily::Bme280:
    if (const auto id = Bme280::identify(bosch, address); id)
      return found_answer(make(std::to_underlying(id->variant), id->chip_id));
    break;
  case ScanFamily::Bme68x: {
    const auto id = Bme68x::identify(bosch, address);
    if (id)
      return found_answer(make(std::to_underlying(id->variant), id->chip_id));
    if (id.error() == Bme68xError::UnknownVariant) {
      auto answer = found_answer(make(0, Bme68x::kChipId));
      answer.detail = std::to_underlying(BoschIdentifyError::UnknownVariant);
      answer.member_unknown = true;
      return answer;
    }
    break;
  }
  case ScanFamily::Bmp3xx:
    if (const auto id = Bmp3xx::identify(bosch, address); id) {
      auto part = make(std::to_underlying(id->variant), id->chip_id);
      part.revision = id->rev_id;
      return found_answer(part);
    }
    break;
  case ScanFamily::Bmp5xx:
    if (const auto id = Bmp5xx::identify(bosch, address); id) {
      auto part = make(std::to_underlying(id->variant), id->chip_id);
      part.revision = id->rev_id;
      return found_answer(part);
    }
    break;
  default:
    break;
  }
  return std::nullopt;
}

[[nodiscard]] inline StepAnswer run_bosch(const I2cScanIo &io,
                                          const ScanStep &step) noexcept {
  const auto bosch = bosch_io(io);
  const auto result = identify_bosch(bosch, step.address);
  if (!result.identity) {
    const auto error = result.identity.error();
    // The id registers name two families. A declared family settles it
    // with its own identify(). The family came from the board, so the part
    // is marked declared and the step keeps Ambiguous in its detail.
    // An unknown member found that way keeps UnknownVariant instead.
    if (error == BoschIdentifyError::Ambiguous) {
      if (step.declared) {
        if (auto answer =
                bosch_family_part(bosch, step.address, *step.declared)) {
          answer->part->declared = true;
          if (!answer->member_unknown)
            answer->detail = std::to_underlying(error);
          return *answer;
        }
      }
      return failed(ScanOutcome::Ambiguous, error);
    }
    // A read of the shared sequence failed, so it saw no id that names
    // another family. A declared family still gets its own identify(),
    // which needs only its own id registers. A BME280 with a good 0xD0 is
    // found even when 0x00 does not read. The detail keeps ReadFailed.
    if (error == BoschIdentifyError::ReadFailed && step.declared) {
      if (auto answer =
              bosch_family_part(bosch, step.address, *step.declared)) {
        if (!answer->member_unknown)
          answer->detail = std::to_underlying(error);
        return *answer;
      }
    }
    // The chip id named the family, and the member or revision is not one
    // the header knows. The family is reported with variant 0 and the
    // error stays in the detail. A BME68x variant_id that names no member,
    // or a BMP5xx REV_ID other than 0x32.
    if (error == BoschIdentifyError::UnknownVariant ||
        error == BoschIdentifyError::UnknownRevision) {
      const bool bmp5xx = error == BoschIdentifyError::UnknownRevision;
      auto part = found(step.address,
                        bmp5xx ? ScanFamily::Bmp5xx : ScanFamily::Bme68x, 0);
      part.id = bmp5xx ? result.bytes.reg_01 : result.bytes.reg_d0;
      part.revision = bmp5xx ? result.bytes.reg_02 : std::nullopt;
      auto answer = found_answer(part);
      answer.detail = std::to_underlying(error);
      answer.member_unknown = true;
      return answer;
    }
    // ReadFailed before any byte came back is an empty address, or a part
    // that refused the first read.
    const bool first_read = !result.bytes.reg_d0 && !result.bytes.reg_01;
    return failed(error == BoschIdentifyError::ReadFailed && first_read
                      ? ScanOutcome::NoAnswer
                      : ScanOutcome::Unrecognized,
                  error);
  }
  const auto [family, variant] = from_bosch_variant(result.identity->variant);
  auto part = found(step.address, family, variant);
  part.id = result.identity->chip_id;
  part.revision = result.identity->rev_id;
  return found_answer(part);
}

// The warm-boot prepare of a step. The result is not used, because a NACK
// here does not prove the sensor absent (scd4x.h, sen6x.h). identify()
// decides afterwards.
inline void run_prepare(const I2cScanIo &io, const ScanStep &step,
                        ScanReport &report) noexcept {
  if (!step.prepare)
    return;
  if (step.probe == ScanProbe::Scd4x) {
    Scd4x scd4x(command_io<Scd4xIo>(io));
    static_cast<void>(scd4x.prepare_after_warm_boot(step.prepare_wake_up));
  } else if (step.probe == ScanProbe::Sen6x) {
    // run_scan() refused a plan with this prepare and no clock.
    const std::uint32_t now_ms = io.millis(io.context);
    Sen6x sen6x(command_io<Sen6xIo>(io));
    static_cast<void>(sen6x.stop_after_warm_reboot(now_ms));
    report.sen6x_stopped_ms = now_ms;
  }
}

[[nodiscard]] inline StepAnswer run_sen6x(const I2cScanIo &io,
                                          const ScanStep &step) noexcept {
  Sen6x sen6x(command_io<Sen6xIo>(io));
  const auto id = sen6x.identify();
  if (!id)
    return failed(id.error() == Sen6xError::WriteNack
                      ? ScanOutcome::NoAnswer
                      : ScanOutcome::Unrecognized,
                  id.error());
  auto part = found(step.address, ScanFamily::Sen6x,
                    id->variant ? std::to_underlying(*id->variant) : 0);
  if (id->serial_number)
    part.serial_text = to_text(*id->serial_number);
  if (id->firmware)
    part.firmware =
        ScanVersion{.major = id->firmware->major, .minor = id->firmware->minor};
  auto answer = found_answer(part);
  // A product type that read cleanly and names no member is an unknown
  // member, sen6x.h identify() step 1. With no product type, both reads
  // failed and only the name gave the family, so a declaration may fill
  // in the member.
  if (id->product_type && !id->variant) {
    answer.detail = std::to_underlying(Sen6xError::UnknownVariant);
    answer.member_unknown = true;
  }
  return answer;
}

// The 0x69 answer, then the family's own identify() for the serial and the
// firmware. A failed extra read leaves those empty.
[[nodiscard]] inline StepAnswer
from_0x69(const I2cScanIo &io, std::uint8_t address,
          const Sensirion0x69Answer &answer) noexcept {
  if (answer.family == Sensirion0x69Family::Sps30) {
    auto part = found(address, ScanFamily::Sps30,
                      std::to_underlying(Sps30Variant::Sps30));
    Sps30 sps30(command_io<Sps30Io>(io));
    if (const auto id = sps30.identify(); id) {
      part.serial_text = to_text(id->serial);
      part.firmware =
          ScanVersion{.major = id->version.major, .minor = id->version.minor};
    }
    return found_answer(part);
  }
  auto part = found(address, ScanFamily::Sen5x,
                    answer.sen5x ? std::to_underlying(*answer.sen5x) : 0);
  Sen5x sen5x(command_io<Sen5xIo>(io), answer.sen5x);
  if (const auto id = sen5x.identify(); id) {
    part.serial_text = to_text(id->serial);
    part.firmware =
        ScanVersion{.major = id->firmware.major, .minor = id->firmware.minor};
  }
  auto step_answer = found_answer(part);
  // A SEN5x answer always comes from a product name that read cleanly. No
  // member means the name has the "SEN5x" form and is none of SEN50, SEN54
  // and SEN55 (sen5x.h), an unknown member.
  step_answer.member_unknown = !answer.sen5x.has_value();
  return step_answer;
}

// One step of sensirion_0x69.h alone. Its detail is the family's own
// WriteNack or UnknownProduct, since the step reports no error of its own.
template <typename Error>
[[nodiscard]] inline StepAnswer run_0x69_step(const I2cScanIo &io,
                                              const ScanStep &step,
                                              Sensirion0x69Step got) noexcept {
  if (got.answer)
    return from_0x69(io, step.address, *got.answer);
  if (got.acked)
    return failed(ScanOutcome::Unrecognized, Error::UnknownProduct);
  return failed(ScanOutcome::NoAnswer, Error::WriteNack);
}

// One helper call.
[[nodiscard]] inline StepAnswer run_probe(const I2cScanIo &io,
                                          const ScanStep &step) noexcept {
  const auto climate = command_io<ClimateIo>(io);
  switch (step.probe) {
  case ScanProbe::None:
    break; // the table refuses a row with no solo helper
  case ScanProbe::Ltr553: {
    const auto result = identify_ltr553(io);
    const auto error = result.identity ? std::optional<Ltr553Error>{}
                                       : result.identity.error();
    // A part number and maker that match name the family, also with a
    // revision the header does not know. That error stays in the detail.
    if (error && *error != Ltr553Error::UnknownRevision)
      return failed(*error == Ltr553Error::IdReadFailed && !result.part_id
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    *error);
    auto part = found(step.address, ScanFamily::Ltr553, 0);
    part.id = *result.part_id;
    part.revision = static_cast<std::uint8_t>(*result.part_id & 0x0Fu);
    auto answer = found_answer(part);
    answer.detail = error ? std::to_underlying(*error) : 0;
    return answer;
  }
  case ScanProbe::Max17048Version: {
    const Max17048 gauge(max17048_io(io));
    const auto version = gauge.read_version();
    if (!version)
      return failed(ScanOutcome::NoAnswer, version.error());
    auto part = found(step.address, ScanFamily::Max17048, 0);
    part.id = *version;
    return {.outcome = ScanOutcome::Confirmed, .detail = 0, .part = part};
  }
  case ScanProbe::Aht2xStatus: {
    const auto status = Aht2x::identify(climate);
    // NotIdentifiable is the only answer when something ACKs (aht2x.h).
    if (!status && status.error() == Aht2xError::NotIdentifiable)
      return {.outcome = ScanOutcome::Confirmed,
              .detail = 0,
              .part = found(step.address, ScanFamily::Aht2x, 0)};
    return failed(ScanOutcome::NoAnswer,
                  status ? Aht2xError::NotIdentifiable : status.error());
  }
  case ScanProbe::Climate0x40:
    return from_climate(identify_0x40(climate));
  case ScanProbe::ShtPair:
    return from_climate(step.address == 0x44 ? identify_0x44(climate)
                                             : identify_0x45(climate));
  case ScanProbe::Sht2x: {
    const auto id = Sht2x::identify(climate, step.address);
    if (!id)
      return failed(id.error() == Sht2xError::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    auto answer = found_answer(from_sht2x(step.address, *id));
    answer.member_unknown = sht2x_rules_out(*id, step.declared_variant);
    return answer;
  }
  case ScanProbe::Hdc1080: {
    const auto id = Hdc1080::identify(climate);
    if (!id)
      return failed(id.error() == Hdc1080Error::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    return found_answer(from_hdc1080(*id));
  }
  case ScanProbe::Sht3x: {
    const auto id = Sht3x::identify(climate, step.address);
    if (!id)
      return failed(id.error() == Sht3xError::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    return found_answer(from_sht3x(*id));
  }
  case ScanProbe::Sht4x: {
    const auto id = Sht4x::identify(climate, step.address);
    if (!id)
      return failed(id.error() == Sht4xError::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    return found_answer(from_sht4x(*id));
  }
  case ScanProbe::Bosch:
    return run_bosch(io, step);
  case ScanProbe::Ens160: {
    Ens160 ens160(ens160_io(io), step.address);
    const auto id = ens160.identify();
    if (!id)
      return failed(id.error() == Ens160Error::ReadFailed
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    auto part = found(step.address, ScanFamily::Ens160,
                      std::to_underlying(id->variant));
    part.id = id->part_id;
    return found_answer(part);
  }
  case ScanProbe::Sgp4x: {
    const auto variant = step.declared_variant;
    Sgp4x sgp4x(command_io<Sgp4xIo>(io),
                variant != 0 ? std::optional{static_cast<Sgp4xVariant>(variant)}
                             : std::nullopt);
    const auto id = sgp4x.identify();
    if (!id)
      return failed(id.error() == Sgp4xError::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    auto part = found(step.address, ScanFamily::Sgp4x,
                      id->variant ? std::to_underlying(*id->variant) : 0);
    part.declared = id->variant.has_value();
    part.serial = id->serial;
    return found_answer(part);
  }
  case ScanProbe::Sfa30: {
    Sfa30 sfa30(command_io<Sfa30Io>(io));
    const auto id = sfa30.identify();
    if (!id)
      return failed(id.error() == Sfa30Error::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    auto part =
        found(step.address, ScanFamily::Sfa30, std::to_underlying(id->variant));
    part.serial_text = to_text(id->marking);
    return found_answer(part);
  }
  case ScanProbe::Scd30: {
    Scd30 scd30(command_io<Scd30Io>(io));
    const auto id = scd30.identify();
    if (!id)
      return failed(id.error() == Scd30Error::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    auto part =
        found(step.address, ScanFamily::Scd30, std::to_underlying(id->variant));
    part.firmware =
        ScanVersion{.major = id->firmware_major, .minor = id->firmware_minor};
    return found_answer(part);
  }
  case ScanProbe::Scd4x: {
    Scd4x scd4x(command_io<Scd4xIo>(io));
    const auto id = scd4x.identify();
    if (!id) {
      // The serial read passed its CRCs and only the variant read failed,
      // so the part is an SCD4x whose member is not known (scd4x.h).
      if (id.error() == Scd4xError::VariantUnavailable) {
        StepAnswer answer =
            found_answer(found(step.address, ScanFamily::Scd4x, 0));
        answer.detail = std::to_underlying(id.error());
        return answer;
      }
      return failed(id.error() == Scd4xError::WriteNack
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    id.error());
    }
    auto part =
        found(step.address, ScanFamily::Scd4x, std::to_underlying(id->variant));
    part.serial = id->serial_number;
    part.id = id->variant_word;
    return found_answer(part);
  }
  case ScanProbe::Sensirion0x69: {
    const auto first =
        step.first.value_or(ScanFamily::Sen5x) == ScanFamily::Sps30
            ? Sensirion0x69Family::Sps30
            : Sensirion0x69Family::Sen5x;
    const auto answer = identify_sensirion_0x69(command_io<Sen5xIo>(io), first);
    if (!answer)
      return failed(answer.error() == Sensirion0x69Error::NoAnswer
                        ? ScanOutcome::NoAnswer
                        : ScanOutcome::Unrecognized,
                    answer.error());
    return from_0x69(io, step.address, *answer);
  }
  case ScanProbe::Sen5x:
    return run_0x69_step<Sen5xError>(
        io, step, sensirion_0x69_sen5x_step(command_io<Sen5xIo>(io)));
  case ScanProbe::Sps30:
    return run_0x69_step<Sps30Error>(
        io, step, sensirion_0x69_sps30_step(command_io<Sen5xIo>(io)));
  case ScanProbe::Sen6x:
    return run_sen6x(io, step);
  }
  return {
      .outcome = ScanOutcome::Unrecognized, .detail = 0, .part = std::nullopt};
}

// Records whether any transaction of one step succeeded, so a helper that
// failed after the part answered is not reported as an empty address.
struct AnsweredIo {
  const I2cScanIo *io = nullptr;
  bool answered = false;
};

inline bool answered_write(void *context, std::uint8_t address,
                           std::span<const std::uint8_t> data) noexcept {
  auto &view = *static_cast<AnsweredIo *>(context);
  const bool ok = view.io->write(view.io->context, address, data);
  view.answered = view.answered || ok;
  return ok;
}
inline bool answered_read(void *context, std::uint8_t address,
                          std::span<std::uint8_t> data) noexcept {
  auto &view = *static_cast<AnsweredIo *>(context);
  const bool ok = view.io->read(view.io->context, address, data);
  view.answered = view.answered || ok;
  return ok;
}
inline bool answered_write_read(void *context, std::uint8_t address,
                                std::span<const std::uint8_t> out,
                                std::span<std::uint8_t> in) noexcept {
  auto &view = *static_cast<AnsweredIo *>(context);
  const bool ok = view.io->write_read(view.io->context, address, out, in);
  view.answered = view.answered || ok;
  return ok;
}
inline void answered_delay(void *context, std::uint32_t milliseconds) noexcept {
  const auto &view = *static_cast<const AnsweredIo *>(context);
  view.io->delay_ms(view.io->context, milliseconds);
}

// One step through AnsweredIo. A helper that reports no answer after a
// transaction of the step succeeded is Unrecognized, with its error kept
// in the detail. NoAnswer stays for a step where nothing succeeded.
[[nodiscard]] inline StepAnswer run_step(const I2cScanIo &io,
                                         const ScanStep &step) noexcept {
  AnsweredIo view{.io = &io, .answered = false};
  const I2cScanIo tracked{.context = &view,
                          .write = answered_write,
                          .read = answered_read,
                          .write_read = answered_write_read,
                          .delay_ms = answered_delay,
                          .probe = nullptr,
                          .millis = nullptr};
  auto answer = run_probe(tracked, step);
  if (answer.outcome == ScanOutcome::NoAnswer && view.answered)
    answer.outcome = ScanOutcome::Unrecognized;
  return answer;
}

// Holds the board's declaration against what the device said.
[[nodiscard]] constexpr StepAnswer
settle_declared(StepAnswer answer, const ScanStep &step) noexcept {
  if (!step.declared || !answer.part)
    return answer;
  auto &part = *answer.part;
  if (part.family != *step.declared) {
    answer.outcome = ScanOutcome::Conflict;
    return answer;
  }
  // A declaration names the member only where the identity leaves it out
  // by design, as an SGP4x does, or names the family alone, as an SHT3x
  // does. A member the part reported as unknown stays variant 0, with the
  // helper's error in the detail. That is never guessed.
  if (step.declared_variant != 0 && !answer.member_unknown) {
    if (part.variant == 0 || scan_variant_generic(part.family, part.variant)) {
      part.variant = step.declared_variant;
      part.declared = true;
    } else if (part.variant != step.declared_variant) {
      answer.outcome = ScanOutcome::Conflict;
    }
  }
  return answer;
}

} // namespace scan_detail

// Runs a plan from plan_scan(). For each address in plan order it runs the
// warm-boot prepares the plan asks for, then the presence probe when `io`
// has one, then each step until one finds a part. A declared MAX17048 or
// AHT that answers its confirm read is Confirmed and takes the declared
// member. A plan that stops a SEN6x after a warm boot needs
// I2cScanIo::millis. On a 64-bit host the report takes
// 1960 bytes and the plan 608, so a board may keep both static rather
// than on a small task stack.
[[nodiscard]] inline std::expected<ScanReport, ScanRunError>
run_scan(const ScanPlan &plan, const I2cScanIo &io) noexcept {
  if (io.write == nullptr || io.read == nullptr || io.write_read == nullptr ||
      io.delay_ms == nullptr)
    return std::unexpected(ScanRunError::IoUnset);
  const auto steps = plan.step_list();
  for (const auto &step : steps)
    if (step.prepare && step.probe == ScanProbe::Sen6x && io.millis == nullptr)
      return std::unexpected(ScanRunError::ClockUnset);
  ScanReport report;
  std::size_t begin = 0;
  while (begin < steps.size()) {
    const std::uint8_t address = steps[begin].address;
    std::size_t end = begin;
    while (end < steps.size() && steps[end].address == address)
      ++end;

    // Prepares first, because a sensor still measuring or asleep from an
    // earlier boot may NACK the presence probe and identify() until then.
    for (std::size_t i = begin; i < end; ++i)
      scan_detail::run_prepare(io, steps[i], report);
    std::optional<bool> present;
    if (io.probe != nullptr)
      present = io.probe(io.context, address);

    bool settled = false;
    for (std::size_t i = begin; i < end; ++i) {
      const auto &step = steps[i];
      ScanStepResult result{.address = address,
                            .probe = step.probe,
                            .outcome = ScanOutcome::Resolved,
                            .detail = 0};
      if (settled) {
        report.steps[report.step_count++] = result;
        continue;
      }
      if (present && !*present) {
        result.outcome = ScanOutcome::NoAnswer;
        report.steps[report.step_count++] = result;
        continue;
      }
      auto answer = scan_detail::run_step(io, step);
      if (answer.part && step.declared &&
          answer.outcome == ScanOutcome::Confirmed) {
        // A confirm read does not name the member, so it is the board's.
        answer.part->variant = step.declared_variant;
        answer.part->declared = true;
      }
      answer = scan_detail::settle_declared(answer, step);
      result.outcome = answer.outcome;
      result.detail = answer.detail;
      report.steps[report.step_count++] = result;
      if (answer.part && report.found_count < report.found.size()) {
        report.found[report.found_count++] = *answer.part;
        settled = true;
      }
    }
    begin = end;
  }
  return report;
}

} // namespace embedded_sensor_codecs
