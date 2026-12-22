// The SEN6x family part of sen6x.h. The descriptor table, identify() by
// product type with the product name fallback, the measured and raw values
// of every layout with their sentinels, command gating by variant and
// firmware, the per variant CO2 window, the warm reboot helper and the per
// variant status bits. test_sen6x.cpp keeps the 1.0.0 SEN63C tests as they
// were.

#include "embedded_sensor_codecs/sen6x.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Sen63cValues;
using codecs::Sen6x;
using codecs::Sen6xError;
using codecs::Sen6xIo;
using codecs::Sen6xLayout;
using codecs::Sen6xQuantity;
using codecs::Sen6xStatus;
using codecs::Sen6xValues;
using codecs::Sen6xVariant;
using codecs::Sen6xVersion;
using Words = std::array<std::uint16_t, codecs::kSen6xMaxValueWords>;
using RawWords = std::array<std::uint16_t, codecs::kSen6xMaxRawWords>;

constexpr std::array<Sen6xVariant, 6> kVariants{
    Sen6xVariant::Sen62, Sen6xVariant::Sen63c, Sen6xVariant::Sen65,
    Sen6xVariant::Sen66, Sen6xVariant::Sen68,  Sen6xVariant::Sen69c};

// The enum numbers are released and must never move.
static_assert(std::to_underlying(Sen6xVariant::Sen62) == 1);
static_assert(std::to_underlying(Sen6xVariant::Sen63c) == 2);
static_assert(std::to_underlying(Sen6xVariant::Sen65) == 3);
static_assert(std::to_underlying(Sen6xVariant::Sen66) == 4);
static_assert(std::to_underlying(Sen6xVariant::Sen68) == 5);
static_assert(std::to_underlying(Sen6xVariant::Sen69c) == 6);
static_assert(codecs::sen6x_variant_name(Sen6xVariant::Sen69c) == "SEN69C");
static_assert(codecs::sen6x_variant_name(static_cast<Sen6xVariant>(0)) ==
              "unknown");
static_assert(Sen6x::kAddresses.size() == 1 && Sen6x::kAddresses[0] == 0x6B);

constexpr Sen6xLayout layout_of(Sen6xVariant v) { return *Sen6x::layout(v); }

// Table 27 command ids, tables 31 to 36 word counts.
static_assert(layout_of(Sen6xVariant::Sen62).values_command.id == 0x04A3);
static_assert(layout_of(Sen6xVariant::Sen63c).values_command.id == 0x0471);
static_assert(layout_of(Sen6xVariant::Sen65).values_command.id == 0x0446);
static_assert(layout_of(Sen6xVariant::Sen66).values_command.id == 0x0300);
static_assert(layout_of(Sen6xVariant::Sen68).values_command.id == 0x0467);
static_assert(layout_of(Sen6xVariant::Sen69c).values_command.id == 0x04B5);
static_assert(Sen6x::value_words(Sen6xVariant::Sen62) == 6);
static_assert(Sen6x::value_words(Sen6xVariant::Sen63c) == 7);
static_assert(Sen6x::value_words(Sen6xVariant::Sen65) == 8);
static_assert(Sen6x::value_words(Sen6xVariant::Sen66) == 9);
static_assert(Sen6x::value_words(Sen6xVariant::Sen68) == 9);
static_assert(Sen6x::value_words(Sen6xVariant::Sen69c) == 10);
// Raw values, 4.8.10 to 4.8.12.
static_assert(layout_of(Sen6xVariant::Sen62).raw_command.id == 0x0492);
static_assert(layout_of(Sen6xVariant::Sen63c).raw_command.id == 0x0492);
static_assert(layout_of(Sen6xVariant::Sen65).raw_command.id == 0x0455);
static_assert(layout_of(Sen6xVariant::Sen66).raw_command.id == 0x0405);
static_assert(layout_of(Sen6xVariant::Sen68).raw_command.id == 0x0455);
static_assert(layout_of(Sen6xVariant::Sen69c).raw_command.id == 0x0455);
static_assert(layout_of(Sen6xVariant::Sen62).raw_words == 2);
static_assert(layout_of(Sen6xVariant::Sen65).raw_words == 4);
static_assert(layout_of(Sen6xVariant::Sen66).raw_words == 5);
static_assert(!Sen6x::layout(static_cast<Sen6xVariant>(0)).has_value());
static_assert(!Sen6x::layout(static_cast<Sen6xVariant>(7)).has_value());

// The classic bug. CO2 is uint16 with 0xFFFF on SEN66 (table 34) and int16
// with 0x7FFF on SEN63C and SEN69C (tables 32 and 36).
static_assert(layout_of(Sen6xVariant::Sen66).value_fields[8].quantity ==
              Sen6xQuantity::Co2);
static_assert(!layout_of(Sen6xVariant::Sen66).value_fields[8].is_signed);
static_assert(layout_of(Sen6xVariant::Sen66).value_fields[8].sentinel ==
              0xFFFF);
static_assert(layout_of(Sen6xVariant::Sen63c).value_fields[6].is_signed);
static_assert(layout_of(Sen6xVariant::Sen63c).value_fields[6].sentinel ==
              0x7FFF);
static_assert(layout_of(Sen6xVariant::Sen69c).value_fields[9].is_signed);
static_assert(layout_of(Sen6xVariant::Sen69c).value_fields[9].sentinel ==
              0x7FFF);
static_assert(layout_of(Sen6xVariant::Sen68).value_fields[8].quantity ==
              Sen6xQuantity::Hcho);

// Table 43 product types.
static_assert(*Sen6x::variant_from_product_type("0x00085800") ==
              Sen6xVariant::Sen62);
static_assert(*Sen6x::variant_from_product_type("0x00085700") ==
              Sen6xVariant::Sen63c);
static_assert(*Sen6x::variant_from_product_type("0x00085200") ==
              Sen6xVariant::Sen65);
static_assert(*Sen6x::variant_from_product_type("0x00085300") ==
              Sen6xVariant::Sen66);
static_assert(*Sen6x::variant_from_product_type("0x00085400") ==
              Sen6xVariant::Sen68);
static_assert(*Sen6x::variant_from_product_type("0x00085900") ==
              Sen6xVariant::Sen69c);
// The same digits without 0x. Sensirion's drivers list this form for all six,
// and a real SEN63C answered "00085700".
static_assert(*Sen6x::variant_from_product_type("00085800") ==
              Sen6xVariant::Sen62);
static_assert(*Sen6x::variant_from_product_type("00085700") ==
              Sen6xVariant::Sen63c);
static_assert(*Sen6x::variant_from_product_type("00085200") ==
              Sen6xVariant::Sen65);
static_assert(*Sen6x::variant_from_product_type("00085300") ==
              Sen6xVariant::Sen66);
static_assert(*Sen6x::variant_from_product_type("00085400") ==
              Sen6xVariant::Sen68);
static_assert(*Sen6x::variant_from_product_type("00085900") ==
              Sen6xVariant::Sen69c);
// Whole text only. No other member, prefix, suffix, case or part of a text.
static_assert([] {
  for (const std::string_view text :
       {"", "0x", "0x00085600", "00085600", "0x000853", "000853", "0085300",
        "85300", "x00085300", "0X00085300", "0x0x00085300", "000085300",
        "000853000", "0x000853000", "00085300 ", " 00085300", "00085300,"})
    if (Sen6x::variant_from_product_type(text))
      return false;
  return true;
}());
static_assert(!Sen6x::variant_from_product_type("SEN66").has_value());
// Not cut at an embedded NUL, and no trailing newline.
static_assert(!Sen6x::variant_from_product_type(std::string_view("00085300\0x",
                                                                 10)));
static_assert(!Sen6x::variant_from_product_type("00085300\n"));

// Command groups of table 27 and capabilities of the product overview.
static_assert(!layout_of(Sen6xVariant::Sen62).groups.co2);
static_assert(!layout_of(Sen6xVariant::Sen62).groups.voc_nox);
static_assert(layout_of(Sen6xVariant::Sen63c).groups.co2);
static_assert(!layout_of(Sen6xVariant::Sen63c).groups.voc_nox);
static_assert(layout_of(Sen6xVariant::Sen65).groups.voc_nox);
static_assert(!layout_of(Sen6xVariant::Sen65).groups.co2);
static_assert(layout_of(Sen6xVariant::Sen66).groups.co2);
static_assert(!layout_of(Sen6xVariant::Sen68).groups.co2);
static_assert(layout_of(Sen6xVariant::Sen69c).groups.co2 &&
              layout_of(Sen6xVariant::Sen69c).groups.voc_nox);
static_assert(Sen6x::capabilities(Sen6xVariant::Sen62).pm_number);
static_assert(Sen6x::capabilities(Sen6xVariant::Sen68).hcho);
static_assert(!Sen6x::capabilities(Sen6xVariant::Sen66).hcho);
static_assert(!Sen6x::capabilities(static_cast<Sen6xVariant>(0)).pm_mass);
// The 24 s window, 4.8.1, SEN63C and SEN69C only.
static_assert(layout_of(Sen6xVariant::Sen63c).co2_conditioning);
static_assert(layout_of(Sen6xVariant::Sen69c).co2_conditioning);
static_assert(!layout_of(Sen6xVariant::Sen66).co2_conditioning);
static_assert(!layout_of(Sen6xVariant::Sen62).co2_conditioning);
// Firmware gates, tables 51, 52 and 60.
static_assert(layout_of(Sen6xVariant::Sen62).firmware.sht_heater_measurements ==
              Sen6xVersion{.major = 6, .minor = 0});
static_assert(layout_of(Sen6xVariant::Sen63c)
                  .firmware.sht_heater_measurements.major == 5);
static_assert(
    layout_of(Sen6xVariant::Sen65).firmware.sht_heater_measurements.major == 5);
static_assert(
    layout_of(Sen6xVariant::Sen66).firmware.sht_heater_measurements.major == 4);
static_assert(
    layout_of(Sen6xVariant::Sen68).firmware.sht_heater_measurements.major == 7);
static_assert(layout_of(Sen6xVariant::Sen69c)
                  .firmware.sht_heater_measurements.major == 9);
static_assert(layout_of(Sen6xVariant::Sen66).firmware.co2_factory_reset ==
              Sen6xVersion{.major = 1, .minor = 2});
static_assert(layout_of(Sen6xVariant::Sen63c).firmware.co2_factory_reset ==
              Sen6xVersion{});
static_assert(Sen6xVersion{.major = 1, .minor = 2} >
              Sen6xVersion{.major = 1, .minor = 1});
static_assert(Sen6xVersion{.major = 2, .minor = 0} >
              Sen6xVersion{.major = 1, .minor = 9});

// The SEN63C decode of the family matches the 1.0.0 SEN63C decode.
constexpr Sen63cValues kOld =
    Sen6x::decode_sen63c({123, 0xFFFF, 0, 6000, 4500, 5000, 415});
constexpr Sen6xValues kNew = Sen6x::decode_measured<Sen6xVariant::Sen63c>(
    {123, 0xFFFF, 0, 6000, 4500, 5000, 415});
static_assert(*kOld.pm1_ug_m3 == *kNew.pm1_ug_m3);
static_assert(!kOld.pm25_ug_m3 && !kNew.pm25_ug_m3);
static_assert(*kOld.pm10_ug_m3 == *kNew.pm10_ug_m3);
static_assert(*kOld.relative_humidity_percent ==
              *kNew.relative_humidity_percent);
static_assert(*kOld.temperature_c == *kNew.temperature_c);
static_assert(*kOld.co2_ppm == *kNew.co2_ppm);
static_assert(kNew.variant == Sen6xVariant::Sen63c && kNew.words == 7);
static_assert(!kNew.voc_index && !kNew.nox_index && !kNew.hcho_ppb);

// SEN69C, every word known. T -10 C, VOC 100.5, NOx 1.0, HCHO 12.3 ppb,
// CO2 612.
constexpr Sen6xValues kSen69c = Sen6x::decode_measured<Sen6xVariant::Sen69c>(
    {52, 85, 101, 112, 5123, 0xF830, 1005, 10, 123, 612});
static_assert(*kSen69c.temperature_c == -10.0f);
static_assert(*kSen69c.voc_index == 100.5f && *kSen69c.nox_index == 1.0f);
static_assert(*kSen69c.hcho_ppb == 12.3f && *kSen69c.co2_ppm == 612);
static_assert(kSen69c.raw[9] == 612);

// CO2 typing. On SEN66 0x7FFF is a real 32767 ppm, 40000 decodes as 40000
// and only 0xFFFF is unknown. On SEN63C and SEN69C 0x7FFF is unknown and
// 0xFFFF reads as -1.
constexpr Sen6xValues kSen66High = Sen6x::decode_measured<Sen6xVariant::Sen66>(
    {0, 0, 0, 0, 0, 0, 0, 0, 0x7FFF});
static_assert(*kSen66High.co2_ppm == 32767);
constexpr Sen6xValues kSen66Above = Sen6x::decode_measured<Sen6xVariant::Sen66>(
    {0, 0, 0, 0, 0, 0, 0, 0, 40000});
static_assert(*kSen66Above.co2_ppm == 40000);
constexpr Sen6xValues kSen66Unknown =
    Sen6x::decode_measured<Sen6xVariant::Sen66>(
        {0, 0, 0, 0, 0, 0, 0, 0, 0xFFFF});
static_assert(!kSen66Unknown.co2_ppm);
constexpr Sen6xValues kSen69cUnknown =
    Sen6x::decode_measured<Sen6xVariant::Sen69c>(
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0x7FFF});
static_assert(!kSen69cUnknown.co2_ppm && kSen69cUnknown.hcho_ppb);
constexpr Sen6xValues kSen63cAllOnes =
    Sen6x::decode_measured<Sen6xVariant::Sen63c>({0, 0, 0, 0, 0, 0, 0xFFFF});
static_assert(*kSen63cAllOnes.co2_ppm == -1);

// A valid descriptor passes the build time check unchanged.
static_assert(codecs::sen6x_checked_layout(Sen6x::kLayouts[3]).value_words ==
              9);

void put_word(std::vector<std::uint8_t> &out, std::uint16_t word) {
  const std::array<std::uint8_t, 2> data{static_cast<std::uint8_t>(word >> 8),
                                         static_cast<std::uint8_t>(word)};
  out.push_back(data[0]);
  out.push_back(data[1]);
  out.push_back(codecs::sensirion_crc8(data));
}

struct FakeBus {
  std::vector<std::uint16_t> commands;
  std::vector<std::uint32_t> delays;
  std::deque<std::vector<std::uint8_t>> replies;
  bool nack_write = false;
  bool nack_read = false;
  int corrupt_byte = -1; // flips one byte of the next reply

  Sen6xIo io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }

  void reply(std::span<const std::uint16_t> words) {
    std::vector<std::uint8_t> bytes;
    for (const auto word : words)
      put_word(bytes, word);
    replies.push_back(bytes);
  }
  void reply(std::initializer_list<std::uint16_t> words) {
    reply(std::span<const std::uint16_t>(words.begin(), words.size()));
  }
  // A 32 character string reply, two characters per word, NUL padded.
  void reply_text(std::string_view text) {
    std::array<std::uint16_t, 16> words{};
    for (std::size_t i = 0; i < text.size() && i < 32; ++i) {
      const auto byte =
          static_cast<std::uint16_t>(static_cast<std::uint8_t>(text[i]));
      words[i / 2] = static_cast<std::uint16_t>(
          words[i / 2] | (i % 2 == 0 ? byte << 8 : byte));
    }
    reply(words);
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Sen6x::kAddress);
    CHECK(data.size() >= 2);
    bus.commands.push_back(
        static_cast<std::uint16_t>((data[0] << 8) | data[1]));
    return !bus.nack_write;
  }
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Sen6x::kAddress);
    if (bus.nack_read)
      return false;
    CHECK(!bus.replies.empty());
    auto bytes = bus.replies.front();
    bus.replies.pop_front();
    // A short reply is a failed read, as the Sen6xIo contract says.
    if (bytes.size() < data.size())
      return false;
    CHECK(bytes.size() == data.size());
    if (bus.corrupt_byte >= 0) {
      bytes[static_cast<std::size_t>(bus.corrupt_byte)] ^= 0x01;
      bus.corrupt_byte = -1;
    }
    std::memcpy(data.data(), bytes.data(), bytes.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    static_cast<FakeBus *>(context)->delays.push_back(milliseconds);
  }
};

// The serial number and version replies identify() reads after the type or
// name. Version 0x0402 is firmware 4.2.
void reply_serial_and_version(FakeBus &bus) {
  bus.reply_text("A1B2C3D4E5F6");
  bus.reply({0x0402});
}

void identify_by_type(Sen6xVariant variant, std::string_view text) {
  FakeBus bus;
  Sen6x sensor(bus.io());
  bus.reply_text(text);
  reply_serial_and_version(bus);
  const auto identity = sensor.identify();
  CHECK(identity.has_value());
  CHECK(identity->variant == variant);
  CHECK(identity->product_type.has_value());
  // Kept as read, for provenance.
  CHECK(identity->product_type->view() == text);
  CHECK(!identity->product_name.has_value());
  CHECK(identity->serial_number->view() == "A1B2C3D4E5F6");
  CHECK((identity->firmware == Sen6xVersion{.major = 4, .minor = 2}));
  CHECK(sensor.variant() == variant);
  CHECK((sensor.firmware() == Sen6xVersion{.major = 4, .minor = 2}));
  // Type, serial number and version, one write and one read each.
  CHECK((bus.commands == std::vector<std::uint16_t>{0xD002, 0xD033, 0xD100}));
  CHECK((bus.delays == std::vector<std::uint32_t>{20, 20, 20}));
  CHECK(bus.replies.empty());
}

// Table 43 prints the type with 0x, Sensirion's drivers list it without.
void identify_every_variant_by_type() {
  for (const auto variant : kVariants) {
    const auto printed = layout_of(variant).product_type;
    CHECK(printed.starts_with("0x"));
    identify_by_type(variant, printed);
    identify_by_type(variant, printed.substr(2));
  }
}

// The text a real SEN63C sent. Before the fix identify() succeeded with no
// variant, and the SEN63C read was then refused.
void identify_the_measured_sen63c() {
  FakeBus bus;
  Sen6x sensor(bus.io());
  bus.reply_text("00085700");
  bus.reply_text("A1B2C3D4E5F6");
  bus.reply({0x0502}); // firmware 5.2
  const auto identity = sensor.identify();
  CHECK(identity.has_value());
  CHECK(identity->variant == Sen6xVariant::Sen63c);
  CHECK((identity->firmware == Sen6xVersion{.major = 5, .minor = 2}));
  bus.reply({1, 2, 3, 4, 5, 6, 7});
  CHECK(sensor.read_sen63c_values().has_value());

  // Unknown text in the same form still names no variant.
  FakeBus other_bus;
  Sen6x other(other_bus.io());
  other_bus.reply_text("00085600");
  other_bus.reply_text("SEN63C");
  reply_serial_and_version(other_bus);
  const auto unknown = other.identify();
  CHECK(unknown.has_value() && !unknown->variant.has_value());
  CHECK(fails_with(other.read_sen63c_values(), Sen6xError::NotSupported));
}

void identify_falls_back_to_the_name() {
  {
    // An unknown type and a SEN6 name, a family member of unknown variant.
    // The name is kept but never mapped to a variant, even "SEN66". A text
    // that matched nothing is not read again.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085600");
    bus.reply_text("SEN66");
    reply_serial_and_version(bus);
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(!identity->variant.has_value());
    CHECK(identity->product_type->view() == "0x00085600");
    CHECK(identity->product_name->view() == "SEN66");
    CHECK(identity->serial_number.has_value() && identity->firmware);
    CHECK(!sensor.variant().has_value());
    CHECK((bus.commands ==
           std::vector<std::uint16_t>{0xD002, 0xD014, 0xD033, 0xD100}));
  }
  {
    // Two type reads that come back short, as firmware without 0xD002
    // might.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply({0x0000});
    bus.reply({0x0000});
    bus.reply_text("SEN63C");
    reply_serial_and_version(bus);
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(!identity->variant && !identity->product_type);
    CHECK(identity->product_name->view() == "SEN63C");
    CHECK((bus.commands ==
           std::vector<std::uint16_t>{0xD002, 0xD002, 0xD014, 0xD033, 0xD100}));
  }
  {
    // Two CRC errors in the type reply fall back too.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085300");
    bus.replies[0][5] ^= 0x01;
    bus.reply_text("0x00085300");
    bus.replies[1][5] ^= 0x01;
    bus.reply_text("SEN6x");
    reply_serial_and_version(bus);
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(!identity->variant && !identity->product_type);
  }
  {
    // One CRC error is a glitch. The second type read names the variant.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085300");
    bus.replies[0][5] ^= 0x01;
    bus.reply_text("0x00085300");
    reply_serial_and_version(bus);
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->variant == Sen6xVariant::Sen66);
    CHECK(!identity->product_name.has_value());
    CHECK((bus.commands ==
           std::vector<std::uint16_t>{0xD002, 0xD002, 0xD033, 0xD100}));
  }
}

void identify_serial_and_version() {
  {
    // A failed serial read leaves the serial empty and identify() succeeds.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085700");
    bus.reply({0x0000}); // short
    bus.reply({0x0500});
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->variant == Sen6xVariant::Sen63c);
    CHECK(!identity->serial_number.has_value());
    CHECK((identity->firmware == Sen6xVersion{.major = 5, .minor = 0}));
  }
  {
    // A failed version read leaves the firmware empty, here and in the
    // driver, so the firmware gated commands stay closed.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085300");
    bus.reply_text("A1");
    bus.reply({0x0102});
    bus.replies.back()[2] ^= 0x01; // version CRC
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->serial_number->view() == "A1");
    CHECK(!identity->firmware.has_value());
    CHECK(!sensor.firmware().has_value());
    const auto reset = sensor.perform_co2_factory_reset(100000);
    CHECK(!reset && reset.error() == Sen6xError::NotSupported);
  }
  {
    // A version read from one sensor never opens a gate for the next. A
    // SEN68 on 7.0 passes its heater gate, then a SEN66 whose version read
    // fails takes its place. The stale 7.0 would pass the SEN66 1.2 factory
    // reset gate, so identify() must drop it.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085400");
    bus.reply_text("A1");
    bus.reply({0x0700});
    CHECK(sensor.identify().has_value());
    bus.reply({0x7FFF, 0x7FFF});
    CHECK(sensor.sht_heater_measurements().has_value());
    bus.reply_text("0x00085300");
    bus.reply_text("A2");
    bus.replies.push_back({}); // short version reply
    const auto swapped = sensor.identify();
    CHECK(swapped && swapped->variant == Sen6xVariant::Sen66);
    CHECK(!sensor.firmware().has_value());
    const auto reset = sensor.perform_co2_factory_reset(100000);
    CHECK(!reset && reset.error() == Sen6xError::NotSupported);
    const auto heater = sensor.sht_heater_measurements();
    CHECK(!heater && heater.error() == Sen6xError::NotSupported);
    CHECK(bus.commands.back() == 0xD100);
  }
  {
    // assume_variant() drops the stored version too.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply({0x0700});
    CHECK(sensor.version().has_value());
    CHECK(sensor.assume_variant(Sen6xVariant::Sen66).has_value());
    CHECK(!sensor.firmware().has_value());
    const auto reset = sensor.perform_co2_factory_reset(100000);
    CHECK(!reset && reset.error() == Sen6xError::NotSupported);
    // A refused assume_variant() changes nothing.
    bus.reply({0x0102});
    CHECK(sensor.version().has_value());
    CHECK(!sensor.assume_variant(static_cast<Sen6xVariant>(0)).has_value());
    CHECK((sensor.firmware() == Sen6xVersion{.major = 1, .minor = 2}));
    CHECK(sensor.variant() == Sen6xVariant::Sen66);
  }
}

void identify_failures() {
  {
    // Neither text says SEN6x. No guess, and no serial or version read.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085600");
    bus.reply_text("SPS30");
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sen6xError::UnknownVariant);
    CHECK(!sensor.variant().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD002, 0xD014}));
  }
  {
    // Nothing at the address. Both type writes and the name write NACK.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.nack_write = true;
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sen6xError::WriteNack);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD002, 0xD002, 0xD014}));
    CHECK(bus.delays.empty());
  }
  {
    // Every read NACKs.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.nack_read = true;
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sen6xError::ReadNack);
  }
  {
    // A device that is no SEN6x sends bytes that fail the CRC.
    FakeBus bus;
    Sen6x sensor(bus.io());
    for (int i = 0; i < 3; ++i)
      bus.replies.push_back(std::vector<std::uint8_t>(48, 0x05));
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sen6xError::Crc);
    CHECK(bus.replies.empty());
  }
  {
    // A non-printable byte in the name after an unknown type.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085600");
    std::array<std::uint16_t, 16> words{};
    words[0] = 0x5301;
    bus.reply(words);
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sen6xError::BadText);
  }
  {
    // A failed identify() forgets the earlier result.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085300");
    reply_serial_and_version(bus);
    CHECK(sensor.identify().has_value());
    CHECK(sensor.variant() == Sen6xVariant::Sen66);
    CHECK(sensor.firmware().has_value());
    bus.nack_write = true;
    CHECK(!sensor.identify().has_value());
    CHECK(!sensor.variant().has_value());
    CHECK(!sensor.firmware().has_value());
  }
  {
    Sen6x sensor(Sen6xIo{});
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sen6xError::IoUnset);
  }
}

// A reply where every field is known, with distinct values.
Words known_words(const Sen6xLayout &layout) {
  Words words{52, 85, 101, 112, 5123, 4321};
  for (std::size_t i = codecs::kSen6xCommonWords; i < layout.value_words; ++i) {
    switch (layout.value_fields[i].quantity) {
    case Sen6xQuantity::VocIndex:
      words[i] = 1005;
      break;
    case Sen6xQuantity::NoxIndex:
      words[i] = 15;
      break;
    case Sen6xQuantity::Hcho:
      words[i] = 123;
      break;
    case Sen6xQuantity::Co2:
      words[i] = 612;
      break;
    default:
      break;
    }
  }
  return words;
}

// A reply where every word is its field's sentinel.
Words unknown_words(const Sen6xLayout &layout) {
  Words words{};
  for (std::size_t i = 0; i < layout.value_words; ++i)
    words[i] = layout.value_fields[i].sentinel;
  return words;
}

void read_values_every_variant() {
  for (const auto variant : kVariants) {
    const auto layout = layout_of(variant);
    const auto &caps = layout.capabilities;
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(variant).has_value());
    const Words known = known_words(layout);
    bus.reply(std::span<const std::uint16_t>(known).first(layout.value_words));
    const auto values = sensor.read_values();
    CHECK(values.has_value());
    CHECK(bus.commands.back() == layout.values_command.id);
    CHECK(bus.delays.back() == 20);
    CHECK(values->variant == variant && values->words == layout.value_words);
    CHECK(*values->pm1_ug_m3 == 5.2f && *values->pm25_ug_m3 == 8.5f);
    CHECK(*values->pm4_ug_m3 == 10.1f && *values->pm10_ug_m3 == 11.2f);
    CHECK(*values->relative_humidity_percent == 51.23f);
    CHECK(*values->temperature_c == 21.605f);
    CHECK(values->voc_index.has_value() == caps.voc_index);
    CHECK(values->nox_index.has_value() == caps.nox_index);
    CHECK(values->hcho_ppb.has_value() == caps.hcho);
    CHECK(values->co2_ppm.has_value() == caps.co2);
    if (caps.voc_index)
      CHECK(*values->voc_index == 100.5f && *values->nox_index == 1.5f);
    if (caps.hcho)
      CHECK(*values->hcho_ppb == 12.3f);
    if (caps.co2)
      CHECK(*values->co2_ppm == 612);
    for (std::size_t i = 0; i < layout.value_words; ++i)
      CHECK(values->raw[i] == known[i]);
    for (std::size_t i = layout.value_words; i < values->raw.size(); ++i)
      CHECK(values->raw[i] == 0);

    // Every sentinel, as before the first result.
    const Words unknown = unknown_words(layout);
    bus.reply(
        std::span<const std::uint16_t>(unknown).first(layout.value_words));
    const auto empty = sensor.read_values();
    CHECK(empty.has_value());
    CHECK(!empty->pm1_ug_m3 && !empty->pm25_ug_m3 && !empty->pm4_ug_m3);
    CHECK(!empty->pm10_ug_m3 && !empty->relative_humidity_percent);
    CHECK(!empty->temperature_c && !empty->voc_index && !empty->nox_index);
    CHECK(!empty->hcho_ppb && !empty->co2_ppm);

    // A CRC failure in the last word fails the whole read.
    bus.reply(std::span<const std::uint16_t>(known).first(layout.value_words));
    bus.corrupt_byte = static_cast<int>(layout.value_words * 3 - 1);
    const auto crc = sensor.read_values();
    CHECK(!crc && crc.error() == Sen6xError::Crc);

    // A reply one word short is a failed read.
    bus.reply(
        std::span<const std::uint16_t>(known).first(layout.value_words - 1));
    const auto short_read = sensor.read_values();
    CHECK(!short_read && short_read.error() == Sen6xError::ReadNack);

    // A NACK on the command reads nothing and waits nothing.
    bus.nack_write = true;
    const auto delays = bus.delays.size();
    const auto busy = sensor.read_values();
    CHECK(!busy && busy.error() == Sen6xError::WriteNack);
    CHECK(bus.delays.size() == delays);
    bus.nack_write = false;

    // Number concentrations use one command for every variant, table 27.
    bus.reply({30, 31, 32, 33, 0xFFFF});
    const auto counts = sensor.read_number_concentrations();
    CHECK(counts.has_value());
    CHECK(*counts->pm2p5_per_cm3 == 3.2f && !counts->pm10_per_cm3);
    CHECK(bus.replies.empty());
  }
}

void read_raw_values_every_variant() {
  for (const auto variant : kVariants) {
    const auto layout = layout_of(variant);
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(variant).has_value());
    const RawWords known{5123, 4321, 30000, 16000, 450};
    bus.reply(std::span<const std::uint16_t>(known).first(layout.raw_words));
    const auto raw = sensor.read_raw_values();
    CHECK(raw.has_value());
    CHECK(bus.commands.back() == layout.raw_command.id);
    CHECK(raw->variant == variant && raw->words == layout.raw_words);
    CHECK(*raw->relative_humidity_percent == 51.23f);
    CHECK(*raw->temperature_c == 21.605f);
    CHECK(raw->voc_ticks.has_value() == layout.capabilities.voc_index);
    CHECK(raw->nox_ticks.has_value() == layout.capabilities.nox_index);
    CHECK(raw->co2_ppm.has_value() == (variant == Sen6xVariant::Sen66));
    if (raw->voc_ticks)
      CHECK(*raw->voc_ticks == 30000 && *raw->nox_ticks == 16000);
    if (raw->co2_ppm)
      CHECK(*raw->co2_ppm == 450);

    const RawWords unknown{0x7FFF, 0x7FFF, 0xFFFF, 0xFFFF, 0xFFFF};
    bus.reply(std::span<const std::uint16_t>(unknown).first(layout.raw_words));
    const auto empty = sensor.read_raw_values();
    CHECK(empty.has_value());
    CHECK(!empty->relative_humidity_percent && !empty->temperature_c);
    CHECK(!empty->voc_ticks && !empty->nox_ticks && !empty->co2_ppm);

    bus.reply(std::span<const std::uint16_t>(known).first(layout.raw_words));
    bus.corrupt_byte = 0;
    const auto crc = sensor.read_raw_values();
    CHECK(!crc && crc.error() == Sen6xError::Crc);
  }
}

// Every refusal below must leave the bus untouched.
void gating_by_variant() {
  for (const auto variant : kVariants) {
    const auto layout = layout_of(variant);
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(variant).has_value());

    // The SEN63C read only on a SEN63C.
    if (variant == Sen6xVariant::Sen63c) {
      bus.reply({1, 2, 3, 4, 5, 6, 7});
      CHECK(sensor.read_sen63c_values().has_value());
    } else {
      const auto refused = sensor.read_sen63c_values();
      CHECK(!refused && refused.error() == Sen6xError::NotSupported);
    }

    // The CO2 group only on SEN63C, SEN66 and SEN69C. No start was sent, so
    // only the gate decides.
    const auto altitude = sensor.set_sensor_altitude(100);
    const auto asc = sensor.set_co2_auto_calibration(true, 100000);
    CHECK(altitude.has_value() == layout.groups.co2);
    CHECK(asc.has_value() == layout.groups.co2);
    if (!layout.groups.co2) {
      CHECK(fails_with(altitude, Sen6xError::NotSupported));
      CHECK(fails_with(asc, Sen6xError::NotSupported));
    }

    std::vector<std::uint16_t> expected;
    if (variant == Sen6xVariant::Sen63c)
      expected.push_back(0x0471);
    if (layout.groups.co2) {
      expected.push_back(0x6736);
      expected.push_back(0x6711);
    }
    CHECK(bus.commands == expected);
    CHECK(bus.replies.empty());
  }

  {
    // A family member of unknown variant takes only the common commands.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085600");
    bus.reply_text("SEN6");
    reply_serial_and_version(bus);
    CHECK(sensor.identify().has_value());
    CHECK(sensor.firmware().has_value());
    bus.commands.clear();
    const auto values = sensor.read_values();
    CHECK(!values && values.error() == Sen6xError::NotSupported);
    const auto raw = sensor.read_raw_values();
    CHECK(!raw && raw.error() == Sen6xError::NotSupported);
    const auto sen63c = sensor.read_sen63c_values();
    CHECK(!sen63c && sen63c.error() == Sen6xError::NotSupported);
    const auto altitude = sensor.set_sensor_altitude(10);
    CHECK(!altitude && altitude.error() == Sen6xError::NotSupported);
    const auto asc = sensor.set_co2_auto_calibration(true, 100000);
    CHECK(!asc && asc.error() == Sen6xError::NotSupported);
    // A known firmware version does not open a gate without a variant.
    const auto heater = sensor.sht_heater_measurements();
    CHECK(!heater && heater.error() == Sen6xError::NotSupported);
    const auto reset = sensor.perform_co2_factory_reset(100000);
    CHECK(!reset && reset.error() == Sen6xError::NotSupported);
    CHECK(bus.commands.empty());
    bus.reply({30, 31, 32, 33, 34});
    CHECK(sensor.read_number_concentrations().has_value());
    bus.reply({0x0000, 0x0010});
    CHECK(sensor.read_device_status().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0316, 0xD206}));
  }

  {
    // Before any identification the 1.0.0 calls are not gated, and the
    // family reads have no layout to use.
    FakeBus bus;
    Sen6x sensor(bus.io());
    const auto values = sensor.read_values();
    CHECK(!values && values.error() == Sen6xError::NotSupported);
    const auto raw = sensor.read_raw_values();
    CHECK(!raw && raw.error() == Sen6xError::NotSupported);
    CHECK(bus.commands.empty());
    CHECK(sensor.set_sensor_altitude(10).has_value());
    bus.reply({1, 2, 3, 4, 5, 6, 7});
    CHECK(sensor.read_sen63c_values().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x6736, 0x0471}));
  }

  FakeBus bus;
  Sen6x sensor(bus.io());
  const auto zero = sensor.assume_variant(static_cast<Sen6xVariant>(0));
  CHECK(!zero && zero.error() == Sen6xError::OutOfRange);
  const auto past = sensor.assume_variant(static_cast<Sen6xVariant>(7));
  CHECK(!past && past.error() == Sen6xError::OutOfRange);
  CHECK(!sensor.variant().has_value());
  CHECK(bus.commands.empty());
}

void heater_firmware_gate() {
  {
    // Get SHT Heater Measurements needs the variant and a version at or
    // above its gate, table 52. Below that, or unknown, it never reaches
    // the bus.
    FakeBus bus;
    Sen6x sensor(bus.io());
    const auto none = sensor.sht_heater_measurements();
    CHECK(!none && none.error() == Sen6xError::NotSupported);
    // Unknown variant and version, Activate waits the older 1300 ms.
    CHECK(sensor.activate_sht_heater().has_value());
    CHECK(bus.delays.back() == 1300);

    CHECK(sensor.assume_variant(Sen6xVariant::Sen66).has_value());
    const auto no_version = sensor.sht_heater_measurements();
    CHECK(!no_version && no_version.error() == Sen6xError::NotSupported);

    bus.reply({0x0309}); // 3.9
    CHECK(sensor.version().has_value());
    CHECK((sensor.firmware() == Sen6xVersion{.major = 3, .minor = 9}));
    const auto old = sensor.sht_heater_measurements();
    CHECK(!old && old.error() == Sen6xError::NotSupported);
    CHECK(sensor.activate_sht_heater().has_value());
    CHECK(bus.delays.back() == 1300);

    bus.reply({0x0400}); // 4.0
    CHECK(sensor.version().has_value());
    CHECK(sensor.activate_sht_heater().has_value());
    CHECK(bus.delays.back() == 20);
    bus.reply({0x7FFF, 0x7FFF}); // still heating
    const auto heating = sensor.sht_heater_measurements();
    CHECK(heating.has_value());
    CHECK(!heating->relative_humidity_percent && !heating->temperature_c);
    bus.reply({4000, 5000});
    const auto done = sensor.sht_heater_measurements();
    CHECK(done.has_value());
    CHECK(*done->relative_humidity_percent == 40.0f);
    CHECK(*done->temperature_c == 25.0f);
    CHECK((bus.commands == std::vector<std::uint16_t>{0x6765, 0xD100, 0x6765,
                                                      0xD100, 0x6765, 0x6790,
                                                      0x6790}));
  }
  {
    // SEN69C needs 9.0, so 8.5 is refused.
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(Sen6xVariant::Sen69c).has_value());
    bus.reply({0x0805});
    CHECK(sensor.version().has_value());
    const auto old = sensor.sht_heater_measurements();
    CHECK(!old && old.error() == Sen6xError::NotSupported);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD100}));
  }
  {
    // A failed version read keeps the earlier version.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply({0x0500});
    CHECK(sensor.version().has_value());
    bus.nack_write = true;
    CHECK(!sensor.version().has_value());
    CHECK((sensor.firmware() == Sen6xVersion{.major = 5, .minor = 0}));
  }
}

void co2_factory_reset_gate() {
  {
    // SEN66 from 1.2, never on an unknown version, table 60.
    FakeBus bus;
    Sen6x sensor(bus.io());
    const auto unidentified = sensor.perform_co2_factory_reset(100000);
    CHECK(!unidentified && unidentified.error() == Sen6xError::NotSupported);
    CHECK(sensor.assume_variant(Sen6xVariant::Sen66).has_value());
    const auto no_version = sensor.perform_co2_factory_reset(100000);
    CHECK(!no_version && no_version.error() == Sen6xError::NotSupported);
    bus.reply({0x0101}); // 1.1
    CHECK(sensor.version().has_value());
    const auto old = sensor.perform_co2_factory_reset(100000);
    CHECK(!old && old.error() == Sen6xError::NotSupported);
    bus.reply({0x0102}); // 1.2
    CHECK(sensor.version().has_value());
    CHECK(sensor.perform_co2_factory_reset(100000).has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD100, 0xD100, 0x6754}));
    CHECK(bus.delays.back() == 1400);
  }
  for (const auto variant : {Sen6xVariant::Sen63c, Sen6xVariant::Sen69c}) {
    // Every version, no version read needed, but not inside the
    // conditioning window.
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(variant).has_value());
    CHECK(sensor.start_continuous_measurement(1000).has_value());
    const auto early = sensor.perform_co2_factory_reset(2000);
    CHECK(!early && early.error() == Sen6xError::ConditioningWindow);
    CHECK(sensor.perform_co2_factory_reset(25000).has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0021, 0x6754}));
  }
  for (const auto variant :
       {Sen6xVariant::Sen62, Sen6xVariant::Sen65, Sen6xVariant::Sen68}) {
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(variant).has_value());
    bus.reply({0x0909});
    CHECK(sensor.version().has_value());
    const auto refused = sensor.perform_co2_factory_reset(100000);
    CHECK(!refused && refused.error() == Sen6xError::NotSupported);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD100}));
  }
}

void co2_window_per_variant() {
  for (const auto variant : kVariants) {
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(variant).has_value());
    CHECK(sensor.start_continuous_measurement(1000).has_value());
    CHECK(sensor.stop_measurement().has_value());
    const auto again = sensor.start_continuous_measurement(3000);
    if (layout_of(variant).co2_conditioning) {
      CHECK(!again && again.error() == Sen6xError::RestartTooSoon);
      CHECK(sensor.conditioning_left_ms(3000) == 22000);
    } else {
      CHECK(again.has_value());
      CHECK(sensor.conditioning_left_ms(3000) == 0);
    }
  }
  {
    // A family member of unknown variant keeps the window.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.reply_text("0x00085600");
    bus.reply_text("SEN6");
    reply_serial_and_version(bus);
    CHECK(sensor.identify().has_value());
    CHECK(sensor.start_continuous_measurement(0).has_value());
    const auto again = sensor.start_continuous_measurement(1000);
    CHECK(!again && again.error() == Sen6xError::RestartTooSoon);
  }
  {
    // SEN66 has no window, so ASC may follow a start at once.
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(Sen6xVariant::Sen66).has_value());
    CHECK(sensor.start_continuous_measurement(0).has_value());
    CHECK(sensor.stop_measurement().has_value());
    CHECK(sensor.set_co2_auto_calibration(true, 1500).has_value());
  }
}

void warm_reboot() {
  {
    // Unidentified, as right after a reboot. Stop, 1400 ms, then the window
    // runs from `now_ms` because the last start is unknown.
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.stop_after_warm_reboot(500).has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0104}));
    CHECK((bus.delays == std::vector<std::uint32_t>{1400}));
    const auto early = sensor.start_continuous_measurement(2000);
    CHECK(!early && early.error() == Sen6xError::RestartTooSoon);
    CHECK(sensor.start_continuous_measurement(24500).has_value());
  }
  {
    // On a SEN66 there is no window, the start may follow at once.
    FakeBus bus;
    Sen6x sensor(bus.io());
    CHECK(sensor.assume_variant(Sen6xVariant::Sen66).has_value());
    CHECK(sensor.stop_after_warm_reboot(500).has_value());
    CHECK(sensor.start_continuous_measurement(1900).has_value());
  }
  {
    // What Stop does to an idle sensor is not documented. A NACK comes back
    // as it is, the 1400 ms still pass in case the sensor was busy, and the
    // window still opens.
    FakeBus bus;
    Sen6x sensor(bus.io());
    bus.nack_write = true;
    const auto nack = sensor.stop_after_warm_reboot(0);
    CHECK(!nack && nack.error() == Sen6xError::WriteNack);
    CHECK((bus.delays == std::vector<std::uint32_t>{1400}));
    CHECK(sensor.conditioning_left_ms(0) == Sen6x::kCo2ConditioningMs);
  }
  Sen6x unset(Sen6xIo{});
  const auto io = unset.stop_after_warm_reboot(0);
  CHECK(!io && io.error() == Sen6xError::IoUnset);
}

void status_per_variant() {
  constexpr Sen6xStatus gas{.raw = 1u << 7};
  constexpr Sen6xStatus hcho{.raw = 1u << 10};
  constexpr Sen6xStatus co2_2{.raw = 1u << 9};
  constexpr Sen6xStatus co2_1{.raw = 1u << 12};
  static_assert(gas.gas_error() && !gas.hcho_error());
  static_assert(hcho.hcho_error() && co2_2.co2_2_error());
  static_assert(!co2_2.co2_error() && co2_1.co2_error());

  // A bit counts only for the variants 4.3 lists it for.
  static_assert(!Sen6x::variant_error(gas, Sen6xVariant::Sen62));
  static_assert(!Sen6x::variant_error(gas, Sen6xVariant::Sen63c));
  static_assert(Sen6x::variant_error(gas, Sen6xVariant::Sen65));
  static_assert(Sen6x::variant_error(gas, Sen6xVariant::Sen69c));
  static_assert(Sen6x::variant_error(hcho, Sen6xVariant::Sen68));
  static_assert(!Sen6x::variant_error(hcho, Sen6xVariant::Sen66));
  static_assert(Sen6x::variant_error(co2_2, Sen6xVariant::Sen66));
  static_assert(!Sen6x::variant_error(co2_2, Sen6xVariant::Sen69c));
  static_assert(Sen6x::variant_error(co2_1, Sen6xVariant::Sen69c));
  static_assert(!Sen6x::variant_error(co2_1, Sen6xVariant::Sen66));
  static_assert(!Sen6x::variant_error(co2_1, static_cast<Sen6xVariant>(0)));
  constexpr Sen6xStatus speed{.raw = 1u << 21};
  for (const auto variant : kVariants) {
    CHECK(!Sen6x::variant_error(speed, variant));
    CHECK(Sen6x::variant_error(Sen6xStatus{.raw = 1u << 11}, variant));
    CHECK(Sen6x::variant_error(Sen6xStatus{.raw = 1u << 6}, variant));
    CHECK(Sen6x::variant_error(Sen6xStatus{.raw = 1u << 4}, variant));
  }

  FakeBus bus;
  Sen6x sensor(bus.io());
  bus.reply({0x0000, 0x0680});
  const auto status = sensor.read_device_status();
  CHECK(status.has_value());
  CHECK(status->hcho_error() && status->co2_2_error());
  CHECK(status->gas_error() && !status->pm_error());
}

void error_names() {
  CHECK(std::string_view{codecs::sen6x_error_name(
            Sen6xError::UnknownVariant)} == "unknown-variant");
  CHECK(std::string_view{codecs::sen6x_error_name(Sen6xError::NotSupported)} ==
        "not-supported");
}
} // namespace

int main() {
  identify_every_variant_by_type();
  identify_the_measured_sen63c();
  identify_falls_back_to_the_name();
  identify_serial_and_version();
  identify_failures();
  read_values_every_variant();
  read_raw_values_every_variant();
  gating_by_variant();
  heater_firmware_gate();
  co2_factory_reset_gate();
  co2_window_per_variant();
  warm_reboot();
  status_per_variant();
  error_names();
  return 0;
}
