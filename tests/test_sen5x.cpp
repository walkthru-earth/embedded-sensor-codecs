// The SEN5x driver on a fake bus. Byte values come from the SEN5x datasheet
// version 2 (March 2022), sections 5.4 and 6, the "Read Mass and Number
// Concentrations" note (0x0413), the raw signals note (0x03D2) and the
// command comments of Sensirion's embedded-i2c-sen5x driver.

#include "embedded_sensor_codecs/sen5x.h"

#include "check.h"
#include "fake_sensirion_bus.h"

#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <optional>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Sen5x;
using codecs::Sen5xCapabilities;
using codecs::Sen5xError;
using codecs::Sen5xIo;
using codecs::Sen5xValues;
using codecs::Sen5xVariant;
using embedded_sensor_codecs_test::FakeSensirionBus;
using embedded_sensor_codecs_test::text_words;
using Bytes = std::vector<std::uint8_t>;

// Datasheet 6 example, CRC of 0xBEEF is 0x92.
constexpr std::array<std::uint8_t, 3> kGoodWord{0xBE, 0xEF, 0x92};
static_assert(*Sen5x::decode_word(kGoodWord) == 0xBEEF);
constexpr std::array<std::uint8_t, 3> kBadWord{0xBE, 0xEF, 0x93};
static_assert(Sen5x::decode_word(kBadWord).error() == Sen5xError::Crc);

// Variant numbers are stored by consumers and never change.
static_assert(std::to_underlying(Sen5xVariant::Sen50) == 1);
static_assert(std::to_underlying(Sen5xVariant::Sen54) == 2);
static_assert(std::to_underlying(Sen5xVariant::Sen55) == 3);
static_assert(codecs::sen5x_variant_name(Sen5xVariant::Sen54) == "SEN54");
static_assert(codecs::sen5x_variant_name(static_cast<Sen5xVariant>(0)) ==
              "unknown");
static_assert(*codecs::sen5x_variant_from_name("SEN55") == Sen5xVariant::Sen55);
static_assert(!codecs::sen5x_variant_from_name("SEN5").has_value());
static_assert(!codecs::sen5x_variant_from_name("SEN55 ").has_value());
static_assert(!codecs::sen5x_variant_from_name("SEN56").has_value());
static_assert(!codecs::sen5x_variant_from_name("00080000").has_value());
static_assert(Sen5x::kAddresses == std::array<std::uint8_t, 1>{0x69});

// The family form, "SEN5" and one digit. No member is guessed from it.
static_assert(codecs::sen5x_is_family_name("SEN56"));
static_assert(codecs::sen5x_is_family_name("SEN50"));
static_assert(!codecs::sen5x_is_family_name("SEN5"));
static_assert(!codecs::sen5x_is_family_name("SEN5X"));
static_assert(!codecs::sen5x_is_family_name("SEN560"));
static_assert(!codecs::sen5x_is_family_name("SEN66"));
static_assert(!codecs::sen5x_is_family_name("00080000"));

// One descriptor per member, in variant order, each with its own bit.
static_assert(codecs::kSen5xDescriptors.size() == Sen5x::kVariants.size());
static_assert([] {
  codecs::Sen5xMembers seen = 0;
  for (std::size_t i = 0; i < Sen5x::kVariants.size(); ++i) {
    const auto &descriptor = codecs::kSen5xDescriptors[i];
    if (descriptor.variant != Sen5x::kVariants[i] ||
        descriptor.bit != (1u << std::to_underlying(descriptor.variant)) ||
        descriptor.product_name !=
            codecs::sen5x_variant_name(descriptor.variant) ||
        descriptor.capabilities.rht_gas_only_mode !=
            codecs::sen5x_supports(Sen5x::kStartRhtGasOnlyMeasurement,
                                   descriptor.variant))
      return false;
    seen |= descriptor.bit;
  }
  return seen == codecs::kSen5xAllMembers;
}());
static_assert(!codecs::sen5x_descriptor(static_cast<Sen5xVariant>(0)));

// Command gating. 0x0037 is SEN54 and SEN55 only. An unknown member, or a
// value outside the enum, gets only what every member lists.
static_assert(!codecs::sen5x_supports(Sen5x::kStartRhtGasOnlyMeasurement,
                                      Sen5xVariant::Sen50));
static_assert(codecs::sen5x_supports(Sen5x::kStartRhtGasOnlyMeasurement,
                                     Sen5xVariant::Sen54));
static_assert(codecs::sen5x_supports(Sen5x::kStartRhtGasOnlyMeasurement,
                                     Sen5xVariant::Sen55));
static_assert(!codecs::sen5x_supports(Sen5x::kStartRhtGasOnlyMeasurement,
                                      std::nullopt));
static_assert(!codecs::sen5x_supports(Sen5x::kStartRhtGasOnlyMeasurement,
                                      static_cast<Sen5xVariant>(7)));
static_assert(codecs::sen5x_supports(Sen5x::kReadMeasuredValues, std::nullopt));
static_assert(codecs::sen5x_supports(Sen5x::kReadMeasuredRawValues,
                                     Sen5xVariant::Sen50));
static_assert(Sen5x::kStartMeasurement.members == codecs::kSen5xAllMembers);
static_assert(Sen5x::kDeviceReset.members == codecs::kSen5xAllMembers);

// Capabilities, datasheet table 1 and figure 5.
static_assert(codecs::sen5x_capabilities(Sen5xVariant::Sen50) ==
              Sen5xCapabilities{.pm_mass = true,
                                .pm_number = true,
                                .typical_particle_size = true});
static_assert(codecs::sen5x_capabilities(Sen5xVariant::Sen54).voc_index);
static_assert(!codecs::sen5x_capabilities(Sen5xVariant::Sen54).nox_index);
static_assert(codecs::sen5x_capabilities(Sen5xVariant::Sen54)
                  .rht_gas_only_mode);
static_assert(!codecs::sen5x_capabilities(Sen5xVariant::Sen50)
                   .rht_gas_only_mode);
static_assert(codecs::sen5x_capabilities(Sen5xVariant::Sen55).nox_index);
static_assert(codecs::sen5x_capabilities(std::nullopt) ==
              codecs::kSen5xFamilyCapabilities);
static_assert(codecs::sen5x_capabilities(static_cast<Sen5xVariant>(9)) ==
              codecs::kSen5xFamilyCapabilities);
static_assert(codecs::kSen5xFamilyCapabilities ==
              codecs::sen5x_capabilities(Sen5xVariant::Sen50));

// Word formats, sign, scale and unknown words, entry by entry.
constexpr bool same(const codecs::Sen5xWordFormat &format, bool is_signed,
                    float scale, std::uint16_t a, std::uint16_t b) {
  return format.is_signed == is_signed && format.scale == scale &&
         format.unknown[0] == a && format.unknown[1] == b;
}
static_assert(same(Sen5x::kMeasuredFormat[0], false, 10.0f, 0xFFFF, 0xFFFF));
static_assert(same(Sen5x::kMeasuredFormat[3], false, 10.0f, 0xFFFF, 0xFFFF));
static_assert(same(Sen5x::kMeasuredFormat[4], true, 100.0f, 0x7FFF, 0xFFFF));
static_assert(same(Sen5x::kMeasuredFormat[5], true, 200.0f, 0x7FFF, 0xFFFF));
static_assert(same(Sen5x::kMeasuredFormat[6], true, 10.0f, 0x7FFF, 0xFFFF));
static_assert(same(Sen5x::kMeasuredFormat[7], true, 10.0f, 0x7FFF, 0xFFFF));
static_assert(same(Sen5x::kPmFormat[4], false, 10.0f, 0xFFFF, 0xFFFF));
static_assert(same(Sen5x::kPmFormat[9], false, 1000.0f, 0xFFFF, 0xFFFF));
static_assert(same(Sen5x::kRawFormat[0], true, 100.0f, 0x7FFF, 0x7FFF));
static_assert(same(Sen5x::kRawFormat[1], true, 200.0f, 0x7FFF, 0x7FFF));
static_assert(same(Sen5x::kRawFormat[2], false, 1.0f, 0xFFFF, 0xFFFF));
static_assert(same(Sen5x::kRawFormat[3], false, 1.0f, 0xFFFF, 0xFFFF));

// Write Auto Cleaning Interval with 604800 s, 0x00093A80, datasheet 6.1.13.
static_assert(Sen5x::encode_write(0x8004, std::array<std::uint16_t, 2>{
                                              0x0009, 0x3A80})[0] == 0x80);

// Measured values for PM1 12.3, PM2.5 45.6, PM4 78.9, PM10 100.0 ug/m3,
// RH 45.67 %, T -10.5 C, VOC 100.0 and NOx 1.0, datasheet 6.1.5 scales.
constexpr std::array<std::uint16_t, 8> kWords{
    123,
    456,
    789,
    1000,
    4567,
    std::bit_cast<std::uint16_t>(static_cast<std::int16_t>(-2100)),
    1000,
    10};

constexpr Sen5xValues kSen55 =
    Sen5x::decode_measured_values(kWords, Sen5xVariant::Sen55);
static_assert(*kSen55.pm1_ug_m3 == 12.3f && *kSen55.pm25_ug_m3 == 45.6f);
static_assert(*kSen55.pm4_ug_m3 == 78.9f && *kSen55.pm10_ug_m3 == 100.0f);
static_assert(*kSen55.relative_humidity_percent == 45.67f);
static_assert(*kSen55.temperature_c == -10.5f);
static_assert(*kSen55.voc_index == 100.0f && *kSen55.nox_index == 1.0f);
static_assert(kSen55.raw == kWords);

// SEN54 has no NOx, even when the word holds a number.
constexpr Sen5xValues kSen54 =
    Sen5x::decode_measured_values(kWords, Sen5xVariant::Sen54);
static_assert(!kSen54.nox_index.has_value() && *kSen54.voc_index == 100.0f);
static_assert(kSen54.raw[7] == 10);
// SEN50 is PM only.
constexpr Sen5xValues kSen50 =
    Sen5x::decode_measured_values(kWords, Sen5xVariant::Sen50);
static_assert(*kSen50.pm25_ug_m3 == 45.6f);
static_assert(!kSen50.relative_humidity_percent && !kSen50.temperature_c);
static_assert(!kSen50.voc_index && !kSen50.nox_index);

// Unknown words. PM words 0xFFFF, as in RHT/Gas-Only Measurement Mode. The
// int16 words take 0xFFFF (datasheet 6.1.5) and 0x7FFF (Sensirion driver).
constexpr Sen5xValues kUnknown = [] {
  auto words = kWords;
  words[0] = 0xFFFF;
  words[3] = 0xFFFF;
  words[4] = 0x7FFF;
  words[5] = 0xFFFF;
  words[6] = 0x7FFF;
  words[7] = 0xFFFF;
  return Sen5x::decode_measured_values(words, Sen5xVariant::Sen55);
}();
static_assert(!kUnknown.pm1_ug_m3 && !kUnknown.pm10_ug_m3);
static_assert(*kUnknown.pm25_ug_m3 == 45.6f && *kUnknown.pm4_ug_m3 == 78.9f);
static_assert(!kUnknown.relative_humidity_percent && !kUnknown.temperature_c);
static_assert(!kUnknown.voc_index && !kUnknown.nox_index);
static_assert(kUnknown.raw[4] == 0x7FFF && kUnknown.raw[5] == 0xFFFF);
// 0xFFFE is a reading, PM 6553.4 and T -0.01 C.
constexpr Sen5xValues kEdge = Sen5x::decode_measured_values(
    {0xFFFE, 0, 0, 0, 0, 0xFFFE, 0, 0}, Sen5xVariant::Sen55);
static_assert(*kEdge.pm1_ug_m3 == 6553.4f && *kEdge.temperature_c == -0.01f);
static_assert(*kEdge.pm25_ug_m3 == 0.0f);
// 0x7FFF is a PM reading, 3276.7 ug/m3, not an unknown word for uint16.
static_assert(*Sen5x::decode_measured_values({0x7FFF, 0, 0, 0, 0, 0, 0, 0},
                                             Sen5xVariant::Sen50)
                   .pm1_ug_m3 == 3276.7f);
// Each int16 word on its own with each unknown word.
static_assert([] {
  for (std::size_t i = 4; i < 8; ++i) {
    for (const std::uint16_t unknown : {0x7FFF, 0xFFFF}) {
      std::array<std::uint16_t, 8> words{};
      words[i] = unknown;
      const auto v = Sen5x::decode_measured_values(words, Sen5xVariant::Sen55);
      const std::array<std::optional<float>, 4> fields{
          v.relative_humidity_percent, v.temperature_c, v.voc_index,
          v.nox_index};
      for (std::size_t j = 0; j < 4; ++j) {
        if (fields[j].has_value() == (j == i - 4))
          return false;
      }
    }
  }
  return true;
}());
// An unknown member fills PM only and keeps every word.
constexpr Sen5xValues kFamily =
    Sen5x::decode_measured_values(kWords, std::nullopt);
static_assert(*kFamily.pm1_ug_m3 == 12.3f && !kFamily.temperature_c);
static_assert(!kFamily.voc_index && kFamily.raw == kWords);

// Read Measured PM Values, 0x0413.
constexpr std::array<std::uint16_t, 10> kPmWords{
    123, 456, 789, 1000, 3005, 3500, 3600, 3610, 3612, 625};
constexpr auto kPm = Sen5x::decode_pm_values(kPmWords);
static_assert(*kPm.pm1_ug_m3 == 12.3f && *kPm.pm10_ug_m3 == 100.0f);
static_assert(*kPm.pm0p5_per_cm3 == 300.5f && *kPm.pm1_per_cm3 == 350.0f);
static_assert(*kPm.pm2p5_per_cm3 == 360.0f && *kPm.pm4_per_cm3 == 361.0f);
static_assert(*kPm.pm10_per_cm3 == 361.2f);
static_assert(*kPm.typical_particle_size_um == 0.625f);
constexpr auto kPmUnknown = Sen5x::decode_pm_values(
    {0xFFFF, 0, 0, 0, 0xFFFF, 0, 0, 0, 0, 0xFFFF});
static_assert(!kPmUnknown.pm1_ug_m3 && !kPmUnknown.pm0p5_per_cm3);
static_assert(!kPmUnknown.typical_particle_size_um);
static_assert(*kPmUnknown.pm25_ug_m3 == 0.0f);
static_assert(*Sen5x::decode_pm_values({0, 0, 0, 0, 0, 0, 0, 0, 0, 0x7FFF})
                   .typical_particle_size_um == 32.767f);

// Read Measured Raw Values, 0x03D2. Raw RH 50.0 %, raw T 25.0 C.
constexpr std::array<std::uint16_t, 4> kRawWords{5000, 5000, 31000, 16000};
constexpr auto kRaw = Sen5x::decode_raw_values(kRawWords, Sen5xVariant::Sen55);
static_assert(*kRaw.relative_humidity_percent == 50.0f);
static_assert(*kRaw.temperature_c == 25.0f);
static_assert(*kRaw.voc_raw == 31000 && *kRaw.nox_raw == 16000);
static_assert(!Sen5x::decode_raw_values(kRawWords, Sen5xVariant::Sen54)
                   .nox_raw.has_value());
static_assert(!Sen5x::decode_raw_values(kRawWords, Sen5xVariant::Sen50)
                   .temperature_c.has_value());
// Raw note sentinels, 0x7FFF for int16 and 0xFFFF for uint16. NOx reads
// 0xFFFF for 10 to 11 s after power-on.
constexpr auto kRawUnknown = Sen5x::decode_raw_values(
    {0x7FFF, 0x7FFF, 0xFFFF, 0xFFFF}, Sen5xVariant::Sen55);
static_assert(!kRawUnknown.relative_humidity_percent);
static_assert(!kRawUnknown.temperature_c);
static_assert(!kRawUnknown.voc_raw && !kRawUnknown.nox_raw);
// 0xFFFF as a raw int16 is a reading, -0.01 % and -0.005 C. 0x7FFF as raw
// VOC or NOx is a reading too.
constexpr auto kRawEdge = Sen5x::decode_raw_values(
    {0xFFFF, 0xFFFF, 0x7FFF, 0x7FFF}, Sen5xVariant::Sen55);
static_assert(*kRawEdge.relative_humidity_percent == -0.01f);
static_assert(*kRawEdge.temperature_c == -0.005f);
static_assert(*kRawEdge.voc_raw == 0x7FFF && *kRawEdge.nox_raw == 0x7FFF);
static_assert(!Sen5x::decode_raw_values(kRawWords, std::nullopt)
                   .voc_raw.has_value());

void identify_every_variant() {
  for (const auto variant : Sen5x::kVariants) {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text(codecs::sen5x_variant_name(variant));
    bus.reply_text("0123456789ABCDEF");
    bus.reply({0x0203});
    CHECK(!sensor.member());
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->variant == variant && sensor.member() == variant);
    CHECK(identity->product_name.view() == codecs::sen5x_variant_name(variant));
    CHECK(identity->serial.view() == "0123456789ABCDEF");
    CHECK(identity->firmware.major == 2 && identity->firmware.minor == 3);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD014, 0xD033, 0xD100}));
    CHECK((bus.delays == std::vector<std::uint32_t>{50, 50, 20}));
    // Reads only, every write is a bare command.
    for (const auto &write : bus.writes)
      CHECK(write.size() == 2);
    CHECK(bus.replies.empty());
  }
}

void identify_unknown_member() {
  // A clean name of the SEN5x form that no source publishes. The family,
  // no member, and the driver keeps to what every member lists.
  FakeSensirionBus bus;
  Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen55);
  bus.reply_text("SEN56");
  bus.reply_text("1");
  bus.reply({0x0300});
  const auto identity = sensor.identify();
  CHECK(identity && !identity->variant);
  CHECK(identity->product_name.view() == "SEN56");
  CHECK(!sensor.member());
  const auto commands = bus.commands.size();
  CHECK(fails_with(sensor.start_rht_gas_only_measurement(),
                   Sen5xError::NotSupported));
  CHECK(bus.commands.size() == commands);
  bus.reply(kWords);
  const auto values = sensor.read_measured_values();
  CHECK(values && *values->pm10_ug_m3 == 100.0f && !values->nox_index);
}

void identify_refusals() {
  // A clean name that is not of the SEN5x form. Nothing more is read, and
  // the member stays as it was.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen54);
    bus.reply_text("SEN66");
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sen5xError::UnknownProduct);
    CHECK(bus.commands.size() == 1 && sensor.member() == Sen5xVariant::Sen54);
  }
  // An SPS30 product type is not a SEN5x name.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text("00080000");
    CHECK(fails_with(sensor.identify(), Sen5xError::UnknownProduct));
  }
  // A NACK on the name, then on a later read.
  {
    FakeSensirionBus bus;
    bus.nack_commands = {0xD014};
    Sen5x sensor(bus.io<Sen5xIo>());
    CHECK(fails_with(sensor.identify(), Sen5xError::WriteNack));
    CHECK(bus.reads == 0 && bus.delays.empty());
  }
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text("SEN54");
    bus.nack_commands = {0xD033};
    CHECK(fails_with(sensor.identify(), Sen5xError::WriteNack));
  }
  // A CRC flip in the last word of the serial.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text("SEN54");
    bus.reply_text("1234");
    bus.replies.back()[47] ^= 0x01;
    CHECK(fails_with(sensor.identify(), Sen5xError::Crc));
    CHECK(bus.replies.empty() && bus.commands.size() == 2);
  }
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text("SEN55");
    bus.corrupt_byte = 47;
    CHECK(fails_with(sensor.identify(), Sen5xError::Crc));
  }
  // A short version reply.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text("SEN55");
    bus.reply_text("1");
    bus.replies.push_back({0x02});
    CHECK(fails_with(sensor.identify(), Sen5xError::ReadNack));
  }
  // A control byte in the name.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text("SEN\n5");
    CHECK(fails_with(sensor.identify(), Sen5xError::BadText));
  }
}

void measure() {
  FakeSensirionBus bus;
  Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen55);
  // 0x0413 needs a stored firmware version above 0.7.
  bus.reply({0x0200});
  CHECK(sensor.firmware_version().has_value());
  bus.commands.clear();
  bus.writes.clear();
  bus.delays.clear();
  CHECK(sensor.start_measurement().has_value());
  bus.reply({0x0001});
  const auto ready = sensor.data_ready();
  CHECK(ready && *ready);
  bus.reply({0x0000});
  const auto idle = sensor.data_ready();
  CHECK(idle && !*idle);
  bus.reply(kWords);
  const auto values = sensor.read_measured_values();
  CHECK(values && *values->temperature_c == -10.5f);
  CHECK(*values->nox_index == 1.0f && values->raw == kWords);
  bus.reply(kPmWords);
  const auto pm = sensor.read_pm_values();
  CHECK(pm && *pm->pm10_per_cm3 == 361.2f);
  bus.reply(kRawWords);
  const auto raw = sensor.read_raw_values();
  CHECK(raw && *raw->voc_raw == 31000 && *raw->nox_raw == 16000);
  CHECK(sensor.start_rht_gas_only_measurement().has_value());
  CHECK(sensor.stop_measurement().has_value());
  CHECK((bus.commands == std::vector<std::uint16_t>{0x0021, 0x0202, 0x0202,
                                                    0x03C4, 0x0413, 0x03D2,
                                                    0x0037, 0x0104}));
  CHECK((bus.delays ==
         std::vector<std::uint32_t>{50, 20, 20, 20, 20, 20, 50, 200}));
  CHECK((bus.writes[0] == Bytes{0x00, 0x21}));
  CHECK(bus.replies.empty());
}

void gating() {
  // SEN50 does not list 0x0037. Nothing is sent and nothing waited.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen50);
    CHECK(!sensor.supports(Sen5x::kStartRhtGasOnlyMeasurement));
    CHECK(fails_with(sensor.start_rht_gas_only_measurement(),
                     Sen5xError::NotSupported));
    CHECK(bus.commands.empty() && bus.delays.empty());
    bus.reply(kRawWords);
    const auto raw = sensor.read_raw_values();
    CHECK(raw && !raw->temperature_c && !raw->voc_raw);
  }
  // Before identify() the member is unknown.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    CHECK(fails_with(sensor.start_rht_gas_only_measurement(),
                     Sen5xError::NotSupported));
    CHECK(sensor.start_measurement().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0021}));
  }
  // A value outside the enum counts as unknown.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), static_cast<Sen5xVariant>(4));
    CHECK(!sensor.member());
    CHECK(fails_with(sensor.start_rht_gas_only_measurement(),
                     Sen5xError::NotSupported));
  }
  // SEN54 lists it.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen54);
    CHECK(sensor.start_rht_gas_only_measurement().has_value());
    CHECK((bus.writes.back() == Bytes{0x00, 0x37}));
  }
  // A missing callback is reported before the gate.
  {
    Sen5x sensor(Sen5xIo{}, Sen5xVariant::Sen50);
    CHECK(fails_with(sensor.start_rht_gas_only_measurement(),
                     Sen5xError::IoUnset));
  }
  CHECK(std::strcmp(codecs::sen5x_error_name(Sen5xError::NotSupported),
                    "not-supported") == 0);
}

void crc_nack_and_short_read() {
  FakeSensirionBus bus;
  Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen55);
  bus.reply({0x0200});
  CHECK(sensor.firmware_version().has_value());
  // A CRC flip in the last word fails the whole read, no partial row.
  bus.reply(kWords);
  bus.corrupt_byte = 23;
  const auto crc = sensor.read_measured_values();
  CHECK(!crc && crc.error() == Sen5xError::Crc);
  bus.reply(kPmWords);
  bus.corrupt_byte = 0;
  CHECK(fails_with(sensor.read_pm_values(), Sen5xError::Crc));

  // A short reply, 7 of the 8 words.
  bus.reply(std::span<const std::uint16_t>(kWords.data(), 7));
  const auto short_read = sensor.read_measured_values();
  CHECK(!short_read && short_read.error() == Sen5xError::ReadNack);

  // A write NACK reads nothing and waits nothing.
  bus.nack_write = true;
  const auto delays = bus.delays.size();
  const auto reads = bus.reads;
  CHECK(fails_with(sensor.read_measured_values(), Sen5xError::WriteNack));
  CHECK(fails_with(sensor.stop_measurement(), Sen5xError::WriteNack));
  CHECK(bus.delays.size() == delays && bus.reads == reads);
  bus.nack_write = false;

  bus.nack_read = true;
  CHECK(fails_with(sensor.data_ready(), Sen5xError::ReadNack));
  bus.nack_read = false;
  CHECK(bus.replies.empty());
  CHECK(std::strcmp(codecs::sen5x_error_name(Sen5xError::UnknownProduct),
                    "unknown-product") == 0);
}

void status_bits() {
  FakeSensirionBus bus;
  Sen5x sensor(bus.io<Sen5xIo>());
  // Speed (21), cleaning (19), gas (7), RHT (6), laser (5), fan (4).
  bus.reply({0x0028, 0x00F0});
  const auto status = sensor.read_device_status();
  CHECK(status && status->raw == 0x002800F0u);
  CHECK(status->fan_speed_warning() && status->fan_cleaning());
  CHECK(status->gas_error() && status->rht_error());
  CHECK(status->laser_error() && status->fan_error() && status->error());
  CHECK(bus.commands.back() == 0xD206);

  // Reserved bits alone are nothing.
  bus.reply({static_cast<std::uint16_t>(~0x0028u),
             static_cast<std::uint16_t>(~0x00F0u)});
  const auto reserved = sensor.read_device_status();
  CHECK(reserved && !reserved->fan_speed_warning());
  CHECK(!reserved->fan_cleaning() && !reserved->error());

  CHECK(sensor.clear_device_status().has_value());
  CHECK((bus.writes.back() == Bytes{0xD2, 0x10}));
  CHECK(bus.delays.back() == 20);

  constexpr codecs::Sen5xStatus kCleaning{.raw = 1u << 19};
  static_assert(kCleaning.fan_cleaning() && !kCleaning.error());
  static_assert(codecs::Sen5xStatus::kDefined == 0x002800F0u);
}

void cleaning_and_reset() {
  FakeSensirionBus bus;
  Sen5x sensor(bus.io<Sen5xIo>());
  CHECK(sensor.start_fan_cleaning().has_value());
  bus.reply({0x0009, 0x3A80});
  const auto interval = sensor.read_auto_cleaning_interval();
  CHECK(interval && *interval == Sen5x::kDefaultAutoCleaningIntervalS);
  CHECK(sensor.write_auto_cleaning_interval(0).has_value());
  CHECK((bus.writes.back() ==
         Bytes{0x80, 0x04, 0x00, 0x00, 0x81, 0x00, 0x00, 0x81}));
  CHECK(sensor.write_auto_cleaning_interval(0x00093A80u).has_value());
  const std::array<std::uint8_t, 2> high{0x00, 0x09};
  const std::array<std::uint8_t, 2> low{0x3A, 0x80};
  CHECK((bus.writes.back() == Bytes{0x80, 0x04, 0x00, 0x09,
                                    codecs::sensirion_crc8(high), 0x3A, 0x80,
                                    codecs::sensirion_crc8(low)}));
  CHECK(sensor.device_reset().has_value());
  CHECK((bus.commands == std::vector<std::uint16_t>{0x5607, 0x8004, 0x8004,
                                                    0x8004, 0xD304}));
  CHECK((bus.delays == std::vector<std::uint32_t>{20, 20, 20, 20, 200}));
}

void unset_io() {
  FakeSensirionBus bus;
  auto io = bus.io<Sen5xIo>();
  io.read = nullptr;
  Sen5x sensor(io);
  CHECK(fails_with(sensor.identify(), Sen5xError::IoUnset));
  CHECK(fails_with(sensor.start_measurement(), Sen5xError::IoUnset));
  CHECK(bus.commands.empty());
  Sen5x empty(Sen5xIo{});
  CHECK(fails_with(empty.data_ready(), Sen5xError::IoUnset));
}

// The PM note gives 0x0413 to firmware above 0.7. With byte 1 read as the
// minor, as the Sensirion driver reads it, that is 0.8 or later. No stored
// version, or one at or below 0.7, returns NotSupported with no bus traffic.
void firmware_gate() {
  static_assert(Sen5x::kReadMeasuredPmValues.min_firmware ==
                codecs::Sen5xVersion{.major = 0, .minor = 8});
  static_assert(Sen5x::kReadMeasuredValues.min_firmware ==
                codecs::Sen5xVersion{});
  static_assert(codecs::Sen5xVersion{0, 7} < codecs::Sen5xVersion{0, 8});
  static_assert(codecs::Sen5xVersion{1, 0} > codecs::Sen5xVersion{0, 8});

  // A member given at construction, no version read yet.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen55);
    CHECK(!sensor.firmware().has_value());
    CHECK(!sensor.supports(Sen5x::kReadMeasuredPmValues));
    CHECK(fails_with(sensor.read_pm_values(), Sen5xError::NotSupported));
    CHECK(bus.commands.empty() && bus.delays.empty() && bus.reads == 0);
  }
  // Firmware 0.7 is not above 0.7.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen50);
    bus.reply({0x0007});
    CHECK(sensor.firmware_version().has_value());
    CHECK((sensor.firmware() == codecs::Sen5xVersion{0, 7}));
    bus.commands.clear();
    CHECK(fails_with(sensor.read_pm_values(), Sen5xError::NotSupported));
    CHECK(bus.commands.empty());
    // Ungated commands still go out.
    CHECK(sensor.start_measurement().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0021}));
  }
  // Firmware 0.8 from firmware_version() opens it.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen50);
    bus.reply({0x0008});
    CHECK(sensor.firmware_version().has_value());
    bus.commands.clear();
    bus.reply(kPmWords);
    const auto pm = sensor.read_pm_values();
    CHECK(pm && *pm->typical_particle_size_um == 0.625f);
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0413}));
  }
  // identify() stores the version, and an unknown member still gets 0x0413,
  // which every member lists.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>());
    bus.reply_text("SEN56");
    bus.reply_text("1");
    bus.reply({0x0100});
    CHECK(sensor.identify().has_value());
    CHECK((sensor.firmware() == codecs::Sen5xVersion{1, 0}));
    bus.commands.clear();
    bus.reply(kPmWords);
    CHECK(sensor.read_pm_values().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0413}));
  }
  // identify() forgets the version first, so a failed one shuts the gate.
  {
    FakeSensirionBus bus;
    Sen5x sensor(bus.io<Sen5xIo>(), Sen5xVariant::Sen55);
    bus.reply({0x0200});
    CHECK(sensor.firmware_version().has_value());
    bus.reply_text("SPS30");
    CHECK(fails_with(sensor.identify(), Sen5xError::UnknownProduct));
    CHECK(!sensor.firmware().has_value());
    bus.commands.clear();
    CHECK(fails_with(sensor.read_pm_values(), Sen5xError::NotSupported));
    CHECK(bus.commands.empty());
  }
}
} // namespace

int main() {
  identify_every_variant();
  identify_unknown_member();
  identify_refusals();
  measure();
  gating();
  crc_nack_and_short_read();
  status_bits();
  cleaning_and_reset();
  unset_io();
  firmware_gate();
  return 0;
}
