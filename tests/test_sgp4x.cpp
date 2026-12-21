// The SGP40 and SGP41 driver on a fake bus. Byte values come from the SGP40
// datasheet version 1.2 and the SGP41 datasheet version 1.0, sections 3
// and 4.

#include "embedded_sensor_codecs/sgp4x.h"

#include "check.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Sgp4x;
using codecs::Sgp4xCompensation;
using codecs::Sgp4xError;
using codecs::Sgp4xIo;
using codecs::Sgp4xVariant;

// The variant numbers are stored by consumers and never change.
static_assert(std::to_underlying(Sgp4xVariant::Sgp40) == 1);
static_assert(std::to_underlying(Sgp4xVariant::Sgp41) == 2);
static_assert(codecs::sgp4x_variant_name(Sgp4xVariant::Sgp40) == "sgp40");
static_assert(codecs::sgp4x_variant_name(Sgp4xVariant::Sgp41) == "sgp41");
static_assert(codecs::sgp4x_variant_name(static_cast<Sgp4xVariant>(0)) ==
              "unknown");
static_assert(Sgp4x::kAddresses.size() == 1 && Sgp4x::kAddresses[0] == 0x59);

// Capabilities per variant.
static_assert(codecs::sgp4x_capabilities(Sgp4xVariant::Sgp40).voc_raw_ticks);
static_assert(!codecs::sgp4x_capabilities(Sgp4xVariant::Sgp40).nox_raw_ticks);
static_assert(codecs::sgp4x_capabilities(Sgp4xVariant::Sgp41).voc_raw_ticks);
static_assert(codecs::sgp4x_capabilities(Sgp4xVariant::Sgp41).nox_raw_ticks);
static_assert(!codecs::sgp4x_capabilities(static_cast<Sgp4xVariant>(0))
                   .voc_raw_ticks);

// Layout rows, table 8 of each datasheet.
static_assert(codecs::sgp4x_layout(Sgp4xVariant::Sgp40)->measure.id == 0x260F);
static_assert(codecs::sgp4x_layout(Sgp4xVariant::Sgp40)->measure.max_ms == 30);
static_assert(codecs::sgp4x_layout(Sgp4xVariant::Sgp40)->conditioning.id == 0);
static_assert(codecs::sgp4x_layout(Sgp4xVariant::Sgp41)->measure.id == 0x2619);
static_assert(codecs::sgp4x_layout(Sgp4xVariant::Sgp41)->measure.max_ms == 50);
static_assert(codecs::sgp4x_layout(Sgp4xVariant::Sgp41)->measure.reply_words ==
              2);
static_assert(codecs::sgp4x_layout(Sgp4xVariant::Sgp41)->conditioning.id ==
              0x2612);
static_assert(!codecs::sgp4x_layout(static_cast<Sgp4xVariant>(3)).has_value());

// The CRCs of table 10 (SGP40) and table 12 (SGP41).
static_assert(codecs::sensirion_crc8(std::array<std::uint8_t, 2>{0x80, 0x00}) ==
              0xA2);
static_assert(codecs::sensirion_crc8(std::array<std::uint8_t, 2>{0x66, 0x66}) ==
              0x93);
static_assert(codecs::sensirion_crc8(std::array<std::uint8_t, 2>{0x00, 0x00}) ==
              0x81);
static_assert(codecs::sensirion_crc8(std::array<std::uint8_t, 2>{0xFF, 0xFF}) ==
              0xAC);

// The measure command without compensation, SGP40 table 9.
static_assert(Sgp4x::encode_command(
                  0x260F, std::array<std::uint16_t, 2>{0x8000, 0x6666}) ==
              std::array<std::uint8_t, 8>{0x26, 0x0F, 0x80, 0x00, 0xA2, 0x66,
                                          0x66, 0x93});

// Compensation ticks, table 10 and table 12. Default, minimum and maximum.
static_assert(codecs::sgp4x_compensation(50.0f, 25.0f)->humidity_ticks ==
              0x8000);
static_assert(codecs::sgp4x_compensation(50.0f, 25.0f)->temperature_ticks ==
              0x6666);
static_assert(codecs::sgp4x_compensation(0.0f, -45.0f)->humidity_ticks == 0);
static_assert(codecs::sgp4x_compensation(0.0f, -45.0f)->temperature_ticks == 0);
static_assert(codecs::sgp4x_compensation(100.0f, 130.0f)->humidity_ticks ==
              0xFFFF);
static_assert(codecs::sgp4x_compensation(100.0f, 130.0f)->temperature_ticks ==
              0xFFFF);
static_assert(Sgp4xCompensation{}.humidity_ticks == 0x8000 &&
              Sgp4xCompensation{}.temperature_ticks == 0x6666);
static_assert(codecs::sgp4x_compensation(100.5f, 25.0f).error() ==
              Sgp4xError::OutOfRange);
static_assert(codecs::sgp4x_compensation(-0.5f, 25.0f).error() ==
              Sgp4xError::OutOfRange);
static_assert(codecs::sgp4x_compensation(50.0f, -45.5f).error() ==
              Sgp4xError::OutOfRange);
static_assert(codecs::sgp4x_compensation(50.0f, 130.5f).error() ==
              Sgp4xError::OutOfRange);

// Serial words, most significant first.
static_assert(Sgp4x::decode_serial({0x0000, 0x0123, 0x4567}) == 0x01234567u);
static_assert(Sgp4x::decode_serial({0xABCD, 0xEF01, 0x2345}) ==
              0xABCDEF012345ull);

// Self test words, SGP40 table 13 and SGP41 table 15.
using codecs::Sgp4xSelfTestFormat;
static_assert(Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PatternByte, 0xD400)
                  ->voc_pass);
static_assert(Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PatternByte, 0xD4FF)
                  ->voc_pass);
static_assert(!Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PatternByte, 0x4B00)
                   ->voc_pass);
static_assert(!Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PatternByte, 0xD400)
                   ->nox_pass.has_value());
static_assert(Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PatternByte, 0x00D4)
                  .error() == Sgp4xError::UnexpectedReply);
static_assert(*Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PixelBits, 0xFFFC)
                   ->nox_pass);
static_assert(Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PixelBits, 0xFFFC)
                  ->voc_pass);
static_assert(!Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PixelBits, 0x0001)
                   ->voc_pass);
static_assert(*Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PixelBits, 0x0001)
                   ->nox_pass);
static_assert(!*Sgp4x::decode_self_test(Sgp4xSelfTestFormat::PixelBits, 0x0002)
                    ->nox_pass);

// Decode runs at compile time. The datasheets define no invalid raw value,
// so 0xFFFF is still a reading.
static_assert(*Sgp4x::decode_sgp40({0xFFFF}).voc_raw_ticks == 0xFFFF);
static_assert(!Sgp4x::decode_sgp40({0x1234}).nox_raw_ticks.has_value());
static_assert(*Sgp4x::decode_sgp41({0x1234, 0x5678}).nox_raw_ticks == 0x5678);
static_assert(Sgp4x::decode_sgp41({0x1234, 0x5678}).raw[0] == 0x1234);

using Bytes = std::vector<std::uint8_t>;

void put_word(Bytes &out, std::uint16_t word) {
  const std::array<std::uint8_t, 2> data{static_cast<std::uint8_t>(word >> 8),
                                         static_cast<std::uint8_t>(word)};
  out.push_back(data[0]);
  out.push_back(data[1]);
  out.push_back(codecs::sensirion_crc8(data));
}

struct FakeBus {
  std::vector<Bytes> writes;
  std::vector<std::uint32_t> delays;
  std::deque<Bytes> replies;
  int reads = 0;
  bool nack_write = false;
  bool nack_read = false;
  int corrupt_byte = -1;

  Sgp4xIo io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }
  void reply(std::initializer_list<std::uint16_t> words) {
    Bytes bytes;
    for (const auto word : words)
      put_word(bytes, word);
    replies.push_back(bytes);
  }
  void reply_bytes(Bytes bytes) { replies.push_back(std::move(bytes)); }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == 0x59);
    bus.writes.emplace_back(data.begin(), data.end());
    return !bus.nack_write;
  }
  // A reply shorter than the read is a short read, the bus reports failure.
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == 0x59);
    ++bus.reads;
    if (bus.nack_read)
      return false;
    CHECK(!bus.replies.empty());
    auto bytes = bus.replies.front();
    bus.replies.pop_front();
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

void identify_each_variant() {
  for (const auto variant : {Sgp4xVariant::Sgp40, Sgp4xVariant::Sgp41}) {
    FakeBus bus;
    Sgp4x sensor(bus.io(), variant);
    bus.reply({0x0000, 0x0402, 0x5D1F});
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->variant.has_value() && *identity->variant == variant);
    CHECK(identity->serial == 0x04025D1Fu);
    CHECK(!identity->variant_from_device);
    // One read only transaction, get serial number, then 1 ms.
    CHECK((bus.writes == std::vector<Bytes>{{0x36, 0x82}}));
    CHECK((bus.delays == std::vector<std::uint32_t>{1}));
    CHECK(bus.reads == 1);
  }
}

void identify_without_variant() {
  // No variant is guessed, and the serial still comes back from one read.
  FakeBus bus;
  Sgp4x sensor(bus.io());
  bus.reply({0x0001, 0x0002, 0x0003});
  const auto identity = sensor.identify();
  CHECK(identity.has_value());
  CHECK(!identity->variant.has_value());
  CHECK(identity->serial == 0x000100020003ull);
  CHECK(!identity->variant_from_device);
  CHECK(bus.writes.size() == 1 && bus.reads == 1);
  bus.reply({0x0001, 0x0002, 0x0003});
  const auto serial = sensor.serial_number();
  CHECK(serial && *serial == 0x000100020003ull);
  // A value that names no member is not a variant either.
  FakeBus other;
  Sgp4x unknown(other.io(), static_cast<Sgp4xVariant>(0));
  other.reply({0x0001, 0x0002, 0x0003});
  const auto none = unknown.identify();
  CHECK(none && !none->variant.has_value() && none->serial == 0x000100020003ull);
  // Measurements need a variant and send nothing without one.
  FakeBus quiet;
  Sgp4x undeclared(quiet.io());
  CHECK(fails_with(undeclared.measure(), Sgp4xError::VariantUndeclared));
  CHECK(fails_with(undeclared.execute_conditioning(),
                   Sgp4xError::VariantUndeclared));
  CHECK(fails_with(undeclared.execute_self_test(),
                   Sgp4xError::VariantUndeclared));
  CHECK(quiet.writes.empty() && quiet.reads == 0);
}

void sgp40_measure() {
  FakeBus bus;
  Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp40);
  bus.reply({0x7A2C});
  const auto values = sensor.measure();
  CHECK(values.has_value());
  CHECK(*values->voc_raw_ticks == 0x7A2C);
  CHECK(!values->nox_raw_ticks.has_value());
  CHECK(values->raw[0] == 0x7A2C && values->raw[1] == 0);
  CHECK((bus.writes[0] ==
         Bytes{0x26, 0x0F, 0x80, 0x00, 0xA2, 0x66, 0x66, 0x93}));
  CHECK((bus.delays == std::vector<std::uint32_t>{30}));
}

void sgp41_measure_with_compensation() {
  FakeBus bus;
  Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp41);
  // 100 %RH and -45 C are the ends of table 12, all ones and all zeros.
  const auto compensation = codecs::sgp4x_compensation(100.0f, -45.0f);
  CHECK(compensation.has_value());
  bus.reply({0x6F00, 0x3E80});
  const auto values = sensor.measure(*compensation);
  CHECK(values.has_value());
  CHECK(*values->voc_raw_ticks == 0x6F00 && *values->nox_raw_ticks == 0x3E80);
  CHECK((bus.writes[0] ==
         Bytes{0x26, 0x19, 0xFF, 0xFF, 0xAC, 0x00, 0x00, 0x81}));
  CHECK((bus.delays == std::vector<std::uint32_t>{50}));
  // NaN never becomes a compensation input.
  const float nan = std::numeric_limits<float>::quiet_NaN();
  CHECK(fails_with(codecs::sgp4x_compensation(nan, 25.0f),
                   Sgp4xError::OutOfRange));
  CHECK(fails_with(codecs::sgp4x_compensation(50.0f, nan),
                   Sgp4xError::OutOfRange));
}

void sgp41_conditioning() {
  FakeBus bus;
  Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp41);
  bus.reply({0x6500});
  const auto voc = sensor.execute_conditioning();
  CHECK(voc && *voc == 0x6500);
  // Section 3.1 and table 9, always the default inputs.
  CHECK((bus.writes[0] ==
         Bytes{0x26, 0x12, 0x80, 0x00, 0xA2, 0x66, 0x66, 0x93}));
  CHECK((bus.delays == std::vector<std::uint32_t>{50}));

  FakeBus quiet;
  Sgp4x sgp40(quiet.io(), Sgp4xVariant::Sgp40);
  CHECK(fails_with(sgp40.execute_conditioning(), Sgp4xError::Unsupported));
  CHECK(quiet.writes.empty() && quiet.reads == 0);
}

void self_test_and_heater_off() {
  {
    FakeBus bus;
    Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp40);
    bus.reply({0xD400});
    const auto passed = sensor.execute_self_test();
    CHECK(passed && passed->voc_pass && !passed->nox_pass.has_value());
    bus.reply({0x4B00});
    const auto failed = sensor.execute_self_test();
    CHECK(failed && !failed->voc_pass);
    bus.reply({0x1234});
    CHECK(fails_with(sensor.execute_self_test(), Sgp4xError::UnexpectedReply));
    CHECK((bus.writes[0] == Bytes{0x28, 0x0E}));
    CHECK((bus.delays == std::vector<std::uint32_t>{320, 320, 320}));
  }
  {
    FakeBus bus;
    Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp41);
    bus.reply({0x0002});
    const auto result = sensor.execute_self_test();
    CHECK(result && result->voc_pass && !*result->nox_pass);
    CHECK(result->raw == 0x0002);
    CHECK(sensor.turn_heater_off().has_value());
    CHECK((bus.writes[1] == Bytes{0x36, 0x15}));
    CHECK((bus.delays == std::vector<std::uint32_t>{320, 1}));
    CHECK(bus.reads == 1); // heater off reads nothing
  }
}

void bus_failures() {
  {
    FakeBus bus;
    Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp40);
    bus.nack_write = true;
    CHECK(fails_with(sensor.measure(), Sgp4xError::WriteNack));
    CHECK(bus.reads == 0 && bus.delays.empty());
  }
  {
    FakeBus bus;
    Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp41);
    bus.nack_read = true;
    CHECK(fails_with(sensor.identify(), Sgp4xError::ReadNack));
  }
  {
    // Two words asked, one sent.
    FakeBus bus;
    Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp41);
    bus.reply({0x1234});
    CHECK(fails_with(sensor.measure(), Sgp4xError::ReadNack));
  }
  {
    // A CRC error in any word of the serial number.
    for (const int byte : {2, 5, 8, 0, 7}) {
      FakeBus bus;
      Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp40);
      bus.reply({0x0001, 0x0002, 0x0003});
      bus.corrupt_byte = byte;
      CHECK(fails_with(sensor.identify(), Sgp4xError::Crc));
    }
  }
  {
    // Bytes with a wrong CRC from the start.
    FakeBus bus;
    Sgp4x sensor(bus.io(), Sgp4xVariant::Sgp40);
    bus.reply_bytes({0xBE, 0xEF, 0x93});
    CHECK(fails_with(sensor.measure(), Sgp4xError::Crc));
  }
  {
    Sgp4x sensor(Sgp4xIo{}, Sgp4xVariant::Sgp40);
    CHECK(fails_with(sensor.measure(), Sgp4xError::IoUnset));
    CHECK(fails_with(sensor.serial_number(), Sgp4xError::IoUnset));
    CHECK(fails_with(sensor.turn_heater_off(), Sgp4xError::IoUnset));
  }
}

void error_names() {
  CHECK(std::strcmp(codecs::sgp4x_error_name(Sgp4xError::VariantUndeclared),
                    "variant-undeclared") == 0);
  CHECK(std::strcmp(codecs::sgp4x_error_name(Sgp4xError::Crc), "crc") == 0);
  CHECK(std::strcmp(codecs::sgp4x_error_name(static_cast<Sgp4xError>(0)),
                    "unknown") == 0);
}

} // namespace

int main() {
  identify_each_variant();
  identify_without_variant();
  sgp40_measure();
  sgp41_measure_with_compensation();
  sgp41_conditioning();
  self_test_and_heater_off();
  bus_failures();
  error_names();
  return 0;
}
