#include "embedded_sensor_codecs/sht2x.h"

#include "check.h"
#include "climate_fake_bus.h"

#include <array>
#include <cstdint>
#include <initializer_list>
#include <string_view>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using climate_test::FakeBus;
using climate_test::near;
using codecs::Sht2x;
using codecs::Sht2xError;
using codecs::Sht2xQuantity;
using codecs::Sht2xResolution;
using codecs::Sht2xUserRegister;
using codecs::Sht2xVariant;
using Bytes = std::vector<std::uint8_t>;

template <std::size_t N>
constexpr std::uint8_t crc0(const std::array<std::uint8_t, N> &bytes) {
  return codecs::climate_crc8(std::span<const std::uint8_t, N>(bytes), 0x00);
}

// HTU21D datasheet HPC199_3 CRC examples, init 0x00.
static_assert(crc0(std::array<std::uint8_t, 1>{0xDC}) == 0x79);
static_assert(crc0(std::array<std::uint8_t, 2>{0x68, 0x3A}) == 0x7C);
static_assert(crc0(std::array<std::uint8_t, 2>{0x4E, 0x85}) == 0x6B);

// The same two replies decoded. 0x683A has status bit 1 set, humidity.
// 0x4E85 has it clear, temperature.
constexpr std::array<std::uint8_t, 3> kHumidity{0x68, 0x3A, 0x7C};
constexpr std::array<std::uint8_t, 3> kTemperature{0x4E, 0x85, 0x6B};
static_assert(*Sht2x::decode_word(kHumidity, Sht2xQuantity::Humidity) ==
              0x683A);
static_assert(*Sht2x::decode_word(kTemperature, Sht2xQuantity::Temperature) ==
              0x4E85);
static_assert(Sht2x::decode_word(kHumidity, Sht2xQuantity::Temperature)
                  .error() == Sht2xError::WrongQuantity);
constexpr std::array<std::uint8_t, 3> kBad{0x68, 0x3A, 0x7D};
static_assert(Sht2x::decode_word(kBad, Sht2xQuantity::Humidity).error() ==
              Sht2xError::Crc);

// Formulas, SHT21 datasheet 6.1 and 6.2. The status bits are cleared.
static_assert(Sht2x::relative_humidity_percent(0x0002) == -6.0f);
static_assert(Sht2x::temperature_c(0x0003) == -46.85f);
static_assert(Sht2x::relative_humidity_percent(0x8000) == 56.5f);

// The variant table lines up with the enum.
constexpr bool table_in_order() {
  for (std::size_t i = 0; i < codecs::kSht2xVariants.size(); ++i)
    if (static_cast<std::size_t>(codecs::kSht2xVariants[i].variant) != i + 1)
      return false;
  return true;
}
static_assert(table_in_order());
static_assert(codecs::sht2x_variant_info(Sht2xVariant::Si7021).humidity_ms[0] ==
              23);
static_assert(
    codecs::sht2x_variant_info(Sht2xVariant::Htu21d).temperature_ms[0] == 50);
static_assert(
    !codecs::sht2x_variant_info(Sht2xVariant::Si7020).times_from_datasheet);
static_assert(codecs::sht2x_variant_info(static_cast<Sht2xVariant>(0))
                  .variant == Sht2xVariant::Sht2xCompatible);

// User register encoders keep the reserved bits. 0x3A is the Si7021 reset
// value, 0x02 the SHT21 one.
static_assert(Sht2xUserRegister{.raw = 0x3A}.resolution() ==
              Sht2xResolution::Rh12T14);
static_assert(Sht2xUserRegister{.raw = 0x3A}
                  .with_resolution(Sht2xResolution::Rh11T11)
                  .raw == 0xBB);
static_assert(Sht2xUserRegister{.raw = 0xBB}
                  .with_resolution(Sht2xResolution::Rh8T12)
                  .raw == 0x3B);
static_assert(Sht2xUserRegister{.raw = 0x3A}.with_heater(true).raw == 0x3E);
static_assert(Sht2xUserRegister{.raw = 0x3E}.with_heater(false).raw == 0x3A);
static_assert(Sht2xUserRegister{.raw = 0x81}.resolution() ==
              Sht2xResolution::Rh11T11);
static_assert(Sht2xUserRegister{.raw = 0x80}.resolution() ==
              Sht2xResolution::Rh10T13);
static_assert(Sht2xUserRegister{.raw = 0x44}.low_supply());
static_assert(Sht2xUserRegister{.raw = 0x44}.heater_on());

static_assert(*Sht2x::heater_control(0xA0, 15) == 0xAF);
static_assert(*Sht2x::heater_control(0xAF, 0) == 0xA0);
static_assert(Sht2x::heater_control(0x00, 16).error() ==
              Sht2xError::BadArgument);

static_assert(Sht2x::variant_from_id(0x0D) == Sht2xVariant::Si7013);
static_assert(Sht2x::variant_from_id(0x14) == Sht2xVariant::Si7020);
static_assert(Sht2x::variant_from_id(0x15) == Sht2xVariant::Si7021);
static_assert(Sht2x::variant_from_id(0xFF) == Sht2xVariant::Sht2xCompatible);

std::uint8_t crc_of(std::initializer_list<std::uint8_t> bytes) {
  std::uint8_t crc = 0x00;
  for (const auto b : bytes)
    crc = codecs::climate_crc8_step(crc, b);
  return crc;
}

// Second access with the second CRC over its own two bytes.
Bytes second_pairwise(std::uint8_t b0, std::uint8_t b1, std::uint8_t b3,
                      std::uint8_t b4) {
  return {b0, b1, crc_of({b0, b1}), b3, b4, crc_of({b3, b4})};
}
// Second access with the second CRC over all four data bytes.
Bytes second_cumulative(std::uint8_t b0, std::uint8_t b1, std::uint8_t b3,
                        std::uint8_t b4) {
  return {b0, b1, crc_of({b0, b1}), b3, b4, crc_of({b0, b1, b3, b4})};
}
// First access with each CRC over its own byte.
Bytes first_own(std::array<std::uint8_t, 4> d) {
  return {d[0], crc_of({d[0]}), d[1], crc_of({d[1]}),
          d[2], crc_of({d[2]}), d[3], crc_of({d[3]})};
}
// First access with each CRC over the data bytes so far.
Bytes first_cumulative(std::array<std::uint8_t, 4> d) {
  return {d[0], crc_of({d[0]}),
          d[1], crc_of({d[0], d[1]}),
          d[2], crc_of({d[0], d[1], d[2]}),
          d[3], crc_of({d[0], d[1], d[2], d[3]})};
}

void variant_names() {
  for (int v = 1; v <= 8; ++v) {
    const auto variant = static_cast<Sht2xVariant>(v);
    CHECK(codecs::sht2x_variant_name(variant) != "unknown");
    CHECK(codecs::sht2x_capabilities(variant).relative_humidity_percent);
  }
  CHECK(codecs::sht2x_variant_name(static_cast<Sht2xVariant>(0)) == "unknown");
  for (int e = 1; e <= 8; ++e)
    CHECK(std::string_view(codecs::sht2x_error_name(
              static_cast<Sht2xError>(e))) != "unknown");
}

void identify_silabs() {
  constexpr std::array<std::pair<std::uint8_t, Sht2xVariant>, 3> kParts{{
      {0x0D, Sht2xVariant::Si7013},
      {0x14, Sht2xVariant::Si7020},
      {0x15, Sht2xVariant::Si7021},
  }};
  for (const auto &[id, variant] : kParts) {
    FakeBus bus;
    bus.reply(0x40, second_pairwise(id, 0xFF, 0xAB, 0xCD));
    bus.reply(0x40, first_own({0x01, 0x02, 0x03, 0x04}));
    bus.reply(0x40, {0x20});
    const auto identity = Sht2x::identify(bus.io());
    CHECK(identity);
    CHECK(identity->variant == variant);
    CHECK(identity->firmware_revision && *identity->firmware_revision == 0x20);
    CHECK(identity->serial ==
          (0x01020304ull << 32 | static_cast<std::uint64_t>(id) << 24 |
           0xFFABCDull));
    CHECK(bus.writes.size() == 3);
    CHECK((bus.writes[0].bytes == Bytes{0xFC, 0xC9}));
    CHECK((bus.writes[1].bytes == Bytes{0xFA, 0x0F}));
    CHECK((bus.writes[2].bytes == Bytes{0x84, 0xB8}));
    CHECK(bus.pending() == 0);
  }
}

void identify_sht2x() {
  // The application note example, serial 0x0080'7654'3210'0112.
  FakeBus bus;
  bus.reply(0x40, second_cumulative(0x01, 0x12, 0x00, 0x80));
  bus.reply(0x40, first_cumulative({0x76, 0x54, 0x32, 0x10}));
  const auto identity = Sht2x::identify(bus.io());
  CHECK(identity);
  CHECK(identity->variant == Sht2xVariant::Sht2xCompatible);
  CHECK(identity->serial == 0x0080765432100112ull);
  CHECK(!identity->firmware_revision);
  CHECK(bus.writes.size() == 2); // never 0x84 0xB8, never 0xFE

  // SNC_1 that looks like a Si7021 id, but the firmware read NACKs.
  FakeBus lookalike;
  lookalike.reply(0x40, second_pairwise(0x15, 0x12, 0x00, 0x80));
  lookalike.reply(0x40, first_own({0x76, 0x54, 0x32, 0x10}));
  const auto nack = Sht2x::identify(lookalike.io());
  CHECK(nack && nack->variant == Sht2xVariant::Sht2xCompatible);
  CHECK(nack->serial == 0x0080765432101512ull);
  CHECK(!nack->firmware_revision);

  // The same with a firmware byte that is neither 0xFF nor 0x20.
  FakeBus odd;
  odd.reply(0x40, second_pairwise(0x14, 0x12, 0x00, 0x80));
  odd.reply(0x40, first_own({0x76, 0x54, 0x32, 0x10}));
  odd.reply(0x40, {0x42});
  const auto other = Sht2x::identify(odd.io());
  CHECK(other && other->variant == Sht2xVariant::Sht2xCompatible);

  // Firmware command NACKed.
  FakeBus refused;
  refused.reply(0x40, second_pairwise(0x0D, 0x12, 0x00, 0x80));
  refused.reply(0x40, first_own({0x76, 0x54, 0x32, 0x10}));
  refused.ack_next_write();
  refused.ack_next_write();
  refused.nack_next_write();
  const auto no_fw = Sht2x::identify(refused.io());
  CHECK(no_fw && no_fw->variant == Sht2xVariant::Sht2xCompatible);
}

void identify_failures() {
  FakeBus bad_second;
  auto reply = second_pairwise(0x15, 0xFF, 0xAB, 0xCD);
  reply[5] ^= 0x01;
  bad_second.reply(0x40, reply);
  CHECK(Sht2x::identify(bad_second.io()).error() == Sht2xError::Unrecognized);
  CHECK(bad_second.writes.size() == 1);

  FakeBus bad_first_byte;
  auto head = second_pairwise(0x15, 0xFF, 0xAB, 0xCD);
  head[2] ^= 0x01;
  bad_first_byte.reply(0x40, head);
  CHECK(Sht2x::identify(bad_first_byte.io()).error() ==
        Sht2xError::Unrecognized);

  FakeBus bad_first;
  bad_first.reply(0x40, second_pairwise(0x15, 0xFF, 0xAB, 0xCD));
  auto first = first_own({0x01, 0x02, 0x03, 0x04});
  first[7] ^= 0x01;
  bad_first.reply(0x40, first);
  CHECK(Sht2x::identify(bad_first.io()).error() == Sht2xError::Unrecognized);

  FakeBus absent;
  absent.absent = {0x40};
  CHECK(Sht2x::identify(absent.io()).error() == Sht2xError::WriteNack);
  FakeBus silent;
  CHECK(Sht2x::identify(silent.io()).error() == Sht2xError::ReadNack);
  FakeBus short_second;
  short_second.reply(0x40, {0x15, 0xFF, 0x00, 0x01, 0x02});
  CHECK(Sht2x::identify(short_second.io()).error() == Sht2xError::ReadNack);
  FakeBus first_silent;
  first_silent.reply(0x40, second_pairwise(0x15, 0xFF, 0xAB, 0xCD));
  CHECK(Sht2x::identify(first_silent.io()).error() == Sht2xError::ReadNack);
  FakeBus first_nack;
  first_nack.reply(0x40, second_pairwise(0x15, 0xFF, 0xAB, 0xCD));
  first_nack.ack_next_write();
  first_nack.nack_next_write();
  CHECK(Sht2x::identify(first_nack.io()).error() == Sht2xError::WriteNack);
  CHECK(Sht2x::identify(codecs::ClimateIo{}).error() == Sht2xError::IoUnset);
}

void measure() {
  FakeBus bus;
  Sht2x sensor(bus.io());
  bus.reply(0x40, {0x4E, 0x85, 0x6B});
  bus.reply(0x40, {0x68, 0x3A, 0x7C});
  const auto values = sensor.measure();
  CHECK(values);
  CHECK(values->raw[0] == 0x4E85 && values->raw[1] == 0x683A);
  CHECK(near(*values->temperature_c, -46.85f + 175.72f * 20100.0f / 65536.0f));
  CHECK(near(*values->relative_humidity_percent,
             -6.0f + 125.0f * 26680.0f / 65536.0f));
  CHECK((bus.writes[0].bytes == Bytes{0xF3}));
  CHECK((bus.writes[1].bytes == Bytes{0xF5}));
  CHECK((bus.delays == std::vector<std::uint32_t>{85, 29}));
  CHECK(bus.read_lengths.back() == 3);

  // The waits follow the variant and resolution.
  FakeBus si;
  Sht2x si7021(si.io(), Sht2xVariant::Si7021);
  si.reply(0x40, {0x4E, 0x85, 0x6B});
  si.reply(0x40, {0x68, 0x3A, 0x7C});
  CHECK(si7021.measure());
  CHECK((si.delays == std::vector<std::uint32_t>{11, 23}));
  FakeBus htu;
  Sht2x htu21d(htu.io(), Sht2xVariant::Htu21d);
  htu.reply(0x40, {0x4E, 0x85, 0x6B});
  htu.reply(0x40, {0x68, 0x3A, 0x7C});
  CHECK(htu21d.measure(Sht2xResolution::Rh8T12));
  CHECK((htu.delays == std::vector<std::uint32_t>{13, 3}));

  // A humidity word where temperature was asked, CRC, NACKs.
  bus.reply(0x40, {0x68, 0x3A, 0x7C});
  CHECK(sensor.measure().error() == Sht2xError::WrongQuantity);
  bus.reply(0x40, {0x4E, 0x85, 0x6A});
  CHECK(sensor.measure().error() == Sht2xError::Crc);
  bus.reply(0x40, {0x4E, 0x85, 0x6B});
  CHECK(sensor.measure().error() == Sht2xError::ReadNack);
  bus.nack_next_write();
  CHECK(sensor.measure().error() == Sht2xError::WriteNack);
  bus.reply(0x40, {0x4E, 0x85});
  CHECK(sensor.measure().error() == Sht2xError::ReadNack); // short read
  Sht2x unset(codecs::ClimateIo{});
  CHECK(unset.measure().error() == Sht2xError::IoUnset);
}

void registers_and_reset() {
  FakeBus bus;
  Sht2x sensor(bus.io(), Sht2xVariant::Si7021);
  bus.reply(0x40, {0x3A});
  const auto user = sensor.read_user_register();
  CHECK(user && user->raw == 0x3A);
  CHECK((bus.writes.back().bytes == Bytes{0xE7}));
  CHECK(sensor.write_user_register(
      user->with_resolution(Sht2xResolution::Rh11T11).with_heater(true)));
  CHECK((bus.writes.back().bytes == Bytes{0xE6, 0xBF}));

  bus.reply(0x40, {0xA0});
  CHECK(sensor.set_heater_level(15));
  CHECK((bus.writes.back().bytes == Bytes{0x51, 0xAF}));
  bus.reply(0x40, {0xA0});
  CHECK(sensor.set_heater_level(16).error() == Sht2xError::BadArgument);
  CHECK(sensor.read_heater_control().error() == Sht2xError::ReadNack);

  CHECK(sensor.soft_reset());
  CHECK((bus.writes.back().bytes == Bytes{0xFE}));
  CHECK(bus.delays.back() == 15);

  Sht2x sht(bus.io());
  CHECK(sht.read_heater_control().error() == Sht2xError::NotSupported);
  CHECK(sht.set_heater_level(1).error() == Sht2xError::NotSupported);
  bus.nack_next_write();
  CHECK(sht.write_user_register({.raw = 0x02}).error() ==
        Sht2xError::WriteNack);
  bus.nack_next_write();
  CHECK(sht.soft_reset().error() == Sht2xError::WriteNack);
  Sht2x unset(codecs::ClimateIo{});
  CHECK(unset.read_user_register().error() == Sht2xError::IoUnset);
  CHECK(unset.soft_reset().error() == Sht2xError::IoUnset);
}

} // namespace

int main() {
  variant_names();
  identify_silabs();
  identify_sht2x();
  identify_failures();
  measure();
  registers_and_reset();
  return 0;
}
