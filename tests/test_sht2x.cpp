#include "embedded_sensor_codecs/sht2x.h"

#include "check.h"
#include "climate_fake_bus.h"

#include <array>
#include <cstdint>
#include <expected>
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

// HTU21D diagnostic words, HPC199_6 "Diagnostic Status". All zero (open
// circuit) and all ones (short circuit) pass the CRC whatever the quantity
// asked for, and leave the value empty with the raw word kept. They apply
// to the HTU21D and to Sht2xCompatible, never to a part that is known not to
// be a HTU21D.
constexpr std::array<std::uint8_t, 3> kOpen{
    0x00, 0x00, crc0(std::array<std::uint8_t, 2>{0x00, 0x00})};
constexpr std::array<std::uint8_t, 3> kShort{
    0xFF, 0xFF, crc0(std::array<std::uint8_t, 2>{0xFF, 0xFF})};
static_assert(Sht2x::kDiagnosticOpenCircuit == 0x0000);
static_assert(Sht2x::kDiagnosticShortCircuit == 0xFFFF);
static_assert(*Sht2x::decode_word(kOpen, Sht2xQuantity::Humidity,
                                  Sht2xVariant::Htu21d) == 0x0000);
static_assert(*Sht2x::decode_word(kOpen, Sht2xQuantity::Temperature,
                                  Sht2xVariant::Htu21d) == 0x0000);
static_assert(*Sht2x::decode_word(kShort, Sht2xQuantity::Temperature,
                                  Sht2xVariant::Htu21d) == 0xFFFF);
static_assert(*Sht2x::decode_word(kShort, Sht2xQuantity::Humidity) == 0xFFFF);
static_assert(*Sht2x::decode_word(kOpen, Sht2xQuantity::Humidity) == 0x0000);
// An SHT21 or Si7021 has no diagnostic words, so the status bits rule.
static_assert(Sht2x::decode_word(kOpen, Sht2xQuantity::Humidity,
                                 Sht2xVariant::Sht21)
                  .error() == Sht2xError::WrongQuantity);
static_assert(Sht2x::decode_word(kShort, Sht2xQuantity::Temperature,
                                 Sht2xVariant::Si7021)
                  .error() == Sht2xError::WrongQuantity);
static_assert(Sht2x::diagnostic_word(0x0000, Sht2xVariant::Sht2xCompatible));
static_assert(Sht2x::diagnostic_word(0xFFFF, Sht2xVariant::Htu21d));
static_assert(!Sht2x::diagnostic_word(0x0000, Sht2xVariant::Sht21));
static_assert(!Sht2x::diagnostic_word(0xFFFF, Sht2xVariant::Si7013));
static_assert(!Sht2x::diagnostic_word(0x0001, Sht2xVariant::Htu21d));
constexpr auto kDiagnosed =
    Sht2x::decode_values(0x0000, 0xFFFF, Sht2xVariant::Htu21d);
static_assert(!kDiagnosed.temperature_c &&
              !kDiagnosed.relative_humidity_percent);
static_assert(kDiagnosed.raw[0] == 0x0000 && kDiagnosed.raw[1] == 0xFFFF);
constexpr auto kHalf =
    Sht2x::decode_values(0x0000, 0x8002, Sht2xVariant::Sht2xCompatible);
static_assert(!kHalf.temperature_c && kHalf.relative_humidity_percent);
constexpr auto kSht21Zero =
    Sht2x::decode_values(0x0000, 0x8002, Sht2xVariant::Sht21);
static_assert(kSht21Zero.temperature_c && *kSht21Zero.temperature_c == -46.85f);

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
// Si7013-A20 table 2 matches the Si7021 times.
static_assert(
    codecs::sht2x_variant_info(Sht2xVariant::Si7013).times_from_datasheet);
static_assert(codecs::sht2x_variant_info(Sht2xVariant::Si7013).humidity_ms ==
              codecs::sht2x_variant_info(Sht2xVariant::Si7021).humidity_ms);
static_assert(codecs::sht2x_variant_info(Sht2xVariant::Si7013).temperature_ms ==
              codecs::sht2x_variant_info(Sht2xVariant::Si7021).temperature_ms);

// Addresses. 0x41 is a Si7013 with AD0 high, nothing else.
static_assert(Sht2x::kAddresses[0] == 0x40 && Sht2x::kAddresses[1] == 0x41);
static_assert(Sht2x::valid_address(0x41));
static_assert(!Sht2x::valid_address(0x42));
static_assert(Sht2x::valid_address(0x41, Sht2xVariant::Si7013));
static_assert(!Sht2x::valid_address(0x41, Sht2xVariant::Si7021));
static_assert(!Sht2x::valid_address(0x41, Sht2xVariant::Sht2xCompatible));
static_assert(Sht2x::valid_address(0x40, Sht2xVariant::Si7013));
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
// Si7006 and engineering samples (Si7021-A20 5.3) fall back as well.
static_assert(Sht2x::variant_from_id(0x06) == Sht2xVariant::Sht2xCompatible);
static_assert(Sht2x::variant_from_id(0x00) == Sht2xVariant::Sht2xCompatible);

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

template <class T>
bool fails_with(const std::expected<T, Sht2xError> &result, Sht2xError error) {
  return !result.has_value() && result.error() == error;
}

void variant_names() {
  for (int v = 1; v <= 8; ++v) {
    const auto variant = static_cast<Sht2xVariant>(v);
    CHECK(codecs::sht2x_variant_name(variant) != "unknown");
    CHECK(codecs::sht2x_capabilities(variant).relative_humidity_percent);
  }
  CHECK(codecs::sht2x_variant_name(static_cast<Sht2xVariant>(0)) == "unknown");
  for (int e = 1; e <= 10; ++e)
    CHECK(std::string_view(codecs::sht2x_error_name(
              static_cast<Sht2xError>(e))) != "unknown");
  CHECK(std::string_view(codecs::sht2x_error_name(
            static_cast<Sht2xError>(11))) == "unknown");
  static_assert(static_cast<int>(Sht2xError::ZeroId) == 10);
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

void identify_si7013_at_0x41() {
  FakeBus bus;
  bus.reply(0x41, second_pairwise(0x0D, 0xFF, 0xAB, 0xCD));
  bus.reply(0x41, first_own({0x01, 0x02, 0x03, 0x04}));
  bus.reply(0x41, {0xFF});
  const auto identity = Sht2x::identify(bus.io(), 0x41);
  CHECK(identity && identity->variant == Sht2xVariant::Si7013);
  CHECK(bus.writes.size() == 3);
  for (const auto &write : bus.writes)
    CHECK(write.address == 0x41);

  // A Si7021 id at 0x41 cannot be right, the Si7021 has only 0x40.
  FakeBus wrong;
  wrong.reply(0x41, second_pairwise(0x15, 0xFF, 0xAB, 0xCD));
  wrong.reply(0x41, first_own({0x01, 0x02, 0x03, 0x04}));
  wrong.reply(0x41, {0xFF});
  CHECK(Sht2x::identify(wrong.io(), 0x41).error() == Sht2xError::Unrecognized);
  // An SHT2x-like id at 0x41 too.
  FakeBus sht;
  sht.reply(0x41, second_cumulative(0x01, 0x12, 0x00, 0x80));
  sht.reply(0x41, first_cumulative({0x76, 0x54, 0x32, 0x10}));
  CHECK(Sht2x::identify(sht.io(), 0x41).error() == Sht2xError::Unrecognized);

  // Any other address is refused before any traffic.
  FakeBus none;
  CHECK(Sht2x::identify(none.io(), 0x42).error() == Sht2xError::BadAddress);
  CHECK(none.writes.empty());

  // A Si7013 driver at 0x41 talks to 0x41.
  FakeBus run;
  Sht2x si7013(run.io(), Sht2xVariant::Si7013, 0x41);
  run.reply(0x41, {0x4E, 0x85, 0x6B});
  run.reply(0x41, {0x68, 0x3A, 0x7C});
  CHECK(si7013.measure());
  CHECK(run.writes.size() == 2 && run.writes[0].address == 0x41 &&
        run.writes[1].address == 0x41);
  CHECK((run.delays == std::vector<std::uint32_t>{11, 23}));
  run.reply(0x41, {0x3A});
  CHECK(si7013.read_user_register());
  CHECK(si7013.soft_reset());
  CHECK(run.writes.back().address == 0x41);

  // 0x41 with any other variant gives BadAddress and no traffic.
  FakeBus refused;
  Sht2x not_si7013(refused.io(), Sht2xVariant::Si7021, 0x41);
  CHECK(not_si7013.measure().error() == Sht2xError::BadAddress);
  CHECK(not_si7013.read_user_register().error() == Sht2xError::BadAddress);
  CHECK(not_si7013.write_user_register({.raw = 0x3A}).error() ==
        Sht2xError::BadAddress);
  CHECK(not_si7013.soft_reset().error() == Sht2xError::BadAddress);
  Sht2x compatible(refused.io(), Sht2xVariant::Sht2xCompatible, 0x41);
  CHECK(compatible.measure().error() == Sht2xError::BadAddress);
  CHECK(refused.writes.empty());
}

void diagnostics() {
  // HTU21D open circuit on temperature, short circuit on humidity.
  FakeBus bus;
  Sht2x htu21d(bus.io(), Sht2xVariant::Htu21d);
  bus.reply(0x40, Bytes(kOpen.begin(), kOpen.end()));
  bus.reply(0x40, Bytes(kShort.begin(), kShort.end()));
  const auto values = htu21d.measure();
  CHECK(values);
  CHECK(!values->temperature_c && !values->relative_humidity_percent);
  CHECK(values->raw[0] == 0x0000 && values->raw[1] == 0xFFFF);

  // The same through Sht2xCompatible, which may be a HTU21D.
  FakeBus any;
  Sht2x compatible(any.io());
  any.reply(0x40, Bytes(kShort.begin(), kShort.end()));
  any.reply(0x40, {0x68, 0x3A, 0x7C});
  const auto mixed = compatible.measure();
  CHECK(mixed && !mixed->temperature_c && mixed->relative_humidity_percent);
  CHECK(mixed->raw[0] == 0xFFFF);

  // An SHT21 never treats them as diagnostics.
  FakeBus sht;
  Sht2x sht21(sht.io(), Sht2xVariant::Sht21);
  sht.reply(0x40, Bytes(kShort.begin(), kShort.end()));
  CHECK(sht21.measure().error() == Sht2xError::WrongQuantity);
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

  // A bus that ACKs every write and reads 0x00, SDA held low for example.
  // With CRC init 0x00 every CRC of the reply passes, so only the zero
  // check refuses it, before any firmware read.
  static_assert(crc0(std::array<std::uint8_t, 2>{0x00, 0x00}) == 0x00);
  FakeBus zeros;
  zeros.reply(0x40, Bytes(6, 0x00));
  zeros.reply(0x40, Bytes(8, 0x00));
  CHECK(fails_with(Sht2x::identify(zeros.io()), Sht2xError::ZeroId));
  CHECK(zeros.writes.size() == 2);
  CHECK(zeros.pending() == 0);
  // The same at 0x41.
  FakeBus zeros_41;
  zeros_41.reply(0x41, Bytes(6, 0x00));
  zeros_41.reply(0x41, Bytes(8, 0x00));
  CHECK(fails_with(Sht2x::identify(zeros_41.io(), 0x41), Sht2xError::ZeroId));

  // Zeros in one access only are still a serial, the documents rule out
  // none. Here SNB_3 to SNB_0 are zero.
  FakeBus half;
  half.reply(0x40, second_cumulative(0x01, 0x12, 0x00, 0x80));
  half.reply(0x40, Bytes(8, 0x00));
  const auto half_id = Sht2x::identify(half.io());
  CHECK(half_id && half_id->variant == Sht2xVariant::Sht2xCompatible);
  CHECK(half_id->serial == 0x0080000000000112ull);
  // And SNC and SNA zero with a real SNB.
  FakeBus other_half;
  other_half.reply(0x40, Bytes(6, 0x00));
  other_half.reply(0x40, first_cumulative({0x76, 0x54, 0x32, 0x10}));
  const auto other_id = Sht2x::identify(other_half.io());
  CHECK(other_id && other_id->serial == 0x0000765432100000ull);

  // A bus that reads 0xFF fails the first CRC, 0xAC for 0xFF from 0x00.
  FakeBus ones;
  ones.reply(0x40, Bytes(6, 0xFF));
  CHECK(fails_with(Sht2x::identify(ones.io()), Sht2xError::Unrecognized));
  CHECK(ones.writes.size() == 1);
}

// Si70xx parts have no diagnostic words, so a zero temperature word decodes
// as the formula value, -46.85 C. A bus held low still fails measure(),
// because the zero humidity word names temperature in its status bit.
void si70xx_zero_words() {
  static_assert(Sht2x::temperature_c(0x0000) == -46.85f);
  FakeBus bus;
  Sht2x si7021(bus.io(), Sht2xVariant::Si7021);
  bus.reply(0x40, Bytes(3, 0x00));
  const auto word =
      si7021.measure_word(Sht2xQuantity::Temperature, Sht2xResolution::Rh12T14);
  CHECK(word && *word == 0x0000);
  bus.reply(0x40, Bytes(3, 0x00));
  bus.reply(0x40, Bytes(3, 0x00));
  CHECK(fails_with(si7021.measure(), Sht2xError::WrongQuantity));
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
  identify_si7013_at_0x41();
  diagnostics();
  identify_failures();
  si70xx_zero_words();
  measure();
  registers_and_reset();
  return 0;
}
