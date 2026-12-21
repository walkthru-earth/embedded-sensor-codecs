#include "embedded_sensor_codecs/sht4x.h"

#include "check.h"
#include "climate_fake_bus.h"

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using climate_test::FakeBus;
using climate_test::near;
using climate_test::sensirion_words;
using codecs::Sht4x;
using codecs::Sht4xError;
using codecs::Sht4xVariant;
using Bytes = std::vector<std::uint8_t>;

// Datasheet 4.4 example, CRC(0xBEEF) = 0x92, the same CRC as sensirion_crc8.
static_assert(codecs::climate_crc8(std::span<const std::uint8_t, 2>(
                                       std::array<std::uint8_t, 2>{0xBE, 0xEF}),
                                   0xFF) == 0x92);

// Formula end points, datasheet 4.6.
static_assert(Sht4x::temperature_c(0) == -45.0f);
static_assert(Sht4x::temperature_c(65535) == 130.0f);
static_assert(Sht4x::relative_humidity_percent(0) == -6.0f);
static_assert(Sht4x::relative_humidity_percent(65535) == 119.0f);
static_assert(codecs::crop_relative_humidity_percent(119.0f) == 100.0f);
static_assert(codecs::crop_relative_humidity_percent(-6.0f) == 0.0f);
static_assert(codecs::crop_relative_humidity_percent(42.5f) == 42.5f);

// A full decode at compile time. 0xBEEF 0x92 twice.
constexpr std::array<std::uint8_t, 6> kReply{0xBE, 0xEF, 0x92,
                                             0xBE, 0xEF, 0x92};
static_assert(Sht4x::decode_measurement(kReply).has_value());
static_assert(Sht4x::decode_measurement(kReply)->raw[0] == 0xBEEF);
static_assert(*Sht4x::decode_serial(kReply) == 0xBEEFBEEFu);
constexpr std::array<std::uint8_t, 6> kBadReply{0xBE, 0xEF, 0x92,
                                                0xBE, 0xEF, 0x93};
static_assert(Sht4x::decode_measurement(kBadReply).error() == Sht4xError::Crc);

// Command table, datasheet table 8, with waits from table 5.
static_assert(Sht4x::measure_command(codecs::Sht4xPrecision::High).id == 0xFD);
static_assert(Sht4x::measure_command(codecs::Sht4xPrecision::Medium).id ==
              0xF6);
static_assert(Sht4x::measure_command(codecs::Sht4xPrecision::Low).id == 0xE0);
static_assert(Sht4x::kMeasureHigh.wait_ms >= 9);
// Every row of table 8 with its wait. 8.3, 4.5 and 1.6 ms rounded up, the
// serial number wait of embedded-i2c-sht4x and the 1 ms soft reset.
static_assert(Sht4x::kMeasureHigh.id == 0xFD &&
              Sht4x::kMeasureHigh.wait_ms == 9);
static_assert(Sht4x::kMeasureMedium.id == 0xF6 &&
              Sht4x::kMeasureMedium.wait_ms == 5);
static_assert(Sht4x::kMeasureLow.id == 0xE0 && Sht4x::kMeasureLow.wait_ms == 2);
static_assert(Sht4x::kReadSerial.id == 0x89 &&
              Sht4x::kReadSerial.wait_ms == 10);
static_assert(Sht4x::kSoftReset.id == 0x94 && Sht4x::kSoftReset.wait_ms == 1);
using codecs::Sht4xHeaterPower;
using codecs::Sht4xHeaterPulse;
static_assert(Sht4x::heater_command(Sht4xHeaterPower::Power200mW,
                                    Sht4xHeaterPulse::Long1s)
                  .id == 0x39);
static_assert(Sht4x::heater_command(Sht4xHeaterPower::Power200mW,
                                    Sht4xHeaterPulse::Short100ms)
                  .id == 0x32);
static_assert(Sht4x::heater_command(Sht4xHeaterPower::Power110mW,
                                    Sht4xHeaterPulse::Long1s)
                  .id == 0x2F);
static_assert(Sht4x::heater_command(Sht4xHeaterPower::Power110mW,
                                    Sht4xHeaterPulse::Short100ms)
                  .id == 0x24);
static_assert(Sht4x::heater_command(Sht4xHeaterPower::Power20mW,
                                    Sht4xHeaterPulse::Long1s)
                  .id == 0x1E);
static_assert(Sht4x::heater_command(Sht4xHeaterPower::Power20mW,
                                    Sht4xHeaterPulse::Short100ms)
                  .id == 0x15);
static_assert(Sht4x::heater_command(Sht4xHeaterPower::Power20mW,
                                    Sht4xHeaterPulse::Long1s)
                  .wait_ms == 1109);

static_assert(Sht4x::valid_address(0x44) && Sht4x::valid_address(0x45) &&
              Sht4x::valid_address(0x46));
static_assert(!Sht4x::valid_address(0x40));

static_assert(static_cast<int>(Sht4xVariant::Sht4x) == 1);
static_assert(codecs::sht4x_variant_name(Sht4xVariant::Sht45) == "SHT45");
static_assert(
    codecs::sht4x_capabilities(Sht4xVariant::Sht40).relative_humidity_percent);

void variant_names() {
  for (const auto variant :
       {Sht4xVariant::Sht4x, Sht4xVariant::Sht40, Sht4xVariant::Sht41,
        Sht4xVariant::Sht43, Sht4xVariant::Sht45}) {
    CHECK(codecs::sht4x_variant_name(variant) != "unknown");
    CHECK(codecs::sht4x_capabilities(variant).temperature_c);
  }
  CHECK(codecs::sht4x_variant_name(static_cast<Sht4xVariant>(0)) == "unknown");
  for (int e = 1; e <= 6; ++e)
    CHECK(std::string_view(codecs::sht4x_error_name(
              static_cast<Sht4xError>(e))) != "unknown");
}

void identify_every_address() {
  for (const std::uint8_t address : Sht4x::kAddresses) {
    FakeBus bus;
    bus.reply(address, sensirion_words({0x1234, 0x5678}));
    bus.reply(address, sensirion_words({0x1234, 0x5678}));
    const auto identity = Sht4x::identify(bus.io(), address);
    CHECK(identity);
    CHECK(identity->variant == Sht4xVariant::Sht4x);
    CHECK(identity->address == address);
    CHECK(identity->serial == 0x12345678u);
    CHECK(bus.writes.size() == 2);
    CHECK((bus.writes[0].bytes == Bytes{0x89}));
    CHECK(bus.writes[0].address == address);
    // 10 ms after each 0x89, the wait Sensirion's embedded-i2c-sht4x uses.
    CHECK((bus.delays == std::vector<std::uint32_t>{10, 10}));
  }
}

void identify_failures() {
  FakeBus bus;
  // A measurement left unread passes its CRC once, then the serial differs.
  bus.reply(0x44, sensirion_words({0x6666, 0x7777}));
  bus.reply(0x44, sensirion_words({0x1234, 0x5678}));
  CHECK(fails_with(Sht4x::identify(bus.io(), 0x44), Sht4xError::Unstable));

  FakeBus crc;
  auto bad = sensirion_words({0x1234, 0x5678});
  bad[5] ^= 0x01;
  crc.reply(0x44, bad);
  CHECK(fails_with(Sht4x::identify(crc.io(), 0x44), Sht4xError::Crc));

  FakeBus absent;
  absent.absent = {0x45};
  CHECK(fails_with(Sht4x::identify(absent.io(), 0x45), Sht4xError::WriteNack));
  CHECK(absent.read_lengths.empty());

  FakeBus busy; // ACKs the command, NACKs the read
  CHECK(fails_with(Sht4x::identify(busy.io(), 0x44), Sht4xError::ReadNack));

  FakeBus empty;
  CHECK(fails_with(Sht4x::identify(codecs::ClimateIo{}, 0x44),
                   Sht4xError::IoUnset));
  CHECK(fails_with(Sht4x::identify(empty.io(), 0x40), Sht4xError::BadAddress));
  CHECK(empty.writes.empty());
}

void measure_and_heater() {
  FakeBus bus;
  Sht4x sensor(bus.io(), 0x44);
  // 25 C is 0x6666 (26214 ticks), 50 %RH is 0x7333 (29491 ticks).
  bus.reply(0x44, sensirion_words({0x6666, 0x7333}));
  const auto values = sensor.measure();
  CHECK(values);
  CHECK(values->raw[0] == 0x6666 && values->raw[1] == 0x7333);
  CHECK(near(*values->temperature_c, 25.0f));
  CHECK(near(*values->relative_humidity_percent, 50.25f, 0.01f));
  CHECK((bus.writes.back().bytes == Bytes{0xFD}));
  CHECK(bus.delays.back() == 9);

  bus.reply(0x44, sensirion_words({0x6666, 0x7333}));
  CHECK(sensor.measure(codecs::Sht4xPrecision::Low));
  CHECK((bus.writes.back().bytes == Bytes{0xE0}));
  CHECK(bus.delays.back() == 2);

  CHECK(bus.read_lengths.back() == 6);
  // A short read, 5 of the 6 bytes.
  bus.reply(0x44, {0x66, 0x66, 0x93, 0x73, 0x33});
  CHECK(fails_with(sensor.measure(), Sht4xError::ReadNack));

  // A heater pulse, sent by the caller with the encoder.
  const auto heater = Sht4x::heater_command(Sht4xHeaterPower::Power20mW,
                                            Sht4xHeaterPulse::Short100ms);
  const std::array<std::uint8_t, 1> id{heater.id};
  CHECK(bus.io().write(bus.io().context, 0x44, id));
  bus.reply(0x44, sensirion_words({0x6666, 0x7333}));
  CHECK(sensor.read_values());

  // CRC failure, NACK and soft reset.
  auto bad = sensirion_words({0x6666, 0x7333});
  bad[2] ^= 0x01;
  bus.reply(0x44, bad);
  CHECK(fails_with(sensor.measure(), Sht4xError::Crc));
  CHECK(fails_with(sensor.measure(), Sht4xError::ReadNack));
  bus.nack_next_write();
  CHECK(fails_with(sensor.measure(), Sht4xError::WriteNack));
  CHECK(sensor.soft_reset());
  CHECK((bus.writes.back().bytes == Bytes{0x94}));
  CHECK(bus.delays.back() == 1);

  bus.reply(0x44, sensirion_words({0xABCD, 0x0123}));
  const auto serial = sensor.read_serial();
  CHECK(serial && *serial == 0xABCD0123u);
  CHECK((bus.writes.back().bytes == Bytes{0x89}));
  CHECK(bus.delays.back() == 10);

  Sht4x wrong(bus.io(), 0x38);
  CHECK(fails_with(wrong.measure(), Sht4xError::BadAddress));
  Sht4x unset(codecs::ClimateIo{}, 0x44);
  CHECK(fails_with(unset.read_values(), Sht4xError::IoUnset));
}

} // namespace

int main() {
  variant_names();
  identify_every_address();
  identify_failures();
  measure_and_heater();
  return 0;
}
