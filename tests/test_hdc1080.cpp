#include "embedded_sensor_codecs/hdc1080.h"

#include "check.h"
#include "climate_fake_bus.h"

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using climate_test::FakeBus;
using codecs::Hdc1080;
using codecs::Hdc1080Config;
using codecs::Hdc1080Error;
using codecs::Hdc1080HumidityResolution;
using codecs::Hdc1080TemperatureResolution;
using codecs::Hdc1080Variant;
using Bytes = std::vector<std::uint8_t>;

// Formulas, datasheet 8.6.1 and 8.6.2. 0x6000 is 21.875 C, 0x8000 is 50 %RH.
static_assert(Hdc1080::temperature_c(0x6000) == 21.875f);
static_assert(Hdc1080::temperature_c(0) == -40.0f);
static_assert(Hdc1080::relative_humidity_percent(0x8000) == 50.0f);

constexpr std::array<std::uint8_t, 4> kReply{0x60, 0x00, 0x80, 0x00};
static_assert(*Hdc1080::decode_measurement(kReply).temperature_c == 21.875f);
static_assert(*Hdc1080::decode_measurement(kReply).relative_humidity_percent ==
              50.0f);
// The two low bits are always 0 (tables 2 and 3). A set bit is no result.
constexpr std::array<std::uint8_t, 4> kOddReply{0x60, 0x01, 0x80, 0x02};
static_assert(!Hdc1080::decode_measurement(kOddReply).temperature_c);
static_assert(
    !Hdc1080::decode_measurement(kOddReply).relative_humidity_percent);
static_assert(Hdc1080::decode_measurement(kOddReply).raw[0] == 0x6001);

// Configuration encoder, table 4.
static_assert(Hdc1080Config::encode(false, true,
                                    Hdc1080TemperatureResolution::Bits14,
                                    Hdc1080HumidityResolution::Bits14)
                  .raw == 0x1000);
static_assert(Hdc1080Config::encode(true, true,
                                    Hdc1080TemperatureResolution::Bits11,
                                    Hdc1080HumidityResolution::Bits8)
                  .raw == 0x3600);
static_assert(Hdc1080Config::encode(false, false,
                                    Hdc1080TemperatureResolution::Bits14,
                                    Hdc1080HumidityResolution::Bits11)
                  .raw == 0x0100);
static_assert(Hdc1080Config{.raw = 0x3E00}.battery_low());
static_assert(Hdc1080Config{.raw = 0x3E00}.heater_on());
static_assert(Hdc1080Config{.raw = 0x3E00}.humidity_resolution() ==
              Hdc1080HumidityResolution::Bits8);
static_assert(Hdc1080Config{.raw = 0x0500}.temperature_resolution() ==
              Hdc1080TemperatureResolution::Bits11);
static_assert(Hdc1080Config{.raw = 0x0100}.humidity_resolution() ==
              Hdc1080HumidityResolution::Bits11);
static_assert(Hdc1080Config{}.sequence());

// Waits: typical sums rounded up plus 2 ms.
static_assert(Hdc1080::conversion_wait_ms(Hdc1080TemperatureResolution::Bits14,
                                          Hdc1080HumidityResolution::Bits14) ==
              15);
static_assert(Hdc1080::conversion_wait_ms(Hdc1080TemperatureResolution::Bits11,
                                          Hdc1080HumidityResolution::Bits8) ==
              9);

// Serial bits 40 to 25, 24 to 9 and 8 to 0, tables 5 to 7.
static_assert(Hdc1080::serial_from_registers(0xFFFF, 0xFFFF, 0xFF80) ==
              0x1FFFFFFFFFFull);
static_assert(Hdc1080::serial_from_registers(0x0001, 0x0000, 0x0000) ==
              0x2000000ull);
static_assert(Hdc1080::serial_from_registers(0x0000, 0x0000, 0x0080) == 1);

void variant_names() {
  for (const auto variant :
       {Hdc1080Variant::Hdc1080Compatible, Hdc1080Variant::Hdc1080,
        Hdc1080Variant::Hdc1050}) {
    CHECK(codecs::hdc1080_variant_name(variant) != "unknown");
    CHECK(codecs::hdc1080_capabilities(variant).temperature_c);
  }
  CHECK(codecs::hdc1080_variant_name(static_cast<Hdc1080Variant>(0)) ==
        "unknown");
  for (int e = 1; e <= 4; ++e)
    CHECK(std::string_view(codecs::hdc1080_error_name(
              static_cast<Hdc1080Error>(e))) != "unknown");
}

void identify() {
  FakeBus bus;
  bus.reply(0x40, {0x10, 0x50});
  bus.reply(0x40, {0x54, 0x49});
  bus.reply(0x40, {0x12, 0x34});
  bus.reply(0x40, {0x56, 0x78});
  bus.reply(0x40, {0x80, 0x00});
  const auto identity = Hdc1080::identify(bus.io());
  CHECK(identity);
  CHECK(identity->variant == Hdc1080Variant::Hdc1080Compatible);
  CHECK(identity->device_id == 0x1050 && identity->manufacturer_id == 0x5449);
  CHECK(identity->serial ==
        Hdc1080::serial_from_registers(0x1234, 0x5678, 0x8000));
  // 0xFF first, 0xFE only after the device id matched.
  CHECK(bus.writes.size() == 5);
  CHECK((bus.writes[0].bytes == Bytes{0xFF}));
  CHECK((bus.writes[1].bytes == Bytes{0xFE}));
  CHECK((bus.writes[2].bytes == Bytes{0xFB}));
  CHECK((bus.writes[4].bytes == Bytes{0xFD}));

  // Another device id stops before 0xFE.
  FakeBus other;
  other.reply(0x40, {0x22, 0x60});
  CHECK(fails_with(Hdc1080::identify(other.io()), Hdc1080Error::Unrecognized));
  CHECK(other.writes.size() == 1);

  FakeBus maker;
  maker.reply(0x40, {0x10, 0x50});
  maker.reply(0x40, {0x00, 0x00});
  CHECK(fails_with(Hdc1080::identify(maker.io()), Hdc1080Error::Unrecognized));

  FakeBus absent;
  absent.absent = {0x40};
  CHECK(fails_with(Hdc1080::identify(absent.io()), Hdc1080Error::WriteNack));
  FakeBus silent;
  CHECK(fails_with(Hdc1080::identify(silent.io()), Hdc1080Error::ReadNack));
  FakeBus serial_nack;
  serial_nack.reply(0x40, {0x10, 0x50});
  serial_nack.reply(0x40, {0x54, 0x49});
  CHECK(
      fails_with(Hdc1080::identify(serial_nack.io()), Hdc1080Error::ReadNack));
  CHECK(fails_with(Hdc1080::identify(codecs::ClimateIo{}),
                   Hdc1080Error::IoUnset));
}

void measure_and_config() {
  FakeBus bus;
  Hdc1080 sensor(bus.io());
  bus.reply(0x40, {0x60, 0x00, 0x80, 0x00});
  const auto values = sensor.measure();
  CHECK(values && *values->temperature_c == 21.875f);
  CHECK(*values->relative_humidity_percent == 50.0f);
  CHECK((bus.writes.back().bytes == Bytes{0x00}));
  CHECK(bus.delays.back() == 15);
  CHECK(bus.read_lengths.back() == 4);

  // Not ready: the read NACKs, then read_result() succeeds.
  CHECK(fails_with(sensor.measure(), Hdc1080Error::ReadNack));
  bus.reply(0x40, {0x60, 0x00, 0x80, 0x00});
  CHECK(sensor.read_result());
  bus.nack_next_write();
  CHECK(fails_with(sensor.measure(), Hdc1080Error::WriteNack));
  bus.reply(0x40, {0x60, 0x00, 0x80});
  CHECK(fails_with(sensor.measure(), Hdc1080Error::ReadNack)); // short read

  bus.reply(0x40, {0x18, 0x00});
  const auto config = sensor.read_config();
  CHECK(config && config->battery_low() && config->sequence());
  CHECK((bus.writes.back().bytes == Bytes{0x02}));
  // Reserved bits 14 and 7 to 0, read-only BTST and RST are all masked off,
  // so a raw value can never reset the part.
  CHECK(sensor.write_config({.raw = 0xFFFF}));
  CHECK((bus.writes.back().bytes == Bytes{0x02, 0x37, 0x00}));
  CHECK(sensor.write_config({.raw = Hdc1080Config::kReset}));
  CHECK((bus.writes.back().bytes == Bytes{0x02, 0x00, 0x00}));
  // The reset is its own call, RST then the start-up wait.
  bus.delays.clear();
  CHECK(sensor.soft_reset());
  CHECK((bus.writes.back().bytes == Bytes{0x02, 0x80, 0x00}));
  CHECK((bus.delays == std::vector<std::uint32_t>{15}));
  bus.nack_next_write();
  CHECK(fails_with(sensor.soft_reset(), Hdc1080Error::WriteNack));

  Hdc1080 unset(codecs::ClimateIo{});
  CHECK(fails_with(unset.measure(), Hdc1080Error::IoUnset));
  CHECK(fails_with(unset.read_config(), Hdc1080Error::IoUnset));
  CHECK(fails_with(unset.soft_reset(), Hdc1080Error::IoUnset));
}

} // namespace

int main() {
  variant_names();
  identify();
  measure_and_config();
  return 0;
}
