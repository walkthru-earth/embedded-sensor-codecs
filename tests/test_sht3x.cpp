#include "embedded_sensor_codecs/sht3x.h"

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
using codecs::Sht3x;
using codecs::Sht3xError;
using codecs::Sht3xRate;
using codecs::Sht3xRepeatability;
using codecs::Sht3xVariant;
using Bytes = std::vector<std::uint8_t>;

// Formula end points, datasheet 4.13.
static_assert(Sht3x::temperature_c(0) == -45.0f);
static_assert(Sht3x::temperature_c(65535) == 130.0f);
static_assert(Sht3x::relative_humidity_percent(0) == 0.0f);
static_assert(Sht3x::relative_humidity_percent(65535) == 100.0f);

// Full decode at compile time, datasheet 4.12 CRC example 0xBEEF 0x92.
constexpr std::array<std::uint8_t, 6> kReply{0xBE, 0xEF, 0x92,
                                             0xBE, 0xEF, 0x92};
static_assert(Sht3x::decode_measurement(kReply)->raw[1] == 0xBEEF);
static_assert(*Sht3x::decode_serial(kReply) == 0xBEEFBEEFu);
constexpr std::array<std::uint8_t, 3> kBadWord{0xBE, 0xEF, 0x91};
static_assert(Sht3x::decode_words<1>(kBadWord).error() == Sht3xError::Crc);

// Command tables 9 and 10.
static_assert(Sht3x::single_shot_command(Sht3xRepeatability::High).id ==
              0x2400);
static_assert(Sht3x::single_shot_command(Sht3xRepeatability::Medium).id ==
              0x240B);
static_assert(Sht3x::single_shot_command(Sht3xRepeatability::Low).id == 0x2416);
static_assert(
    Sht3x::periodic_command(Sht3xRate::Mps0p5, Sht3xRepeatability::High).id ==
    0x2032);
static_assert(
    Sht3x::periodic_command(Sht3xRate::Mps1, Sht3xRepeatability::Medium).id ==
    0x2126);
static_assert(Sht3x::periodic_command(Sht3xRate::Mps2, Sht3xRepeatability::Low)
                  .id == 0x222B);
static_assert(Sht3x::periodic_command(Sht3xRate::Mps4, Sht3xRepeatability::High)
                  .id == 0x2334);
static_assert(Sht3x::periodic_command(Sht3xRate::Mps10, Sht3xRepeatability::Low)
                  .id == 0x272A);
// Every cell of datasheet table 10, rows 0.5, 1, 2, 4 and 10 mps, columns
// high, medium and low repeatability.
constexpr std::array<std::array<std::uint16_t, 3>, 5> kTable10{{
    {0x2032, 0x2024, 0x202F},
    {0x2130, 0x2126, 0x212D},
    {0x2236, 0x2220, 0x222B},
    {0x2334, 0x2322, 0x2329},
    {0x2737, 0x2721, 0x272A},
}};
static_assert([] {
  constexpr std::array<Sht3xRate, 5> kRates{Sht3xRate::Mps0p5, Sht3xRate::Mps1,
                                            Sht3xRate::Mps2, Sht3xRate::Mps4,
                                            Sht3xRate::Mps10};
  constexpr std::array<Sht3xRepeatability, 3> kRepeatabilities{
      Sht3xRepeatability::High, Sht3xRepeatability::Medium,
      Sht3xRepeatability::Low};
  for (std::size_t r = 0; r < kRates.size(); ++r)
    for (std::size_t c = 0; c < kRepeatabilities.size(); ++c)
      if (Sht3x::periodic_command(kRates[r], kRepeatabilities[c]).id !=
          kTable10[r][c])
        return false;
  return true;
}());
static_assert(Sht3x::kHeaterEnable == 0x306D &&
              Sht3x::kHeaterDisable == 0x3066);

static_assert(codecs::Sht3xStatus{.raw = 0x2012}.heater_on());
static_assert(codecs::Sht3xStatus{.raw = 0x2012}.reset_detected());
static_assert(codecs::Sht3xStatus{.raw = 0x2012}.command_failed());
static_assert(!codecs::Sht3xStatus{.raw = 0x2012}.alert_pending());
static_assert(!codecs::Sht3xStatus{.raw = 0x2012}.write_crc_failed());

static_assert(codecs::sht3x_variant_name(Sht3xVariant::Sht31) == "SHT31");

void variant_names() {
  for (const auto variant : {Sht3xVariant::Sht3x, Sht3xVariant::Sht30,
                             Sht3xVariant::Sht31, Sht3xVariant::Sht35}) {
    CHECK(codecs::sht3x_variant_name(variant) != "unknown");
    CHECK(codecs::sht3x_capabilities(variant).relative_humidity_percent);
  }
  CHECK(codecs::sht3x_variant_name(static_cast<Sht3xVariant>(9)) == "unknown");
  for (int e = 1; e <= 6; ++e)
    CHECK(std::string_view(codecs::sht3x_error_name(
              static_cast<Sht3xError>(e))) != "unknown");
}

void identify_every_address() {
  for (const std::uint8_t address : Sht3x::kAddresses) {
    FakeBus bus;
    bus.reply(address, sensirion_words({0xCAFE, 0x0042}));
    bus.reply(address, sensirion_words({0xCAFE, 0x0042}));
    const auto identity = Sht3x::identify(bus.io(), address);
    CHECK(identity);
    CHECK(identity->variant == Sht3xVariant::Sht3x);
    CHECK(identity->serial == 0xCAFE0042u);
    CHECK((bus.writes[0].bytes == Bytes{0x36, 0x82}));
    CHECK((bus.delays == std::vector<std::uint32_t>{1, 1}));
  }
}

void identify_failures() {
  FakeBus unstable;
  unstable.reply(0x44, sensirion_words({0x6000, 0x8000}));
  unstable.reply(0x44, sensirion_words({0xCAFE, 0x0042}));
  CHECK(fails_with(Sht3x::identify(unstable.io(), 0x44), Sht3xError::Unstable));

  FakeBus crc;
  auto bad = sensirion_words({0xCAFE, 0x0042});
  bad[2] ^= 0x80;
  crc.reply(0x45, bad);
  CHECK(fails_with(Sht3x::identify(crc.io(), 0x45), Sht3xError::Crc));

  FakeBus absent;
  absent.absent = {0x44};
  CHECK(fails_with(Sht3x::identify(absent.io(), 0x44), Sht3xError::WriteNack));

  FakeBus busy;
  CHECK(fails_with(Sht3x::identify(busy.io(), 0x44), Sht3xError::ReadNack));
  CHECK(fails_with(Sht3x::identify(busy.io(), 0x46), Sht3xError::BadAddress));
  CHECK(fails_with(Sht3x::identify(codecs::ClimateIo{}, 0x44),
                   Sht3xError::IoUnset));
}

void measure_periodic_status() {
  FakeBus bus;
  Sht3x sensor(bus.io(), 0x45);
  // 25 C is 0x6666, 40 %RH is 0x6666 too (26214 / 65535).
  bus.reply(0x45, sensirion_words({0x6666, 0x6666}));
  const auto values = sensor.measure();
  CHECK(values);
  CHECK(near(*values->temperature_c, 25.0f));
  CHECK(near(*values->relative_humidity_percent, 40.0f));
  CHECK((bus.writes.back().bytes == Bytes{0x24, 0x00}));
  CHECK(bus.delays.back() == 16);

  bus.reply(0x45, sensirion_words({0x6666, 0x6666}));
  CHECK(sensor.measure(Sht3xRepeatability::Medium));
  CHECK((bus.writes.back().bytes == Bytes{0x24, 0x0B}));
  CHECK(bus.delays.back() == 7);

  CHECK(sensor.start_periodic(Sht3xRate::Mps1, Sht3xRepeatability::High));
  CHECK((bus.writes.back().bytes == Bytes{0x21, 0x30}));
  CHECK(fails_with(sensor.fetch(), Sht3xError::ReadNack)); // no data yet
  CHECK((bus.writes.back().bytes == Bytes{0xE0, 0x00}));
  bus.reply(0x45, sensirion_words({0x6666, 0x6666}));
  CHECK(sensor.fetch());
  CHECK(sensor.stop_periodic());
  CHECK((bus.writes.back().bytes == Bytes{0x30, 0x93}));
  CHECK(sensor.start_art());
  CHECK((bus.writes.back().bytes == Bytes{0x2B, 0x32}));

  bus.reply(0x45, sensirion_words({0x8010}));
  const auto status = sensor.read_status();
  CHECK(status && status->alert_pending() && status->reset_detected());
  CHECK((bus.writes.back().bytes == Bytes{0xF3, 0x2D}));
  CHECK(sensor.clear_status());
  CHECK((bus.writes.back().bytes == Bytes{0x30, 0x41}));
  CHECK(sensor.soft_reset());
  CHECK((bus.writes.back().bytes == Bytes{0x30, 0xA2}));
  CHECK(bus.delays.back() == 2);

  bus.reply(0x45, sensirion_words({0x0001, 0x0002}));
  const auto serial = sensor.read_serial();
  CHECK(serial && *serial == 0x00010002u);

  auto bad = sensirion_words({0x6666, 0x6666});
  bad[5] ^= 0x01;
  bus.reply(0x45, bad);
  CHECK(fails_with(sensor.measure(), Sht3xError::Crc));
  auto bad_status = sensirion_words({0x8010});
  bad_status[0] ^= 0x01;
  bus.reply(0x45, bad_status);
  CHECK(fails_with(sensor.read_status(), Sht3xError::Crc));
  bus.nack_next_write();
  CHECK(fails_with(sensor.measure(), Sht3xError::WriteNack));
  bus.reply(0x45, {0x66, 0x66, 0x93});
  CHECK(fails_with(sensor.measure(), Sht3xError::ReadNack)); // short read

  Sht3x wrong(bus.io(), 0x40);
  CHECK(fails_with(wrong.measure(), Sht3xError::BadAddress));
}

} // namespace

int main() {
  variant_names();
  identify_every_address();
  identify_failures();
  measure_periodic_status();
  return 0;
}
