#include "embedded_sensor_codecs/aht2x.h"

#include "check.h"
#include "climate_fake_bus.h"

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using climate_test::FakeBus;
using codecs::Aht2x;
using codecs::Aht2xError;
using codecs::Aht2xVariant;
using Bytes = std::vector<std::uint8_t>;

// Formulas, AHT20 6.1 and 6.2. Half scale is 50 %RH and 50 C.
static_assert(Aht2x::relative_humidity_percent(0x80000) == 50.0f);
static_assert(Aht2x::temperature_c(0x80000) == 50.0f);
static_assert(Aht2x::temperature_c(0) == -50.0f);

// Status 0x18, humidity 0x80000, temperature 0x40000 (0 C).
constexpr std::array<std::uint8_t, 6> kReply{0x18, 0x80, 0x00,
                                             0x04, 0x00, 0x00};
static_assert(Aht2x::decode_measurement(kReply, Aht2xVariant::Aht20)->raw[0] ==
              0x80000);
static_assert(Aht2x::decode_measurement(kReply, Aht2xVariant::Aht20)->raw[1] ==
              0x40000);
static_assert(*Aht2x::decode_measurement(kReply, Aht2xVariant::Aht21)
                   ->temperature_c == 0.0f);
static_assert(*Aht2x::decode_measurement(kReply, Aht2xVariant::Aht10)
                   ->relative_humidity_percent == 50.0f);
// Busy bit.
constexpr std::array<std::uint8_t, 6> kBusy{0x98, 0x80, 0x00, 0x04, 0x00, 0x00};
static_assert(Aht2x::decode_measurement(kBusy, Aht2xVariant::Aht20).error() ==
              Aht2xError::Busy);
// Calibration bits clear: no values, raw kept. 0x08 is enough for the AHT10
// but not for the AHT20 or AHT21, whose May 2021 data sheets need 0x18.
constexpr std::array<std::uint8_t, 6> kCal08{0x08, 0x80, 0x00,
                                             0x04, 0x00, 0x00};
static_assert(Aht2x::decode_measurement(kCal08, Aht2xVariant::Aht10)
                  ->temperature_c.has_value());
static_assert(!Aht2x::decode_measurement(kCal08, Aht2xVariant::Aht20)
                   ->temperature_c.has_value());
static_assert(!Aht2x::decode_measurement(kCal08, Aht2xVariant::Aht21)
                   ->temperature_c.has_value());
static_assert(!Aht2x::decode_measurement(kCal08, Aht2xVariant::Aht21)
                   ->relative_humidity_percent.has_value());
static_assert(Aht2x::decode_measurement(kCal08, Aht2xVariant::Aht21)->raw[0] ==
              0x80000);

constexpr bool table_in_order() {
  for (std::size_t i = 0; i < codecs::kAht2xVariants.size(); ++i)
    if (static_cast<std::size_t>(codecs::kAht2xVariants[i].variant) != i + 1)
      return false;
  return true;
}
static_assert(table_in_order());
static_assert(codecs::aht2x_variant_info(Aht2xVariant::Aht10).init_command ==
              0xE1);
// The AHT20 follows its May 2021 data sheet, the AHT21 flow. No 0xBE, no
// 0xBA, 100 ms power up, 10 ms before the trigger, mask 0x18.
static_assert(codecs::aht2x_variant_info(Aht2xVariant::Aht20).init_command ==
              0);
static_assert(
    codecs::aht2x_variant_info(Aht2xVariant::Aht20).soft_reset_command == 0);
static_assert(codecs::aht2x_variant_info(Aht2xVariant::Aht20).power_up_ms ==
              100);
static_assert(codecs::aht2x_variant_info(Aht2xVariant::Aht20).pre_trigger_ms ==
              10);
static_assert(codecs::aht2x_variant_info(Aht2xVariant::Aht20).calibrated_mask ==
              0x18);
static_assert(Aht2x::kAht20ManualInitialize[0] == 0xBE);
static_assert(Aht2x::kAht20ManualSoftReset[0] == 0xBA);
static_assert(codecs::aht2x_variant_info(Aht2xVariant::Aht21).init_command ==
              0);
static_assert(!codecs::aht2x_variant_info(Aht2xVariant::Aht10).has_crc);

Bytes with_crc(Bytes bytes) {
  std::uint8_t crc = 0xFF;
  for (const auto b : bytes)
    crc = codecs::climate_crc8_step(crc, b);
  bytes.push_back(crc);
  return bytes;
}

void variant_names() {
  for (const auto variant :
       {Aht2xVariant::Aht10, Aht2xVariant::Aht20, Aht2xVariant::Aht21}) {
    CHECK(codecs::aht2x_variant_name(variant) != "unknown");
    CHECK(codecs::aht2x_capabilities(variant).temperature_c);
  }
  CHECK(codecs::aht2x_variant_name(static_cast<Aht2xVariant>(0)) == "unknown");
  for (int e = 1; e <= 8; ++e)
    CHECK(std::string_view(codecs::aht2x_error_name(
              static_cast<Aht2xError>(e))) != "unknown");
}

void identify() {
  // Something answers: never a variant.
  FakeBus bus;
  bus.reply(0x38, {0x18});
  CHECK(fails_with(Aht2x::identify(bus.io()), Aht2xError::NotIdentifiable));
  CHECK(bus.writes.empty());
  FakeBus absent;
  absent.absent = {0x38};
  CHECK(fails_with(Aht2x::identify(absent.io()), Aht2xError::ReadNack));
  CHECK(fails_with(Aht2x::identify(codecs::ClimateIo{}), Aht2xError::IoUnset));
}

void measure_every_variant() {
  const Bytes data{0x18, 0x80, 0x00, 0x04, 0x00, 0x00};
  for (const auto variant :
       {Aht2xVariant::Aht10, Aht2xVariant::Aht20, Aht2xVariant::Aht21}) {
    FakeBus bus;
    Aht2x sensor(bus.io(), variant);
    const bool crc = codecs::aht2x_variant_info(variant).has_crc;
    bus.reply(0x38, crc ? with_crc(data) : data);
    const auto values = sensor.measure();
    CHECK(values);
    CHECK(*values->temperature_c == 0.0f);
    CHECK(*values->relative_humidity_percent == 50.0f);
    CHECK((bus.writes.back().bytes == Bytes{0xAC, 0x33, 0x00}));
    CHECK(bus.delays.back() == 80);
    CHECK(bus.read_lengths.back() == (crc ? 7u : 6u));
    if (variant == Aht2xVariant::Aht10)
      CHECK((bus.delays == std::vector<std::uint32_t>{80}));
    else
      CHECK((bus.delays == std::vector<std::uint32_t>{10, 80}));
  }
}

void measure_failures() {
  FakeBus bus;
  Aht2x sensor(bus.io(), Aht2xVariant::Aht20);
  auto bad = with_crc({0x18, 0x80, 0x00, 0x04, 0x00, 0x00});
  bad[6] ^= 0x01;
  bus.reply(0x38, bad);
  CHECK(fails_with(sensor.measure(), Aht2xError::Crc));
  bus.reply(0x38, with_crc({0x98, 0x80, 0x00, 0x04, 0x00, 0x00}));
  CHECK(fails_with(sensor.measure(), Aht2xError::Busy));
  bus.reply(0x38, with_crc({0x18, 0x80, 0x00, 0x04, 0x00, 0x00}));
  CHECK(sensor.read_result()); // retry after Busy
  CHECK(fails_with(sensor.measure(), Aht2xError::ReadNack));
  // An AHT20 reply without its CRC byte is a short read.
  bus.reply(0x38, {0x18, 0x80, 0x00, 0x04, 0x00, 0x00});
  CHECK(fails_with(sensor.measure(), Aht2xError::ReadNack));
  bus.nack_next_write();
  CHECK(fails_with(sensor.measure(), Aht2xError::WriteNack));
  FakeBus aht10_bus;
  Aht2x aht10(aht10_bus.io(), Aht2xVariant::Aht10);
  CHECK(fails_with(aht10.read_result(), Aht2xError::ReadNack));
  Aht2x unset(codecs::ClimateIo{}, Aht2xVariant::Aht20);
  CHECK(fails_with(unset.measure(), Aht2xError::IoUnset));
  CHECK(fails_with(unset.read_result(), Aht2xError::IoUnset));
  CHECK(fails_with(unset.read_status(), Aht2xError::IoUnset));
}

void calibration() {
  // Already calibrated: one status read, nothing written.
  FakeBus ready;
  Aht2x aht20(ready.io(), Aht2xVariant::Aht20);
  ready.reply(0x38, {0x1C});
  CHECK(aht20.ensure_calibrated());
  CHECK(ready.writes.empty());

  // AHT20 with 0x08 only: the May 2021 data sheet needs 0x18 and gives no
  // command for it, so nothing is written, never 0xBE.
  FakeBus init;
  Aht2x fresh(init.io(), Aht2xVariant::Aht20);
  init.reply(0x38, {0x08});
  CHECK(fails_with(fresh.ensure_calibrated(), Aht2xError::Uncalibrated));
  CHECK(init.writes.empty());
  CHECK(init.delays.empty());

  // AHT10 calibrates with 0xE1 0x08 0x00, waits 10 ms and reads again.
  FakeBus first;
  Aht2x aht10_ok(first.io(), Aht2xVariant::Aht10);
  first.reply(0x38, {0x00});
  first.reply(0x38, {0x08});
  CHECK(aht10_ok.ensure_calibrated());
  CHECK((first.writes.back().bytes == Bytes{0xE1, 0x08, 0x00}));
  CHECK((first.delays == std::vector<std::uint32_t>{10}));

  // AHT10 uses 0xE1, and stays uncalibrated here.
  FakeBus old;
  Aht2x aht10(old.io(), Aht2xVariant::Aht10);
  old.reply(0x38, {0x00});
  old.reply(0x38, {0x00});
  CHECK(fails_with(aht10.ensure_calibrated(), Aht2xError::Uncalibrated));
  CHECK((old.writes.back().bytes == Bytes{0xE1, 0x08, 0x00}));
  old.reply(0x38, {0x00});
  CHECK(fails_with(aht10.ensure_calibrated(), Aht2xError::ReadNack));
  old.reply(0x38, {0x00});
  old.nack_next_write();
  CHECK(fails_with(aht10.ensure_calibrated(), Aht2xError::WriteNack));
  CHECK(fails_with(aht10.ensure_calibrated(), Aht2xError::ReadNack));

  // AHT21 with 0x08 only: needs a vendor routine, nothing written.
  FakeBus aht21_bus;
  Aht2x aht21(aht21_bus.io(), Aht2xVariant::Aht21);
  aht21_bus.reply(0x38, {0x08});
  CHECK(fails_with(aht21.ensure_calibrated(), Aht2xError::Uncalibrated));
  CHECK(aht21_bus.writes.empty());
  aht21_bus.reply(0x38, {0x18});
  CHECK(aht21.ensure_calibrated());
}

void soft_reset() {
  FakeBus bus;
  Aht2x aht10(bus.io(), Aht2xVariant::Aht10);
  CHECK(aht10.soft_reset());
  CHECK((bus.writes.back().bytes == Bytes{0xBA}));
  CHECK(bus.delays.back() == 20);
  bus.nack_next_write();
  CHECK(fails_with(aht10.soft_reset(), Aht2xError::WriteNack));
  const auto writes = bus.writes.size();
  Aht2x aht20(bus.io(), Aht2xVariant::Aht20);
  CHECK(fails_with(aht20.soft_reset(), Aht2xError::NotSupported));
  CHECK(bus.writes.size() == writes);
  Aht2x aht21(bus.io(), Aht2xVariant::Aht21);
  CHECK(fails_with(aht21.soft_reset(), Aht2xError::NotSupported));
  Aht2x unset(codecs::ClimateIo{}, Aht2xVariant::Aht10);
  CHECK(fails_with(unset.soft_reset(), Aht2xError::IoUnset));
}

} // namespace

int main() {
  variant_names();
  identify();
  measure_every_variant();
  measure_failures();
  calibration();
  soft_reset();
  return 0;
}
