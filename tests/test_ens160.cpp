// The ENS160 driver on a fake register bus. Values come from the ENS160
// datasheet version 1.3, section 16.

#include "embedded_sensor_codecs/ens160.h"

#include "check.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Ens160;
using codecs::Ens160Error;
using codecs::Ens160Io;
using codecs::Ens160Opmode;
using codecs::Ens160Validity;
using codecs::Ens160Variant;

static_assert(std::to_underlying(Ens160Variant::Ens160) == 1);
static_assert(codecs::ens160_variant_name(Ens160Variant::Ens160) == "ens160");
static_assert(codecs::ens160_variant_name(static_cast<Ens160Variant>(0)) ==
              "unknown");
static_assert(Ens160::kAddresses == std::array<std::uint8_t, 2>{0x52, 0x53});
static_assert(codecs::ens160_capabilities(Ens160Variant::Ens160).aqi_uba_index);
static_assert(codecs::ens160_capabilities(Ens160Variant::Ens160).tvoc_ppb);
static_assert(codecs::ens160_capabilities(Ens160Variant::Ens160).eco2_ppm);
static_assert(!codecs::ens160_capabilities(static_cast<Ens160Variant>(0))
                   .eco2_ppm);

// PART_ID 0x0160 is sent as 0x60 then 0x01 (16.2.1).
static_assert(Ens160::decode_part_id(std::array<std::uint8_t, 2>{0x60, 0x01}) ==
              0x0160);

// 25 C is 0x4A8A and 50 %RH is 0x6400, the examples of 16.2.5 and 16.2.6.
static_assert(*codecs::ens160_compensation(25.0f, 50.0f) ==
              std::array<std::uint8_t, 4>{0x8A, 0x4A, 0x00, 0x64});
static_assert(*codecs::ens160_compensation(-40.0f, 0.0f) ==
              std::array<std::uint8_t, 4>{0x4A, 0x3A, 0x00, 0x00});
static_assert(*codecs::ens160_compensation(85.0f, 100.0f) ==
              std::array<std::uint8_t, 4>{0x8A, 0x59, 0x00, 0xC8});
// Both words round to the nearest step. The examples above already need
// rounding up for temperature, since each has a fraction of .6 steps.
// 37.3f %RH is 19097.6 steps, so 19098 (0x4A9A), which needs rounding up
// for humidity. 0.01f C is 17482.24 steps, so 17482 (0x444A), which fails
// a rounding that always goes up.
static_assert(*codecs::ens160_compensation(25.0f, 37.3f) ==
              std::array<std::uint8_t, 4>{0x8A, 0x4A, 0x9A, 0x4A});
static_assert(*codecs::ens160_compensation(0.01f, 50.0f) ==
              std::array<std::uint8_t, 4>{0x4A, 0x44, 0x00, 0x64});
static_assert(codecs::ens160_compensation(-40.5f, 50.0f).error() ==
              Ens160Error::OutOfRange);
static_assert(codecs::ens160_compensation(85.5f, 50.0f).error() ==
              Ens160Error::OutOfRange);
static_assert(codecs::ens160_compensation(25.0f, 100.5f).error() ==
              Ens160Error::OutOfRange);
static_assert(codecs::ens160_compensation(25.0f, -0.5f).error() ==
              Ens160Error::OutOfRange);

// DEVICE_STATUS fields, table 26.
static_assert(codecs::Ens160Status{.raw = 0x80}.running());
static_assert(codecs::Ens160Status{.raw = 0x40}.error());
static_assert(codecs::Ens160Status{.raw = 0x00}.validity() ==
              Ens160Validity::Normal);
static_assert(codecs::Ens160Status{.raw = 0x04}.validity() ==
              Ens160Validity::WarmUp);
static_assert(codecs::Ens160Status{.raw = 0x08}.validity() ==
              Ens160Validity::InitialStartUp);
static_assert(codecs::Ens160Status{.raw = 0x0C}.validity() ==
              Ens160Validity::InvalidOutput);
static_assert(codecs::Ens160Status{.raw = 0x02}.new_data());
static_assert(codecs::Ens160Status{.raw = 0x01}.new_gpr());
static_assert(!codecs::Ens160Status{.raw = 0xFC}.new_data());

// Decode runs at compile time.
static_assert(*Ens160::decode_values(std::array<std::uint8_t, 6>{
                   0x82, 0x03, 0xE8, 0x03, 0x58, 0x02})
                   .tvoc_ppb == 1000);
static_assert(Ens160::decode_raw_resistance(std::array<std::uint8_t, 8>{
                  0x00, 0x50, 0, 0, 0, 0, 0x00, 0x60})
                  .r4_raw == 0x6000);

struct FakeBus {
  std::array<std::uint8_t, 256> registers{};
  std::vector<std::pair<std::uint8_t, std::size_t>> reads;
  std::vector<std::pair<std::uint8_t, std::vector<std::uint8_t>>> writes;
  std::uint8_t address = 0x52;
  bool fail_read = false;
  bool fail_write = false;

  FakeBus() {
    registers[0x00] = 0x60;
    registers[0x01] = 0x01;
    registers[0x10] = 0x01; // idle after power up
  }
  Ens160Io io() { return {.context = this, .read = read, .write = write}; }

  static bool read(void *context, std::uint8_t address, std::uint8_t reg,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == bus.address);
    CHECK(reg + data.size() <= bus.registers.size());
    bus.reads.emplace_back(reg, data.size());
    if (bus.fail_read)
      return false;
    std::memcpy(data.data(), bus.registers.data() + reg, data.size());
    return true;
  }
  static bool write(void *context, std::uint8_t address, std::uint8_t reg,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == bus.address);
    CHECK(reg + data.size() <= bus.registers.size());
    bus.writes.emplace_back(
        reg, std::vector<std::uint8_t>(data.begin(), data.end()));
    if (bus.fail_write)
      return false;
    std::memcpy(bus.registers.data() + reg, data.data(), data.size());
    return true;
  }
};

void identify_at_each_address() {
  for (const std::uint8_t address : Ens160::kAddresses) {
    FakeBus bus;
    bus.address = address;
    Ens160 sensor(bus.io(), address);
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->variant == Ens160Variant::Ens160);
    CHECK(identity->part_id == 0x0160);
    // PART_ID as two one-byte reads, LSB first, and nothing written.
    CHECK((bus.reads == std::vector<std::pair<std::uint8_t, std::size_t>>{
                            {0x00, 1}, {0x01, 1}}));
    CHECK(bus.writes.empty());
  }
}

void identify_refuses_other_parts() {
  {
    // An ADXL345 at 0x53 answers 0xE5 at register 0x00. Its register 0x01
    // is "Reserved, do not access" (ADXL345 Rev. G table 19), so identify
    // stops after the one-byte read and never reads 0x01.
    FakeBus bus;
    bus.address = 0x53;
    bus.registers[0x00] = 0xE5;
    bus.registers[0x01] = 0x00;
    Ens160 sensor(bus.io(), 0x53);
    CHECK(fails_with(sensor.identify(), Ens160Error::UnknownPartId));
    CHECK((bus.reads ==
           std::vector<std::pair<std::uint8_t, std::size_t>>{{0x00, 1}}));
  }
  {
    // LSB 0x60 with another MSB. Both bytes read, then refused.
    FakeBus bus;
    bus.registers[0x01] = 0x02;
    Ens160 sensor(bus.io());
    CHECK(fails_with(sensor.identify(), Ens160Error::UnknownPartId));
    CHECK(bus.reads.size() == 2);
  }
  {
    // The ENS161 reports 0x0161. This header does not cover it.
    FakeBus bus;
    bus.registers[0x00] = 0x61;
    Ens160 sensor(bus.io());
    CHECK(fails_with(sensor.identify(), Ens160Error::UnknownPartId));
    CHECK(bus.reads.size() == 1);
  }
  {
    // Byte order matters. 0x6001 is not the part.
    FakeBus bus;
    bus.registers[0x00] = 0x01;
    bus.registers[0x01] = 0x60;
    Ens160 sensor(bus.io());
    CHECK(fails_with(sensor.identify(), Ens160Error::UnknownPartId));
    CHECK(bus.reads.size() == 1);
  }
  {
    // A read that fails on the MSB.
    struct FailSecond {
      int reads = 0;
      static bool read(void *context, std::uint8_t, std::uint8_t reg,
                       std::span<std::uint8_t> data) {
        auto &self = *static_cast<FailSecond *>(context);
        ++self.reads;
        if (reg != 0x00)
          return false;
        data[0] = 0x60;
        return true;
      }
    } fail;
    Ens160 sensor(Ens160Io{.context = &fail, .read = FailSecond::read});
    CHECK(fails_with(sensor.identify(), Ens160Error::ReadFailed));
    CHECK(fail.reads == 2);
  }
  {
    // An address outside kAddresses sends nothing.
    FakeBus bus;
    Ens160 sensor(bus.io(), 0x54);
    CHECK(fails_with(sensor.identify(), Ens160Error::BadAddress));
    CHECK(fails_with(sensor.set_opmode(Ens160Opmode::Standard),
                     Ens160Error::BadAddress));
    CHECK(bus.reads.empty() && bus.writes.empty());
  }
}

void values_normal_operation() {
  FakeBus bus;
  Ens160 sensor(bus.io());
  CHECK(sensor.set_opmode(Ens160Opmode::Standard).has_value());
  CHECK(bus.writes[0].first == 0x10 &&
        bus.writes[0].second == std::vector<std::uint8_t>{0x02});
  const auto mode = sensor.opmode();
  CHECK(mode && *mode == 0x02);
  // Running, normal, new data. AQI 3, TVOC 1000 ppb, eCO2 600 ppm.
  bus.registers[0x20] = 0x82;
  bus.registers[0x21] = 0x03;
  bus.registers[0x22] = 0xE8;
  bus.registers[0x23] = 0x03;
  bus.registers[0x24] = 0x58;
  bus.registers[0x25] = 0x02;
  const auto values = sensor.read_values();
  CHECK(values.has_value());
  CHECK(values->status.running() && values->status.new_data());
  CHECK(values->status.validity() == Ens160Validity::Normal);
  CHECK(*values->aqi_uba_index == 3);
  CHECK(*values->tvoc_ppb == 1000);
  CHECK(*values->eco2_ppm == 600);
  CHECK((values->raw ==
         std::array<std::uint8_t, 6>{0x82, 0x03, 0xE8, 0x03, 0x58, 0x02}));
  CHECK(bus.reads.back().first == 0x20 && bus.reads.back().second == 6);
  // The highest values of table 4, and reserved AQI bits set.
  bus.registers[0x21] = 0xFD;
  bus.registers[0x22] = 0xE8;
  bus.registers[0x23] = 0xFD;
  bus.registers[0x24] = 0xE8;
  bus.registers[0x25] = 0xFD;
  const auto high = sensor.read_values();
  CHECK(high && *high->aqi_uba_index == 5 && *high->tvoc_ppb == 65000 &&
        *high->eco2_ppm == 65000);
}

void values_invalid_and_warm_up() {
  FakeBus bus;
  Ens160 sensor(bus.io());
  bus.registers[0x21] = 0x02;
  bus.registers[0x22] = 0x10;
  bus.registers[0x24] = 0x90;
  bus.registers[0x25] = 0x01;
  // Invalid output, every field empty and the raw bytes kept.
  bus.registers[0x20] = 0x8E;
  const auto invalid = sensor.read_values();
  CHECK(invalid.has_value());
  CHECK(invalid->status.validity() == Ens160Validity::InvalidOutput);
  CHECK(!invalid->aqi_uba_index && !invalid->tvoc_ppb && !invalid->eco2_ppm);
  CHECK(invalid->raw[3] == 0x00 && invalid->raw[4] == 0x90);
  // Warm-up and initial start-up keep the values.
  for (const std::uint8_t status : {0x86, 0x8A}) {
    bus.registers[0x20] = status;
    const auto early = sensor.read_values();
    CHECK(early && *early->aqi_uba_index == 2 && *early->tvoc_ppb == 16 &&
          *early->eco2_ppm == 400);
  }
  // AQI 0, 6 and 7 are not on the UBA scale.
  bus.registers[0x20] = 0x82;
  for (const std::uint8_t aqi : {0x00, 0x06, 0x07}) {
    bus.registers[0x21] = aqi;
    const auto values = sensor.read_values();
    CHECK(values && !values->aqi_uba_index && values->tvoc_ppb.has_value());
  }
  // STATER is reported as it is.
  bus.registers[0x20] = 0x40;
  const auto status = sensor.status();
  CHECK(status && status->error() && !status->running());
}

void compensation() {
  FakeBus bus;
  Ens160 sensor(bus.io());
  const auto bytes = codecs::ens160_compensation(25.0f, 50.0f);
  CHECK(bytes.has_value());
  CHECK(sensor.write_compensation(*bytes).has_value());
  CHECK(bus.writes.size() == 1 && bus.writes[0].first == 0x13);
  CHECK((bus.writes[0].second == std::vector<std::uint8_t>{0x8A, 0x4A, 0x00,
                                                            0x64}));
  // The chip echoes the inputs in DATA_T and DATA_RH.
  bus.registers[0x30] = 0x8A;
  bus.registers[0x31] = 0x4A;
  bus.registers[0x32] = 0x00;
  bus.registers[0x33] = 0x64;
  const auto used = sensor.read_compensation_used();
  CHECK(used.has_value());
  CHECK(std::fabs(*used->temperature_c - 25.0f) < 0.01f);
  CHECK(*used->relative_humidity_percent == 50.0f);
  CHECK(used->raw[1] == 0x4A);
  // NaN never becomes an input.
  const float nan = std::numeric_limits<float>::quiet_NaN();
  CHECK(fails_with(codecs::ens160_compensation(nan, 50.0f),
                   Ens160Error::OutOfRange));
  CHECK(fails_with(codecs::ens160_compensation(25.0f, nan),
                   Ens160Error::OutOfRange));
}

void raw_resistance() {
  FakeBus bus;
  Ens160 sensor(bus.io());
  // R1raw 0x5000 and R4raw 0x6000.
  bus.registers[0x48] = 0x00;
  bus.registers[0x49] = 0x50;
  bus.registers[0x4E] = 0x00;
  bus.registers[0x4F] = 0x60;
  const auto raw = sensor.read_raw_resistance();
  CHECK(raw.has_value());
  CHECK(raw->r1_raw == 0x5000 && raw->r4_raw == 0x6000);
  CHECK(bus.reads.back().first == 0x48 && bus.reads.back().second == 8);
  // 2 ^ (0x5000 / 2048) = 2 ^ 10 and 2 ^ (0x6000 / 2048) = 2 ^ 12.
  CHECK(codecs::ens160_resistance_ohm(raw->r1_raw) == 1024.0f);
  CHECK(codecs::ens160_resistance_ohm(raw->r4_raw) == 4096.0f);
  CHECK(codecs::ens160_resistance_ohm(0) == 1.0f);
}

void firmware_version() {
  FakeBus bus;
  Ens160 sensor(bus.io());
  CHECK(sensor.request_firmware_version().has_value());
  CHECK(bus.writes[0].first == 0x12 &&
        bus.writes[0].second == std::vector<std::uint8_t>{0x0E});
  // NEWGPR clear, so no answer yet, and only the status is read.
  bus.registers[0x20] = 0x00;
  CHECK(fails_with(sensor.read_firmware_version(), Ens160Error::NotReady));
  CHECK(bus.reads.size() == 1);
  bus.registers[0x20] = 0x01;
  bus.registers[0x4C] = 5;
  bus.registers[0x4D] = 4;
  bus.registers[0x4E] = 6;
  const auto version = sensor.read_firmware_version();
  CHECK(version && version->major == 5 && version->minor == 4 &&
        version->release == 6);
  CHECK(bus.reads.back().first == 0x4C && bus.reads.back().second == 3);
  CHECK(sensor.clear_gpr().has_value());
  CHECK(bus.writes.back().second == std::vector<std::uint8_t>{0xCC});
}

void bus_failures() {
  {
    FakeBus bus;
    bus.fail_read = true;
    Ens160 sensor(bus.io());
    CHECK(fails_with(sensor.identify(), Ens160Error::ReadFailed));
    CHECK(fails_with(sensor.read_values(), Ens160Error::ReadFailed));
    CHECK(fails_with(sensor.read_firmware_version(), Ens160Error::ReadFailed));
  }
  {
    FakeBus bus;
    bus.fail_write = true;
    Ens160 sensor(bus.io());
    CHECK(fails_with(sensor.set_opmode(Ens160Opmode::Idle),
                     Ens160Error::WriteFailed));
    CHECK(fails_with(sensor.write_compensation({}), Ens160Error::WriteFailed));
  }
  {
    Ens160 sensor(Ens160Io{});
    CHECK(fails_with(sensor.identify(), Ens160Error::IoUnset));
    CHECK(fails_with(sensor.clear_gpr(), Ens160Error::IoUnset));
  }
  {
    // A read only bus.
    FakeBus bus;
    Ens160 sensor(Ens160Io{.context = &bus, .read = FakeBus::read});
    CHECK(sensor.identify().has_value());
    CHECK(fails_with(sensor.set_opmode(Ens160Opmode::Standard),
                     Ens160Error::IoUnset));
  }
  CHECK(std::strcmp(codecs::ens160_error_name(Ens160Error::UnknownPartId),
                    "unknown-part-id") == 0);
  CHECK(std::strcmp(codecs::ens160_error_name(static_cast<Ens160Error>(0)),
                    "unknown") == 0);
}

} // namespace

int main() {
  identify_at_each_address();
  identify_refuses_other_parts();
  values_normal_operation();
  values_invalid_and_warm_up();
  compensation();
  raw_resistance();
  firmware_version();
  bus_failures();
  return 0;
}
