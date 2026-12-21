// The SCD30 driver on a fake bus. Byte values come from the SCD30
// Interface Description version 1.0 D1, section 1.4, CRC bytes included.

#include "embedded_sensor_codecs/scd30.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <span>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Scd30;
using codecs::Scd30Error;
using codecs::Scd30Io;
using codecs::Scd30Values;
using codecs::Scd30Variant;
using Bytes = std::vector<std::uint8_t>;
using Write5 = std::array<std::uint8_t, 5>;

static_assert(static_cast<int>(Scd30Variant::Scd30) == 1);
static_assert(codecs::scd30_variant_name(Scd30Variant::Scd30) == "scd30");
static_assert(codecs::scd30_variant_name(static_cast<Scd30Variant>(0)) ==
              "unknown");
static_assert(
    codecs::scd30_capabilities(Scd30Variant::Scd30).needs_clock_stretching);
static_assert(codecs::scd30_capabilities(Scd30Variant::Scd30).max_ppm == 10000);
static_assert(
    !codecs::scd30_capabilities(static_cast<Scd30Variant>(2)).co2_ppm);
static_assert(Scd30::kAddresses[0] == 0x61);
// The bus requirements a board must check, section 1.1.
static_assert(Scd30::kMaxI2cHz == 100000 && Scd30::kRecommendedI2cHz == 50000);
static_assert(Scd30::kClockStretchMs == 30);
static_assert(Scd30::kClockStretchDailyMaxMs == 150);
static_assert(Scd30::kReadDelayMs > 3);

// Write examples, sections 1.4.1, 1.4.3, 1.4.6, the FRC section, 1.4.7 and
// 1.4.8.
static_assert(*Scd30::encode_trigger_continuous_measurement(0) ==
              Write5{0x00, 0x10, 0x00, 0x00, 0x81});
static_assert(*Scd30::encode_set_measurement_interval_s(2) ==
              Write5{0x46, 0x00, 0x00, 0x02, 0xE3});
static_assert(*Scd30::encode_set_automatic_self_calibration(false) ==
              Write5{0x53, 0x06, 0x00, 0x00, 0x81});
static_assert(*Scd30::encode_set_automatic_self_calibration(true) ==
              Write5{0x53, 0x06, 0x00, 0x01, 0xB0});
static_assert(*Scd30::encode_set_forced_recalibration_ppm(450) ==
              Write5{0x52, 0x04, 0x01, 0xC2, 0x50});
static_assert(*Scd30::encode_set_temperature_offset_centi_c(500) ==
              Write5{0x54, 0x03, 0x01, 0xF4, 0x33});
static_assert(*Scd30::encode_set_altitude_m(1000) ==
              Write5{0x51, 0x02, 0x03, 0xE8, 0xD4});

// Documented ranges.
static_assert(Scd30::encode_trigger_continuous_measurement(700).has_value());
static_assert(Scd30::encode_trigger_continuous_measurement(1400).has_value());
static_assert(Scd30::encode_trigger_continuous_measurement(699).error() ==
              Scd30Error::OutOfRange);
static_assert(Scd30::encode_trigger_continuous_measurement(1401).error() ==
              Scd30Error::OutOfRange);
static_assert(Scd30::encode_set_measurement_interval_s(1800).has_value());
static_assert(Scd30::encode_set_measurement_interval_s(1).error() ==
              Scd30Error::OutOfRange);
static_assert(Scd30::encode_set_measurement_interval_s(1801).error() ==
              Scd30Error::OutOfRange);
static_assert(Scd30::encode_set_forced_recalibration_ppm(400).has_value());
static_assert(Scd30::encode_set_forced_recalibration_ppm(2000).has_value());
static_assert(Scd30::encode_set_forced_recalibration_ppm(399).error() ==
              Scd30Error::OutOfRange);
static_assert(Scd30::encode_set_forced_recalibration_ppm(2001).error() ==
              Scd30Error::OutOfRange);

// Section 1.4.5. 400 ppm is 0x43C80000.
static_assert(*Scd30::decode_float(0x43C8, 0x0000) == 400.0f);
// The section 1.4.5 example, about 439 ppm, 27.2 degC and 48.8 %RH.
constexpr Scd30Values kDecoded =
    Scd30::decode_measurement({0x43DB, 0x8C2E, 0x41D9, 0xE7FF, 0x4243, 0x3A1B});
static_assert(*kDecoded.co2_ppm > 439.0f && *kDecoded.co2_ppm < 439.2f);
static_assert(*kDecoded.temperature_c > 27.2f &&
              *kDecoded.temperature_c < 27.3f);
static_assert(*kDecoded.relative_humidity_percent > 47.9f &&
              *kDecoded.relative_humidity_percent < 48.9f);
static_assert(kDecoded.raw[0] == 0x43DB);
// NaN and infinity are empty, the rest of the row stays.
constexpr Scd30Values kBroken =
    Scd30::decode_measurement({0x7FC0, 0, 0x7F80, 0, 0x4243, 0x3A1B});
static_assert(!kBroken.co2_ppm.has_value());
static_assert(!kBroken.temperature_c.has_value());
static_assert(kBroken.relative_humidity_percent.has_value());
static_assert(!Scd30::decode_float(0xFF80, 0).has_value());
static_assert(Scd30::decode_float(0x8000, 0).has_value()); // -0.0

struct FakeBus {
  std::vector<Bytes> writes;
  std::vector<std::uint32_t> delays;
  std::vector<char> order; // 'w', 'd' or 'r', one per callback
  std::deque<Bytes> replies;
  bool nack_write = false;
  bool nack_read = false;

  Scd30Io io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Scd30::kAddress);
    bus.writes.emplace_back(data.begin(), data.end());
    bus.order.push_back('w');
    return !bus.nack_write;
  }
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Scd30::kAddress);
    bus.order.push_back('r');
    if (bus.nack_read || bus.replies.empty())
      return false;
    const Bytes bytes = bus.replies.front();
    bus.replies.pop_front();
    if (bytes.size() < data.size())
      return false;
    CHECK(bytes.size() == data.size());
    std::memcpy(data.data(), bytes.data(), bytes.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    auto &bus = *static_cast<FakeBus *>(context);
    bus.delays.push_back(milliseconds);
    bus.order.push_back('d');
  }
};

void identify() {
  FakeBus bus;
  Scd30 sensor(bus.io());
  bus.replies.push_back({0x03, 0x42, 0xF3}); // section 1.4.9
  const auto identity = sensor.identify();
  CHECK(identity.has_value());
  CHECK(identity->variant == Scd30Variant::Scd30);
  CHECK(identity->firmware_major == 3 && identity->firmware_minor == 0x42);
  CHECK((bus.writes == std::vector<Bytes>{{0xD1, 0x00}}));
  // No repeated start, the write and the read are apart with the delay.
  CHECK((bus.order == std::vector<char>{'w', 'd', 'r'}));
  CHECK((bus.delays == std::vector<std::uint32_t>{Scd30::kReadDelayMs}));
}

void identify_failures() {
  {
    FakeBus bus;
    Scd30 sensor(bus.io());
    bus.nack_write = true;
    CHECK(fails_with(sensor.identify(), Scd30Error::WriteNack));
    CHECK(bus.delays.empty()); // no wait and no read after a NACK
  }
  {
    FakeBus bus;
    Scd30 sensor(bus.io());
    bus.nack_read = true;
    CHECK(fails_with(sensor.identify(), Scd30Error::ReadNack));
  }
  {
    FakeBus bus;
    Scd30 sensor(bus.io());
    bus.replies.push_back({0x03, 0x42});
    CHECK(fails_with(sensor.identify(), Scd30Error::ReadNack));
  }
  {
    FakeBus bus;
    Scd30 sensor(bus.io());
    bus.replies.push_back({0x03, 0x42, 0xF4});
    CHECK(fails_with(sensor.identify(), Scd30Error::Crc));
  }
  {
    Scd30 sensor(Scd30Io{});
    CHECK(fails_with(sensor.identify(), Scd30Error::IoUnset));
  }
}

void continuous_measurement() {
  FakeBus bus;
  Scd30 sensor(bus.io());
  CHECK(sensor.trigger_continuous_measurement(0).has_value());
  bus.replies.push_back({0x00, 0x01, 0xB0}); // section 1.4.4, ready
  const auto ready = sensor.data_ready();
  CHECK(ready && *ready);
  bus.replies.push_back({0x00, 0x00, 0x81});
  const auto not_ready = sensor.data_ready();
  CHECK(not_ready && !*not_ready);
  bus.replies.push_back({0x43, 0xDB, 0xCB, 0x8C, 0x2E, 0x8F, 0x41, 0xD9, 0x70,
                         0xE7, 0xFF, 0xF5, 0x42, 0x43, 0xBF, 0x3A, 0x1B,
                         0x74}); // section 1.4.5
  const auto values = sensor.read_measurement();
  CHECK(values.has_value());
  CHECK(*values->co2_ppm > 439.0f && *values->co2_ppm < 439.2f);
  CHECK(*values->temperature_c > 27.2f && *values->temperature_c < 27.3f);
  CHECK(*values->relative_humidity_percent > 47.9f &&
        *values->relative_humidity_percent < 48.9f);
  CHECK(sensor.stop_continuous_measurement().has_value());
  CHECK((bus.writes == std::vector<Bytes>{{0x00, 0x10, 0x00, 0x00, 0x81},
                                          {0x02, 0x02},
                                          {0x02, 0x02},
                                          {0x03, 0x00},
                                          {0x01, 0x04}}));
  CHECK((bus.order == std::vector<char>{'w', 'w', 'd', 'r', 'w', 'd', 'r', 'w',
                                        'd', 'r', 'w'}));

  // One flipped CRC in the middle of the row fails the whole read.
  bus.replies.push_back({0x43, 0xDB, 0xCB, 0x8C, 0x2E, 0x8F, 0x41, 0xD9, 0x71,
                         0xE7, 0xFF, 0xF5, 0x42, 0x43, 0xBF, 0x3A, 0x1B, 0x74});
  CHECK(fails_with(sensor.read_measurement(), Scd30Error::Crc));
}

// Section 1.4.4 says the status is 1 when a measurement waits. Any other
// word is not ready.
void data_ready_only_one() {
  FakeBus bus;
  Scd30 sensor(bus.io());
  for (const std::uint16_t word :
       {std::uint16_t{0x0002}, std::uint16_t{0x0100}, std::uint16_t{0xFFFF}}) {
    const std::array<std::uint8_t, 2> data{
        static_cast<std::uint8_t>(word >> 8),
        static_cast<std::uint8_t>(word & 0xFFu)};
    bus.replies.push_back({data[0], data[1], codecs::sensirion_crc8(data)});
    const auto ready = sensor.data_ready();
    CHECK(ready && !*ready);
  }
}

void settings() {
  FakeBus bus;
  Scd30 sensor(bus.io());
  CHECK(sensor.set_measurement_interval_s(2).has_value());
  bus.replies.push_back({0x00, 0x02, 0xE3}); // section 1.4.3
  const auto interval = sensor.measurement_interval_s();
  CHECK(interval && *interval == 2);
  CHECK(sensor.set_automatic_self_calibration(false).has_value());
  bus.replies.push_back({0x00, 0x00, 0x81}); // section 1.4.6
  const auto asc = sensor.automatic_self_calibration();
  CHECK(asc && !*asc);
  CHECK(sensor.set_forced_recalibration_ppm(450).has_value());
  CHECK(sensor.set_temperature_offset_centi_c(500).has_value());
  CHECK(sensor.set_altitude_m(1000).has_value());
  CHECK(sensor.soft_reset().has_value());
  CHECK((bus.writes.back() == Bytes{0xD3, 0x04}));
  CHECK(bus.writes.size() == 8);

  // Out of range arguments never reach the bus.
  CHECK(fails_with(sensor.trigger_continuous_measurement(500),
                   Scd30Error::OutOfRange));
  CHECK(
      fails_with(sensor.set_measurement_interval_s(0), Scd30Error::OutOfRange));
  CHECK(fails_with(sensor.set_forced_recalibration_ppm(100),
                   Scd30Error::OutOfRange));
  CHECK(bus.writes.size() == 8);
}

void error_names() {
  for (int i = 1; i <= 5; ++i)
    CHECK(std::strcmp(codecs::scd30_error_name(static_cast<Scd30Error>(i)),
                      "unknown") != 0);
  CHECK(std::strcmp(codecs::scd30_error_name(static_cast<Scd30Error>(6)),
                    "unknown") == 0);
}

} // namespace

int main() {
  identify();
  identify_failures();
  continuous_measurement();
  data_ready_only_one();
  settings();
  error_names();
  return 0;
}
