// LTR-553 driver on a fake bus. Ported from the firmware ltr553-test, with
// the span callbacks and the std::expected begin() of this library.

#include "embedded_sensor_codecs/ltr553.h"

#include "check.h"

#include <algorithm>
#include <array>
#include <span>
#include <string_view>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Ltr553Error;

struct FakeIo {
  std::array<std::uint8_t, 256> registers{};
  std::vector<std::pair<std::uint8_t, std::uint8_t>> writes;
  std::vector<std::uint8_t> reads;
  std::uint32_t clock = 0;
  int fail_read = -1;
  int fail_write_index = -1;

  FakeIo() {
    registers[0x86] = 0x92;
    registers[0x87] = 0x05;
  }
  codecs::Ltr553Io callbacks() {
    return {this, read, write, delay_ms, millis};
  }
  static bool read(void *context, std::uint8_t address, std::uint8_t reg,
                   std::span<std::uint8_t> data) {
    auto &io = *static_cast<FakeIo *>(context);
    CHECK(address == codecs::Ltr553::kAddress);
    CHECK(static_cast<std::size_t>(reg) + data.size() <= io.registers.size());
    io.reads.push_back(reg);
    if (reg == io.fail_read)
      return false;
    std::copy_n(io.registers.begin() + reg, data.size(), data.begin());
    return true;
  }
  static bool write(void *context, std::uint8_t address, std::uint8_t reg,
                    std::uint8_t value) {
    auto &io = *static_cast<FakeIo *>(context);
    CHECK(address == codecs::Ltr553::kAddress);
    io.writes.emplace_back(reg, value);
    return static_cast<int>(io.writes.size() - 1) != io.fail_write_index;
  }
  static void delay_ms(void *context, std::uint32_t milliseconds) {
    CHECK(milliseconds == 100);
    static_cast<FakeIo *>(context)->clock += milliseconds;
  }
  static std::uint32_t millis(void *context) {
    return static_cast<FakeIo *>(context)->clock;
  }
};

void test_setup() {
  const std::vector<std::pair<std::uint8_t, std::uint8_t>> expected = {
      {0x80, 0x00}, {0x81, 0x00}, {0x8f, 0x00}, {0x82, 0x2a}, {0x83, 0x01},
      {0x84, 0x05}, {0x85, 0x04}, {0x80, 0x01}, {0x81, 0x23}};
  FakeIo io;
  codecs::Ltr553 sensor(io.callbacks());
  CHECK(!sensor.available());
  CHECK(!sensor.read().io_error && io.reads.empty());
  CHECK(sensor.begin().has_value() && sensor.available());
  CHECK(io.clock == 100 && io.writes == expected);
  io.clock += 1099;
  CHECK(!sensor.read().als_valid && io.reads.size() == 1);
  ++io.clock;
  static_cast<void>(sensor.read());
  CHECK(io.reads.back() == 0x8c);

  for (std::size_t index = 0; index < expected.size(); ++index) {
    FakeIo failing;
    failing.fail_write_index = static_cast<int>(index);
    codecs::Ltr553 broken(failing.callbacks());
    const auto started = broken.begin();
    CHECK(!started && started.error() == Ltr553Error::WriteFailed);
    CHECK(!broken.available());
    CHECK(failing.writes.size() == index + 3);
    CHECK(failing.writes[index] == expected[index]);
    CHECK(failing.writes[index + 1] == expected[0]);
    CHECK(failing.writes[index + 2] == expected[1]);
  }
  for (int reg : {0x86, 0x87}) {
    FakeIo wrong_id;
    wrong_id.registers[reg] ^= 1;
    codecs::Ltr553 broken(wrong_id.callbacks());
    const auto started = broken.begin();
    CHECK(!started && started.error() == Ltr553Error::WrongId);
    CHECK(wrong_id.writes.empty());
  }
  FakeIo failed_id;
  failed_id.fail_read = 0x86;
  codecs::Ltr553 broken(failed_id.callbacks());
  const auto unread = broken.begin();
  CHECK(!unread && unread.error() == Ltr553Error::IdReadFailed);
  CHECK(failed_id.writes.empty());
  codecs::Ltr553 disconnected(codecs::Ltr553Io{});
  const auto unset = disconnected.begin();
  CHECK(!unset && unset.error() == Ltr553Error::IoUnset);
  CHECK(!disconnected.read().als_valid);
  // A missing clock alone is refused before any delay or bus traffic.
  FakeIo clockless;
  auto io_without_clock = clockless.callbacks();
  io_without_clock.millis = nullptr;
  codecs::Ltr553 no_clock(io_without_clock);
  const auto clock_unset = no_clock.begin();
  CHECK(!clock_unset && clock_unset.error() == Ltr553Error::IoUnset);
  CHECK(clockless.clock == 0 && clockless.reads.empty());
  static_assert(codecs::ltr553_error_name(Ltr553Error::WrongId)[0] == 'w');
}

void test_readings() {
  FakeIo io;
  io.clock = std::numeric_limits<std::uint32_t>::max() - 150;
  codecs::Ltr553 sensor(io.callbacks());
  CHECK(sensor.begin().has_value());
  io.clock += 1100; // A wraparound is a normal warmup deadline.
  io.registers[0x88] = 0x34;
  io.registers[0x89] = 0x12;
  io.registers[0x8a] = 0x78;
  io.registers[0x8b] = 0x56;
  io.registers[0x8d] = 0xff;
  io.registers[0x8e] = 0x07;
  io.registers[0x8c] = 0x05;
  auto reading = sensor.read();
  CHECK(reading.als_valid && reading.proximity_valid && !reading.io_error);
  CHECK(reading.als_ch1 == 0x1234 && reading.als_ch0 == 0x5678);
  CHECK(reading.proximity == 2047);
  CHECK(reading.als_fresh && reading.proximity_fresh);
  for (std::uint8_t bad_gain_or_validity : {0x10, 0x20, 0x40, 0x80}) {
    io.registers[0x8c] = bad_gain_or_validity | 0x05;
    reading = sensor.read();
    CHECK(!reading.als_valid && reading.proximity_valid);
  }
  io.registers[0x8c] = 0x05;
  io.registers[0x8e] = 0xff;
  reading = sensor.read();
  CHECK(reading.proximity_saturated && !reading.proximity_valid);
  CHECK(reading.proximity == 2047 && reading.als_valid);
  io.registers[0x8e] = 0x07;
  io.registers[0x8c] = 0;
  io.reads.clear();
  reading = sensor.read();
  CHECK(io.reads == std::vector<std::uint8_t>{0x8c});
  CHECK(!reading.als_fresh && !reading.proximity_fresh);
  CHECK(!reading.als_valid && !reading.proximity_valid);
  CHECK(reading.als_ch0 == 0 && reading.proximity == 0); // No stale cache.
  io.registers[0x8c] = 0x05;
  for (int reg : {0x8c, 0x88, 0x8d}) {
    io.fail_read = reg;
    reading = sensor.read();
    CHECK(reading.io_error);
    CHECK(reading.als_valid == (reg == 0x8d));
    CHECK(reading.proximity_valid == (reg == 0x88));
  }
  io.fail_read = -1;
  CHECK(sensor.read().als_valid); // Transient I/O failures can recover.
}

void test_identify() {
  static_assert(codecs::Ltr553::kAddresses.size() == 1 &&
                codecs::Ltr553::kAddresses[0] == codecs::Ltr553::kAddress);
  {
    // One byte each from 0x86 and 0x87, no write, no wait, no clock.
    FakeIo io;
    codecs::Ltr553Io callbacks{.context = &io, .read = FakeIo::read};
    const codecs::Ltr553 sensor{callbacks};
    const auto result = sensor.identify();
    CHECK(result.identity.has_value());
    CHECK(result.identity->part_number == 0x9);
    CHECK(result.identity->revision == 0x2);
    CHECK(result.identity->manufacturer_id == 0x05);
    CHECK(result.bytes.part_id == 0x92 && result.bytes.manufacturer_id == 0x05);
    CHECK((io.reads == std::vector<std::uint8_t>{0x86, 0x87}));
    CHECK(io.writes.empty());
    CHECK(io.clock == 0);
    CHECK(!sensor.available());
  }
  {
    // Another revision keeps its byte and is not a wrong part.
    FakeIo io;
    io.registers[0x86] = 0x93;
    const codecs::Ltr553 sensor{io.callbacks()};
    const auto result = sensor.identify();
    CHECK(result.identity.error() == Ltr553Error::UnknownRevision);
    CHECK(result.bytes.part_id == 0x93 && result.bytes.manufacturer_id == 0x05);
    CHECK(std::string_view(codecs::ltr553_error_name(
              Ltr553Error::UnknownRevision)) == "unknown-revision");
  }
  {
    // A wrong part number stops before 0x87.
    FakeIo io;
    io.registers[0x86] = 0x82;
    const codecs::Ltr553 sensor{io.callbacks()};
    const auto result = sensor.identify();
    CHECK(result.identity.error() == Ltr553Error::WrongId);
    CHECK(result.bytes.part_id == 0x82 && !result.bytes.manufacturer_id);
    CHECK((io.reads == std::vector<std::uint8_t>{0x86}));
  }
  {
    FakeIo io;
    io.registers[0x87] = 0x06;
    const codecs::Ltr553 sensor{io.callbacks()};
    const auto result = sensor.identify();
    CHECK(result.identity.error() == Ltr553Error::WrongId);
    CHECK(result.bytes.manufacturer_id == 0x06);
    CHECK((io.reads == std::vector<std::uint8_t>{0x86, 0x87}));
  }
  for (const int reg : {0x86, 0x87}) {
    FakeIo io;
    io.fail_read = reg;
    const codecs::Ltr553 sensor{io.callbacks()};
    const auto result = sensor.identify();
    CHECK(result.identity.error() == Ltr553Error::IdReadFailed);
    CHECK(result.bytes.part_id.has_value() == (reg == 0x87));
  }
  {
    const codecs::Ltr553 sensor{codecs::Ltr553Io{}};
    CHECK(sensor.identify().identity.error() == Ltr553Error::IoUnset);
  }
  {
    // identify() leaves a running part as it was.
    FakeIo io;
    codecs::Ltr553 sensor{io.callbacks()};
    CHECK(sensor.begin().has_value());
    const auto writes = io.writes.size();
    CHECK(sensor.identify().identity.has_value());
    CHECK(io.writes.size() == writes);
    CHECK(sensor.available());
  }
}
} // namespace

int main() {
  test_setup();
  test_readings();
  test_identify();
}
