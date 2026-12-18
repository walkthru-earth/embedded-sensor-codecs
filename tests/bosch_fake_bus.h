#pragma once

// A fake I2C bus with one 256-byte register file per 7-bit address, shared
// by the Bosch tests. A read or write of n bytes from register r touches r to
// r + n - 1, like the auto-increment of the Bosch parts. An address that is
// not present NACKs.

#include "embedded_sensor_codecs/bosch_common.h"

#include "check.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace embedded_sensor_codecs_test {

struct BoschFakeBus {
  struct Access {
    std::uint8_t address = 0;
    std::uint8_t reg = 0;
    std::size_t size = 0;
  };

  std::array<std::array<std::uint8_t, 256>, 128> registers{};
  std::array<bool, 128> present{};
  std::vector<Access> reads;
  std::vector<std::pair<std::uint8_t, std::uint8_t>> writes; // reg, value
  int fail_read_reg = -1;  // NACK, bus error or short read on this register
  int fail_write_reg = -1; // NACK on a write to this register
  int fail_after_reads = -1; // every read after this many fails

  void add(std::uint8_t address) { present[address] = true; }
  void set(std::uint8_t address, std::uint8_t reg,
           std::span<const std::uint8_t> bytes) {
    for (std::size_t i = 0; i < bytes.size(); ++i)
      registers[address][(reg + i) & 0xFF] = bytes[i];
  }

  embedded_sensor_codecs::BoschIo read_only() { return {this, read, nullptr}; }
  embedded_sensor_codecs::BoschIo read_write() { return {this, read, write}; }

  static bool read(void *context, std::uint8_t address, std::uint8_t reg,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<BoschFakeBus *>(context);
    CHECK(address < 128 && !data.empty());
    bus.reads.push_back({address, reg, data.size()});
    if (!bus.present[address] || reg == bus.fail_read_reg)
      return false;
    if (bus.fail_after_reads >= 0 &&
        static_cast<int>(bus.reads.size()) > bus.fail_after_reads)
      return false;
    for (std::size_t i = 0; i < data.size(); ++i)
      data[i] = bus.registers[address][(reg + i) & 0xFF];
    return true;
  }

  static bool write(void *context, std::uint8_t address, std::uint8_t reg,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<BoschFakeBus *>(context);
    CHECK(address < 128 && data.size() == 1);
    bus.writes.emplace_back(reg, data[0]);
    if (!bus.present[address] || reg == bus.fail_write_reg)
      return false;
    bus.registers[address][reg] = data[0];
    return true;
  }
};

// Float results compared with a reference value.
inline bool near(float value, double expected, double tolerance) {
  const double difference = static_cast<double>(value) - expected;
  return difference <= tolerance && difference >= -tolerance;
}

} // namespace embedded_sensor_codecs_test
