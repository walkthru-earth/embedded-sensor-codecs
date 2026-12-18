#pragma once

// A scripted I2C bus for the temperature and humidity tests. Every write is
// recorded with its address. A write ACKs unless a NACK was queued for it.
// A read takes the next queued reply for its address, and with none queued
// it NACKs, as a busy or absent part does. A reply shorter than the read is
// a short read, and the bus reports failure.

#include "embedded_sensor_codecs/climate_common.h"
#include "embedded_sensor_codecs/sensirion_crc.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <map>
#include <span>
#include <vector>

namespace climate_test {

namespace codecs = embedded_sensor_codecs;

struct Write {
  std::uint8_t address = 0;
  std::vector<std::uint8_t> bytes;
  bool operator==(const Write &) const = default;
};

struct FakeBus {
  std::vector<Write> writes;
  std::vector<std::uint32_t> delays;
  std::map<std::uint8_t, std::deque<std::vector<std::uint8_t>>> replies;
  std::deque<bool> write_acks; // front used per write, ACK when empty
  std::deque<bool> read_acks;  // front used per read, false NACKs it
  // Addresses where nothing is fitted, every write and read NACKs.
  std::vector<std::uint8_t> absent;
  // Reads asked for, by length, so a test can see a short read request.
  std::vector<std::size_t> read_lengths;

  codecs::ClimateIo io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }

  void reply(std::uint8_t address, std::vector<std::uint8_t> bytes) {
    replies[address].push_back(std::move(bytes));
  }
  void nack_next_write() { write_acks.push_back(false); }
  void ack_next_write() { write_acks.push_back(true); }
  void nack_next_read() { read_acks.push_back(false); }

  [[nodiscard]] bool is_absent(std::uint8_t address) const {
    for (const auto a : absent)
      if (a == address)
        return true;
    return false;
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    bus.writes.push_back({address, {data.begin(), data.end()}});
    if (bus.is_absent(address))
      return false;
    if (bus.write_acks.empty())
      return true;
    const bool ack = bus.write_acks.front();
    bus.write_acks.pop_front();
    return ack;
  }
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    bus.read_lengths.push_back(data.size());
    if (bus.is_absent(address))
      return false;
    if (!bus.read_acks.empty()) {
      const bool ack = bus.read_acks.front();
      bus.read_acks.pop_front();
      if (!ack)
        return false;
    }
    auto &queue = bus.replies[address];
    if (queue.empty())
      return false;
    const auto bytes = queue.front();
    queue.pop_front();
    if (bytes.size() < data.size())
      return false;
    CHECK(bytes.size() == data.size());
    std::memcpy(data.data(), bytes.data(), bytes.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    static_cast<FakeBus *>(context)->delays.push_back(milliseconds);
  }

  [[nodiscard]] std::size_t pending() const {
    std::size_t n = 0;
    for (const auto &[address, queue] : replies)
      n += queue.size();
    return n;
  }
};

// Sensirion words with their CRC-8 init 0xFF, as SHT3x and SHT4x send them.
inline std::vector<std::uint8_t>
sensirion_words(std::initializer_list<std::uint16_t> words) {
  std::vector<std::uint8_t> out;
  for (const auto word : words) {
    const std::array<std::uint8_t, 2> data{
        static_cast<std::uint8_t>(word >> 8),
        static_cast<std::uint8_t>(word & 0xFFu)};
    out.push_back(data[0]);
    out.push_back(data[1]);
    out.push_back(codecs::sensirion_crc8(data));
  }
  return out;
}

inline bool near(float a, float b, float tolerance = 0.001f) {
  const float d = a - b;
  return d < tolerance && d > -tolerance;
}

} // namespace climate_test
