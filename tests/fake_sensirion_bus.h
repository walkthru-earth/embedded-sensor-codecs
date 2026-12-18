#pragma once

// A fake Sensirion I2C bus for the SEN5x, SPS30 and 0x69 tests. One callback
// call is one whole transaction, as the drivers expect.

#include "embedded_sensor_codecs/sensirion_crc.h"

#include "check.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <span>
#include <string_view>
#include <vector>

namespace embedded_sensor_codecs_test {

inline void put_word(std::vector<std::uint8_t> &out, std::uint16_t word) {
  const std::array<std::uint8_t, 2> data{static_cast<std::uint8_t>(word >> 8),
                                         static_cast<std::uint8_t>(word)};
  out.push_back(data[0]);
  out.push_back(data[1]);
  out.push_back(embedded_sensor_codecs::sensirion_crc8(data));
}

// `text` as N words of two characters, MSB first, NUL padded.
template <std::size_t N>
constexpr std::array<std::uint16_t, N> text_words(std::string_view text) {
  std::array<std::uint16_t, N> words{};
  for (std::size_t i = 0; i < text.size() && i < N * 2; ++i) {
    const auto byte = static_cast<std::uint8_t>(text[i]);
    if (i % 2 == 0)
      words[i / 2] = static_cast<std::uint16_t>(byte << 8);
    else
      words[i / 2] = static_cast<std::uint16_t>(words[i / 2] | byte);
  }
  return words;
}

struct FakeSensirionBus {
  std::uint8_t address = 0x69;
  std::vector<std::uint16_t> commands;           // every command written
  std::vector<std::vector<std::uint8_t>> writes; // every write, whole
  std::vector<std::uint32_t> delays;             // every delay asked for
  std::deque<std::vector<std::uint8_t>> replies;
  std::vector<std::uint16_t> nack_commands; // writes of these NACK
  bool nack_write = false;
  bool nack_read = false;
  int corrupt_byte = -1; // flips one byte of the next reply
  int reads = 0;

  template <typename Io> Io io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }

  void reply(std::span<const std::uint16_t> words) {
    std::vector<std::uint8_t> bytes;
    for (const auto word : words)
      put_word(bytes, word);
    replies.push_back(bytes);
  }
  void reply(std::initializer_list<std::uint16_t> words) {
    reply(std::span<const std::uint16_t>(words.begin(), words.size()));
  }
  void reply_text(std::string_view text) {
    const auto words = text_words<16>(text);
    reply(words);
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeSensirionBus *>(context);
    CHECK(address == bus.address);
    CHECK(data.size() >= 2 && (data.size() - 2) % 3 == 0);
    bus.writes.emplace_back(data.begin(), data.end());
    const auto command = static_cast<std::uint16_t>((data[0] << 8) | data[1]);
    bus.commands.push_back(command);
    if (std::find(bus.nack_commands.begin(), bus.nack_commands.end(),
                  command) != bus.nack_commands.end())
      return false;
    return !bus.nack_write;
  }
  // A reply shorter than the read is a short read, the bus reports failure.
  // A longer one is cut, as a controller that sends NACK early would.
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeSensirionBus *>(context);
    CHECK(address == bus.address);
    ++bus.reads;
    if (bus.nack_read)
      return false;
    CHECK(!bus.replies.empty());
    auto bytes = bus.replies.front();
    bus.replies.pop_front();
    if (bytes.size() < data.size())
      return false;
    if (bus.corrupt_byte >= 0) {
      bytes[static_cast<std::size_t>(bus.corrupt_byte)] ^= 0x01;
      bus.corrupt_byte = -1;
    }
    std::memcpy(data.data(), bytes.data(), data.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    static_cast<FakeSensirionBus *>(context)->delays.push_back(milliseconds);
  }
};

} // namespace embedded_sensor_codecs_test
