// The Plantower command answer window. A parser accepts the 8-byte answer to
// 0xE1 and 0xE4 only after note_command_sent(), and a parser that never had
// a command noted returns the same frames and counters as release 1.0.0.

#include "embedded_sensor_codecs/pms_frame.h"

#include "check.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <numeric>
#include <optional>
#include <random>
#include <utility>
#include <vector>

namespace {
namespace plantower = embedded_sensor_codecs::plantower;
using plantower::PmsVariant;

// Any frame of the family from its data words, with the length word and sum
// the manuals give.
std::vector<std::uint8_t> build(std::initializer_list<std::uint16_t> words) {
  std::vector<std::uint8_t> bytes{0x42, 0x4d};
  const auto length = static_cast<std::uint16_t>(2 * words.size() + 2);
  bytes.push_back(static_cast<std::uint8_t>(length >> 8));
  bytes.push_back(static_cast<std::uint8_t>(length));
  for (const auto word : words) {
    bytes.push_back(static_cast<std::uint8_t>(word >> 8));
    bytes.push_back(static_cast<std::uint8_t>(word));
  }
  std::uint16_t sum = 0;
  for (const auto byte : bytes)
    sum = static_cast<std::uint16_t>(sum + byte);
  bytes.push_back(static_cast<std::uint8_t>(sum >> 8));
  bytes.push_back(static_cast<std::uint8_t>(sum));
  return bytes;
}

// The v1.0.0 test frame. Words 1 to 10 are 1 to 10, then word 11, word 12
// and version 7.
std::vector<std::uint8_t> frame(std::uint16_t word11, std::uint16_t word12) {
  return build({1, 2, 3, 4, 5, 6, 7, 8, 9, 10, word11, word12, 0x0700});
}

// An answer as PTQ3004 V1.0 section 16 item 3 shows it.
std::vector<std::uint8_t> answer(std::uint8_t command, std::uint8_t data) {
  return build({static_cast<std::uint16_t>((command << 8) | data)});
}

void push_all(plantower::Parser &parser, const std::vector<std::uint8_t> &bytes,
              std::vector<plantower::Frame> &frames) {
  for (const auto byte : bytes)
    if (const auto result = parser.push(byte))
      frames.push_back(*result);
}

// The parser of release 1.0.0 (commit a850abb5), src/pms_frame.cpp and the
// Parser class of pms_frame.h, kept here unchanged in behavior as the
// reference. Only the names differ.
class ReleaseOneParser {
public:
  explicit ReleaseOneParser(plantower::Model model) : model_(model) {}

  std::optional<plantower::Frame> push(std::uint8_t byte) {
    if (used_ == 0 && byte != 0x42)
      return std::nullopt;
    buffer_[used_++] = byte;
    if (used_ == 2 && buffer_[1] != 0x4d) {
      resynchronize();
      return std::nullopt;
    }
    if (used_ == 4 && word_at(2) != plantower::kPayloadLength) {
      ++length_failures_;
      resynchronize();
      return std::nullopt;
    }
    if (used_ < buffer_.size())
      return std::nullopt;
    const auto sum =
        std::accumulate(buffer_.begin(), buffer_.end() - 2, std::uint16_t{0},
                        [](std::uint16_t accumulated, std::uint8_t value) {
                          return static_cast<std::uint16_t>(accumulated + value);
                        });
    if (sum != word_at(30)) {
      ++checksum_failures_;
      resynchronize();
      return std::nullopt;
    }
    plantower::Frame frame{};
    frame.cf1_pm1 = word_at(4);
    frame.cf1_pm25 = word_at(6);
    frame.cf1_pm10 = word_at(8);
    frame.atmospheric_pm1 = word_at(10);
    frame.atmospheric_pm25 = word_at(12);
    frame.atmospheric_pm10 = word_at(14);
    const bool t = model_ == plantower::Model::Pms5003t;
    frame.particle_count_fields = t ? 4 : 6;
    for (std::size_t index = 0; index < frame.particle_count_fields; ++index)
      frame.particle_counts[index] = word_at(16 + index * 2);
    if (t) {
      frame.temperature_deci_c = static_cast<std::int16_t>(word_at(24));
      frame.humidity_deci_percent = word_at(26);
      frame.has_temperature_humidity = true;
    }
    frame.firmware_version = buffer_[28];
    frame.sensor_error = buffer_[29];
    used_ = 0;
    return frame;
  }

  std::uint32_t checksum_failures() const { return checksum_failures_; }
  std::uint32_t length_failures() const { return length_failures_; }

private:
  std::uint16_t word_at(std::size_t offset) const {
    return static_cast<std::uint16_t>((buffer_[offset] << 8) |
                                      buffer_[offset + 1]);
  }
  void resynchronize() {
    shift_to_next_header();
    while (used_ >= 4 && word_at(2) != plantower::kPayloadLength) {
      ++length_failures_;
      shift_to_next_header();
    }
  }
  void shift_to_next_header() {
    std::size_t next = used_;
    for (std::size_t index = 1; index + 1 < used_; ++index) {
      if (buffer_[index] == 0x42 && buffer_[index + 1] == 0x4d) {
        next = index;
        break;
      }
    }
    if (next == used_ && used_ != 0 && buffer_[used_ - 1] == 0x42) {
      buffer_[0] = 0x42;
      used_ = 1;
      return;
    }
    if (next < used_) {
      std::copy(buffer_.begin() + static_cast<std::ptrdiff_t>(next),
                buffer_.begin() + static_cast<std::ptrdiff_t>(used_),
                buffer_.begin());
      used_ -= next;
      return;
    }
    used_ = 0;
  }

  plantower::Model model_;
  std::array<std::uint8_t, plantower::kFrameBytes> buffer_{};
  std::size_t used_ = 0;
  std::uint32_t checksum_failures_ = 0;
  std::uint32_t length_failures_ = 0;
};

// The release 1.0 fields of two frames.
bool same_release_one_fields(const plantower::Frame &a,
                             const plantower::Frame &b) {
  return a.cf1_pm1 == b.cf1_pm1 && a.cf1_pm25 == b.cf1_pm25 &&
         a.cf1_pm10 == b.cf1_pm10 && a.atmospheric_pm1 == b.atmospheric_pm1 &&
         a.atmospheric_pm25 == b.atmospheric_pm25 &&
         a.atmospheric_pm10 == b.atmospheric_pm10 &&
         a.particle_counts == b.particle_counts &&
         a.particle_count_fields == b.particle_count_fields &&
         a.temperature_deci_c == b.temperature_deci_c &&
         a.humidity_deci_percent == b.humidity_deci_percent &&
         a.has_temperature_humidity == b.has_temperature_humidity &&
         a.firmware_version == b.firmware_version &&
         a.sensor_error == b.sensor_error;
}

// Which commands open the window. PTQ3004 V1.0 section 16 item 3.
static_assert(plantower::pms_command_expects_answer(plantower::encode_sleep()));
static_assert(plantower::pms_command_expects_answer(plantower::encode_wake()));
static_assert(plantower::pms_command_expects_answer(
    plantower::encode_set_mode(plantower::PmsMode::Passive)));
static_assert(plantower::pms_command_expects_answer(
    plantower::encode_set_mode(plantower::PmsMode::Active)));
// 0xE2 answers with a data frame, not with the 8 bytes.
static_assert(
    !plantower::pms_command_expects_answer(plantower::encode_read_passive()));
// Undocumented data bytes and malformed frames open nothing.
static_assert(!plantower::pms_command_expects_answer(
    plantower::encode_pms_command(plantower::kCommandSleep, 0x02)));
static_assert(!plantower::pms_command_expects_answer(
    plantower::encode_pms_command(0xE3, 0x00)));
static_assert(!plantower::pms_command_expects_answer(
    {0x42, 0x4D, 0xE4, 0x00, 0x00, 0x01, 0x74}));
static_assert(!plantower::pms_command_expects_answer(
    {0x42, 0x4C, 0xE4, 0x00, 0x00, 0x01, 0x72}));
static_assert(!plantower::pms_command_expects_answer(
    {0x42, 0x4D, 0xE4, 0x00, 0x00, 0x02, 0x73}));
// One frame on the wire, one more, then the answer.
static_assert(plantower::kAnswerWindowBytes == 88);

// The v1.0.0 resynchronize() case, with the bytes it used. A cut frame, then
// 42 4D 00 04, then a good frame. Without a command noted, length 4 is a
// length failure as in v1.0.0, pinned and auto alike.
void release_one_resynchronize() {
  const auto bytes = frame(251, 634);
  std::vector<std::uint8_t> stream(bytes.begin(), bytes.begin() + 14);
  for (const std::uint8_t byte : {0x42, 0x4d, 0x00, 0x04})
    stream.push_back(byte);
  stream.insert(stream.end(), bytes.begin(), bytes.end());
  for (const auto variant : {std::optional<PmsVariant>{PmsVariant::Pms5003t},
                             std::optional<PmsVariant>{}}) {
    plantower::Parser parser =
        variant ? plantower::Parser{*variant} : plantower::Parser{};
    std::size_t parsed = 0;
    std::optional<plantower::Frame> result;
    for (std::size_t at = 0; at < stream.size(); ++at)
      if (const auto got = parser.push(stream[at])) {
        result = got;
        parsed = at + 1;
      }
    CHECK(parsed == stream.size());
    CHECK(parser.checksum_failures() == 1 && parser.length_failures() == 1);
    CHECK(parser.command_answers() == 0 && !parser.last_answer());
    CHECK(result.has_value() && result->values.pm25_ug_m3 == 5);
  }
}

// Seven noise bytes 42 4D 00 04 50 5F 01 right before a real frame. Read as an
// answer, they take the frame's first 0x42 as the low sum byte and the sum
// is good. With no window open the frame is returned and the length word 4
// is a length failure. The window also refuses them, because 0x50 is not the
// command noted.
void noise_answer_before_frame() {
  const auto real = frame(251, 634);
  std::vector<std::uint8_t> stream{0x42, 0x4d, 0x00, 0x04, 0x50, 0x5f, 0x01};
  // The candidate's sum over its first six bytes is 0x0142, and the frame's
  // 0x42 is its low sum byte.
  std::uint16_t sum = 0;
  for (std::size_t index = 0; index < 6; ++index)
    sum = static_cast<std::uint16_t>(sum + stream[index]);
  CHECK(sum == 0x0142 && stream[6] == 0x01 && real[0] == 0x42);
  stream.insert(stream.end(), real.begin(), real.end());
  for (const bool window : {false, true}) {
    for (const auto variant : {std::optional<PmsVariant>{PmsVariant::Pms5003t},
                               std::optional<PmsVariant>{}}) {
      plantower::Parser parser =
          variant ? plantower::Parser{*variant} : plantower::Parser{};
      if (window)
        parser.note_command_sent(plantower::encode_sleep());
      std::vector<plantower::Frame> frames;
      push_all(parser, stream, frames);
      CHECK(frames.size() == 1 && frames[0].values.pm25_ug_m3 == 5);
      CHECK(parser.length_failures() == 1 && parser.checksum_failures() == 0);
      CHECK(parser.command_answers() == 0);
      CHECK(parser.answer_expected() == window);
    }
    // v1.0.0 gives the same.
    ReleaseOneParser reference{plantower::Model::Pms5003t};
    int frames = 0;
    for (const auto byte : stream)
      frames += reference.push(byte) ? 1 : 0;
    CHECK(frames == 1 && reference.length_failures() == 1 &&
          reference.checksum_failures() == 0);
  }
}

// A real answer inside the window is kept and closes the window. The same
// answer again is a length failure.
void answer_inside_window() {
  for (const auto variant : {std::optional<PmsVariant>{PmsVariant::Pmsx003},
                             std::optional<PmsVariant>{}}) {
    plantower::Parser parser =
        variant ? plantower::Parser{*variant} : plantower::Parser{};
    CHECK(!parser.answer_expected());
    parser.note_command_sent(plantower::encode_sleep());
    CHECK(parser.answer_expected());
    std::vector<plantower::Frame> frames;
    push_all(parser, answer(0xE4, 0x00), frames);
    CHECK(frames.empty());
    CHECK(parser.command_answers() == 1 && !parser.answer_expected());
    CHECK(parser.last_answer().has_value() &&
          parser.last_answer()->command == 0xE4 &&
          parser.last_answer()->data == 0x00);
    CHECK(parser.length_failures() == 0 && parser.checksum_failures() == 0);
    push_all(parser, answer(0xE4, 0x00), frames);
    CHECK(parser.command_answers() == 1 && parser.length_failures() == 1);
    // A frame on the wire before the answer does not close the window.
    parser.note_command_sent(
        plantower::encode_set_mode(plantower::PmsMode::Passive));
    std::vector<std::uint8_t> stream = frame(251, 634);
    const auto reply = answer(0xE1, 0x00);
    stream.insert(stream.end(), reply.begin(), reply.end());
    push_all(parser, stream, frames);
    CHECK(frames.size() == 1);
    CHECK(parser.command_answers() == 2 && !parser.answer_expected());
    CHECK(parser.last_answer()->command == 0xE1 &&
          parser.last_answer()->data == 0x00);
    CHECK(parser.length_failures() == 1 && parser.checksum_failures() == 0);
  }
}

// A bad-sum answer inside the window is a checksum failure and leaves the
// window open, so a good answer after it is still kept.
void bad_sum_answer_inside_window() {
  plantower::Parser parser{};
  parser.note_command_sent(plantower::encode_wake());
  auto bad = answer(0xE4, 0x01);
  bad[7] ^= 1;
  std::vector<plantower::Frame> frames;
  push_all(parser, bad, frames);
  CHECK(parser.checksum_failures() == 1 && parser.length_failures() == 0);
  CHECK(parser.command_answers() == 0 && parser.answer_expected());
  push_all(parser, answer(0xE4, 0x01), frames);
  CHECK(parser.command_answers() == 1 && !parser.answer_expected());
  CHECK(frames.empty());
}

// An answer for a command other than the one noted is refused, even with a
// good sum, and counts as a length failure.
void answer_for_other_command() {
  plantower::Parser parser{PmsVariant::Pmsx003};
  parser.note_command_sent(plantower::encode_sleep());
  std::vector<plantower::Frame> frames;
  push_all(parser, answer(0xE1, 0x01), frames);
  CHECK(parser.command_answers() == 0 && parser.length_failures() == 1);
  CHECK(parser.answer_expected());
  // A command with no 8-byte answer leaves the window as it was.
  parser.note_command_sent(plantower::encode_read_passive());
  push_all(parser, answer(0xE4, 0x00), frames);
  CHECK(parser.command_answers() == 1 && !parser.answer_expected());
  // And opens none on its own.
  parser.note_command_sent(plantower::encode_read_passive());
  CHECK(!parser.answer_expected());
}

// A second note_command_sent() restarts an open window. The byte count starts
// again and the answer must carry the new command byte.
void second_command_restarts_window() {
  for (const auto variant : {std::optional<PmsVariant>{PmsVariant::Pmsx003},
                             std::optional<PmsVariant>{}}) {
    plantower::Parser parser =
        variant ? plantower::Parser{*variant} : plantower::Parser{};
    std::vector<plantower::Frame> frames;
    parser.note_command_sent(plantower::encode_sleep());
    const std::vector<std::uint8_t> noise(80, 0x00);
    push_all(parser, noise, frames);
    CHECK(parser.answer_expected());
    parser.note_command_sent(
        plantower::encode_set_mode(plantower::PmsMode::Passive));
    // The old command's answer is refused, and its 8 bytes count.
    push_all(parser, answer(0xE4, 0x00), frames);
    CHECK(parser.command_answers() == 0 && parser.length_failures() == 1);
    // 8 + 72 + 8 bytes since the second call, so the answer's last byte is
    // byte 88 of the new window. The first window ran out long before.
    push_all(parser, std::vector<std::uint8_t>(72, 0x00), frames);
    CHECK(parser.answer_expected());
    push_all(parser, answer(0xE1, 0x00), frames);
    CHECK(parser.command_answers() == 1 && !parser.answer_expected());
    CHECK(parser.last_answer()->command == 0xE1);
    CHECK(parser.length_failures() == 1 && frames.empty());
  }
}

// The risk that stays inside the window. Seven noise bytes carrying the
// noted command byte, with a sum ending in 0x42, take a real frame's first
// byte as their low sum byte. The answer is counted and the frame is lost.
// pms_frame.h and the README document this.
void noise_answer_inside_window_is_a_known_risk() {
  for (const auto &[command, noise] :
       {std::pair{plantower::encode_sleep(),
                  std::vector<std::uint8_t>{0x42, 0x4d, 0x00, 0x04, 0xe4,
                                            0xcb, 0x02}},
        std::pair{plantower::encode_set_mode(plantower::PmsMode::Passive),
                  std::vector<std::uint8_t>{0x42, 0x4d, 0x00, 0x04, 0xe1,
                                            0xce, 0x02}}}) {
    std::uint16_t sum = 0;
    for (std::size_t index = 0; index < 6; ++index)
      sum = static_cast<std::uint16_t>(sum + noise[index]);
    CHECK(sum == 0x0242);
    std::vector<std::uint8_t> stream = noise;
    const auto real = frame(251, 634);
    stream.insert(stream.end(), real.begin(), real.end());
    plantower::Parser parser{};
    parser.note_command_sent(command);
    std::vector<plantower::Frame> frames;
    push_all(parser, stream, frames);
    CHECK(frames.empty() && parser.command_answers() == 1);
    // Without the window the same bytes give the frame.
    plantower::Parser closed{};
    push_all(closed, stream, frames);
    CHECK(frames.size() == 1 && closed.command_answers() == 0 &&
          closed.length_failures() == 1);
  }
}

// The window counts every byte pushed since note_command_sent(). An answer
// whose last byte is byte kAnswerWindowBytes is kept. One byte later it is a
// length failure. Noise before a header counts too.
void window_closes_by_bytes() {
  for (const auto variant : {std::optional<PmsVariant>{PmsVariant::Pmsx003},
                             std::optional<PmsVariant>{}}) {
    for (const std::size_t extra : {std::size_t{0}, std::size_t{1}}) {
      plantower::Parser parser =
          variant ? plantower::Parser{*variant} : plantower::Parser{};
      parser.note_command_sent(plantower::encode_sleep());
      std::vector<std::uint8_t> stream = frame(1, 2);
      const auto second = frame(3, 4);
      stream.insert(stream.end(), second.begin(), second.end());
      const auto reply = answer(0xE4, 0x00);
      const std::size_t noise =
          plantower::kAnswerWindowBytes - stream.size() - reply.size() + extra;
      stream.insert(stream.end(), noise, std::uint8_t{0x00});
      stream.insert(stream.end(), reply.begin(), reply.end());
      CHECK(stream.size() == plantower::kAnswerWindowBytes + extra);
      std::vector<plantower::Frame> frames;
      push_all(parser, stream, frames);
      CHECK(frames.size() == 2);
      CHECK(parser.command_answers() == (extra == 0 ? 1U : 0U));
      CHECK(parser.length_failures() == (extra == 0 ? 0U : 1U));
      CHECK(!parser.answer_expected());
    }
  }
  // The window closes on its own, with nothing after it.
  plantower::Parser parser{};
  parser.note_command_sent(plantower::encode_sleep());
  for (std::size_t index = 0; index + 1 < plantower::kAnswerWindowBytes; ++index)
    CHECK(!parser.push(0x00).has_value());
  CHECK(parser.answer_expected());
  CHECK(!parser.push(0x00).has_value());
  CHECK(!parser.answer_expected());
}

// A recovered data frame followed by a whole answer. Inside the window the
// answer is kept on the byte that returns the frame. Without a window it
// waits for the next push and is a length failure there.
void answer_after_recovered_frame() {
  const auto inner = build({11, 12, 13, 14, 15, 16, 0, 0, 0});
  const auto reply = answer(0xE1, 0x01);
  std::vector<std::uint8_t> bytes{0x42, 0x4d, 0x00, 0x24};
  bytes.insert(bytes.end(), inner.begin(), inner.end());
  bytes.insert(bytes.end(), reply.begin(), reply.end());
  const auto next = build({7, 8, 9, 7, 8, 9, 60000, 20000, 8000, 40, 9, 2,
                           0x9800});
  bytes.insert(bytes.end(), next.begin(), next.begin() + 4);
  for (const bool window : {true, false}) {
    plantower::Parser parser{};
    if (window)
      parser.note_command_sent(
          plantower::encode_set_mode(plantower::PmsMode::Active));
    std::optional<plantower::Frame> result;
    for (const auto byte : bytes)
      result = parser.push(byte);
    CHECK(result.has_value() && result->variant == PmsVariant::Pms3003);
    CHECK(parser.checksum_failures() == 1);
    CHECK(parser.command_answers() == (window ? 1U : 0U));
    CHECK(parser.length_failures() == 0);
    std::optional<plantower::Frame> rest;
    for (std::size_t index = 4; index < next.size(); ++index)
      if (const auto got = parser.push(next[index]))
        rest = got;
    CHECK(rest.has_value() && rest->values.pm25_ug_m3 == 8);
    CHECK(parser.length_failures() == (window ? 0U : 1U));
  }
}

// Random streams built from frames, cut frames, answers, noise answers, bad
// headers and noise. With no command noted, a parser pinned through Model or
// PmsVariant returns, on the same byte, a frame with the same release 1.0
// fields as v1.0.0, and keeps the same counters after every byte. An auto
// parser fed no 24 or 40-byte frame returns frames on the same bytes with
// the same counters and PM words. No parser counts an answer.
void matches_release_one() {
  std::mt19937 random{20261219U};
  const auto pick = [&random](std::uint32_t bound) {
    return static_cast<std::uint32_t>(random() % bound);
  };
  const auto any_byte = [&pick] {
    // Weighted toward the header and the answer length.
    static constexpr std::array<std::uint8_t, 6> kBiased{0x42, 0x4d, 0x00,
                                                         0x04, 0x1c, 0xe4};
    return pick(2) == 0 ? kBiased[pick(kBiased.size())]
                        : static_cast<std::uint8_t>(pick(256));
  };
  // Totals, so a generator that stops making frames or failures is caught.
  std::uint64_t frames = 0, length_failures = 0, checksum_failures = 0;
  int auto_rounds = 0;
  for (int round = 0; round < 4000; ++round) {
    const bool with_other_sizes = round % 2 == 0;
    std::vector<std::uint8_t> stream;
    const int tokens = 1 + static_cast<int>(pick(40));
    for (int token = 0; token < tokens; ++token) {
      switch (pick(with_other_sizes ? 10 : 8)) {
      case 0: {
        const auto good = build(
            {static_cast<std::uint16_t>(pick(65536)), 2, 3, 4, 5,
             static_cast<std::uint16_t>(pick(65536)), 7, 8, 9, 10,
             static_cast<std::uint16_t>(pick(65536)),
             static_cast<std::uint16_t>(pick(65536)),
             static_cast<std::uint16_t>(pick(65536))});
        stream.insert(stream.end(), good.begin(), good.end());
        break;
      }
      case 1: {
        const auto cut = frame(static_cast<std::uint16_t>(pick(65536)), 5);
        stream.insert(stream.end(), cut.begin(),
                      cut.begin() + 1 + pick(cut.size() - 1));
        break;
      }
      case 2: {
        const auto reply = answer(pick(2) == 0 ? 0xE1 : 0xE4,
                                  static_cast<std::uint8_t>(pick(2)));
        stream.insert(stream.end(), reply.begin(), reply.end());
        break;
      }
      case 3: {
        // Seven bytes whose good sum ends with a 0x42 still to come.
        const auto command = static_cast<std::uint8_t>(pick(256));
        const auto data =
            static_cast<std::uint8_t>(0x42 - 0x42 - 0x4d - 0x04 - command);
        const auto sum =
            static_cast<std::uint16_t>(0x42 + 0x4d + 0x04 + command + data);
        stream.insert(stream.end(),
                      {0x42, 0x4d, 0x00, 0x04, command, data,
                       static_cast<std::uint8_t>(sum >> 8)});
        const auto good = frame(static_cast<std::uint16_t>(pick(65536)), 1);
        stream.insert(stream.end(), good.begin(), good.end());
        break;
      }
      case 4: {
        auto length = static_cast<std::uint16_t>(pick(64));
        if (!with_other_sizes && (length == 20 || length == 36))
          length = 4;
        stream.insert(stream.end(), {0x42, 0x4d,
                                     static_cast<std::uint8_t>(length >> 8),
                                     static_cast<std::uint8_t>(length)});
        break;
      }
      case 5: {
        const auto count = 1 + pick(6);
        for (std::uint32_t index = 0; index < count; ++index)
          stream.push_back(any_byte());
        break;
      }
      case 6: {
        auto bad = frame(static_cast<std::uint16_t>(pick(65536)), 9);
        bad[pick(bad.size())] ^= static_cast<std::uint8_t>(1U << pick(8));
        stream.insert(stream.end(), bad.begin(), bad.end());
        break;
      }
      case 7: {
        auto reply = answer(0xE4, 0x00);
        reply[pick(reply.size())] ^= static_cast<std::uint8_t>(1U << pick(8));
        stream.insert(stream.end(), reply.begin(), reply.end());
        break;
      }
      case 8: {
        const auto small = build({1, 2, 3, 4, 5, 6, 0, 0, 0});
        stream.insert(stream.end(), small.begin(), small.end());
        break;
      }
      default: {
        const auto large =
            build({1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 250, 500, 0, 0x0700});
        stream.insert(stream.end(), large.begin(), large.end());
        break;
      }
      }
    }

    // An auto parser takes 24 and 40-byte frames that v1.0.0 refuses. The
    // parser buffer is always a run of the stream, so a stream with no such
    // header cannot give it one.
    bool other_size_header = with_other_sizes;
    for (std::size_t index = 0; index + 3 < stream.size(); ++index)
      other_size_header = other_size_header ||
                          (stream[index] == 0x42 && stream[index + 1] == 0x4d &&
                           stream[index + 2] == 0x00 &&
                           (stream[index + 3] == 20 || stream[index + 3] == 36));
    for (const auto model : {plantower::Model::Pmsa003, plantower::Model::Pms5003t}) {
      ReleaseOneParser reference{model};
      plantower::Parser by_model{model};
      plantower::Parser by_variant{model == plantower::Model::Pms5003t
                                       ? PmsVariant::Pms5003t
                                       : PmsVariant::Pmsx003};
      plantower::Parser automatic{};
      for (const auto byte : stream) {
        const auto expected = reference.push(byte);
        frames += expected ? 1U : 0U;
        const auto got = by_model.push(byte);
        const auto got_variant = by_variant.push(byte);
        const auto got_auto = automatic.push(byte);
        CHECK(expected.has_value() == got.has_value());
        CHECK(expected.has_value() == got_variant.has_value());
        if (expected && got && got_variant) {
          CHECK(same_release_one_fields(*expected, *got));
          CHECK(same_release_one_fields(*expected, *got_variant));
        }
        CHECK(by_model.checksum_failures() == reference.checksum_failures());
        CHECK(by_model.length_failures() == reference.length_failures());
        CHECK(by_variant.checksum_failures() == reference.checksum_failures());
        CHECK(by_variant.length_failures() == reference.length_failures());
        CHECK(by_model.command_answers() == 0 &&
              by_variant.command_answers() == 0 &&
              automatic.command_answers() == 0);
        if (other_size_header)
          continue;
        CHECK(expected.has_value() == got_auto.has_value());
        if (expected && got_auto)
          CHECK(expected->atmospheric_pm25 == got_auto->atmospheric_pm25 &&
                expected->cf1_pm1 == got_auto->cf1_pm1 &&
                expected->atmospheric_pm10 == got_auto->atmospheric_pm10);
        CHECK(automatic.checksum_failures() == reference.checksum_failures());
        CHECK(automatic.length_failures() == reference.length_failures());
      }
      if (model == plantower::Model::Pmsa003) {
        length_failures += reference.length_failures();
        checksum_failures += reference.checksum_failures();
        auto_rounds += other_size_header ? 0 : 1;
      }
    }
  }
  CHECK(frames > 20000);
  CHECK(length_failures > 20000 && checksum_failures > 8000);
  CHECK(auto_rounds > 1000);
}
} // namespace

int main() {
  release_one_resynchronize();
  noise_answer_before_frame();
  answer_inside_window();
  bad_sum_answer_inside_window();
  answer_for_other_command();
  second_command_restarts_window();
  noise_answer_inside_window_is_a_known_risk();
  window_closes_by_bytes();
  answer_after_recovered_frame();
  matches_release_one();
  return 0;
}
