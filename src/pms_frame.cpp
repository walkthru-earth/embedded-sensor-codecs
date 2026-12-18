#include "embedded_sensor_codecs/pms_frame.h"

#include <algorithm>
#include <numeric>
#include <utility>

namespace embedded_sensor_codecs::plantower {

namespace {

[[nodiscard]] constexpr PmsLayout layout_of(PmsVariant variant) noexcept {
  // Only called with a pinned or locked variant, which always names a row.
  // The constructor drops a pin that names none. The table is in enum order,
  // checked by layouts_consistent().
  return kPmsLayouts[std::to_underlying(variant) - 1];
}

} // namespace

std::uint16_t Parser::word_at(std::size_t offset) const noexcept {
  return static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(buffer_[offset]) << 8) | buffer_[offset + 1]);
}

bool Parser::length_accepted(std::uint16_t length) const noexcept {
  if (length == kAnswerLength)
    return answer_accepted();
  if (pinned_)
    return length == layout_of(*pinned_).length;
  return std::ranges::any_of(kPmsLayouts, [length](const PmsLayout &layout) {
    return layout.length == length;
  });
}

void Parser::shift_to_next_header() noexcept {
  std::size_t next = used_;
  for (std::size_t index = 1; index + 1 < used_; ++index) {
    if (buffer_[index] == 0x42 && buffer_[index + 1] == 0x4d) {
      next = index;
      break;
    }
  }
  if (next == used_ && used_ > 1 && buffer_[used_ - 1] == 0x42) {
    buffer_[0] = 0x42;
    used_ = 1;
    return;
  }
  consume(next);
}

void Parser::consume(std::size_t bytes) noexcept {
  if (bytes >= used_) {
    used_ = 0;
    return;
  }
  // The destination starts before the source, so a forward copy is safe on
  // the overlap.
  std::copy(buffer_.begin() + static_cast<std::ptrdiff_t>(bytes),
            buffer_.begin() + static_cast<std::ptrdiff_t>(used_),
            buffer_.begin());
  used_ -= bytes;
}

// A candidate with length word 4 is an answer only inside the window, and
// only for the command noted. The command byte is checked as soon as it is
// in, so a wrong one is refused like any other length.
bool Parser::answer_accepted() const noexcept {
  if (answer_bytes_left_ == 0)
    return false;
  return used_ < 5 || buffer_[4] == answer_command_;
}

// Records the whole answer at the front of the buffer and closes the window.
void Parser::take_answer() noexcept {
  ++command_answers_;
  last_answer_ = PmsCommandAnswer{.command = buffer_[4], .data = buffer_[5]};
  answer_bytes_left_ = 0;
  consume(4U + kAnswerLength);
}

void Parser::note_command_sent(const PmsCommandFrame &command) noexcept {
  if (!pms_command_expects_answer(command))
    return;
  answer_command_ = command[2];
  answer_bytes_left_ = kAnswerWindowBytes;
}

std::optional<Frame> Parser::push(std::uint8_t byte) noexcept {
  return feed(byte, nullptr);
}

std::optional<Frame> Parser::push(std::uint8_t byte,
                                  const PmsContext &context) noexcept {
  return feed(byte, &context);
}

// The window counts every byte pushed, noise before a header included. The
// byte that ends an answer is still inside, because the count drops after
// the byte is handled.
std::optional<Frame> Parser::feed(std::uint8_t byte,
                                  const PmsContext *context) noexcept {
  std::optional<Frame> frame;
  if (used_ != 0 || byte == 0x42) {
    buffer_[used_++] = byte;
    frame = try_complete(context);
  }
  if (answer_bytes_left_ != 0)
    --answer_bytes_left_;
  return frame;
}

// Works on the front of the buffer until it needs more bytes or completes a
// data frame. Every pass that does not return drops at least one byte, so
// the loop ends. A header moved to the front by a resync may already hold
// its length word or a whole frame, so the checks run again after each move.
// The buffer never holds more than kMaxFrameBytes, because a frame is
// handled as soon as its last byte is in.
std::optional<Frame> Parser::try_complete(const PmsContext *context) noexcept {
  for (;;) {
    if (used_ == 0)
      return std::nullopt;
    if (buffer_[0] != 0x42) {
      shift_to_next_header();
      continue;
    }
    if (used_ < 2)
      return std::nullopt;
    if (buffer_[1] != 0x4d) {
      shift_to_next_header();
      continue;
    }
    if (used_ < 4)
      return std::nullopt;
    const std::uint16_t length = word_at(2);
    if (!length_accepted(length)) {
      ++length_failures_;
      shift_to_next_header();
      continue;
    }
    const std::size_t total = 4U + length;
    if (used_ < total)
      return std::nullopt;
    if (!checksum_ok(total)) {
      ++checksum_failures_;
      shift_to_next_header();
      continue;
    }
    if (length == kAnswerLength) {
      take_answer();
      continue;
    }
    if (!pinned_) {
      // A new frame size means a different sensor.
      if (last_length_ != 0 && last_length_ != length)
        detector_.reset();
      if (length == kPayloadLength && context != nullptr) {
        std::array<std::uint16_t, 13> words{};
        for (std::size_t index = 0; index < words.size(); ++index)
          words[index] = word_at(4 + 2 * index);
        detector_.observe(words, context->now_us, context->wake_us,
                          context->reference);
      }
    }
    last_length_ = length;
    Frame frame = decode(length);
    last_version_ = frame.values.firmware_version;
    consume(total);
    drain_answers();
    return frame;
  }
}

bool Parser::checksum_ok(std::size_t total) const noexcept {
  const auto sum = std::accumulate(
      buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(total - 2),
      std::uint16_t{0}, [](std::uint16_t accumulated, std::uint8_t value) {
        return static_cast<std::uint16_t>(accumulated + value);
      });
  return sum == word_at(total - 2);
}

// After a data frame, records a whole answer that already sits at the front
// of the buffer while the window is open, so it is not held back until the
// next push. The window closes on that answer, so at most one is taken.
// Anything else waits for the next push, which counts it. A data frame left
// behind is never complete, because a rejected candidate holds at most 40
// bytes and the frame just returned took at least 24 of them.
void Parser::drain_answers() noexcept {
  constexpr std::size_t kAnswerBytes = 4U + kAnswerLength;
  if (used_ >= kAnswerBytes && buffer_[0] == 0x42 && buffer_[1] == 0x4d &&
      word_at(2) == kAnswerLength && answer_accepted() &&
      checksum_ok(kAnswerBytes))
    take_answer();
}

Frame Parser::decode(std::uint16_t length) const noexcept {
  // The layout to decode with. Empty for a 32-byte frame in auto mode while
  // the detector has no lock, and then only words 1 to 10 decode.
  std::optional<PmsLayout> layout;
  if (pinned_) {
    layout = layout_of(*pinned_);
  } else if (length != kPayloadLength) {
    for (const auto &candidate : kPmsLayouts)
      if (candidate.length == length)
        layout = candidate;
  } else if (const auto locked = detector_.variant()) {
    layout = layout_of(*locked);
  }

  Frame frame{};
  frame.length = length;
  frame.data_words = static_cast<std::uint8_t>((length - 2) / 2);
  for (std::size_t index = 0; index < frame.data_words; ++index)
    frame.words[index] = word_at(4 + 2 * index);
  if (layout)
    frame.variant = layout->variant;

  // Data word n, 1-based, or nothing for kNoWord.
  const auto word = [&frame](std::uint8_t number) -> std::optional<std::uint16_t> {
    if (number == kNoWord)
      return std::nullopt;
    return frame.words[number - 1U];
  };
  auto &values = frame.values;
  // Data words 1 to 6 are the PM words in every layout.
  values.pm1_cf1_ug_m3 = frame.words[0];
  values.pm25_cf1_ug_m3 = frame.words[1];
  values.pm10_cf1_ug_m3 = frame.words[2];
  values.pm1_ug_m3 = frame.words[3];
  values.pm25_ug_m3 = frame.words[4];
  values.pm10_ug_m3 = frame.words[5];
  std::array<std::optional<std::uint16_t>, kCountBins> counts{};
  // Without a lock the first four bins still decode. Data words 7 to 10 are
  // the >0.3 to >2.5 um counts in all three 32-byte layouts.
  const std::uint8_t bins = layout ? layout->count_bins : 4;
  for (std::uint8_t bin = 0; bin < bins; ++bin)
    counts[bin] = frame.words[kFirstCountWord - 1U + bin];
  values.gt0p3um_per_dl = counts[0];
  values.gt0p5um_per_dl = counts[1];
  values.gt1um_per_dl = counts[2];
  values.gt2p5um_per_dl = counts[3];
  values.gt5um_per_dl = counts[4];
  values.gt10um_per_dl = counts[5];
  values.formaldehyde_ug_m3 = word(layout ? layout->formaldehyde_word : kNoWord);
  const auto temperature = word(layout ? layout->temperature_word : kNoWord);
  const auto humidity = word(layout ? layout->humidity_word : kNoWord);
  const auto version_error = word(layout ? layout->version_error_word : kNoWord);
  if (temperature)
    values.temperature_c =
        static_cast<float>(static_cast<std::int16_t>(*temperature)) / 10.0f;
  if (humidity)
    values.relative_humidity_percent = static_cast<float>(*humidity) / 10.0f;
  if (version_error) {
    values.firmware_version = static_cast<std::uint8_t>(*version_error >> 8);
    values.error_code = static_cast<std::uint8_t>(*version_error & 0xFF);
  }

  // The release 1.0 fields.
  frame.cf1_pm1 = frame.words[0];
  frame.cf1_pm25 = frame.words[1];
  frame.cf1_pm10 = frame.words[2];
  frame.atmospheric_pm1 = frame.words[3];
  frame.atmospheric_pm25 = frame.words[4];
  frame.atmospheric_pm10 = frame.words[5];
  while (frame.particle_count_fields < kCountBins &&
         counts[frame.particle_count_fields]) {
    frame.particle_counts[frame.particle_count_fields] =
        *counts[frame.particle_count_fields];
    ++frame.particle_count_fields;
  }
  if (temperature && humidity) {
    frame.temperature_deci_c = static_cast<std::int16_t>(*temperature);
    frame.humidity_deci_percent = *humidity;
    frame.has_temperature_humidity = true;
  }
  frame.firmware_version = values.firmware_version.value_or(0);
  frame.sensor_error = values.error_code.value_or(0);
  return frame;
}

PmsEvidence Parser::evidence() const noexcept {
  if (pinned_)
    return {.state = PmsDetection::Pinned};
  if (last_length_ == 0)
    return {.state = PmsDetection::Unknown};
  if (last_length_ != kPayloadLength)
    return {.state = PmsDetection::Locked};
  return detector_.evidence();
}

std::expected<PmsIdentity, PmsError> Parser::identify() const noexcept {
  if (last_length_ == 0)
    return std::unexpected(PmsError::NoFrame);
  std::optional<PmsVariant> variant = pinned_;
  if (!variant && last_length_ != kPayloadLength) {
    for (const auto &layout : kPmsLayouts)
      if (layout.length == last_length_)
        variant = layout.variant;
  }
  if (!variant) {
    if (detector_.evidence().state == PmsDetection::Fault)
      return std::unexpected(PmsError::Fault);
    variant = detector_.variant();
  }
  if (!variant)
    return std::unexpected(PmsError::Undetermined);
  return PmsIdentity{.variant = *variant,
                     .pinned = pinned_.has_value(),
                     .firmware_version = last_version_};
}

void Parser::note_wake(std::int64_t wake_us) noexcept {
  detector_.start_wake(wake_us);
}

void Parser::reset_detection() noexcept {
  last_length_ = 0;
  last_version_.reset();
  detector_.reset();
}

} // namespace embedded_sensor_codecs::plantower
