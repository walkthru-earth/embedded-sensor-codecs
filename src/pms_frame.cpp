#include "embedded_sensor_codecs/pms_frame.h"

#include <algorithm>
#include <numeric>
#include <utility>

namespace embedded_sensor_codecs::plantower {

namespace {

// The 32-byte candidates in the order of Parser::against_.
constexpr std::array<PmsVariant, 3> k32ByteCandidates{
    PmsVariant::Pmsx003, PmsVariant::Pms5003t, PmsVariant::Pms5003s};
constexpr std::uint8_t kAllCandidates = 0b111;

[[nodiscard]] constexpr PmsLayout layout_of(PmsVariant variant) noexcept {
  // The table is in enum order, checked by layouts_consistent().
  return kPmsLayouts[std::to_underlying(variant) - 1];
}

// The layouts a decode may assume, at most three.
struct LayoutSet {
  std::array<PmsLayout, 3> layouts{};
  std::size_t size = 0;
};

// The data word that every layout in the set uses for one quantity, or
// kNoWord when they disagree or none carries it.
template <typename WordOf>
[[nodiscard]] constexpr std::uint8_t agreed_word(const LayoutSet &set,
                                                 WordOf word_of) noexcept {
  if (set.size == 0)
    return kNoWord;
  const std::uint8_t first = word_of(set.layouts[0]);
  for (std::size_t index = 1; index < set.size; ++index)
    if (word_of(set.layouts[index]) != first)
      return kNoWord;
  return first;
}

[[nodiscard]] constexpr std::uint8_t count_word(const PmsLayout &layout,
                                                std::uint8_t bin) noexcept {
  return bin < layout.count_bins
             ? static_cast<std::uint8_t>(kFirstCountWord + bin)
             : kNoWord;
}

void bump(std::uint8_t &count) noexcept {
  if (count != 0xFF)
    ++count;
}

} // namespace

std::uint16_t Parser::word_at(std::size_t offset) const noexcept {
  return static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(buffer_[offset]) << 8) | buffer_[offset + 1]);
}

bool Parser::length_accepted(std::uint16_t length) const noexcept {
  if (length == kAnswerLength)
    return true;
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

std::optional<Frame> Parser::push(std::uint8_t byte) noexcept {
  if (used_ == 0 && byte != 0x42)
    return std::nullopt;
  buffer_[used_++] = byte;
  return try_complete();
}

// Works on the front of the buffer until it needs more bytes or completes a
// data frame. Every pass that does not return drops at least one byte, so
// the loop ends. A header moved to the front by a resync may already hold
// its length word or a whole frame, so the checks run again after each move.
// The buffer never holds more than kMaxFrameBytes, because a frame is
// handled as soon as its last byte is in.
std::optional<Frame> Parser::try_complete() noexcept {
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
    const auto sum = std::accumulate(
        buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(total - 2),
        std::uint16_t{0}, [](std::uint16_t accumulated, std::uint8_t value) {
          return static_cast<std::uint16_t>(accumulated + value);
        });
    if (sum != word_at(total - 2)) {
      ++checksum_failures_;
      shift_to_next_header();
      continue;
    }
    if (length == kAnswerLength) {
      ++command_answers_;
      last_answer_ = PmsCommandAnswer{.command = buffer_[4], .data = buffer_[5]};
      consume(total);
      continue;
    }
    if (!pinned_) {
      // A new frame size means a different sensor.
      if (last_length_ != 0 && last_length_ != length)
        reset_detection();
      if (length == kPayloadLength) {
        std::array<std::uint16_t, 13> words{};
        for (std::size_t index = 0; index < words.size(); ++index)
          words[index] = word_at(4 + 2 * index);
        observe_32_byte(words);
      }
    }
    last_length_ = length;
    Frame frame = decode(length);
    last_version_ = frame.values.firmware_version;
    consume(total);
    return frame;
  }
}

void Parser::observe_32_byte(
    std::span<const std::uint16_t, 13> words) noexcept {
  if (distinct_frames_ != 0 &&
      std::ranges::equal(words, last_words_))
    return;
  std::ranges::copy(words, last_words_.begin());
  if (distinct_frames_ != 0xFFFFFFFFU)
    ++distinct_frames_;
  const std::uint16_t gt2p5 = words[9];
  const std::uint16_t word11 = words[10];
  const std::uint16_t word12 = words[11];
  const std::uint16_t word13 = words[12];
  // Cumulative bins, the >5 um count at most the >2.5 um count and the
  // >10 um count at most the >5 um count. Both six-bin layouts.
  if (word11 > gt2p5 || word12 > word11) {
    bump(against_[0]);
    bump(against_[2]);
  }
  const auto temperature = static_cast<std::int16_t>(word11);
  if (temperature < kTemperatureMinDeciC ||
      temperature > kTemperatureMaxDeciC || word12 > kHumidityMaxDeciPercent)
    bump(against_[1]);
  if (word13 > kFormaldehydeMaxUgM3)
    bump(against_[2]);
}

std::uint8_t Parser::candidates() const noexcept {
  std::uint8_t mask = 0;
  for (std::size_t index = 0; index < against_.size(); ++index)
    if (against_[index] < kRuleOutFrames)
      mask = static_cast<std::uint8_t>(mask | (1U << index));
  return mask;
}

Frame Parser::decode(std::uint16_t length) const noexcept {
  LayoutSet set{};
  if (pinned_) {
    set.layouts[set.size++] = layout_of(*pinned_);
  } else if (length != kPayloadLength) {
    for (const auto &layout : kPmsLayouts)
      if (layout.length == length)
        set.layouts[set.size++] = layout;
  } else {
    const std::uint8_t remaining = candidates();
    const std::uint8_t usable =
        distinct_frames_ < kDetectionMinimumFrames || remaining == 0
            ? kAllCandidates
            : remaining;
    for (std::size_t index = 0; index < k32ByteCandidates.size(); ++index)
      if ((usable & (1U << index)) != 0)
        set.layouts[set.size++] = layout_of(k32ByteCandidates[index]);
  }

  Frame frame{};
  frame.length = length;
  frame.data_words = static_cast<std::uint8_t>((length - 2) / 2);
  for (std::size_t index = 0; index < frame.data_words; ++index)
    frame.words[index] = word_at(4 + 2 * index);
  if (set.size == 1)
    frame.variant = set.layouts[0].variant;

  // Data word n, 1-based, when every layout agrees on it.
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
  for (std::uint8_t bin = 0; bin < kCountBins; ++bin)
    counts[bin] = word(agreed_word(set, [bin](const PmsLayout &layout) {
      return count_word(layout, bin);
    }));
  values.gt0p3um_per_dl = counts[0];
  values.gt0p5um_per_dl = counts[1];
  values.gt1um_per_dl = counts[2];
  values.gt2p5um_per_dl = counts[3];
  values.gt5um_per_dl = counts[4];
  values.gt10um_per_dl = counts[5];
  values.formaldehyde_ug_m3 = word(agreed_word(
      set, [](const PmsLayout &layout) { return layout.formaldehyde_word; }));
  const auto temperature = word(agreed_word(
      set, [](const PmsLayout &layout) { return layout.temperature_word; }));
  const auto humidity = word(agreed_word(
      set, [](const PmsLayout &layout) { return layout.humidity_word; }));
  const auto version_error = word(agreed_word(
      set, [](const PmsLayout &layout) { return layout.version_error_word; }));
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
  PmsEvidence result{.state = PmsDetection::Unknown,
                     .distinct_frames = distinct_frames_,
                     .against_pmsx003 = against_[0],
                     .against_pms5003t = against_[1],
                     .against_pms5003s = against_[2]};
  if (pinned_) {
    result.state = PmsDetection::Pinned;
  } else if (last_length_ != 0 && last_length_ != kPayloadLength) {
    result.state = PmsDetection::Detected;
  } else if (last_length_ == kPayloadLength) {
    const std::uint8_t remaining = candidates();
    if (remaining == 0)
      result.state = PmsDetection::Conflict;
    else if (distinct_frames_ >= kDetectionMinimumFrames &&
             (remaining & (remaining - 1)) == 0)
      result.state = PmsDetection::Detected;
  }
  return result;
}

std::expected<PmsIdentity, PmsError> Parser::identify() const noexcept {
  if (last_length_ == 0)
    return std::unexpected(PmsError::NoFrame);
  if (pinned_)
    return PmsIdentity{.variant = *pinned_,
                       .pinned = true,
                       .firmware_version = last_version_};
  if (last_length_ != kPayloadLength) {
    for (const auto &layout : kPmsLayouts)
      if (layout.length == last_length_)
        return PmsIdentity{.variant = layout.variant,
                           .pinned = false,
                           .firmware_version = last_version_};
  }
  const auto state = evidence().state;
  if (state == PmsDetection::Conflict)
    return std::unexpected(PmsError::Conflict);
  if (state != PmsDetection::Detected)
    return std::unexpected(PmsError::Undetermined);
  const std::uint8_t remaining = candidates();
  for (std::size_t index = 0; index < k32ByteCandidates.size(); ++index)
    if (remaining == (1U << index))
      return PmsIdentity{.variant = k32ByteCandidates[index],
                         .pinned = false,
                         .firmware_version = last_version_};
  return std::unexpected(PmsError::Undetermined);
}

void Parser::reset_detection() noexcept {
  last_length_ = 0;
  last_version_.reset();
  distinct_frames_ = 0;
  against_ = {};
  last_words_ = {};
}

} // namespace embedded_sensor_codecs::plantower
