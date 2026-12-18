#pragma once

// Plantower PMS UART frames, every member whose frame starts 0x42 0x4D.
// Written from the Plantower data manuals listed below, no vendor or library
// code.
//
// A frame is 0x42 0x4D, a 16-bit length word, N data words MSB first and a
// 16-bit sum of every byte before it. The length word counts the data and
// checksum bytes, 2 x N + 2. The family uses three frame sizes.
//
// | Length | Bytes | Members | Layout |
// | --- | --- | --- | --- |
// | 20 | 24 | PMS2003, PMS3003 | PM words, three reserved words |
// | 28 | 32 | PMS1003, PMS5003, PMS7003, PMS7003M, PMSA003, PMS9103M | PM words, six count bins, version and error |
// | 28 | 32 | PMS5003T | PM words, four count bins, temperature, humidity, version and error |
// | 28 | 32 | PMS5003S | PM words, six count bins, formaldehyde |
// | 36 | 40 | PMS5003ST | PM words, six count bins, formaldehyde, temperature, humidity, reserved, version and error |
//
// Sources, each read from the PDF.
// - PMS5003 series data manual V2.3 (2016-06), Appendix I and II.
// - PMS5003 datasheet PTQ3004-2015 V1.0 (2019-07-31), sections 5 and 8,
//   Appendix A (section 15) and Appendix B (section 16).
// - PMS5003T specification PTQ3007-2015 V1.1 (2019-11-06), section 4
//   (technical index), section 7 (output), Appendix A and B (sections 13, 14).
// - PMS5003S data manual V2.2 (2016-04-07), technical index, note 9,
//   Appendix A and B.
// - PMS5003ST series data manual V2.6 (2017-02-01), technical index,
//   Appendix I and II.
// - PMSA003 series data manual V2.6 (2018-02-26), PMS7003 data manual V2.2
//   (2016-04-07), PMS7003M data manual V2.5 (2016-07-02) and PMS9103M
//   specification PTQ3064-2020 V1.2 (2020-12-03), each Appendix A and B.
// - PMSX0XX series data manual V1.2, undated, by the distributor Shanghai
//   One-xin, not on Plantower letterhead. It is the only source for the
//   24-byte PMS2003 and PMS3003 frame.
// No manual documents a model or capability field or command. PMS9003M has
// no manual we could read, so it is not listed above.
//
// The length word separates the frame sizes without doubt. Within the 32-byte
// size three layouts share every byte position and differ only in what data
// words 11 to 13 mean. Data words 1 to 10 mean the same in all three. A
// Parser built with a variant decodes that layout. A Parser built with no
// argument detects the layout from the frames, see PmsDetection below.

#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <initializer_list>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs::plantower {

// One value per frame layout. The values never change once released. They
// start at 1, because the OpenSensor firmware writes 0 for unknown.
//
// Pmsx003 is the six-bin 32-byte layout. PMS1003, PMS5003, PMS7003,
// PMS7003M, PMSA003 and PMS9103M all send it, and nothing on the wire tells
// them apart, so no decoder can name the model within it.
// Pms3003 is the 24-byte layout of PMS2003 and PMS3003.
enum class PmsVariant : std::uint8_t {
  Pmsx003 = 1,
  Pms5003t = 2,
  Pms5003s = 3,
  Pms5003st = 4,
  Pms3003 = 5,
};

[[nodiscard]] constexpr std::string_view
pms_variant_name(PmsVariant variant) noexcept {
  switch (variant) {
  case PmsVariant::Pmsx003:
    return "PMSx003";
  case PmsVariant::Pms5003t:
    return "PMS5003T";
  case PmsVariant::Pms5003s:
    return "PMS5003S";
  case PmsVariant::Pms5003st:
    return "PMS5003ST";
  case PmsVariant::Pms3003:
    return "PMS3003";
  }
  return "unknown";
}

// The model names of release 1.0. They pin a layout, Pmsa003 the six-bin
// layout and Pms5003t the PMS5003T layout.
enum class Model : std::uint8_t { Pmsa003, Pms5003t };

// Data words are numbered from 1 as in the manuals. kNoWord marks a quantity
// the layout does not carry.
inline constexpr std::uint8_t kNoWord = 0;
inline constexpr std::uint8_t kMaxDataWords = 17;
inline constexpr std::size_t kMaxFrameBytes = 4 + 2 * kMaxDataWords + 2;
// The particle count bins in order, >0.3, >0.5, >1.0, >2.5, >5.0 and >10 um.
// Every layout that has count bins starts them at data word 7.
inline constexpr std::uint8_t kFirstCountWord = 7;
inline constexpr std::uint8_t kCountBins = 6;

// Where each quantity sits in one layout.
struct PmsLayout {
  PmsVariant variant;
  std::uint16_t length;          // the length word, 2 x data_words + 2
  std::uint8_t data_words;       // data words 1 to 6 are always the PM words
  std::uint8_t count_bins;       // from data word 7, the first N bins above
  std::uint8_t formaldehyde_word; // value / 1000 mg/m3
  std::uint8_t temperature_word;  // value / 10 C
  std::uint8_t humidity_word;     // value / 10 %
  std::uint8_t version_error_word; // high byte version, low byte error code
};

// One row per variant, in PmsVariant order. Sources per row, the data
// manuals above.
// - Pmsx003. PMS5003 PTQ3004 V1.0 Appendix A. V2.3 calls word 13
//   reserved, the later manuals call it version and error code.
// - Pms5003t. PMS5003T V1.1 Appendix A.
// - Pms5003s. PMS5003S V2.2 Appendix A. Word 13 is formaldehyde and the
//   frame has no version or error byte.
// - Pms5003st. PMS5003ST V2.6 Appendix I. Word 16 is reserved.
// - Pms3003. PMSX0XX V1.2. Words 7 to 9 are reserved.
inline constexpr std::array<PmsLayout, 5> kPmsLayouts{{
    {.variant = PmsVariant::Pmsx003, .length = 28, .data_words = 13,
     .count_bins = 6, .formaldehyde_word = kNoWord,
     .temperature_word = kNoWord, .humidity_word = kNoWord,
     .version_error_word = 13},
    {.variant = PmsVariant::Pms5003t, .length = 28, .data_words = 13,
     .count_bins = 4, .formaldehyde_word = kNoWord, .temperature_word = 11,
     .humidity_word = 12, .version_error_word = 13},
    {.variant = PmsVariant::Pms5003s, .length = 28, .data_words = 13,
     .count_bins = 6, .formaldehyde_word = 13, .temperature_word = kNoWord,
     .humidity_word = kNoWord, .version_error_word = kNoWord},
    {.variant = PmsVariant::Pms5003st, .length = 36, .data_words = 17,
     .count_bins = 6, .formaldehyde_word = 13, .temperature_word = 14,
     .humidity_word = 15, .version_error_word = 17},
    {.variant = PmsVariant::Pms3003, .length = 20, .data_words = 9,
     .count_bins = 0, .formaldehyde_word = kNoWord,
     .temperature_word = kNoWord, .humidity_word = kNoWord,
     .version_error_word = kNoWord},
}};

[[nodiscard]] constexpr std::optional<PmsLayout>
pms_layout(PmsVariant variant) noexcept {
  for (const auto &layout : kPmsLayouts)
    if (layout.variant == variant)
      return layout;
  return std::nullopt;
}

namespace detail {
[[nodiscard]] consteval bool layouts_consistent() {
  std::uint8_t expected_value = 1;
  for (const auto &layout : kPmsLayouts) {
    // Table order is enum order, so the enum value indexes the table.
    if (static_cast<std::uint8_t>(layout.variant) != expected_value++)
      return false;
    if (layout.length != 2 * layout.data_words + 2 ||
        layout.data_words > kMaxDataWords || layout.data_words < 6)
      return false;
    if (layout.count_bins > kCountBins ||
        (layout.count_bins != 0 &&
         kFirstCountWord + layout.count_bins - 1 > layout.data_words))
      return false;
    // No word may carry two quantities.
    std::array<std::uint8_t, kMaxDataWords + 1> uses{};
    for (std::uint8_t word = 1; word <= 6; ++word)
      ++uses[word];
    for (std::uint8_t bin = 0; bin < layout.count_bins; ++bin)
      ++uses[kFirstCountWord + bin];
    for (const auto word :
         {layout.formaldehyde_word, layout.temperature_word,
          layout.humidity_word, layout.version_error_word}) {
      if (word > layout.data_words)
        return false;
      if (word != kNoWord)
        ++uses[word];
    }
    for (const auto count : uses)
      if (count > 1)
        return false;
  }
  return true;
}
} // namespace detail
static_assert(detail::layouts_consistent(),
              "pms_layout_table_inconsistent");

// Which quantities a variant fills, so a board can tag its columns.
struct PmsCapabilities {
  bool pm_cf1 = false;         // PM1.0, PM2.5, PM10 at CF=1
  bool pm_atmospheric = false; // PM1.0, PM2.5, PM10 atmospheric
  std::uint8_t count_bins = 0; // the first N of >0.3 to >10 um
  bool formaldehyde = false;
  bool temperature = false;
  bool relative_humidity = false;
  bool version_error = false;
};

[[nodiscard]] constexpr PmsCapabilities
pms_capabilities(PmsVariant variant) noexcept {
  const auto layout = pms_layout(variant);
  if (!layout)
    return {};
  return {.pm_cf1 = true,
          .pm_atmospheric = true,
          .count_bins = layout->count_bins,
          .formaldehyde = layout->formaldehyde_word != kNoWord,
          .temperature = layout->temperature_word != kNoWord,
          .relative_humidity = layout->humidity_word != kNoWord,
          .version_error = layout->version_error_word != kNoWord};
}

// UART and timing, from the manuals above.
// 9600 bit/s, 8 data bits, no parity, 1 stop bit. Every manual, Appendix A
// or I.
inline constexpr std::uint32_t kBaudRate = 9600;
// Stable data needs at least 30 s after a wake from sleep, because of the
// fan. PMS5003 PTQ3004 V1.0 section 8 note 4, PMS5003T V1.1 section 6
// note 4, PMS5003S V2.2 note 4 and PMS5003ST V2.6 note 4 give the same 30 s.
inline constexpr std::uint32_t kWakeSettleS = 30;
// Active mode sends a frame every 200 to 800 ms in fast mode. In stable mode
// the real update comes every 2.3 s. PMS5003 PTQ3004 V1.0 section 5 and
// PMS5003ST V2.6 output result. PMS5003T V1.1 section 7 says about 2 s and
// that stable mode sends each set of values three times.
inline constexpr std::uint32_t kFastIntervalMinMs = 200;
inline constexpr std::uint32_t kFastIntervalMaxMs = 800;
inline constexpr std::uint32_t kStableUpdateMs = 2300;
// The formaldehyde probe needs at least 48 h of continuous power to
// polarize fully. PMS5003S V2.2 note 9.
inline constexpr std::uint32_t kFormaldehydePolarizeH = 48;

// Release 1.0 names for the 32-byte frame.
inline constexpr std::size_t kFrameBytes = 32;
inline constexpr std::uint16_t kPayloadLength = 28;

// Decoded values. Empty means the layout does not carry the quantity, or the
// parser has not yet settled what the word means (see PmsDetection).
// Counts are particles above the size in 0.1 L of air, one deciliter.
struct PmsValues {
  std::optional<std::uint16_t> pm1_cf1_ug_m3;
  std::optional<std::uint16_t> pm25_cf1_ug_m3;
  std::optional<std::uint16_t> pm10_cf1_ug_m3;
  std::optional<std::uint16_t> pm1_ug_m3;  // atmospheric
  std::optional<std::uint16_t> pm25_ug_m3; // atmospheric
  std::optional<std::uint16_t> pm10_ug_m3; // atmospheric
  std::optional<std::uint16_t> gt0p3um_per_dl;
  std::optional<std::uint16_t> gt0p5um_per_dl;
  std::optional<std::uint16_t> gt1um_per_dl;
  std::optional<std::uint16_t> gt2p5um_per_dl;
  std::optional<std::uint16_t> gt5um_per_dl;
  std::optional<std::uint16_t> gt10um_per_dl;
  // The manual gives value / 1000 mg/m3, which is the value in ug/m3.
  std::optional<std::uint16_t> formaldehyde_ug_m3;
  // value / 10. The PMS5003ST manual says the word is signed. The PMS5003T
  // manual does not say, and the parser reads it signed there too.
  std::optional<float> temperature_c;
  std::optional<float> relative_humidity_percent; // value / 10
  std::optional<std::uint8_t> firmware_version;
  std::optional<std::uint8_t> error_code; // the manuals give no meanings
};

struct Frame {
  // Release 1.0 fields. They cannot say unknown, so a quantity the parser
  // cannot decode reads 0 here. New callers read `values` instead.
  std::uint16_t cf1_pm1 = 0;
  std::uint16_t cf1_pm25 = 0;
  std::uint16_t cf1_pm10 = 0;
  std::uint16_t atmospheric_pm1 = 0;
  std::uint16_t atmospheric_pm25 = 0;
  std::uint16_t atmospheric_pm10 = 0;
  // >0.3, >0.5, >1.0, >2.5, >5.0 and >10 um per 0.1 L. Only the first
  // particle_count_fields are filled.
  std::array<std::uint16_t, 6> particle_counts{};
  std::uint8_t particle_count_fields = 0;
  std::int16_t temperature_deci_c = 0;
  std::uint16_t humidity_deci_percent = 0;
  bool has_temperature_humidity = false;
  std::uint8_t firmware_version = 0;
  std::uint8_t sensor_error = 0;

  // The layout the values were decoded with. Empty while a parser in auto
  // mode has not settled the 32-byte layout.
  std::optional<PmsVariant> variant;
  PmsValues values;
  // Provenance. The length word and data words 1 to data_words, as sent.
  std::uint16_t length = 0;
  std::uint8_t data_words = 0;
  std::array<std::uint16_t, kMaxDataWords> words{};
};

// Host commands, passive mode. 0x42 0x4D CMD DATAH DATAL and a 16-bit sum
// of those five bytes. PMS5003 V2.3 Appendix II, the same table in every
// manual above. DATAH is "don't care" in the manuals, the encoders send 0.
using PmsCommandFrame = std::array<std::uint8_t, 7>;
inline constexpr std::uint8_t kCommandReadPassive = 0xE2;
inline constexpr std::uint8_t kCommandChangeMode = 0xE1;
inline constexpr std::uint8_t kCommandSleep = 0xE4;

enum class PmsMode : std::uint8_t { Passive = 0x00, Active = 0x01 };

[[nodiscard]] constexpr PmsCommandFrame
encode_pms_command(std::uint8_t command, std::uint8_t data_low) noexcept {
  const auto sum =
      static_cast<std::uint16_t>(0x42 + 0x4D + command + 0x00 + data_low);
  return {0x42,
          0x4D,
          command,
          0x00,
          data_low,
          static_cast<std::uint8_t>(sum >> 8),
          static_cast<std::uint8_t>(sum & 0xFF)};
}
// One frame in passive mode. The answer is a normal frame of the sensor's
// size.
[[nodiscard]] constexpr PmsCommandFrame encode_read_passive() noexcept {
  return encode_pms_command(kCommandReadPassive, 0x00);
}
[[nodiscard]] constexpr PmsCommandFrame encode_set_mode(PmsMode mode) noexcept {
  return encode_pms_command(kCommandChangeMode, static_cast<std::uint8_t>(mode));
}
[[nodiscard]] constexpr PmsCommandFrame encode_sleep() noexcept {
  return encode_pms_command(kCommandSleep, 0x00);
}
[[nodiscard]] constexpr PmsCommandFrame encode_wake() noexcept {
  return encode_pms_command(kCommandSleep, 0x01);
}

// The 8-byte answer to 0xE1 and 0xE4, length word 4, the command byte and
// one data byte. Only PMS5003 PTQ3004 V1.0 Appendix B documents it. The
// other manuals do not mention an answer.
inline constexpr std::uint16_t kAnswerLength = 4;
struct PmsCommandAnswer {
  std::uint8_t command = 0;
  std::uint8_t data = 0;
};

// Auto detection of the 32-byte layout. Project heuristic, not from a
// manual. No manual offers a model field or command.
//
// The parser keeps three candidates, Pmsx003, Pms5003t and Pms5003s. Each
// frame that differs from the last counted one in data words 1 to 13 is a
// distinct frame. Stable mode repeats each value set three times, so a
// repeat is not new evidence. Each distinct frame is tested against these
// constraints, and a frame that breaks one counts against the candidate.
// - Pmsx003 and Pms5003s. The count bins are cumulative ("beyond 0.3 um",
//   "beyond 0.5 um" and so on in every manual), so word 11 (>5 um) is at most
//   word 10 (>2.5 um) and word 12 (>10 um) at most word 11.
// - Pms5003t. Temperature, word 11 read signed, lies within -10 C, the
//   lowest operating temperature, and 99 C, the top of the measuring range
//   (PMS5003T V1.1 section 4). Humidity, word 12, is at most 100.0 %.
// - Pms5003s. Formaldehyde, word 13, is at most 2000 ug/m3, the 0 to
//   2 mg/m3 maximum range (PMS5003S V2.2 technical index).
// A candidate with kRuleOutFrames such frames is ruled out. Before
// kDetectionMinimumFrames distinct frames, or once every candidate is ruled
// out, only words 1 to 10 decode. Otherwise a word decodes when every
// remaining candidate gives it the same meaning. The variant is detected
// when exactly one candidate remains.
//
// What the rule cannot guarantee.
// - It never names the model within Pmsx003.
// - It never detects a PMS5003S. Its words 1 to 12 mean the same as on a
//   six-bin sensor, and no documented constraint on the version and error
//   word can fail, so Pmsx003 is never ruled out while Pms5003s stands. Once
//   Pms5003t is ruled out, all six count bins decode and word 13 stays
//   empty. Pin Pms5003s to read formaldehyde.
// - It rests on the bins being cumulative, which follows from the manuals'
//   wording but which no manual states as a guarantee, and on the ranges in
//   the manuals. A clone or a faulty sensor that breaks them can be ruled
//   out wrongly. It then reaches Conflict, or in the worst case a wrong
//   variant.
// - A six-bin sensor in clean air sends small counts in words 11 and 12,
//   which read as a plausible 0 to 2 C and 0 to 2 % for Pms5003t. Nothing
//   rules Pms5003t out then, so words 11 and 12 stay empty until the air
//   carries more than 99 >5 um particles per 0.1 L (word 11 above 990) or
//   more than 1000 >10 um particles, or forever. Pin the variant when the
//   board knows it.
// - A PMS5003T in hot, dry and dusty air, where word 10 is at least 10 x
//   the temperature and the humidity in % is at most the temperature in C,
//   breaks no six-bin constraint. Detection waits until conditions change.
// - A six-bin sensor whose word 13 is below 2001 (the V2.3 manual calls
//   that word reserved, so an old unit may send 0) cannot be told from a
//   PMS5003S. Word 13 then stays empty.
// - The parser does not know time. Frames sent during the warm-up after a
//   wake count like any other. The constraints hold for any frame a sensor
//   of that layout can send, so this costs nothing unless a sensor breaks
//   them while warming. Call reset_detection() after a swap or a rewake
//   if a different sensor may be attached.
inline constexpr std::uint8_t kRuleOutFrames = 3;
inline constexpr std::uint32_t kDetectionMinimumFrames = 10;
inline constexpr std::int16_t kTemperatureMinDeciC = -100;
inline constexpr std::int16_t kTemperatureMaxDeciC = 990;
inline constexpr std::uint16_t kHumidityMaxDeciPercent = 1000;
inline constexpr std::uint16_t kFormaldehydeMaxUgM3 = 2000;

enum class PmsDetection : std::uint8_t {
  Pinned = 1,   // built with a variant, no detection runs
  Unknown = 2,  // no frame yet, or the 32-byte layout is not settled
  Detected = 3, // one variant, from the length word or the rule above
  Conflict = 4, // every 32-byte candidate is ruled out
};

struct PmsEvidence {
  PmsDetection state = PmsDetection::Unknown;
  std::uint32_t distinct_frames = 0; // 32-byte frames since the last reset
  // Frames that broke a constraint of each candidate, saturated at 255.
  std::uint8_t against_pmsx003 = 0;
  std::uint8_t against_pms5003t = 0;
  std::uint8_t against_pms5003s = 0;
};

enum class [[nodiscard]] PmsError : std::uint8_t {
  NoFrame = 1,      // no checksum-valid frame since construction or reset
  Undetermined = 2, // the 32-byte layout is not settled yet
  Conflict = 3,     // every 32-byte candidate is ruled out
};

struct PmsIdentity {
  PmsVariant variant = PmsVariant::Pmsx003;
  bool pinned = false; // the caller named the variant, nothing was detected
  std::optional<std::uint8_t> firmware_version; // from the latest frame
};

// Streaming parser. It takes split and concatenated frames, skips noise
// before a header, and resynchronizes on the next header after a bad length
// or checksum. No heap.
class Parser {
public:
  // Auto mode. Accepts every frame size and detects the layout.
  constexpr Parser() noexcept = default;
  // Pinned mode. Accepts only the variant's frame size and decodes its
  // layout. Frames of another size count as length failures.
  explicit constexpr Parser(PmsVariant variant) noexcept : pinned_(variant) {}
  explicit constexpr Parser(Model model) noexcept
      : pinned_(model == Model::Pms5003t ? PmsVariant::Pms5003t
                                         : PmsVariant::Pmsx003) {}

  // Feeds one byte. Returns the frame on the byte that completes a frame with
  // a good length and checksum, and nothing on every other byte. A command
  // answer is counted and kept in last_answer(), never returned here.
  [[nodiscard]] std::optional<Frame> push(std::uint8_t byte) noexcept;

  // Frames dropped for a bad checksum and for a length word the parser does
  // not accept.
  [[nodiscard]] constexpr std::uint32_t checksum_failures() const noexcept {
    return checksum_failures_;
  }
  [[nodiscard]] constexpr std::uint32_t length_failures() const noexcept {
    return length_failures_;
  }
  [[nodiscard]] constexpr std::uint32_t command_answers() const noexcept {
    return command_answers_;
  }
  [[nodiscard]] constexpr std::optional<PmsCommandAnswer>
  last_answer() const noexcept {
    return last_answer_;
  }

  [[nodiscard]] PmsEvidence evidence() const noexcept;
  // The variant behind the latest frame. Reads no bus, it uses only frames
  // already pushed. Within Pmsx003 the model cannot be identified.
  [[nodiscard]] std::expected<PmsIdentity, PmsError> identify() const noexcept;
  // Forgets the detection evidence, for a sensor that may have been swapped.
  // Keeps the counters and any partial frame.
  void reset_detection() noexcept;

private:
  [[nodiscard]] std::uint16_t word_at(std::size_t offset) const noexcept;
  [[nodiscard]] bool length_accepted(std::uint16_t length) const noexcept;
  [[nodiscard]] std::optional<Frame> try_complete() noexcept;
  void consume(std::size_t bytes) noexcept;
  void resynchronize() noexcept;
  void shift_to_next_header() noexcept;
  void observe_32_byte(std::span<const std::uint16_t, 13> words) noexcept;
  [[nodiscard]] std::uint8_t candidates() const noexcept;
  [[nodiscard]] Frame decode(std::uint16_t length) const noexcept;

  std::optional<PmsVariant> pinned_;
  std::array<std::uint8_t, kMaxFrameBytes> buffer_{};
  std::size_t used_ = 0;
  std::uint32_t checksum_failures_ = 0;
  std::uint32_t length_failures_ = 0;
  std::uint32_t command_answers_ = 0;
  std::optional<PmsCommandAnswer> last_answer_;

  // Detection state, auto mode only.
  std::uint16_t last_length_ = 0; // 0 before the first frame since reset
  std::optional<std::uint8_t> last_version_;
  std::uint32_t distinct_frames_ = 0;
  std::array<std::uint8_t, 3> against_{}; // Pmsx003, Pms5003t, Pms5003s
  std::array<std::uint16_t, 13> last_words_{};
};

} // namespace embedded_sensor_codecs::plantower
