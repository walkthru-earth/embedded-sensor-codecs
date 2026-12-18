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
// argument detects the layout from the frames, see PmsDetector below.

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
// Checks a layout table. Takes the table, so a negative compile test can feed
// it a malformed one.
[[nodiscard]] consteval bool
layouts_consistent(std::span<const PmsLayout> table) {
  std::uint8_t expected_value = 1;
  for (const auto &layout : table) {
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
static_assert(detail::layouts_consistent(kPmsLayouts),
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
// parser has not locked the layout that gives the word its meaning (see
// PmsDetector).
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
  // values.firmware_version and values.error_code when they are known, and
  // 0 otherwise. A Pms5003s or Pms3003 frame has no error byte, and in auto
  // mode a 32-byte frame has none until its layout is locked. So 0 here
  // means "no error" only when variant is set and values.error_code holds a
  // value. Callers read values.error_code, which is empty when unknown.
  std::uint8_t firmware_version = 0;
  std::uint8_t sensor_error = 0;

  // The layout the values were decoded with. Empty while a parser in auto
  // mode has not locked the 32-byte layout. Words 11 to 13 then decode to
  // nothing.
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
// one data byte. Only PMS5003 PTQ3004 V1.0 section 16 (Appendix B) item 3
// documents it, as answer b) for 0xE1 and c) for 0xE4. The table there ties
// the answer to the command, not to its data byte, so a wake (0xE4 with
// data 0x01) may answer too. Item 3 a) says 0xE2 answers with a normal
// frame. The other manuals list only that 0xE2 answer. PMS5003 V2.3, PMS5003T
// PTQ3007 V1.1, PMS5003S V2.2, PMS5003ST V2.6, PMSA003 V2.6, PMS7003 V2.2,
// PMS7003M V2.5 and PMS9103M PTQ3064 V1.2 each give it in Appendix B or II.
// No manual says the sensor sends an answer on its own.
inline constexpr std::uint16_t kAnswerLength = 4;
struct PmsCommandAnswer {
  std::uint8_t command = 0;
  std::uint8_t data = 0;
};

// True when `command` is a well formed host frame (header and sum as the
// encoders above build them) for 0xE1 or 0xE4 with a data byte of 0x00 or
// 0x01, the commands PTQ3004 V1.0 section 16 item 3 says answer with 8 bytes.
[[nodiscard]] constexpr bool
pms_command_expects_answer(const PmsCommandFrame &command) noexcept {
  const auto sum = static_cast<std::uint16_t>(
      command[0] + command[1] + command[2] + command[3] + command[4]);
  return command[0] == 0x42 && command[1] == 0x4D &&
         (command[2] == kCommandChangeMode || command[2] == kCommandSleep) &&
         command[4] <= 0x01 &&
         command[5] == static_cast<std::uint8_t>(sum >> 8) &&
         command[6] == static_cast<std::uint8_t>(sum & 0xFF);
}

// How many bytes, counted from Parser::note_command_sent(), may pass before
// the answer's last byte. Project heuristic, no manual gives an answer
// latency. A frame may already be on the wire when the command goes out, at
// most kMaxFrameBytes. The sensor may send one more whole frame before it
// acts on the command. Then come the 8 answer bytes. Every byte pushed counts,
// noise included.
inline constexpr std::uint16_t kAnswerWindowBytes =
    2 * kMaxFrameBytes + 4 + kAnswerLength;

// Detection of the 32-byte layout. Project heuristic, new here. No manual
// offers a model field or command, and none of the open drivers we read
// (PMserial, PyPMS, ESPHome pmsx003, ESPEasy P053) detects the T or S variant
// from frame content. The rule needs bench validation with a real PMS5003T,
// a PMS5003S and a six-bin unit before anyone relies on it.
//
// The three layouts are Pmsx003 (six bins, version and error in word 13),
// Pms5003t (four bins, temperature in word 11, humidity in word 12, version
// and error in word 13) and Pms5003s (six bins, formaldehyde in word 13).
// Words 1 to 10 mean the same in all three and always decode. Words 11 to 13
// decode only once a layout is locked.
//
// Gates. A frame counts as a distinct update only when all of these hold.
// - At least kWakeSettleS have passed since the caller's wake stamp. The
//   manuals ask for 30 s of fan run before stable data.
// - Not every data word is 0.
// - Words 1 to 13 differ from the last distinct update. Stable mode sends
//   each value set three times (PMS5003T V1.1 section 7).
// A wake stamp other than the last one seen restarts detection, so the rule
// runs again after every wake.
//
// Each distinct update adds at most one contradiction per layout.
// - Pmsx003 and Pms5003s. Word 11 (>5 um) above word 10 (>2.5 um), or word
//   12 (>10 um) above word 11. Every manual defines the bins as particles
//   "beyond" a size, so they never grow with the size. No manual states this
//   as a guarantee.
// - Pmsx003 and Pms5003t. The high byte of word 13 differs from the last
//   distinct update. Both layouts put the firmware version there, and a
//   version should not change while the sensor runs. That is an inference,
//   no manual says it.
// - Pms5003t. Word 11 read signed outside -100 to 990, or word 12 above
//   1000, which is 100.0 %. PMS5003T V1.1 section 4 gives a 0 to 99 C
//   measuring range and a -10 to 60 C operating range. The upper bound is
//   the measuring range, because a sensor in a sunlit enclosure can read
//   above 60 C. The lower bound is the operating range.
// - Pms5003s. Word 13 above 2000, the 0 to 2 mg/m3 maximum range in ug/m3
//   (PMS5003S V2.2 technical index).
// - Pms5003t, the step rule. Word 11 moved by more than kStepMaxDeciC
//   (2.0 C) or word 12 by more than kStepMaxDeciPercent (5.0 %) since the
//   last distinct update, when that update came at most kStepWindowMs
//   before. Project heuristic. The PMS5003T reads a temperature and
//   humidity chip inside the sensor, and the sensor sends a new value set
//   every 200 to 800 ms in fast mode and about every 2.3 s in stable mode
//   (kFastIntervalMaxMs, kStableUpdateMs). A chip cannot move 2 C or 5 %
//   between two such updates. The >5 and >10 um counts that a six-bin
//   sensor sends in words 11 and 12 jump by tens between updates in dust.
//   This rule, not the reference, is what keeps a six-bin sensor in dust
//   from locking Pms5003t. How well it does depends on how much the sensor
//   averages its counts inside, and no manual says. A six-bin sensor whose
//   averaged >5 and >10 um counts move less than the limits in steady dust
//   is not caught. Until a bench run with a real six-bin unit in dust
//   confirms the rule, auto mode should not write deployed columns, and a
//   board that knows the model pins it. The window keeps a caller that polls in passive
//   mode only now and then from reading a real change over minutes as a
//   step. Such a caller loses this protection, so it should pin the
//   variant. The step memory is part of the evidence, so every wake and
//   note_wake() drop it.
// - With a reference. A caller may pass a trusted temperature and humidity
//   from another sensor on the same Thing. The rule is sign aware, and all
//   three margins are a project heuristic.
//   - Agreement. Word 11 / 10 within kReferenceToleranceC of the reference
//     temperature and word 12 / 10 within kReferenceTolerancePercent of the
//     reference humidity, on the same update. That counts against Pmsx003
//     and Pms5003s. The tolerances start from the PMS5003T consistency of
//     1.5 C and 3 % (V1.1 section 4) and add room for self-heating and for
//     where the reference sits.
//   - Cold. Word 11 / 10 more than kReferenceColdMarginC below the reference
//     temperature. That counts against Pms5003t. A six-bin sensor in clean
//     air decodes its small >5 um count as 0 to 2 C, so this tells it from a
//     PMS5003T.
//   - A dry reference weakens the humidity half of agreement. At 10 to 20 %
//     the 15 % tolerance passes any word 12 up to about 300, so a >10 um
//     count agrees on humidity almost always, and only the >5 um count has
//     to land near 10 x the reference temperature. The step rule above is
//     the guard against that in dust.
//   - Once the frame alone rules Pms5003t out with kRuleOutContradictions,
//     agreement no longer counts against Pmsx003 and Pms5003s, and their
//     counts fall back to the frame-only ones. A six-bin sensor whose
//     counts happen to agree with the reference then still locks Pmsx003
//     instead of ending in Fault. reference_agreements keeps counting.
//   - A Pms5003t lock that needs reference agreement to rule out Pmsx003 or
//     Pms5003s, because the bin, version and formaldehyde rules alone did
//     not reach kRuleOutContradictions, also needs at least
//     kReferenceAgreementsToLock agreeing updates since the wake. A six-bin
//     sensor whose >5 and >10 um counts track the reference for a few
//     updates by chance must not lock Pms5003t. Project heuristic.
//   - Anything else adds nothing. The fan and laser warm a PMS5003T's own
//     sensor, and an enclosure or sun warms it more, so it reads warmer than
//     the air around it. Warmer air holds the same water at a lower relative
//     humidity, so its humidity reads lower. A warm reading or a humidity
//     disagreement is what a real PMS5003T sends and is never counted
//     against it. A reference next to a heat source, warmer than the PMS by
//     more than kReferenceColdMarginC, breaks the cold rule.
//
// Decision.
// - Lock a layout when it has 0 contradictions, both others have at least
//   kRuleOutContradictions, and at least kLockMinimumUpdates distinct updates
//   were seen.
// - Fault when all three have at least kRuleOutContradictions.
// - Otherwise Unknown, and words 11 to 13 stay empty.
// - After a lock, kRuleOutContradictions contradictions of the locked layout
//   drop all evidence and return to Unknown.
//
// What the rule cannot guarantee.
// - It never names the model within Pmsx003. PMS1003, PMS5003, PMS7003,
//   PMS7003M, PMSA003 and PMS9103M send the same frame.
// - Without a reference, or with one that sits less than
//   kReferenceColdMarginC above the decoded reading, a six-bin sensor in
//   clean air is never locked.
//   Its small >5 and >10 um counts read as a plausible 0 to 2 C and 0 to 2 %,
//   so nothing contradicts Pms5003t.
// - A PMS5003T in hot, dry and dusty air, where the >2.5 um count is at least
//   10 x the temperature and the humidity in % is at most the temperature in
//   C, contradicts neither six-bin layout. Without a reference the lock waits.
// - When Pms5003s stays a candidate. Three things rule it out, word 13 above
//   2000, the >5 um or >10 um count above the next smaller bin on words 10
//   to 12, and a reference that agrees with words 11 and 12 read as
//   temperature and humidity. A version byte of 0x08 or more (0x98 gives
//   38912) puts word 13 above 2000. Pms5003s stays in contention only when
//   all three leave it there, meaning word 13 at or below 2000 (a version
//   byte of 0x00 to 0x06, 0x07 with an error byte up to 0xD0, or the 0 an
//   old V2.3 unit may send in its reserved word), cumulative bins, and no
//   agreeing reference. Then neither Pmsx003 nor Pms5003t locks. Pin the
//   variant when that is the case and the board knows it.
// - A real PMS5003S locks only after its formaldehyde crosses a multiple of
//   256 ug/m3 three times, the only documented way to contradict Pmsx003.
// - A lock is the layout the heuristic favours, not proof. A clone, a faulty
//   sensor, or a six-bin sensor whose >5 and >10 um counts stay within the
//   step limits and track the reference for kReferenceAgreementsToLock
//   updates can be locked wrongly. A dry reference makes the last more
//   likely. Pin the variant whenever the board knows the model.
// - One temperature or humidity jump past the step limits before a lock,
//   from a gust, a door or a breath, blocks a Pms5003t lock until the next
//   wake, because a lock needs zero contradictions. After a lock, three
//   jumps return the detector to Unknown.
// - Three such jumps rule Pms5003t out from the frame alone, and agreement
//   then stops counting against the six-bin layouts. A real PMS5003T in hot
//   dust breaks no bin rule, so it can then lock Pmsx003, and its
//   temperature and humidity are written as the >5 and >10 um counts. A
//   review simulation put this near 0.8 % with humidity swinging 2 % per
//   update. Pinning is the fix.
// - A layout with 1 or 2 contradictions blocks its own lock until the next
//   wake or reset(), even if the contradictions came from a corrupted frame
//   that passed the 16-bit sum.
inline constexpr std::uint8_t kRuleOutContradictions = 3;
inline constexpr std::uint32_t kLockMinimumUpdates = 20;
inline constexpr std::int16_t kTemperatureMinDeciC = -100;
inline constexpr std::int16_t kTemperatureMaxDeciC = 990;
inline constexpr std::uint16_t kHumidityMaxDeciPercent = 1000;
inline constexpr std::uint16_t kFormaldehydeMaxUgM3 = 2000;
inline constexpr float kReferenceToleranceC = 5.0f;
inline constexpr float kReferenceTolerancePercent = 15.0f;
inline constexpr float kReferenceColdMarginC = 10.0f;
static_assert(kReferenceColdMarginC > kReferenceToleranceC,
              "pms_reference_margins_overlap");
inline constexpr std::uint32_t kReferenceAgreementsToLock = 10;
inline constexpr int kStepMaxDeciC = 20;       // 2.0 C
inline constexpr int kStepMaxDeciPercent = 50; // 5.0 %
inline constexpr std::uint32_t kStepWindowMs = 5000;
static_assert(kStepWindowMs >= 2 * kStableUpdateMs,
              "pms_step_window_shorter_than_two_updates");
static_assert(kReferenceAgreementsToLock >= kRuleOutContradictions &&
                  kReferenceAgreementsToLock <= kLockMinimumUpdates,
              "pms_reference_agreements_out_of_range");

enum class PmsDetection : std::uint8_t {
  Pinned = 1,  // built with a variant, no detection runs
  Unknown = 2, // no frame yet, or the 32-byte layout is not locked
  Locked = 3,  // one layout, from the length word or the rule above
  Fault = 4,   // every 32-byte layout is contradicted
};

// A trusted reading from another sensor on the same Thing, taken close to
// the frame. The caller decides what is trusted and fresh.
struct PmsReference {
  float temperature_c = 0.0f;
  float relative_humidity_percent = 0.0f;
};

// The state and the counts behind it, for a board to store with its rows.
struct PmsEvidence {
  PmsDetection state = PmsDetection::Unknown;
  std::uint32_t distinct_updates = 0; // since the last wake or reset
  // Contradictions per layout, saturated at 255.
  std::uint8_t against_pmsx003 = 0;
  std::uint8_t against_pms5003t = 0;
  std::uint8_t against_pms5003s = 0;
  // Contradictions of the locked layout since the lock.
  std::uint8_t against_lock = 0;
  // Distinct updates that were compared with a reference, and those of them
  // that agreed with words 11 and 12 read as temperature and humidity.
  std::uint32_t reference_updates = 0;
  std::uint32_t reference_agreements = 0;
};

// The detector on its own, constexpr, so its rule can be tested at compile
// time. Parser in auto mode runs one.
class PmsDetector {
public:
  static constexpr std::array<PmsVariant, 3> kLayouts{
      PmsVariant::Pmsx003, PmsVariant::Pms5003t, PmsVariant::Pms5003s};

  // Data words 1 to 13 of a checksum-valid 32-byte frame, the caller's
  // monotonic clock and the wake stamp of the sensor, both in microseconds.
  constexpr void observe(std::span<const std::uint16_t, 13> words,
                         std::int64_t now_us, std::int64_t wake_us,
                         std::optional<PmsReference> reference) noexcept {
    if (!wake_us_ || *wake_us_ != wake_us)
      start_wake(wake_us);
    if (now_us < wake_us ||
        static_cast<std::uint64_t>(now_us) - static_cast<std::uint64_t>(wake_us) <
            std::uint64_t{kWakeSettleS} * 1000000U)
      return;
    bool all_zero = true;
    for (const auto word : words)
      all_zero = all_zero && word == 0;
    if (all_zero)
      return;
    if (distinct_ != 0) {
      bool same = true;
      for (std::size_t index = 0; index < words.size(); ++index)
        same = same && words[index] == last_[index];
      if (same)
        return;
    }
    const bool version_changed =
        distinct_ != 0 && (words[12] >> 8) != (last_[12] >> 8);
    // The step from the last distinct update, judged only when that update
    // is recent enough for the limits to hold.
    bool stepped = false;
    if (distinct_ != 0 && now_us >= last_update_us_ &&
        static_cast<std::uint64_t>(now_us) -
                static_cast<std::uint64_t>(last_update_us_) <=
            std::uint64_t{kStepWindowMs} * 1000U) {
      const int temperature_step =
          static_cast<int>(static_cast<std::int16_t>(words[10])) -
          static_cast<int>(static_cast<std::int16_t>(last_[10]));
      const int humidity_step =
          static_cast<int>(words[11]) - static_cast<int>(last_[11]);
      stepped = temperature_step > kStepMaxDeciC ||
                -temperature_step > kStepMaxDeciC ||
                humidity_step > kStepMaxDeciPercent ||
                -humidity_step > kStepMaxDeciPercent;
    }
    for (std::size_t index = 0; index < words.size(); ++index)
      last_[index] = words[index];
    last_update_us_ = now_us;
    if (distinct_ != 0xFFFFFFFFU)
      ++distinct_;

    // Contradictions from the frame alone, then from the reference.
    std::array<bool, 3> contradicted{};
    const std::uint16_t gt2p5 = words[9];
    const std::uint16_t word11 = words[10];
    const std::uint16_t word12 = words[11];
    const std::uint16_t word13 = words[12];
    if (word11 > gt2p5 || word12 > word11)
      contradicted[0] = contradicted[2] = true;
    if (version_changed)
      contradicted[0] = contradicted[1] = true;
    const auto temperature = static_cast<std::int16_t>(word11);
    if (temperature < kTemperatureMinDeciC ||
        temperature > kTemperatureMaxDeciC || word12 > kHumidityMaxDeciPercent)
      contradicted[1] = true;
    if (word13 > kFormaldehydeMaxUgM3)
      contradicted[2] = true;
    if (stepped)
      contradicted[1] = true;
    for (std::size_t index = 0; index < contradicted.size(); ++index)
      if (contradicted[index] && from_frame_[index] != 0xFF)
        ++from_frame_[index];
    if (reference && finite(reference->temperature_c) &&
        finite(reference->relative_humidity_percent)) {
      if (reference_updates_ != 0xFFFFFFFFU)
        ++reference_updates_;
      const float t_c = static_cast<float>(temperature) / 10.0f;
      const float rh_percent = static_cast<float>(word12) / 10.0f;
      if (distance(t_c, reference->temperature_c) <= kReferenceToleranceC &&
          distance(rh_percent, reference->relative_humidity_percent) <=
              kReferenceTolerancePercent) {
        if (agreements_ != 0xFFFFFFFFU)
          ++agreements_;
        // Once the frame alone rules Pms5003t out, agreement is chance and
        // says nothing against the six-bin layouts.
        if (from_frame_[1] < kRuleOutContradictions)
          contradicted[0] = contradicted[2] = true;
      } else if (t_c < reference->temperature_c - kReferenceColdMarginC)
        contradicted[1] = true;
    }
    for (std::size_t index = 0; index < contradicted.size(); ++index)
      if (contradicted[index] && against_[index] != 0xFF)
        ++against_[index];
    // With Pms5003t ruled out by the frame, the six-bin layouts are judged
    // by the frame alone, so earlier agreement does not push them to Fault.
    if (from_frame_[1] >= kRuleOutContradictions) {
      against_[0] = from_frame_[0];
      against_[2] = from_frame_[2];
    }

    if (locked_) {
      if (contradicted[*locked_] && ++against_lock_ >= kRuleOutContradictions)
        start_wake(*wake_us_);
      return;
    }
    if (distinct_ < kLockMinimumUpdates)
      return;
    for (std::size_t index = 0; index < against_.size(); ++index) {
      bool others_out = true;
      for (std::size_t other = 0; other < against_.size(); ++other)
        if (other != index)
          others_out = others_out && against_[other] >= kRuleOutContradictions;
      if (against_[index] == 0 && others_out && !needs_agreements(index))
        locked_ = index;
    }
  }

  // The locked layout, or empty while Unknown or Fault.
  [[nodiscard]] constexpr std::optional<PmsVariant> variant() const noexcept {
    if (!locked_)
      return std::nullopt;
    return kLayouts[*locked_];
  }

  [[nodiscard]] constexpr PmsEvidence evidence() const noexcept {
    bool fault = !locked_;
    for (const auto count : against_)
      fault = fault && count >= kRuleOutContradictions;
    return {.state = locked_ ? PmsDetection::Locked
                     : fault ? PmsDetection::Fault
                             : PmsDetection::Unknown,
            .distinct_updates = distinct_,
            .against_pmsx003 = against_[0],
            .against_pms5003t = against_[1],
            .against_pms5003s = against_[2],
            .against_lock = against_lock_,
            .reference_updates = reference_updates_,
            .reference_agreements = agreements_};
  }

  // Drops all evidence and the wake stamp.
  constexpr void reset() noexcept { *this = PmsDetector{}; }

  // Drops all evidence and opens a wake at wake_us. Frames are then judged
  // against this stamp, and observe() with the same stamp does not restart.
  constexpr void start_wake(std::int64_t wake_us) noexcept {
    reset();
    wake_us_ = wake_us;
  }

private:
  // True when locking the layout at `index` needs reference agreement to
  // rule another layout out, and too few updates agreed. Agreement counts
  // against Pmsx003 and Pms5003s only, so only they are checked. The cold
  // rule against Pms5003t is not covered. With today's rules the Pms5003s
  // check never decides. A Pms5003t lock needs no version change, so every
  // frame-only contradiction of Pmsx003 is a bin one, which also counts
  // against Pms5003s. It stays so that a new frame rule against Pmsx003
  // alone cannot open the floor.
  [[nodiscard]] constexpr bool
  needs_agreements(std::size_t index) const noexcept {
    if (agreements_ >= kReferenceAgreementsToLock)
      return false;
    for (const std::size_t other : {std::size_t{0}, std::size_t{2}})
      if (other != index && from_frame_[other] < kRuleOutContradictions)
        return true;
    return false;
  }

  [[nodiscard]] static constexpr bool finite(float value) noexcept {
    return value == value && value > -1.0e30f && value < 1.0e30f;
  }
  [[nodiscard]] static constexpr float distance(float a, float b) noexcept {
    return a > b ? a - b : b - a;
  }

  std::optional<std::int64_t> wake_us_;
  std::array<std::uint16_t, 13> last_{};
  std::int64_t last_update_us_ = 0;
  std::uint32_t distinct_ = 0;
  std::uint32_t reference_updates_ = 0;
  std::uint32_t agreements_ = 0;
  std::array<std::uint8_t, 3> against_{};
  std::array<std::uint8_t, 3> from_frame_{}; // against_ without the reference
  std::optional<std::size_t> locked_;
  std::uint8_t against_lock_ = 0;
};

enum class [[nodiscard]] PmsError : std::uint8_t {
  NoFrame = 1,      // no checksum-valid frame since construction or reset
  Undetermined = 2, // the 32-byte layout is not locked
  Fault = 3,        // every 32-byte layout is contradicted
};

struct PmsIdentity {
  PmsVariant variant = PmsVariant::Pmsx003;
  bool pinned = false; // the caller named the variant, nothing was detected
  std::optional<std::uint8_t> firmware_version; // from the latest frame
};

// What auto mode needs besides the bytes. The caller's monotonic clock, the
// sensor's last wake (boot, a wake command or the rewake after a silence in
// pms_status.h), and an optional trusted reference.
struct PmsContext {
  std::int64_t now_us = 0;
  std::int64_t wake_us = 0;
  std::optional<PmsReference> reference;
};

// Streaming parser. It takes split and concatenated frames, skips noise
// before a header, and resynchronizes on the next header after a bad length
// or checksum. No heap.
class Parser {
public:
  // Auto mode. Accepts every frame size. The 24 and 40-byte layouts lock from
  // the length word. The 32-byte layout locks through PmsDetector, fed only
  // by push(byte, context), because the rule needs the time since the wake.
  constexpr Parser() noexcept = default;
  // Pinned mode, the override. Accepts only the variant's frame size,
  // decodes its layout and runs no detection. Frames of another size count
  // as length failures. A value that names no variant, such as 0 or a number
  // read back from storage, is not a pin. The parser then runs in auto mode,
  // and evidence().state is never Pinned, which is how a caller sees that
  // the pin was not taken.
  explicit constexpr Parser(PmsVariant variant) noexcept
      : pinned_(pms_layout(variant) ? std::optional<PmsVariant>{variant}
                                    : std::nullopt) {}
  explicit constexpr Parser(Model model) noexcept
      : pinned_(model == Model::Pms5003t ? PmsVariant::Pms5003t
                                         : PmsVariant::Pmsx003) {}

  // Feeds one byte. Returns the frame on the byte that completes a frame with
  // a good length and checksum, and nothing on every other byte. A command
  // answer accepted inside the answer window (see note_command_sent()) is
  // counted and kept in last_answer(), never returned here. When a resync
  // completes a data frame and a whole accepted answer follows it in the
  // buffer, that answer is recorded before the frame is returned. In auto
  // mode this overload never feeds the detector, so a 32-byte frame decodes
  // words 1 to 10 only, unless an earlier push(byte, context) locked it.
  [[nodiscard]] std::optional<Frame> push(std::uint8_t byte) noexcept;
  // The same, and in auto mode each 32-byte frame goes to the detector before
  // it is decoded.
  [[nodiscard]] std::optional<Frame> push(std::uint8_t byte,
                                          const PmsContext &context) noexcept;

  // Tells the parser the host just wrote `command` to the sensor. When
  // pms_command_expects_answer(command) holds, it opens the answer window.
  // Inside it the parser accepts one 8-byte answer whose command byte is the
  // command's, and the window closes on that answer. It also closes when
  // kAnswerWindowBytes bytes have been pushed since this call, and an answer
  // must have its last byte among them. A data frame does not close it,
  // because a frame may be on the wire when the command goes out. Any other
  // command leaves the window as it is. A second call restarts the window for
  // the new command. Call it right after the write, once every byte received
  // before the write has been pushed. Pinned and auto parsers follow the
  // same rule. Keeps the counters, the evidence and any partial frame.
  //
  // Outside the window a length word of 4 is a length failure, as in release
  // 1.0.0. A sensor answers only a command the host sent, so a `42 4D 00 04`
  // seen without one is noise. Accepting it anyway would let seven noise
  // bytes such as `42 4D 00 04 50 5F 01` use the first byte of the next real
  // frame as their checksum and swallow that frame. A parser that never had
  // a command noted returns the same frames and counters as release 1.0.0.
  //
  // A risk stays inside the window. Seven noise bytes that carry the noted
  // command byte and whose sum ends in 0x42, `42 4D 00 04 E4 CB 02` after
  // 0xE4 or `42 4D 00 04 E1 CE 02` after 0xE1, right before a real frame and
  // within kAnswerWindowBytes of this call, still make a good-sum answer out
  // of the frame's first byte. That frame is then dropped, and only
  // command_answers() moves. The window keeps this to the bytes after a
  // command, it does not remove it. The answer's data byte is not checked,
  // because the manual names it ("work", "sleep") without giving its value.
  //
  // last_answer() keeps the command and data bytes as the sensor sent them.
  void note_command_sent(const PmsCommandFrame &command) noexcept;
  // True while the answer window is open.
  [[nodiscard]] constexpr bool answer_expected() const noexcept {
    return answer_bytes_left_ != 0;
  }

  // Frames dropped for a bad checksum and for a length word the parser does
  // not accept. A length word of 4 counts here outside the answer window,
  // and inside it when the candidate's command byte is not the command noted.
  // A candidate with length 4 accepted inside the window and a bad sum counts
  // as a checksum failure and leaves the window open.
  [[nodiscard]] constexpr std::uint32_t checksum_failures() const noexcept {
    return checksum_failures_;
  }
  [[nodiscard]] constexpr std::uint32_t length_failures() const noexcept {
    return length_failures_;
  }
  // Answers with a good sum accepted inside the answer window. At most one
  // per note_command_sent(). Stays 0 for a parser that never had a command
  // noted.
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
  // Opens a wake before the next frame is decoded. It drops the lock and the
  // evidence, so the next frame decodes words 11 to 13 to nothing instead of
  // with a lock from before the wake. Pass the same stamp as
  // PmsContext::wake_us afterwards. The detector also restarts on any new
  // wake stamp in PmsContext, but only when that frame is observed, after
  // which it is decoded. Firmware that knows a wake happened (boot, a wake
  // command, or a silence seen before the next byte is pushed) calls this
  // before push. Keeps the counters and any partial frame.
  void note_wake(std::int64_t wake_us) noexcept;

private:
  [[nodiscard]] std::uint16_t word_at(std::size_t offset) const noexcept;
  [[nodiscard]] bool length_accepted(std::uint16_t length) const noexcept;
  [[nodiscard]] bool answer_accepted() const noexcept;
  void take_answer() noexcept;
  [[nodiscard]] std::optional<Frame> feed(std::uint8_t byte,
                                          const PmsContext *context) noexcept;
  [[nodiscard]] std::optional<Frame>
  try_complete(const PmsContext *context) noexcept;
  void consume(std::size_t bytes) noexcept;
  void shift_to_next_header() noexcept;
  [[nodiscard]] Frame decode(std::uint16_t length) const noexcept;
  [[nodiscard]] bool checksum_ok(std::size_t total) const noexcept;
  void drain_answers() noexcept;

  std::optional<PmsVariant> pinned_;
  std::array<std::uint8_t, kMaxFrameBytes> buffer_{};
  std::size_t used_ = 0;
  std::uint32_t checksum_failures_ = 0;
  std::uint32_t length_failures_ = 0;
  std::uint32_t command_answers_ = 0;
  std::optional<PmsCommandAnswer> last_answer_;
  // The answer window. Bytes still allowed, 0 when closed, and the command
  // byte the answer must carry.
  std::uint16_t answer_bytes_left_ = 0;
  std::uint8_t answer_command_ = 0;

  std::uint16_t last_length_ = 0; // 0 before the first frame since reset
  std::optional<std::uint8_t> last_version_;
  PmsDetector detector_;
};

} // namespace embedded_sensor_codecs::plantower
