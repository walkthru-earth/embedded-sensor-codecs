// Plantower frame parser on byte streams. Ported from the firmware
// pms-frame-test, with the push(byte) API of this library.

#include "embedded_sensor_codecs/pms_frame.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <utility>
#include <vector>

namespace {
namespace plantower = embedded_sensor_codecs::plantower;

std::array<std::uint8_t, 32> frame(std::uint16_t word11, std::uint16_t word12,
                                   std::uint8_t error = 0) {
  std::array<std::uint8_t, 32> bytes{};
  bytes[0] = 0x42;
  bytes[1] = 0x4d;
  bytes[3] = 28;
  for (int i = 0; i < 10; ++i)
    bytes[4 + 2 * i + 1] = static_cast<std::uint8_t>(i + 1);
  bytes[24] = static_cast<std::uint8_t>(word11 >> 8);
  bytes[25] = static_cast<std::uint8_t>(word11);
  bytes[26] = static_cast<std::uint8_t>(word12 >> 8);
  bytes[27] = static_cast<std::uint8_t>(word12);
  bytes[28] = 7;
  bytes[29] = error;
  std::uint16_t sum = 0;
  for (int i = 0; i < 30; ++i)
    sum = static_cast<std::uint16_t>(sum + bytes[i]);
  bytes[30] = static_cast<std::uint8_t>(sum >> 8);
  bytes[31] = static_cast<std::uint8_t>(sum);
  return bytes;
}

// The firmware tests fed push(byte, frame), which kept the last frame. This
// keeps that shape so the checks below read the same.
bool push(plantower::Parser &parser, std::uint8_t byte,
          plantower::Frame &result) {
  if (const auto parsed = parser.push(byte)) {
    result = *parsed;
    return true;
  }
  return false;
}

void models() {
  const auto bytes = frame(251, 634);
  plantower::Parser temp_parser{plantower::Model::Pms5003t};
  plantower::Frame result{};
  for (std::size_t i = 0; i < 31; ++i)
    CHECK(!push(temp_parser, bytes[i], result));
  CHECK(push(temp_parser, bytes[31], result));
  CHECK(result.particle_count_fields == 4);
  CHECK(result.particle_counts[3] == 10);
  CHECK(result.particle_counts[4] == 0 && result.particle_counts[5] == 0);
  CHECK(result.has_temperature_humidity);
  CHECK(result.temperature_deci_c == 251);
  CHECK(result.humidity_deci_percent == 634);
  CHECK(result.atmospheric_pm25 == 5);
  CHECK(result.cf1_pm1 == 1 && result.cf1_pm25 == 2 && result.cf1_pm10 == 3);
  CHECK(result.atmospheric_pm1 == 4 && result.atmospheric_pm10 == 6);
  CHECK(result.firmware_version == 7 && result.sensor_error == 0);
  plantower::Parser particle_parser{plantower::Model::Pmsa003};
  for (std::uint8_t byte : bytes)
    static_cast<void>(push(particle_parser, byte, result));
  CHECK(result.particle_count_fields == 6);
  CHECK(result.particle_counts[4] == 251);
  CHECK(result.particle_counts[5] == 634);
  CHECK(!result.has_temperature_humidity);
  auto bad = bytes;
  bad[12] ^= 1;
  for (std::uint8_t byte : bad)
    CHECK(!push(temp_parser, byte, result));
  CHECK(temp_parser.checksum_failures() == 1);
  for (std::uint8_t byte : bytes)
    static_cast<void>(push(temp_parser, byte, result));
  CHECK(result.has_temperature_humidity && result.temperature_deci_c == 251);

  // A negative PMS5003T temperature is two's complement, -1.5 C is -15.
  const auto cold = frame(static_cast<std::uint16_t>(-15), 500);
  plantower::Parser cold_parser{plantower::Model::Pms5003t};
  for (std::uint8_t byte : cold)
    static_cast<void>(push(cold_parser, byte, result));
  CHECK(result.temperature_deci_c == -15);

  // The sensor error byte is passed through.
  const auto failing = frame(0, 0, 0x5a);
  plantower::Parser error_parser{plantower::Model::Pmsa003};
  for (std::uint8_t byte : failing)
    static_cast<void>(push(error_parser, byte, result));
  CHECK(result.sensor_error == 0x5a);
}

// A cut frame, then a header with a bad length, then a good frame. The
// checksum failure moves the bad header to the front with its length word
// already there. It counts as a length failure, not a second checksum
// failure, and the good frame still parses on its last byte.
void resynchronize() {
  const auto bytes = frame(251, 634);
  plantower::Frame result{};
  plantower::Parser resync{plantower::Model::Pms5003t};
  std::vector<std::uint8_t> stream(bytes.begin(), bytes.begin() + 14);
  for (std::uint8_t byte : {0x42, 0x4d, 0x00, 0x04})
    stream.push_back(byte);
  stream.insert(stream.end(), bytes.begin(), bytes.end());
  std::size_t parsed = 0, at = 0;
  for (std::uint8_t byte : stream) {
    ++at;
    if (push(resync, byte, result))
      parsed = at;
  }
  CHECK(parsed == stream.size());
  CHECK(resync.checksum_failures() == 1 && resync.length_failures() == 1);
  CHECK(result.temperature_deci_c == 251 && result.atmospheric_pm25 == 5);

  // Noise before a header, a lone 0x42 at the end of a bad header, two frames
  // back to back.
  plantower::Parser noisy{plantower::Model::Pms5003t};
  std::vector<std::uint8_t> noise{0x00, 0x4d, 0x42, 0x00, 0x42};
  noise.insert(noise.end(), bytes.begin(), bytes.end());
  noise.insert(noise.end(), bytes.begin(), bytes.end());
  int frames = 0;
  for (std::uint8_t byte : noise)
    frames += push(noisy, byte, result) ? 1 : 0;
  CHECK(frames == 2);
  CHECK(noisy.checksum_failures() == 0 && noisy.length_failures() == 0);
}

// The fourth byte check in push(). A fresh header with a wrong length is
// refused there as a length failure, not later as a checksum failure.
void bad_length_on_fresh_header() {
  const auto bytes = frame(251, 634);
  plantower::Frame result{};
  plantower::Parser parser{plantower::Model::Pms5003t};
  std::vector<std::uint8_t> stream{0x42, 0x4d, 0x00, 0x04};
  stream.insert(stream.end(), bytes.begin(), bytes.end());
  int frames = 0;
  for (std::uint8_t byte : stream)
    frames += push(parser, byte, result) ? 1 : 0;
  CHECK(frames == 1);
  CHECK(parser.length_failures() == 1);
  CHECK(parser.checksum_failures() == 0);
  CHECK(result.temperature_deci_c == 251);
}

// The resync loop from firmware #178. After a cut frame, two bad headers in a
// row are each refused for their length, so the loop must keep moving past
// every wrong length word, not stop after one.
void two_bad_headers_after_cut_frame() {
  const auto bytes = frame(251, 634);
  plantower::Frame result{};
  plantower::Parser parser{plantower::Model::Pms5003t};
  std::vector<std::uint8_t> stream(bytes.begin(), bytes.begin() + 14);
  for (std::uint8_t byte : {0x42, 0x4d, 0x00, 0x04, 0x42, 0x4d, 0x00, 0x05})
    stream.push_back(byte);
  stream.insert(stream.end(), bytes.begin(), bytes.end());
  int frames = 0;
  for (std::uint8_t byte : stream)
    frames += push(parser, byte, result) ? 1 : 0;
  CHECK(frames == 1);
  CHECK(parser.length_failures() == 2);
  CHECK(parser.checksum_failures() == 1);
  CHECK(result.temperature_deci_c == 251);
}
// Any frame of the family from its data words. The length word and checksum
// follow the manuals, 2 x N + 2 and the sum of every byte before it.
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

// A 32-byte frame. PM words 1 to 6 carry `pm`, so frames with a different
// `pm` are distinct. Words 7 to 9 are large cumulative counts.
std::vector<std::uint8_t> frame32(std::uint16_t pm, std::uint16_t gt2p5,
                                  std::uint16_t word11, std::uint16_t word12,
                                  std::uint16_t word13) {
  return build({pm, static_cast<std::uint16_t>(pm + 1),
                static_cast<std::uint16_t>(pm + 2), pm,
                static_cast<std::uint16_t>(pm + 1),
                static_cast<std::uint16_t>(pm + 2), 60000, 20000, 8000, gt2p5,
                word11, word12, word13});
}

// Feeds a whole frame and returns what its last byte gave. No earlier byte
// may complete a frame.
std::optional<plantower::Frame> feed(plantower::Parser &parser,
                                     const std::vector<std::uint8_t> &bytes) {
  for (std::size_t i = 0; i + 1 < bytes.size(); ++i)
    CHECK(!parser.push(bytes[i]).has_value());
  return parser.push(bytes.back());
}

using plantower::PmsDetection;
using plantower::PmsError;
using plantower::PmsVariant;

// The enum values are a contract with the firmware, 0 is never a variant.
static_assert(std::to_underlying(PmsVariant::Pmsx003) == 1);
static_assert(std::to_underlying(PmsVariant::Pms5003t) == 2);
static_assert(std::to_underlying(PmsVariant::Pms5003s) == 3);
static_assert(std::to_underlying(PmsVariant::Pms5003st) == 4);
static_assert(std::to_underlying(PmsVariant::Pms3003) == 5);
static_assert(plantower::pms_variant_name(PmsVariant::Pms5003st) ==
              "PMS5003ST");
static_assert(plantower::pms_variant_name(PmsVariant::Pmsx003) == "PMSx003");
// Frame sizes from the length word, 4 + length.
static_assert(plantower::pms_layout(PmsVariant::Pms3003)->length == 20);
static_assert(plantower::pms_layout(PmsVariant::Pmsx003)->length == 28);
static_assert(plantower::pms_layout(PmsVariant::Pms5003t)->length == 28);
static_assert(plantower::pms_layout(PmsVariant::Pms5003s)->length == 28);
static_assert(plantower::pms_layout(PmsVariant::Pms5003st)->length == 36);
static_assert(plantower::kMaxFrameBytes == 40);
// Capabilities per variant.
constexpr auto kT = plantower::pms_capabilities(PmsVariant::Pms5003t);
static_assert(kT.count_bins == 4 && kT.temperature && kT.relative_humidity &&
              kT.version_error && !kT.formaldehyde);
constexpr auto kS = plantower::pms_capabilities(PmsVariant::Pms5003s);
static_assert(kS.count_bins == 6 && kS.formaldehyde && !kS.temperature &&
              !kS.version_error);
constexpr auto kSt = plantower::pms_capabilities(PmsVariant::Pms5003st);
static_assert(kSt.count_bins == 6 && kSt.formaldehyde && kSt.temperature &&
              kSt.relative_humidity && kSt.version_error);
constexpr auto kX = plantower::pms_capabilities(PmsVariant::Pmsx003);
static_assert(kX.count_bins == 6 && kX.version_error && !kX.temperature);
constexpr auto k3003 = plantower::pms_capabilities(PmsVariant::Pms3003);
static_assert(k3003.pm_cf1 && k3003.pm_atmospheric && k3003.count_bins == 0 &&
              !k3003.version_error);
static_assert(!plantower::pms_capabilities(static_cast<PmsVariant>(0)).pm_cf1);

// Host commands. 0x42 + 0x4D + 0xE2 is 0x171 and so on.
static_assert(plantower::encode_read_passive() ==
              plantower::PmsCommandFrame{0x42, 0x4D, 0xE2, 0x00, 0x00, 0x01,
                                         0x71});
static_assert(plantower::encode_set_mode(plantower::PmsMode::Passive) ==
              plantower::PmsCommandFrame{0x42, 0x4D, 0xE1, 0x00, 0x00, 0x01,
                                         0x70});
static_assert(plantower::encode_set_mode(plantower::PmsMode::Active) ==
              plantower::PmsCommandFrame{0x42, 0x4D, 0xE1, 0x00, 0x01, 0x01,
                                         0x71});
static_assert(plantower::encode_sleep() ==
              plantower::PmsCommandFrame{0x42, 0x4D, 0xE4, 0x00, 0x00, 0x01,
                                         0x73});
static_assert(plantower::encode_wake() ==
              plantower::PmsCommandFrame{0x42, 0x4D, 0xE4, 0x00, 0x01, 0x01,
                                         0x74});

// The example frame of PMS5003 PTQ3004 V1.0 Appendix A, checksum 0x0613.
void manual_example() {
  const std::vector<std::uint8_t> bytes{
      0x42, 0x4d, 0x00, 0x1c, 0x00, 0x67, 0x00, 0x9f, 0x00, 0xae, 0x00,
      0x44, 0x00, 0x69, 0x00, 0x74, 0x43, 0xb6, 0x14, 0x38, 0x04, 0x3a,
      0x00, 0x5a, 0x00, 0x1a, 0x00, 0x04, 0x98, 0x00, 0x06, 0x13};
  plantower::Parser parser{PmsVariant::Pmsx003};
  const auto result = feed(parser, bytes);
  CHECK(result.has_value());
  CHECK(result->variant == PmsVariant::Pmsx003);
  CHECK(result->values.pm25_cf1_ug_m3 == 0x9f);
  CHECK(result->values.gt0p3um_per_dl == 17334);
  CHECK(result->values.gt10um_per_dl == 4);
  CHECK(result->values.firmware_version == 0x98);
  CHECK(result->values.error_code == 0);
  CHECK(!result->values.temperature_c && !result->values.formaldehyde_ug_m3);
  CHECK(result->length == 28 && result->data_words == 13);
  CHECK(result->words[12] == 0x9800);
  const auto identity = parser.identify();
  CHECK(identity.has_value() && identity->pinned &&
        identity->variant == PmsVariant::Pmsx003 &&
        identity->firmware_version == 0x98);
  CHECK(parser.evidence().state == PmsDetection::Pinned);
}

// Every pinned layout decodes its own words.
void pinned_layouts() {
  // PMS5003ST, 40 bytes. -5.5 C is -55, signed.
  const auto st = build({1, 2, 3, 4, 5, 6, 700, 600, 500, 400, 300, 200, 85,
                         static_cast<std::uint16_t>(-55), 456, 0, 0x2107});
  CHECK(st.size() == 40);
  plantower::Parser st_parser{PmsVariant::Pms5003st};
  auto result = feed(st_parser, st);
  CHECK(result.has_value() && result->variant == PmsVariant::Pms5003st);
  CHECK(result->values.formaldehyde_ug_m3 == 85);
  CHECK(result->values.temperature_c == -5.5f);
  CHECK(result->values.relative_humidity_percent == 45.6f);
  CHECK(result->values.gt10um_per_dl == 200);
  CHECK(result->values.firmware_version == 0x21 &&
        result->values.error_code == 0x07);
  CHECK(result->particle_count_fields == 6 && result->has_temperature_humidity);
  CHECK(result->temperature_deci_c == -55 && result->humidity_deci_percent == 456);
  CHECK(result->firmware_version == 0x21 && result->sensor_error == 0x07);
  CHECK(result->data_words == 17 && result->words[15] == 0);

  // PMS5003S, word 13 is formaldehyde and there is no version byte.
  plantower::Parser s_parser{PmsVariant::Pms5003s};
  result = feed(s_parser, frame32(10, 40, 9, 2, 123));
  CHECK(result.has_value() && result->variant == PmsVariant::Pms5003s);
  CHECK(result->values.formaldehyde_ug_m3 == 123);
  CHECK(result->values.gt5um_per_dl == 9 && result->values.gt10um_per_dl == 2);
  CHECK(!result->values.firmware_version && !result->values.error_code);
  CHECK(result->firmware_version == 0 && result->sensor_error == 0);

  // PMS3003, 24 bytes, words 7 to 9 reserved.
  const auto small = build({11, 12, 13, 14, 15, 16, 0, 0, 0});
  CHECK(small.size() == 24);
  plantower::Parser small_parser{PmsVariant::Pms3003};
  result = feed(small_parser, small);
  CHECK(result.has_value() && result->variant == PmsVariant::Pms3003);
  CHECK(result->values.pm10_ug_m3 == 16 && result->values.pm1_cf1_ug_m3 == 11);
  CHECK(!result->values.gt0p3um_per_dl && !result->values.firmware_version);
  CHECK(result->particle_count_fields == 0);

  // A pinned parser refuses another frame size as a length failure, then
  // takes its own frame.
  plantower::Parser t_parser{plantower::Model::Pms5003t};
  for (const auto byte : st)
    CHECK(!t_parser.push(byte).has_value());
  CHECK(t_parser.length_failures() == 1);
  result = feed(t_parser, frame32(10, 40, 251, 634, 0x0700));
  CHECK(result.has_value() && result->variant == PmsVariant::Pms5003t);
  CHECK(result->values.temperature_c == 25.1f);
  CHECK(!result->values.gt5um_per_dl);
}

// Inside the answer window the 8-byte answer to 0xE1 and 0xE4 is kept, not
// returned and not a failure. A bad answer checksum is a checksum failure.
// test_pms_answer.cpp covers the window itself.
void command_answers() {
  plantower::Parser parser{plantower::Model::Pmsa003};
  CHECK(!parser.identify().has_value() &&
        parser.identify().error() == PmsError::NoFrame);
  const auto answer = build({0xE400});
  CHECK(answer.size() == 8);
  parser.note_command_sent(plantower::encode_sleep());
  for (const auto byte : answer)
    CHECK(!parser.push(byte).has_value());
  CHECK(parser.command_answers() == 1);
  CHECK(parser.last_answer().has_value() &&
        parser.last_answer()->command == 0xE4 &&
        parser.last_answer()->data == 0x00);
  CHECK(parser.length_failures() == 0 && parser.checksum_failures() == 0);
  auto bad = build({0xE101});
  bad[7] ^= 1;
  parser.note_command_sent(plantower::encode_set_mode(plantower::PmsMode::Active));
  for (const auto byte : bad)
    CHECK(!parser.push(byte).has_value());
  CHECK(parser.checksum_failures() == 1 && parser.command_answers() == 1);
  // An answer does not count as a frame for identify().
  CHECK(parser.identify().error() == PmsError::NoFrame);
  CHECK(feed(parser, frame32(5, 40, 9, 2, 0x9800)).has_value());
  CHECK(parser.identify().has_value());
}

// 24 and 40 byte frames name their variant from the length word alone,
// with or without a context.
void auto_by_length() {
  plantower::Parser parser{};
  CHECK(parser.evidence().state == PmsDetection::Unknown);
  const auto st = build({1, 2, 3, 4, 5, 6, 700, 600, 500, 400, 300, 200, 85,
                         250, 456, 0, 0x2100});
  auto result = feed(parser, st);
  CHECK(result.has_value() && result->variant == PmsVariant::Pms5003st);
  CHECK(result->values.temperature_c == 25.0f);
  CHECK(parser.evidence().state == PmsDetection::Locked);
  auto identity = parser.identify();
  CHECK(identity.has_value() && !identity->pinned &&
        identity->variant == PmsVariant::Pms5003st &&
        identity->firmware_version == 0x21);
  result = feed(parser, build({11, 12, 13, 14, 15, 16, 0, 0, 0}));
  CHECK(result.has_value() && result->variant == PmsVariant::Pms3003);
  identity = parser.identify();
  CHECK(identity.has_value() && identity->variant == PmsVariant::Pms3003 &&
        !identity->firmware_version);
  CHECK(parser.length_failures() == 0);
}

// ---- PmsDetector, at compile time ----

using Words = std::array<std::uint16_t, 13>;
constexpr std::int64_t kSecond = 1000000;
constexpr std::int64_t kWake = 5 * kSecond;
constexpr std::int64_t kSettled = kWake + 30 * kSecond;

// Data words 1 to 13. `pm` makes updates distinct. Words 7 to 9 are large
// cumulative counts.
constexpr Words words(std::uint16_t pm, std::uint16_t gt2p5,
                      std::uint16_t word11, std::uint16_t word12,
                      std::uint16_t word13) {
  return {pm,    pm,    pm,     pm,     pm,     pm,    60000,
          20000, 8000,  gt2p5,  word11, word12, word13};
}

// `count` distinct updates after the settle time.
constexpr void run(plantower::PmsDetector &detector, std::uint16_t count,
                   std::uint16_t gt2p5, std::uint16_t word11,
                   std::uint16_t word12, std::uint16_t word13,
                   std::optional<plantower::PmsReference> reference =
                       std::nullopt,
                   std::uint16_t first_pm = 1) {
  for (std::uint16_t pm = first_pm; pm < first_pm + count; ++pm)
    detector.observe(words(pm, gt2p5, word11, word12, word13),
                     kSettled + pm * kSecond, kWake, reference);
}

// The gates. Frames inside the 30 s after a wake, all-zero frames and
// repeats are no update. A new wake stamp restarts.
consteval bool gates() {
  plantower::PmsDetector detector;
  detector.observe(words(1, 40, 251, 634, 0x0700),
                   kWake + 30 * kSecond - 1, kWake, std::nullopt);
  if (detector.evidence().distinct_updates != 0)
    return false;
  detector.observe(Words{}, kSettled, kWake, std::nullopt);
  detector.observe(words(1, 40, 251, 634, 0x0700), kWake - 1, kWake,
                   std::nullopt);
  if (detector.evidence().distinct_updates != 0)
    return false;
  for (int repeat = 0; repeat < 3; ++repeat)
    detector.observe(words(1, 40, 251, 634, 0x0700), kSettled, kWake,
                     std::nullopt);
  if (detector.evidence().distinct_updates != 1 ||
      detector.evidence().against_pmsx003 != 1)
    return false;
  detector.observe(words(2, 40, 251, 634, 0x0700), kWake * 9 + kSecond,
                   kWake * 9, std::nullopt);
  // The new wake dropped the evidence, and this frame is inside its 30 s.
  return detector.evidence().distinct_updates == 0 &&
         detector.evidence().against_pmsx003 == 0;
}
static_assert(gates());

// The settle time holds back updates that would lock. Thirty distinct
// PMS5003T updates that agree with a reference, one a second from the wake
// up to wake + 29 s, leave no evidence and no lock. Twenty more from wake +
// 30 s lock Pms5003t.
consteval bool settle_holds_back_lock() {
  constexpr plantower::PmsReference agreeing{
      .temperature_c = 25.0f, .relative_humidity_percent = 63.0f};
  plantower::PmsDetector detector;
  for (std::uint16_t pm = 1; pm <= 30; ++pm)
    detector.observe(words(pm, 40, 251, 634, 0x0700),
                     kWake + (pm - 1) * kSecond, kWake, agreeing);
  const auto held = detector.evidence();
  if (detector.variant() || held.state != PmsDetection::Unknown ||
      held.distinct_updates != 0 || held.against_pmsx003 != 0 ||
      held.against_pms5003t != 0 || held.against_pms5003s != 0 ||
      held.reference_updates != 0 || held.reference_agreements != 0)
    return false;
  for (std::uint16_t pm = 31; pm < 31 + plantower::kLockMinimumUpdates; ++pm)
    detector.observe(words(pm, 40, 251, 634, 0x0700),
                     kWake + (pm - 1) * kSecond, kWake, agreeing);
  const auto settled = detector.evidence();
  return detector.variant() == PmsVariant::Pms5003t &&
         settled.state == PmsDetection::Locked &&
         settled.distinct_updates == plantower::kLockMinimumUpdates &&
         settled.reference_agreements == plantower::kLockMinimumUpdates;
}
static_assert(settle_holds_back_lock());

// A PMS5003T indoors. 25.1 C is above the >2.5 um count of 40, which no
// six-bin sensor sends. It locks on the 20th update, not the 19th.
consteval bool locks_pms5003t() {
  plantower::PmsDetector detector;
  run(detector, plantower::kLockMinimumUpdates - 1, 40, 251, 634, 0x0700);
  if (detector.variant() ||
      detector.evidence().state != PmsDetection::Unknown)
    return false;
  run(detector, 1, 40, 251, 634, 0x0700, std::nullopt, 100);
  const auto evidence = detector.evidence();
  return detector.variant() == PmsVariant::Pms5003t &&
         evidence.state == PmsDetection::Locked &&
         evidence.distinct_updates == 20 && evidence.against_pms5003t == 0 &&
         evidence.against_pmsx003 == 20 && evidence.against_pms5003s == 20;
}
static_assert(locks_pms5003t());

// A six-bin sensor in dusty air. 1500 >5 um particles read as 150 C, above
// the 99 C measuring range, version 0x98 reads as 38.9 mg/m3.
consteval bool locks_six_bin_in_dust() {
  plantower::PmsDetector detector;
  run(detector, 20, 3000, 1500, 300, 0x9800);
  return detector.variant() == PmsVariant::Pmsx003;
}
static_assert(locks_six_bin_in_dust());

// A six-bin sensor in clean air stays Unknown without a reference. A
// reference of 25 C shows that 0.5 C, more than 10 C colder, is not a
// PMS5003T.
consteval bool clean_air_needs_reference() {
  plantower::PmsDetector alone;
  run(alone, 200, 20, 5, 1, 0x9800);
  if (alone.variant() || alone.evidence().against_pms5003t != 0)
    return false;
  plantower::PmsDetector with_reference;
  run(with_reference, 20, 20, 5, 1, 0x9800,
      plantower::PmsReference{.temperature_c = 25.0f,
                              .relative_humidity_percent = 45.0f});
  return with_reference.variant() == PmsVariant::Pmsx003 &&
         with_reference.evidence().reference_updates == 20 &&
         with_reference.evidence().against_pms5003t == 20;
}
static_assert(clean_air_needs_reference());

// A PMS5003T at 35.0 C and 25.0 %, version 0x91, in hot, dry and dusty air
// breaks no six-bin rule. Its version rules Pms5003s out. A reference within
// 5 C and 15 % locks it. A reference 6 C cooler and 20 % wetter is what
// self-heating looks like. It adds nothing, so the detector waits, and it
// never locks Pmsx003 or reaches Fault. The same reference with clean bins
// lets the bins rule Pmsx003 out, and Pms5003t locks.
consteval bool pms5003t_with_reference() {
  constexpr plantower::PmsReference near{.temperature_c = 31.0f,
                                         .relative_humidity_percent = 37.0f};
  constexpr plantower::PmsReference self_heated{
      .temperature_c = 29.0f, .relative_humidity_percent = 45.0f};
  plantower::PmsDetector alone;
  run(alone, 50, 3000, 350, 250, 0x9100);
  if (alone.variant())
    return false;
  plantower::PmsDetector with_near;
  run(with_near, 20, 3000, 350, 250, 0x9100, near);
  if (with_near.variant() != PmsVariant::Pms5003t)
    return false;
  plantower::PmsDetector dusty;
  run(dusty, 200, 3000, 350, 250, 0x9100, self_heated);
  const auto evidence = dusty.evidence();
  if (dusty.variant() || evidence.state != PmsDetection::Unknown ||
      evidence.against_pms5003t != 0 || evidence.reference_updates != 200)
    return false;
  plantower::PmsDetector clean;
  run(clean, 20, 40, 350, 250, 0x9100, self_heated);
  return clean.variant() == PmsVariant::Pms5003t &&
         clean.evidence().state == PmsDetection::Locked;
}
static_assert(pms5003t_with_reference());

// Warmer than the reference never counts against Pms5003t, however far.
// Colder by more than 10 C always does.
consteval bool reference_sign() {
  plantower::PmsDetector warm;
  run(warm, 5, 3000, 600, 100, 0x9100,
      plantower::PmsReference{.temperature_c = 20.0f,
                              .relative_humidity_percent = 60.0f});
  plantower::PmsDetector cold;
  run(cold, 5, 3000, 189, 100, 0x9100,
      plantower::PmsReference{.temperature_c = 29.0f,
                              .relative_humidity_percent = 10.0f});
  plantower::PmsDetector colder;
  run(colder, 5, 3000, 189, 100, 0x9100,
      plantower::PmsReference{.temperature_c = 29.0f,
                              .relative_humidity_percent = 30.0f});
  // 18.9 C is 10.1 C below 29 C, only colder by more than the margin counts.
  plantower::PmsDetector edge;
  run(edge, 5, 3000, 190, 100, 0x9100,
      plantower::PmsReference{.temperature_c = 29.0f,
                              .relative_humidity_percent = 30.0f});
  return warm.evidence().against_pms5003t == 0 &&
         cold.evidence().against_pms5003t == 5 &&
         colder.evidence().against_pms5003t == 5 &&
         edge.evidence().against_pms5003t == 0;
}
static_assert(reference_sign());

// A PMS5003T in a sunlit enclosure at 65.0 C, inside the 0 to 99 C measuring
// range. It locks, the operating range is not a contradiction.
consteval bool hot_enclosure_pms5003t() {
  plantower::PmsDetector detector;
  run(detector, 20, 40, 650, 150, 0x9100);
  return detector.variant() == PmsVariant::Pms5003t &&
         detector.evidence().against_pms5003t == 0;
}
static_assert(hot_enclosure_pms5003t());

// The >10 um count above the >5 um count alone contradicts both six-bin
// layouts.
consteval bool larger_bin_above_smaller() {
  plantower::PmsDetector detector;
  run(detector, 1, 3000, 200, 300, 0x0000);
  return detector.evidence().against_pmsx003 == 1 &&
         detector.evidence().against_pms5003s == 1 &&
         detector.evidence().against_pms5003t == 0;
}
static_assert(larger_bin_above_smaller());

// A six-bin sensor in dry dust, the reviewer's case. Its >5 um count jumps
// between readings of 25.0 C and 90.0 C, and the >10 um count between 20.0
// and 10.0 %, which a 10 to 20 % reference passes. 15 of 20 updates agree
// with the reference. The steps rule Pms5003t out from the frame, agreement
// then stops counting, and the sensor locks its own layout. It never locks
// Pms5003t and never reaches Fault.
consteval bool jumping_dust_never_pms5003t() {
  plantower::PmsDetector detector;
  constexpr plantower::PmsReference reference{
      .temperature_c = 25.0f, .relative_humidity_percent = 15.0f};
  for (std::uint16_t pm = 1; pm <= 20; ++pm) {
    const bool agrees = pm % 4 != 0;
    detector.observe(words(pm, 3000, agrees ? 250 : 900, agrees ? 200 : 100,
                           0x9800),
                     kSettled + pm * kSecond, kWake, reference);
    if (detector.variant() == PmsVariant::Pms5003t ||
        detector.evidence().state == PmsDetection::Fault)
      return false;
  }
  const auto evidence = detector.evidence();
  if (detector.variant() != PmsVariant::Pmsx003 ||
      evidence.reference_agreements != 15 || evidence.against_pmsx003 != 0 ||
      evidence.against_pms5003t < 3)
    return false;
  // After the lock, more chance agreement does not count against it.
  for (std::uint16_t pm = 21; pm <= 30; ++pm)
    detector.observe(words(pm, 3000, pm % 2 == 0 ? 250 : 900,
                           pm % 2 == 0 ? 200 : 100, 0x9800),
                     kSettled + pm * kSecond, kWake, reference);
  return detector.variant() == PmsVariant::Pmsx003 &&
         detector.evidence().against_lock == 0;
}
static_assert(jumping_dust_never_pms5003t());

// A six-bin sensor whose >5 and >10 um counts hold steady at a reading of
// 25.0 C and 20.0 %, inside the step limits, and agree with the reference on
// some updates. No step rules Pms5003t out, so the floor is the guard. 3 and
// 9 agreeing updates do not lock Pms5003t, 10 do. That lock is the wrong
// lock the header names, and why a board that knows the model pins it.
consteval bool steady_agreement(std::uint16_t agreeing, bool locks) {
  plantower::PmsDetector detector;
  for (std::uint16_t pm = 1; pm <= 20; ++pm)
    detector.observe(words(pm, 3000, 250, 200, 0x9800),
                     kSettled + pm * kSecond, kWake,
                     pm <= agreeing
                         ? std::optional{plantower::PmsReference{
                               .temperature_c = 25.0f,
                               .relative_humidity_percent = 15.0f}}
                         : std::nullopt);
  return detector.evidence().reference_agreements == agreeing &&
         detector.evidence().against_pmsx003 == agreeing &&
         detector.evidence().against_pms5003t == 0 &&
         (locks ? detector.variant() == PmsVariant::Pms5003t
                : !detector.variant());
}
static_assert(steady_agreement(3, false));
static_assert(steady_agreement(9, false));
static_assert(steady_agreement(10, true));

// A real PMS5003T in dust, warming by 0.1 C and drying by 0.2 % each update,
// with a reference that follows the room. No step crosses a limit, so it
// still locks.
consteval bool smooth_pms5003t_locks() {
  plantower::PmsDetector detector;
  for (std::uint16_t pm = 1; pm <= 20; ++pm)
    detector.observe(
        words(pm, 3000, static_cast<std::uint16_t>(250 + pm),
              static_cast<std::uint16_t>(400 - 2 * pm), 0x9100),
        kSettled + pm * kSecond, kWake,
        plantower::PmsReference{.temperature_c = 25.0f,
                                .relative_humidity_percent = 40.0f});
  return detector.variant() == PmsVariant::Pms5003t &&
         detector.evidence().against_pms5003t == 0;
}
static_assert(smooth_pms5003t_locks());

// The step limits, at the edge. 2.0 C and 5.0 % are allowed, 2.1 C and 5.1 %
// are a step. A step against the update before a gap over kStepWindowMs, or
// before a new wake stamp, is not judged. The new stamp here lies in the
// past, as when a caller learns of a wake late, so the settle time has
// passed and only the dropped step memory keeps the step out.
consteval std::uint8_t steps(std::uint16_t t2, std::uint16_t h2,
                             std::int64_t gap_us, bool new_wake) {
  plantower::PmsDetector detector;
  detector.observe(words(1, 3000, 250, 400, 0x9100), kSettled, kWake,
                   std::nullopt);
  const std::int64_t wake = new_wake ? kWake - kSecond : kWake;
  detector.observe(words(2, 3000, t2, h2, 0x9100), kSettled + gap_us, wake,
                   std::nullopt);
  return detector.evidence().against_pms5003t;
}
static_assert(steps(270, 400, kSecond, false) == 0);
static_assert(steps(230, 450, kSecond, false) == 0);
static_assert(steps(271, 400, kSecond, false) == 1);
static_assert(steps(229, 400, kSecond, false) == 1);
static_assert(steps(250, 451, kSecond, false) == 1);
static_assert(steps(250, 349, kSecond, false) == 1);
static_assert(steps(300, 400, 5 * kSecond, false) == 1);
static_assert(steps(300, 400, 5 * kSecond + 1, false) == 0);
static_assert(steps(300, 400, kSecond, true) == 0);

// A repeated frame is no update, so it is never a step, and the step is
// judged against the last distinct update. Negative temperatures step by
// their signed difference.
consteval bool steps_skip_repeats() {
  plantower::PmsDetector detector;
  detector.observe(words(1, 3000, 250, 400, 0x9100), kSettled, kWake,
                   std::nullopt);
  for (int repeat = 0; repeat < 3; ++repeat)
    detector.observe(words(1, 3000, 250, 400, 0x9100),
                     kSettled + repeat * kSecond, kWake, std::nullopt);
  detector.observe(words(2, 3000, 260, 400, 0x9100), kSettled + 4 * kSecond,
                   kWake, std::nullopt);
  plantower::PmsDetector cold;
  cold.observe(words(1, 3000, static_cast<std::uint16_t>(-15), 400, 0x9100),
               kSettled, kWake, std::nullopt);
  cold.observe(words(2, 3000, 5, 400, 0x9100), kSettled + kSecond, kWake,
               std::nullopt);
  // Stable mode repeats a set for a while. The step window runs from the
  // first frame of a set, so repeats do not stretch it.
  plantower::PmsDetector held;
  held.observe(words(1, 3000, 250, 400, 0x9100), kSettled, kWake,
               std::nullopt);
  held.observe(words(1, 3000, 250, 400, 0x9100), kSettled + 2 * kSecond,
               kWake, std::nullopt);
  held.observe(words(1, 3000, 250, 400, 0x9100), kSettled + 4 * kSecond,
               kWake, std::nullopt);
  held.observe(words(2, 3000, 300, 400, 0x9100), kSettled + 6 * kSecond,
               kWake, std::nullopt);
  return detector.evidence().distinct_updates == 2 &&
         detector.evidence().against_pms5003t == 0 &&
         cold.evidence().against_pms5003t == 0 &&
         held.evidence().against_pms5003t == 0;
}
static_assert(steps_skip_repeats());

// The first update after a wake has nothing to step from, even when the
// clock is near zero and the wake stamp lies before it.
consteval bool first_update_never_steps() {
  plantower::PmsDetector detector;
  detector.observe(words(1, 3000, 250, 400, 0x9100), kSecond, -40 * kSecond,
                   std::nullopt);
  return detector.evidence().distinct_updates == 1 &&
         detector.evidence().against_pms5003t == 0;
}
static_assert(first_update_never_steps());

// A lock that needs no agreement is not held back by the floor. Clean bins
// rule Pmsx003 out from the frame, so three agreements are enough.
consteval bool agreement_floor_only_when_needed() {
  plantower::PmsDetector detector;
  for (std::uint16_t pm = 1; pm <= 20; ++pm)
    detector.observe(words(pm, 40, 251, 634, 0x0700), kSettled + pm * kSecond,
                     kWake,
                     pm <= 3 ? std::optional{plantower::PmsReference{
                                   .temperature_c = 25.0f,
                                   .relative_humidity_percent = 63.0f}}
                             : std::nullopt);
  return detector.variant() == PmsVariant::Pms5003t &&
         detector.evidence().reference_agreements == 3;
}
static_assert(agreement_floor_only_when_needed());

// start_wake() drops a lock at once and keeps the new stamp.
consteval bool start_wake_drops_lock() {
  plantower::PmsDetector detector;
  run(detector, 20, 40, 251, 634, 0x0700);
  if (detector.variant() != PmsVariant::Pms5003t)
    return false;
  detector.start_wake(kWake * 9);
  if (detector.variant() || detector.evidence().distinct_updates != 0)
    return false;
  // The same stamp does not restart, so updates after the settle time count.
  detector.observe(words(1, 40, 251, 634, 0x0700), kWake * 9 + 31 * kSecond,
                   kWake * 9, std::nullopt);
  return detector.evidence().distinct_updates == 1;
}
static_assert(start_wake_drops_lock());

// A reference that is not finite is ignored.
consteval bool non_finite_reference_ignored() {
  plantower::PmsDetector detector;
  const float nan = __builtin_nanf("");
  run(detector, 5, 20, 5, 1, 0x9800,
      plantower::PmsReference{.temperature_c = nan,
                              .relative_humidity_percent = 45.0f});
  return detector.evidence().reference_updates == 0 &&
         detector.evidence().against_pms5003t == 0;
}
static_assert(non_finite_reference_ignored());

// A PMS5003S whose formaldehyde crosses 256 ug/m3 changes the high byte of
// word 13, which a version byte would not do. In dusty air that locks it.
consteval bool locks_pms5003s() {
  plantower::PmsDetector detector;
  for (std::uint16_t pm = 1; pm <= 20; ++pm)
    detector.observe(words(pm, 3000, 700, 300, pm % 2 == 0 ? 250 : 260),
                     kSettled + pm * kSecond, kWake, std::nullopt);
  return detector.variant() == PmsVariant::Pms5003s;
}
static_assert(locks_pms5003s());

// Every layout contradicted is a fault, never a guess.
consteval bool fault() {
  plantower::PmsDetector detector;
  run(detector, 3, 0, 1500, 5, 0x9800);
  return !detector.variant() &&
         detector.evidence().state == PmsDetection::Fault;
}
static_assert(fault());

// A layout with one contradiction blocks its own lock.
consteval bool one_contradiction_blocks_lock() {
  plantower::PmsDetector detector;
  run(detector, 1, 3000, 1500, 300, 0x9800);
  // >5 um above >2.5 um once, against Pmsx003 and Pms5003s.
  detector.observe(words(50, 100, 1500, 300, 0x9800), kSettled + 50 * kSecond,
                   kWake, std::nullopt);
  run(detector, 40, 3000, 1500, 300, 0x9800, std::nullopt, 100);
  return !detector.variant() &&
         detector.evidence().against_pmsx003 == 1 &&
         detector.evidence().state == PmsDetection::Unknown;
}
static_assert(one_contradiction_blocks_lock());

// After a lock, three contradictions of the locked layout return to
// Unknown with the evidence dropped. Two do not.
consteval bool unlock_after_three() {
  plantower::PmsDetector detector;
  run(detector, 20, 40, 251, 634, 0x0700);
  if (detector.variant() != PmsVariant::Pms5003t)
    return false;
  // 99.0 % is fine, 150.0 % is not a humidity.
  run(detector, 2, 40, 251, 1500, 0x0700, std::nullopt, 100);
  if (detector.variant() != PmsVariant::Pms5003t ||
      detector.evidence().against_lock != 2)
    return false;
  run(detector, 1, 40, 251, 1500, 0x0700, std::nullopt, 200);
  return !detector.variant() &&
         detector.evidence().state == PmsDetection::Unknown &&
         detector.evidence().distinct_updates == 0;
}
static_assert(unlock_after_three());

// ---- Parser in auto mode ----

std::optional<plantower::Frame> feed(plantower::Parser &parser,
                                     const std::vector<std::uint8_t> &bytes,
                                     const plantower::PmsContext &context) {
  for (std::size_t i = 0; i + 1 < bytes.size(); ++i)
    CHECK(!parser.push(bytes[i], context).has_value());
  return parser.push(bytes.back(), context);
}

// A PMS5003T through the parser. Words 11 to 13 stay empty until the lock,
// then decode on the frame that locks it.
void auto_detects_pms5003t() {
  plantower::Parser parser{};
  // Inside the 30 s after the wake, nothing counts.
  auto result = feed(parser, frame32(1, 40, 251, 634, 0x0700),
                     {.now_us = kWake + kSecond, .wake_us = kWake, .reference = std::nullopt});
  CHECK(result.has_value() && !result->variant);
  CHECK(parser.evidence().distinct_updates == 0);
  for (std::uint16_t pm = 1; pm < plantower::kLockMinimumUpdates; ++pm) {
    result = feed(parser, frame32(pm, 40, 251, 634, 0x0700),
                  {.now_us = kSettled + pm, .wake_us = kWake, .reference = std::nullopt});
    CHECK(result.has_value() && !result->variant);
    CHECK(!result->values.temperature_c && !result->values.gt5um_per_dl);
    CHECK(!result->values.firmware_version &&
          !result->values.formaldehyde_ug_m3);
    CHECK(result->values.gt2p5um_per_dl == 40 &&
          result->values.gt0p3um_per_dl == 60000 &&
          result->values.pm25_ug_m3 == pm + 1);
    CHECK(result->particle_count_fields == 4 &&
          !result->has_temperature_humidity && result->firmware_version == 0);
  }
  CHECK(parser.evidence().state == PmsDetection::Unknown);
  CHECK(parser.identify().error() == PmsError::Undetermined);
  result = feed(parser, frame32(200, 40, 251, 634, 0x0700),
                {.now_us = kSettled + 200, .wake_us = kWake, .reference = std::nullopt});
  CHECK(result.has_value() && result->variant == PmsVariant::Pms5003t);
  CHECK(result->values.temperature_c == 25.1f);
  CHECK(result->values.relative_humidity_percent == 63.4f);
  CHECK(result->values.firmware_version == 0x07);
  CHECK(!result->values.gt5um_per_dl && !result->values.formaldehyde_ug_m3);
  CHECK(result->has_temperature_humidity && result->temperature_deci_c == 251);
  CHECK(parser.evidence().state == PmsDetection::Locked);
  const auto identity = parser.identify();
  CHECK(identity.has_value() && identity->variant == PmsVariant::Pms5003t &&
        !identity->pinned && identity->firmware_version == 0x07);
  // A frame without a context still decodes with the lock.
  result = feed(parser, frame32(201, 40, 251, 634, 0x0700));
  CHECK(result.has_value() && result->variant == PmsVariant::Pms5003t);
  // A new wake restarts detection.
  result = feed(parser, frame32(202, 40, 251, 634, 0x0700),
                {.now_us = kSettled * 10, .wake_us = kSettled * 9, .reference = std::nullopt});
  CHECK(result.has_value() && !result->variant);
}

// Without a context the detector is never fed.
void auto_without_context_never_locks() {
  plantower::Parser parser{};
  std::optional<plantower::Frame> result;
  for (std::uint16_t pm = 1; pm < 100; ++pm)
    result = feed(parser, frame32(pm, 40, 251, 634, 0x0700));
  CHECK(result.has_value() && !result->variant);
  CHECK(parser.evidence().distinct_updates == 0);
  CHECK(parser.identify().error() == PmsError::Undetermined);
}

// A six-bin sensor in clean air, told apart by a reference. Then a fault.
void auto_reference_and_fault() {
  plantower::Parser parser{};
  const plantower::PmsContext context{
      .now_us = kSettled,
      .wake_us = kWake,
      .reference = plantower::PmsReference{.temperature_c = 24.0f,
                                           .relative_humidity_percent = 45.0f}};
  std::optional<plantower::Frame> result;
  for (std::uint16_t pm = 1; pm <= plantower::kLockMinimumUpdates; ++pm)
    result = feed(parser, frame32(pm, 20, 5, 1, 0x9800), context);
  CHECK(result.has_value() && result->variant == PmsVariant::Pmsx003);
  CHECK(result->values.gt5um_per_dl == 5 && result->values.gt10um_per_dl == 1);
  CHECK(result->values.firmware_version == 0x98 && !result->values.temperature_c);
  CHECK(result->particle_count_fields == 6);

  plantower::Parser faulty{};
  for (std::uint16_t pm = 1; pm <= 3; ++pm)
    result = feed(faulty, frame32(pm, 0, 1500, 5, 0x9800),
                  {.now_us = kSettled, .wake_us = kWake, .reference = std::nullopt});
  CHECK(faulty.evidence().state == PmsDetection::Fault);
  CHECK(faulty.identify().error() == PmsError::Fault);
  CHECK(result.has_value() && !result->variant &&
        result->values.gt2p5um_per_dl == 0 && !result->values.gt5um_per_dl);
}

// A new frame size and reset_detection() both drop the evidence.
void auto_resets() {
  plantower::Parser parser{};
  for (std::uint16_t pm = 1; pm <= plantower::kLockMinimumUpdates; ++pm)
    static_cast<void>(feed(parser, frame32(pm, 40, 251, 634, 0x0700),
                           {.now_us = kSettled, .wake_us = kWake, .reference = std::nullopt}));
  CHECK(parser.identify()->variant == PmsVariant::Pms5003t);
  static_cast<void>(feed(parser, build({1, 2, 3, 4, 5, 6, 0, 0, 0})));
  CHECK(parser.identify()->variant == PmsVariant::Pms3003);
  auto result = feed(parser, frame32(1, 40, 251, 634, 0x0700),
                     {.now_us = kSettled, .wake_us = kWake, .reference = std::nullopt});
  CHECK(result.has_value() && !result->variant);
  CHECK(parser.evidence().distinct_updates == 1);
  parser.reset_detection();
  CHECK(parser.identify().error() == PmsError::NoFrame);
  CHECK(parser.evidence().distinct_updates == 0);
}

// note_wake() before push makes the first frame of a new wake decode without
// the old lock.
void note_wake_before_push() {
  plantower::Parser parser{};
  for (std::uint16_t pm = 1; pm <= plantower::kLockMinimumUpdates; ++pm)
    static_cast<void>(feed(parser, frame32(pm, 40, 251, 634, 0x0700),
                           {.now_us = kSettled, .wake_us = kWake,
                            .reference = std::nullopt}));
  CHECK(parser.evidence().state == PmsDetection::Locked);
  constexpr std::int64_t kNextWake = kSettled * 4;
  parser.note_wake(kNextWake);
  CHECK(parser.evidence().state == PmsDetection::Unknown);
  // Without note_wake this frame would decode with the old lock.
  const auto result =
      feed(parser, frame32(300, 40, 251, 634, 0x0700),
           {.now_us = kNextWake + kSecond, .wake_us = kNextWake,
            .reference = std::nullopt});
  CHECK(result.has_value() && !result->variant &&
        !result->values.temperature_c);
  CHECK(parser.evidence().distinct_updates == 0);
}

// A value that names no variant is not a pin, the parser runs in auto mode.
void invalid_pin() {
  for (const std::uint8_t raw : {std::uint8_t{0}, std::uint8_t{6},
                                 std::uint8_t{255}}) {
    plantower::Parser parser{static_cast<PmsVariant>(raw)};
    CHECK(parser.evidence().state == PmsDetection::Unknown);
    auto result = feed(parser, frame32(5, 40, 251, 634, 0x0700));
    CHECK(result.has_value() && !result->variant &&
          result->values.pm25_ug_m3 == 6);
    result = feed(parser, build({11, 12, 13, 14, 15, 16, 0, 0, 0}));
    CHECK(result.has_value() && result->variant == PmsVariant::Pms3003);
    const auto identity = parser.identify();
    CHECK(identity.has_value() && !identity->pinned);
    CHECK(parser.length_failures() == 0);
  }
}

// The error byte is unknown while the layout is. The legacy field then
// holds 0, and only values.error_code tells the two apart.
void error_byte_unknown_until_locked() {
  plantower::Parser parser{};
  auto result = feed(parser, frame32(5, 40, 251, 634, 0x0733));
  CHECK(result.has_value() && !result->variant);
  CHECK(!result->values.error_code && !result->values.firmware_version);
  CHECK(result->sensor_error == 0 && result->firmware_version == 0);
  plantower::Parser pinned{PmsVariant::Pms5003t};
  result = feed(pinned, frame32(5, 40, 251, 634, 0x0733));
  CHECK(result.has_value() && result->values.error_code == 0x33 &&
        result->sensor_error == 0x33);
}

// A rejected 40-byte candidate holding a 24-byte frame and then a whole
// command answer, inside the answer window. The answer is recorded on the
// byte that returns the frame, and the partial header after it waits for the
// next push.
void answer_after_recovered_frame() {
  plantower::Parser parser{};
  parser.note_command_sent(plantower::encode_set_mode(plantower::PmsMode::Active));
  const auto inner = build({11, 12, 13, 14, 15, 16, 0, 0, 0});
  const auto answer = build({0xE101});
  CHECK(inner.size() == 24 && answer.size() == 8);
  std::vector<std::uint8_t> bytes{0x42, 0x4d, 0x00, 0x24};
  bytes.insert(bytes.end(), inner.begin(), inner.end());
  bytes.insert(bytes.end(), answer.begin(), answer.end());
  const auto next = frame32(7, 40, 9, 2, 0x9800);
  bytes.insert(bytes.end(), next.begin(), next.begin() + 4);
  CHECK(bytes.size() == 40);
  const auto result = feed(parser, bytes);
  CHECK(result.has_value() && result->variant == PmsVariant::Pms3003);
  CHECK(parser.checksum_failures() == 1 && parser.command_answers() == 1);
  CHECK(parser.last_answer().has_value() &&
        parser.last_answer()->command == 0xE1 &&
        parser.last_answer()->data == 0x01);
  std::optional<plantower::Frame> rest;
  for (std::size_t index = 4; index < next.size(); ++index)
    rest = parser.push(next[index]);
  CHECK(rest.has_value() && rest->values.pm25_ug_m3 == 8);
}

// A pinned parser runs no detection, whatever the context.
void pinned_skips_detection() {
  plantower::Parser parser{PmsVariant::Pmsx003};
  std::optional<plantower::Frame> result;
  for (std::uint16_t pm = 1; pm <= 30; ++pm)
    result = feed(parser, frame32(pm, 40, 251, 634, 0x9800),
                  {.now_us = kSettled, .wake_us = kWake, .reference = std::nullopt});
  CHECK(result.has_value() && result->variant == PmsVariant::Pmsx003);
  CHECK(result->values.gt5um_per_dl == 251);
  CHECK(parser.evidence().state == PmsDetection::Pinned);
  CHECK(parser.evidence().distinct_updates == 0);
}

// A false header that claims 40 bytes swallows the start of a real 32-byte
// frame. After its checksum fails the real frame is already whole in the
// buffer and comes out on that same byte.
void resync_inside_long_frame() {
  plantower::Parser parser{};
  const auto real = frame32(7, 40, 251, 634, 0x0700);
  const auto next = frame32(8, 40, 251, 634, 0x0700);
  std::vector<std::uint8_t> stream{0x42, 0x4d, 0x00, 0x24};
  stream.insert(stream.end(), real.begin(), real.end());
  stream.insert(stream.end(), next.begin(), next.end());
  std::vector<std::size_t> completed;
  for (std::size_t i = 0; i < stream.size(); ++i)
    if (const auto result = parser.push(stream[i])) {
      completed.push_back(i + 1);
      CHECK(result->values.pm1_ug_m3 == (completed.size() == 1 ? 7 : 8));
    }
  CHECK(completed.size() == 2);
  CHECK(completed[0] == 40 && completed[1] == stream.size());
  CHECK(parser.checksum_failures() == 1 && parser.length_failures() == 0);
}
} // namespace

int main() {
  models();
  resynchronize();
  bad_length_on_fresh_header();
  two_bad_headers_after_cut_frame();
  manual_example();
  pinned_layouts();
  command_answers();
  auto_by_length();
  auto_detects_pms5003t();
  auto_without_context_never_locks();
  auto_reference_and_fault();
  auto_resets();
  pinned_skips_detection();
  note_wake_before_push();
  invalid_pin();
  error_byte_unknown_until_locked();
  answer_after_recovered_frame();
  resync_inside_long_frame();
  return 0;
}
