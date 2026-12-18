// The MH-Z19B and MH-Z19C frame encoders and reply parser. Frames come from
// the Winsen MH-Z19B User's Manual version 1.2, section 7, and the MH-Z19C
// User's Manual version 1.2, checksum bytes included.

#include "embedded_sensor_codecs/mhz19.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <optional>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Mhz19;
using codecs::Mhz19Error;
using codecs::Mhz19Frame;
using codecs::Mhz19Parser;
using codecs::Mhz19Values;
using codecs::Mhz19Variant;
using Bytes = std::vector<std::uint8_t>;

static_assert(static_cast<int>(Mhz19Variant::Mhz19B) == 1);
static_assert(static_cast<int>(Mhz19Variant::Mhz19C) == 2);
static_assert(codecs::mhz19_variant_name(Mhz19Variant::Mhz19B) == "mh-z19b");
static_assert(codecs::mhz19_variant_name(Mhz19Variant::Mhz19C) == "mh-z19c");
static_assert(codecs::mhz19_variant_name(static_cast<Mhz19Variant>(0)) ==
              "unknown");
static_assert(
    codecs::mhz19_capabilities(Mhz19Variant::Mhz19B).zero_calibration_command);
static_assert(
    !codecs::mhz19_capabilities(Mhz19Variant::Mhz19C).zero_calibration_command);
static_assert(
    !codecs::mhz19_capabilities(Mhz19Variant::Mhz19C).detection_range_command);
static_assert(
    codecs::mhz19_capabilities(Mhz19Variant::Mhz19C).self_calibration_command);
static_assert(codecs::mhz19_capabilities(Mhz19Variant::Mhz19B).preheat_ms ==
              180000);
static_assert(codecs::mhz19_capabilities(Mhz19Variant::Mhz19C).preheat_ms ==
              60000);

// Neither manual offers a way to read the member.
static_assert(Mhz19::identify().error() == Mhz19Error::NotIdentifiable);

// Every request example in both manuals.
static_assert(Mhz19::encode_read_co2() ==
              Mhz19Frame{0xFF, 0x01, 0x86, 0, 0, 0, 0, 0, 0x79});
static_assert(Mhz19::encode_zero_calibration<Mhz19Variant::Mhz19B>() ==
              Mhz19Frame{0xFF, 0x01, 0x87, 0, 0, 0, 0, 0, 0x78});
static_assert(*Mhz19::encode_span_calibration<Mhz19Variant::Mhz19B>(2000) ==
              Mhz19Frame{0xFF, 0x01, 0x88, 0x07, 0xD0, 0, 0, 0, 0xA0});
static_assert(Mhz19::encode_self_calibration(true) ==
              Mhz19Frame{0xFF, 0x01, 0x79, 0xA0, 0, 0, 0, 0, 0xE6});
static_assert(Mhz19::encode_self_calibration(false) ==
              Mhz19Frame{0xFF, 0x01, 0x79, 0x00, 0, 0, 0, 0, 0x86});
static_assert(*Mhz19::encode_detection_range<Mhz19Variant::Mhz19B>(2000) ==
              Mhz19Frame{0xFF, 0x01, 0x99, 0, 0, 0, 0x07, 0xD0, 0x8F});
static_assert(*Mhz19::encode_detection_range<Mhz19Variant::Mhz19B>(10000) ==
              Mhz19Frame{0xFF, 0x01, 0x99, 0, 0, 0, 0x27, 0x10, 0x2F});
static_assert((*Mhz19::encode_detection_range<Mhz19Variant::Mhz19B>(5000))[6] ==
              0x13);
static_assert(Mhz19::encode_detection_range<Mhz19Variant::Mhz19B>(3000)
                  .error() == Mhz19Error::OutOfRange);
static_assert(Mhz19::encode_span_calibration<Mhz19Variant::Mhz19B>(0).error() ==
              Mhz19Error::OutOfRange);

// The reply example, 544 ppm.
constexpr Mhz19Frame kReply{0xFF, 0x86, 0x02, 0x20, 0, 0, 0, 0, 0x58};
static_assert(Mhz19::checksum(kReply) == 0x58);
static_assert(*Mhz19::decode_reading(kReply).co2_ppm == 544);
static_assert(Mhz19::decode_reading(kReply).raw[8] == 0x58);

std::vector<Mhz19Values> feed(Mhz19Parser &parser, const Bytes &bytes) {
  std::vector<Mhz19Values> values;
  for (const auto byte : bytes)
    if (const auto reading = parser.push(byte))
      values.push_back(*reading);
  return values;
}

Bytes reply_for(std::uint16_t ppm, std::uint8_t extra = 0) {
  Mhz19Frame frame{0xFF,
                   0x86,
                   static_cast<std::uint8_t>(ppm >> 8),
                   static_cast<std::uint8_t>(ppm & 0xFFu),
                   extra,
                   0,
                   0,
                   0,
                   0};
  frame[8] = Mhz19::checksum(frame);
  return Bytes(frame.begin(), frame.end());
}

void parse_reply() {
  Mhz19Parser parser;
  auto values = feed(parser, {0xFF, 0x86, 0x02, 0x20, 0, 0, 0, 0, 0x58});
  CHECK(values.size() == 1 && *values[0].co2_ppm == 544);
  // Undocumented bytes 4 to 7 are kept, not read.
  values = feed(parser, reply_for(500, 0x47));
  CHECK(values.size() == 1 && *values[0].co2_ppm == 500);
  CHECK(values[0].raw[4] == 0x47);
  // Two frames back to back.
  Bytes two = reply_for(400);
  const Bytes second = reply_for(10000);
  two.insert(two.end(), second.begin(), second.end());
  values = feed(parser, two);
  CHECK(values.size() == 2 && *values[1].co2_ppm == 10000);
  CHECK(parser.checksum_failures() == 0 && parser.format_failures() == 0);
}

void checksum_failure_and_resync() {
  Mhz19Parser parser;
  // A bad checksum, then a good frame.
  Bytes bytes{0xFF, 0x86, 0x02, 0x20, 0, 0, 0, 0, 0x59};
  const Bytes good = reply_for(800);
  bytes.insert(bytes.end(), good.begin(), good.end());
  const auto values = feed(parser, bytes);
  CHECK(values.size() == 1 && *values[0].co2_ppm == 800);
  CHECK(parser.checksum_failures() == 1);

  // Noise, a stray 0xFF and an echo of our own request before a reply.
  Mhz19Parser noisy;
  Bytes line{0x00, 0xFF, 0x12};
  const auto request = Mhz19::encode_read_co2();
  line.insert(line.end(), request.begin(), request.end());
  const Bytes reply = reply_for(612);
  line.insert(line.end(), reply.begin(), reply.end());
  const auto clean = feed(noisy, line);
  CHECK(clean.size() == 1 && *clean[0].co2_ppm == 612);
  CHECK(noisy.format_failures() > 0);

  // A reply that hides a 0xFF 0x86 in its body is not split there.
  Mhz19Parser inner;
  const auto tricky = feed(inner, reply_for(0xFF86));
  CHECK(tricky.size() == 1 && *tricky[0].co2_ppm == 0xFF86);

  // reset() forgets half a frame.
  Mhz19Parser half;
  CHECK(feed(half, {0xFF, 0x86, 0x02}).empty());
  half.reset();
  CHECK(feed(half, reply_for(450)).size() == 1);
}

void error_names() {
  for (int i = 1; i <= 2; ++i)
    CHECK(std::strcmp(codecs::mhz19_error_name(static_cast<Mhz19Error>(i)),
                      "unknown") != 0);
  CHECK(std::strcmp(codecs::mhz19_error_name(static_cast<Mhz19Error>(3)),
                    "unknown") == 0);
}

} // namespace

int main() {
  parse_reply();
  checksum_failure_and_resync();
  error_names();
  return 0;
}
