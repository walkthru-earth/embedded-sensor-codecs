// The Senseair S8 Modbus encoder and reply parser. Frames come from
// Senseair TDE2067 revision 3, appendix A, CRC bytes included. The SCD30
// Interface Description version 1.0 D1 section 1.4.3 Modbus examples check
// the CRC against a second vendor.

#include "embedded_sensor_codecs/senseair_s8.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::SenseairS8;
using codecs::SenseairS8Error;
using codecs::SenseairS8Frame;
using codecs::SenseairS8Parser;
using codecs::SenseairS8Reply;
using codecs::SenseairS8ReplyKind;
using codecs::SenseairS8Status;
using codecs::SenseairS8Variant;
using Bytes = std::vector<std::uint8_t>;

static_assert(static_cast<int>(SenseairS8Variant::S8) == 1);
static_assert(codecs::senseair_s8_variant_name(SenseairS8Variant::S8) == "s8");
static_assert(codecs::senseair_s8_variant_name(
                  static_cast<SenseairS8Variant>(0)) == "unknown");
static_assert(codecs::senseair_s8_capabilities(SenseairS8Variant::S8).co2_ppm);
static_assert(
    !codecs::senseair_s8_capabilities(static_cast<SenseairS8Variant>(9))
         .co2_ppm);

// The Modbus CRC on both vendors' examples, low byte first on the wire.
constexpr std::array<std::uint8_t, 6> kReadCo2Body{0xFE, 0x04, 0x00,
                                                   0x03, 0x00, 0x01};
static_assert(codecs::modbus_rtu_crc16(kReadCo2Body) == 0xC5D5);
constexpr std::array<std::uint8_t, 6> kScd30Interval{0x61, 0x06, 0x00,
                                                     0x25, 0x00, 0x02};
static_assert(codecs::modbus_rtu_crc16(kScd30Interval) == 0x6010);
constexpr std::array<std::uint8_t, 5> kScd30Reply{0x61, 0x03, 0x02, 0x00, 0x02};
static_assert(codecs::modbus_rtu_crc16(kScd30Reply) == 0x8DB9);

// Every request in TDE2067 appendix A.
static_assert(*SenseairS8::encode_read_co2() ==
              SenseairS8Frame{0xFE, 0x04, 0x00, 0x03, 0x00, 0x01, 0xD5, 0xC5});
static_assert(*SenseairS8::encode_read_input_registers<1>(0xFE, 0) ==
              SenseairS8Frame{0xFE, 0x04, 0x00, 0x00, 0x00, 0x01, 0x25, 0xC5});
static_assert(*SenseairS8::encode_read_values() ==
              SenseairS8Frame{0xFE, 0x04, 0x00, 0x00, 0x00, 0x04, 0xE5, 0xC6});
static_assert(*SenseairS8::encode_clear_acknowledgement() ==
              SenseairS8Frame{0xFE, 0x06, 0x00, 0x00, 0x00, 0x00, 0x9D, 0xC5});
static_assert(*SenseairS8::encode_background_calibration() ==
              SenseairS8Frame{0xFE, 0x06, 0x00, 0x01, 0x7C, 0x06, 0x6C, 0xC7});
static_assert(*SenseairS8::encode_read_acknowledgement() ==
              SenseairS8Frame{0xFE, 0x03, 0x00, 0x00, 0x00, 0x01, 0x90, 0x05});
static_assert(*SenseairS8::encode_read_abc_period() ==
              SenseairS8Frame{0xFE, 0x03, 0x00, 0x1F, 0x00, 0x01, 0xA1, 0xC3});
static_assert(*SenseairS8::encode_set_abc_period_hours(0) ==
              SenseairS8Frame{0xFE, 0x06, 0x00, 0x1F, 0x00, 0x00, 0xAC, 0x03});
static_assert(*SenseairS8::encode_set_abc_period_hours(180) ==
              SenseairS8Frame{0xFE, 0x06, 0x00, 0x1F, 0x00, 0xB4, 0xAC, 0x74});
// Not in the appendix, the CRC comes from the function above.
static_assert(*SenseairS8::encode_identify() ==
              SenseairS8Frame{0xFE, 0x04, 0x00, 0x19, 0x00, 0x06, 0xB5, 0xC0});
static_assert((*SenseairS8::encode_zero_calibration())[5] == 0x07);
static_assert((*SenseairS8::encode_read_co2(0x01))[0] == 0x01);

// Addresses and register ranges, TDE2067 section 4.2 and section 6.
static_assert(SenseairS8::encode_read_co2(0).error() ==
              SenseairS8Error::OutOfRange);
static_assert(SenseairS8::encode_read_co2(248).error() ==
              SenseairS8Error::OutOfRange);
static_assert(SenseairS8::encode_read_co2(0xFF).error() ==
              SenseairS8Error::OutOfRange);
static_assert(SenseairS8::encode_read_co2(247).has_value());
static_assert(
    SenseairS8::encode_read_input_registers<1>(0xFE, 0x1F).has_value());
static_assert(SenseairS8::encode_read_input_registers<2>(0xFE, 0x1F).error() ==
              SenseairS8Error::OutOfRange);
static_assert(SenseairS8::encode_read_input_registers<1>(0xFE, 0x20).error() ==
              SenseairS8Error::OutOfRange);
static_assert(
    SenseairS8::encode_read_holding_registers<6>(0xFE, 0x1A).has_value());
static_assert(SenseairS8::encode_write_register(0xFE, 0x20, 0).error() ==
              SenseairS8Error::OutOfRange);

static_assert(SenseairS8::has_status(0x0021, SenseairS8Status::FatalError));
static_assert(SenseairS8::has_status(0x0021, SenseairS8Status::OutOfRange));
static_assert(!SenseairS8::has_status(0x0021, SenseairS8Status::MemoryError));

// Feeds bytes and returns every reply in order.
std::vector<SenseairS8Reply> feed(SenseairS8Parser &parser,
                                  const Bytes &bytes) {
  std::vector<SenseairS8Reply> replies;
  for (const auto byte : bytes)
    if (const auto reply = parser.push(byte))
      replies.push_back(*reply);
  return replies;
}

Bytes with_crc(Bytes body) {
  const auto crc = codecs::modbus_rtu_crc16(body);
  body.push_back(static_cast<std::uint8_t>(crc & 0xFFu));
  body.push_back(static_cast<std::uint8_t>(crc >> 8));
  return body;
}

void appendix_replies() {
  SenseairS8Parser parser;
  // Read CO2, 400 ppm.
  auto replies = feed(parser, {0xFE, 0x04, 0x02, 0x01, 0x90, 0xAC, 0xD8});
  CHECK(replies.size() == 1);
  CHECK(replies[0].kind == SenseairS8ReplyKind::Registers);
  CHECK(replies[0].address == 0xFE && replies[0].function == 0x04);
  CHECK(*SenseairS8::decode_co2_ppm(replies[0]) == 400);

  // Meter status, no error.
  replies = feed(parser, {0xFE, 0x04, 0x02, 0x00, 0x00, 0xAD, 0x24});
  CHECK(replies.size() == 1 && replies[0].registers[0] == 0);

  // Input registers 1 to 4.
  replies = feed(parser, {0xFE, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                          0x01, 0x90, 0x16, 0xE6});
  CHECK(replies.size() == 1);
  const auto values = SenseairS8::decode_values(replies[0]);
  CHECK(values.has_value());
  CHECK(values->meter_status == 0 && values->output_status == 0);
  CHECK(*values->co2_ppm == 400);
  CHECK((values->raw == std::array<std::uint16_t, 4>{0, 0, 0, 0x0190}));

  // Write echoes, clear acknowledgement and background calibration.
  replies = feed(parser, {0xFE, 0x06, 0x00, 0x00, 0x00, 0x00, 0x9D, 0xC5, 0xFE,
                          0x06, 0x00, 0x01, 0x7C, 0x06, 0x6C, 0xC7});
  CHECK(replies.size() == 2);
  CHECK(replies[0].kind == SenseairS8ReplyKind::WriteEcho);
  CHECK(
      SenseairS8::check_write_echo(replies[0], SenseairS8::kAcknowledgement, 0)
          .has_value());
  CHECK(SenseairS8::check_write_echo(replies[1], SenseairS8::kSpecialCommand,
                                     SenseairS8::kBackgroundCalibration)
            .has_value());
  CHECK(fails_with(SenseairS8::check_write_echo(replies[1],
                                                SenseairS8::kSpecialCommand,
                                                SenseairS8::kZeroCalibration),
                   SenseairS8Error::UnexpectedReply));

  // Acknowledgement register with bit 5 set.
  replies = feed(parser, {0xFE, 0x03, 0x02, 0x00, 0x20, 0xAD, 0x88});
  CHECK(replies.size() == 1);
  const auto ack = SenseairS8::decode_holding_register(replies[0]);
  CHECK(ack && (*ack & SenseairS8::kAckBackgroundCalibration) != 0);
  CHECK((*ack & SenseairS8::kAckZeroCalibration) == 0);

  // ABC period 180 h.
  replies = feed(parser, {0xFE, 0x03, 0x02, 0x00, 0xB4, 0xAC, 0x27});
  CHECK(replies.size() == 1);
  CHECK(*SenseairS8::decode_holding_register(replies[0]) == 180);

  CHECK(parser.crc_failures() == 0 && parser.format_failures() == 0);
}

void identify() {
  SenseairS8Parser parser;
  const auto replies =
      feed(parser, with_crc({0xFE, 0x04, 0x0C, 0x00, 0x01, 0x23, 0x45, 0x00,
                             0x02, 0x01, 0x05, 0x0A, 0x0B, 0x0C, 0x0D}));
  CHECK(replies.size() == 1);
  const auto identity = SenseairS8::identify(replies[0]);
  CHECK(identity.has_value());
  CHECK(identity->variant == SenseairS8Variant::S8);
  CHECK(identity->sensor_type_id == 0x012345);
  CHECK(identity->memory_map_version == 2);
  CHECK(identity->firmware_main == 1 && identity->firmware_sub == 5);
  CHECK(identity->serial_number == 0x0A0B0C0D);
  // The high byte of IR26 is not part of the type id.
  const auto high =
      feed(parser, with_crc({0xFE, 0x04, 0x0C, 0xFF, 0x01, 0x23, 0x45, 0x00,
                             0x02, 0x01, 0x05, 0x0A, 0x0B, 0x0C, 0x0D}));
  CHECK(high.size() == 1);
  CHECK(SenseairS8::identify(high[0])->sensor_type_id == 0x012345);
}

void wrong_replies() {
  SenseairS8Parser parser;
  // An exception reply, illegal data address on function 4.
  auto replies = feed(parser, with_crc({0xFE, 0x84, 0x02}));
  CHECK(replies.size() == 1);
  CHECK(replies[0].kind == SenseairS8ReplyKind::Exception);
  CHECK(replies[0].function == 0x04);
  CHECK(replies[0].exception_code == SenseairS8::kIllegalDataAddress);
  CHECK(fails_with(SenseairS8::decode_values(replies[0]),
                   SenseairS8Error::Exception));
  CHECK(
      fails_with(SenseairS8::identify(replies[0]), SenseairS8Error::Exception));
  CHECK(fails_with(SenseairS8::check_write_echo(replies[0], 0, 0),
                   SenseairS8Error::Exception));

  // A good frame that answers another request.
  replies = feed(parser, {0xFE, 0x04, 0x02, 0x01, 0x90, 0xAC, 0xD8});
  CHECK(fails_with(SenseairS8::decode_values(replies[0]),
                   SenseairS8Error::UnexpectedReply));
  CHECK(fails_with(SenseairS8::identify(replies[0]),
                   SenseairS8Error::UnexpectedReply));
  CHECK(fails_with(SenseairS8::decode_holding_register(replies[0]),
                   SenseairS8Error::UnexpectedReply));
  CHECK(fails_with(SenseairS8::check_write_echo(replies[0], 3, 1),
                   SenseairS8Error::UnexpectedReply));
}

void crc_failure_and_resync() {
  SenseairS8Parser parser;
  // A flipped CRC byte, then a good frame. The bad one is dropped.
  const auto replies = feed(parser, {0xFE, 0x04, 0x02, 0x01, 0x90, 0xAC, 0xD9,
                                     0xFE, 0x04, 0x02, 0x01, 0x90, 0xAC, 0xD8});
  CHECK(replies.size() == 1);
  CHECK(*SenseairS8::decode_co2_ppm(replies[0]) == 400);
  CHECK(parser.crc_failures() == 1);

  // A real frame that starts inside a candidate whose CRC fails. The
  // candidate FE 04 02 13 FE 04 02 holds the first 3 bytes of the real
  // frame. Only dropping one byte, never the whole candidate, finds it.
  SenseairS8Parser overlap;
  const auto inside = feed(overlap, {0xFE, 0x04, 0x02, 0x13, 0xFE, 0x04, 0x02,
                                     0x01, 0x90, 0xAC, 0xD8});
  CHECK(inside.size() == 1);
  CHECK(*SenseairS8::decode_co2_ppm(inside[0]) == 400);
  CHECK(overlap.crc_failures() == 1);

  // Line noise before a frame.
  SenseairS8Parser noisy;
  const auto clean = feed(noisy, {0x00, 0x13, 0xFE, 0x77, 0xFE, 0x04, 0x02,
                                  0x01, 0x90, 0xAC, 0xD8});
  CHECK(clean.size() == 1);
  CHECK(noisy.format_failures() == 4);

  // A byte count that no reply carries.
  SenseairS8Parser odd;
  CHECK(feed(odd, {0xFE, 0x04, 0x03}).empty());
  CHECK(odd.format_failures() >= 1);
  CHECK(feed(odd, {0xFE, 0x04, 0x12}).empty()); // 9 registers
}

void address_filter_and_reset() {
  SenseairS8Parser parser(0x01);
  // A reply from another address is not returned.
  CHECK(feed(parser, {0xFE, 0x04, 0x02, 0x01, 0x90, 0xAC, 0xD8}).empty());
  const auto replies = feed(parser, with_crc({0x01, 0x04, 0x02, 0x01, 0x90}));
  CHECK(replies.size() == 1 && replies[0].address == 0x01);

  // reset() forgets half a frame.
  SenseairS8Parser half;
  CHECK(feed(half, {0xFE, 0x04, 0x02, 0x01}).empty());
  half.reset();
  CHECK(feed(half, {0xFE, 0x04, 0x02, 0x01, 0x90, 0xAC, 0xD8}).size() == 1);
}

void error_names() {
  for (int i = 1; i <= 3; ++i)
    CHECK(std::strcmp(
              codecs::senseair_s8_error_name(static_cast<SenseairS8Error>(i)),
              "unknown") != 0);
  CHECK(std::strcmp(
            codecs::senseair_s8_error_name(static_cast<SenseairS8Error>(4)),
            "unknown") == 0);
}

} // namespace

int main() {
  appendix_replies();
  identify();
  wrong_replies();
  crc_failure_and_resync();
  address_filter_and_reset();
  error_names();
  return 0;
}
