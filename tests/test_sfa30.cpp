// The SFA30 driver on a fake I2C bus and the SHDLC codec on byte streams.
// Byte values come from the SFA30 datasheet version 1.3, section 4, and the
// SFA30 I2C interface note version 1.0, section 2. Every UART frame here is
// one of the datasheet's example frames unless its comment says otherwise.

#include "embedded_sensor_codecs/sfa30.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Sfa30;
using codecs::Sfa30Error;
using codecs::Sfa30Io;
using codecs::Sfa30Uart;
using codecs::Sfa30UartFrame;
using codecs::Sfa30UartParser;
using codecs::Sfa30Variant;
using Bytes = std::vector<std::uint8_t>;

static_assert(std::to_underlying(Sfa30Variant::Sfa30) == 1);
static_assert(codecs::sfa30_variant_name(Sfa30Variant::Sfa30) == "sfa30");
static_assert(codecs::sfa30_variant_name(static_cast<Sfa30Variant>(0)) ==
              "unknown");
static_assert(Sfa30::kAddresses.size() == 1 && Sfa30::kAddresses[0] == 0x5D);
static_assert(codecs::sfa30_capabilities(Sfa30Variant::Sfa30).hcho_ppb);
static_assert(
    codecs::sfa30_capabilities(Sfa30Variant::Sfa30).relative_humidity_percent);
static_assert(codecs::sfa30_capabilities(Sfa30Variant::Sfa30).temperature_c);
static_assert(!codecs::sfa30_capabilities(static_cast<Sfa30Variant>(0))
                   .hcho_ppb);

// Datasheet 4.2 figure 4 and table 10. Address 0, command 0, length 2, data
// 0x01 0x01 sums to 0x04, inverted 0xFB.
static_assert(Sfa30Uart::checksum(std::array<std::uint8_t, 5>{
                  0x00, 0x00, 0x02, 0x01, 0x01}) == 0xFB);

template <std::size_t N>
constexpr bool same(const codecs::Sfa30UartRequest<N> &request,
                    std::initializer_list<std::uint8_t> expected) {
  if (request.size != expected.size())
    return false;
  std::size_t i = 0;
  for (const std::uint8_t byte : expected)
    if (request.bytes[i++] != byte)
      return false;
  return true;
}

// The MOSI example frames of 4.3.1 to 4.3.5, built at compile time.
static_assert(same(Sfa30Uart::start_measurement(),
                   {0x7E, 0x00, 0x00, 0x01, 0x00, 0xFE, 0x7E}));
static_assert(same(Sfa30Uart::stop_measurement(),
                   {0x7E, 0x00, 0x01, 0x00, 0xFE, 0x7E}));
static_assert(same(Sfa30Uart::read_measured_values(),
                   {0x7E, 0x00, 0x03, 0x01, 0x02, 0xF9, 0x7E}));
static_assert(same(Sfa30Uart::read_device_marking(),
                   {0x7E, 0x00, 0xD0, 0x01, 0x06, 0x28, 0x7E}));
static_assert(same(Sfa30Uart::device_reset(),
                   {0x7E, 0x00, 0xD3, 0x00, 0x2C, 0x7E}));

// Table 9 example. Data 0x43 0x11 0x7F goes out as 0x43 0x7D 0x31 0x7F.
// Command 0x05 is made up, the checksum is ~(0x05 + 0x03 + 0x43 + 0x11 +
// 0x7F) = ~0xDB = 0x24.
static_assert(same(Sfa30Uart::encode(0x05, std::array<std::uint8_t, 3>{
                                               0x43, 0x11, 0x7F}),
                   {0x7E, 0x00, 0x05, 0x03, 0x43, 0x7D, 0x31, 0x7F, 0x24,
                    0x7E}));
// Every stuffed byte. Data 0x7E
// 0x7D 0x13 0x11 with command 0x00 sums to 0x04 + 0x7E + 0x7D + 0x13 + 0x11
// = 0x123, LSB 0x23, inverted 0xDC.
static_assert(same(Sfa30Uart::encode(0x00, std::array<std::uint8_t, 4>{
                                               0x7E, 0x7D, 0x13, 0x11}),
                   {0x7E, 0x00, 0x00, 0x04, 0x7D, 0x5E, 0x7D, 0x5D, 0x7D,
                    0x33, 0x7D, 0x31, 0xDC, 0x7E}));
// Checksum 0x7E is stuffed. Command 0x81 with no data, ~0x81 = 0x7E.
static_assert(same(Sfa30Uart::encode(0x81, std::array<std::uint8_t, 0>{}),
                   {0x7E, 0x00, 0x81, 0x00, 0x7D, 0x5E, 0x7E}));

// I2C decode at compile time, the values of the datasheet UART example.
static_assert(*Sfa30::decode_values({0x0063, 0x109A, 0x11BE}).hcho_ppb ==
              19.8f);
static_assert(
    *Sfa30::decode_values({0x0063, 0x109A, 0x11BE}).relative_humidity_percent ==
    42.5f);
static_assert(*Sfa30::decode_values({0x0063, 0x109A, 0x11BE}).temperature_c ==
              22.71f);
// Two's complement, -400 / 200 = -2 C.
static_assert(*Sfa30::decode_values({0, 0, 0xFE70}).temperature_c == -2.0f);
static_assert(Sfa30::decode_values({0, 0, 0xFE70}).raw[2] == -400);

// The datasheet UART replies.
const Bytes kValuesReply{0x7E, 0x00, 0x03, 0x00, 0x06, 0x00, 0x63,
                         0x10, 0x9A, 0x7D, 0x31, 0xBE, 0x1A, 0x7E};
const Bytes kMarkingReply{0x7E, 0x00, 0xD0, 0x00, 0x7D, 0x31, 0x32, 0x30,
                          0x33, 0x36, 0x35, 0x43, 0x36, 0x32, 0x39, 0x46,
                          0x30, 0x37, 0x33, 0x42, 0x45, 0x31, 0x00, 0xA2,
                          0x7E};
const Bytes kStartReply{0x7E, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x7E};
const Bytes kStopReply{0x7E, 0x00, 0x01, 0x00, 0x00, 0xFE, 0x7E};
const Bytes kResetReply{0x7E, 0x00, 0xD3, 0x00, 0x00, 0x2C, 0x7E};
// Not in the datasheet. Read Measured Values before the first result, state
// 0x20 (4.3.3), checksum ~(0x03 + 0x20) = 0xDC.
const Bytes kNoDataReply{0x7E, 0x00, 0x03, 0x20, 0x00, 0xDC, 0x7E};
// Not in the datasheet. Stop while idle, state 0x43 (4.3.2), ~0x44 = 0xBB.
const Bytes kNotAllowedReply{0x7E, 0x00, 0x01, 0x43, 0x00, 0xBB, 0x7E};

// Feeds every byte and collects the frames.
std::vector<Sfa30UartFrame> feed(Sfa30UartParser &parser, const Bytes &bytes) {
  std::vector<Sfa30UartFrame> frames;
  for (const std::uint8_t byte : bytes)
    if (auto frame = parser.push(byte))
      frames.push_back(*frame);
  return frames;
}

Bytes join(std::initializer_list<Bytes> parts) {
  Bytes out;
  for (const auto &part : parts)
    out.insert(out.end(), part.begin(), part.end());
  return out;
}

void uart_values_and_marking() {
  Sfa30UartParser parser;
  const auto values_frames = feed(parser, kValuesReply);
  CHECK(values_frames.size() == 1);
  const auto &frame = values_frames[0];
  CHECK(frame.address == 0 && frame.command == 0x03 && frame.state == 0);
  CHECK(frame.length == 6 && frame.data[4] == 0x11);
  const auto values = Sfa30Uart::decode_values(frame);
  CHECK(values.has_value());
  CHECK(*values->hcho_ppb == 19.8f);
  CHECK(*values->relative_humidity_percent == 42.5f);
  CHECK(*values->temperature_c == 22.71f);
  CHECK(values->raw[0] == 99 && values->raw[1] == 4250 &&
        values->raw[2] == 4542);

  const auto marking_frames = feed(parser, kMarkingReply);
  CHECK(marking_frames.size() == 1);
  const auto identity = Sfa30Uart::identify(marking_frames[0]);
  CHECK(identity.has_value());
  CHECK(identity->variant == Sfa30Variant::Sfa30);
  CHECK(identity->marking.view() == "20365C629F073BE1");
  CHECK(std::strcmp(identity->marking.c_str(), "20365C629F073BE1") == 0);
  CHECK(parser.checksum_failures() == 0 && parser.framing_failures() == 0);
}

void uart_acks_and_states() {
  Sfa30UartParser parser;
  const auto frames =
      feed(parser, join({kStartReply, kStopReply, kResetReply, kNoDataReply,
                         kNotAllowedReply}));
  CHECK(frames.size() == 5);
  CHECK(Sfa30Uart::check_ack(frames[0], Sfa30Uart::kStartMeasurement));
  CHECK(Sfa30Uart::check_ack(frames[1], Sfa30Uart::kStopMeasurement));
  CHECK(Sfa30Uart::check_ack(frames[2], Sfa30Uart::kDeviceReset));
  CHECK(fails_with(Sfa30Uart::check_ack(frames[0], Sfa30Uart::kStopMeasurement),
                   Sfa30Error::WrongCommand));
  CHECK(fails_with(Sfa30Uart::decode_values(frames[3]), Sfa30Error::NoData));
  CHECK(fails_with(Sfa30Uart::check_ack(frames[4], Sfa30Uart::kStopMeasurement),
                   Sfa30Error::DeviceError));
  CHECK(frames[4].state == Sfa30Uart::kCodeNotAllowedNow);
  CHECK(fails_with(Sfa30Uart::decode_values(frames[0]),
                   Sfa30Error::WrongCommand));
  CHECK(fails_with(Sfa30Uart::decode_marking(frames[1]),
                   Sfa30Error::WrongCommand));
  // The slave address is always 0 (4.2). Not in the datasheet, the values
  // reply with address 1, checksum ~(0x01 + 0x1E5) = ~0xE6 = 0x19.
  Sfa30UartParser other;
  Bytes from_one = kValuesReply;
  from_one[1] = 0x01;
  from_one[12] = 0x19;
  const auto addressed = feed(other, from_one);
  CHECK(addressed.size() == 1 && addressed[0].address == 1);
  CHECK(fails_with(Sfa30Uart::decode_values(addressed[0]),
                   Sfa30Error::WrongAddress));
  Sfa30UartFrame ack_from_one = frames[0];
  ack_from_one.address = 1;
  CHECK(fails_with(
      Sfa30Uart::check_ack(ack_from_one, Sfa30Uart::kStartMeasurement),
      Sfa30Error::WrongAddress));
  CHECK(std::strcmp(codecs::sfa30_error_name(Sfa30Error::WrongAddress),
                    "wrong-address") == 0);

  // The error flag with the no data code is a device error.
  Sfa30UartFrame flagged = frames[3];
  flagged.state = Sfa30Uart::kStateErrorFlag | Sfa30Uart::kCodeNoData;
  CHECK(fails_with(Sfa30Uart::decode_values(flagged), Sfa30Error::DeviceError));
  // Wrong data lengths.
  Sfa30UartFrame short_values = frames[3];
  short_values.state = 0;
  short_values.length = 4;
  CHECK(fails_with(Sfa30Uart::decode_values(short_values),
                   Sfa30Error::BadLength));
  Sfa30UartFrame ack_with_data = frames[0];
  ack_with_data.length = 1;
  CHECK(fails_with(
      Sfa30Uart::check_ack(ack_with_data, Sfa30Uart::kStartMeasurement),
      Sfa30Error::BadLength));
  Sfa30UartFrame empty_marking{.address = 0,
                               .command = Sfa30Uart::kReadDeviceInformation,
                               .state = 0,
                               .length = 0,
                               .data = {}};
  CHECK(fails_with(Sfa30Uart::decode_marking(empty_marking),
                   Sfa30Error::BadLength));
  empty_marking.length = 33;
  CHECK(fails_with(Sfa30Uart::decode_marking(empty_marking),
                   Sfa30Error::BadLength));
  // A marking of only a NUL, or with no NUL, or with a control byte.
  empty_marking.length = 1;
  CHECK(fails_with(Sfa30Uart::decode_marking(empty_marking),
                   Sfa30Error::BadText));
  empty_marking.length = 2;
  empty_marking.data[0] = 'A';
  empty_marking.data[1] = 'B';
  CHECK(fails_with(Sfa30Uart::decode_marking(empty_marking),
                   Sfa30Error::BadText));
  empty_marking.data[1] = 0x09;
  CHECK(fails_with(Sfa30Uart::decode_marking(empty_marking),
                   Sfa30Error::BadText));
}

void uart_stream_resynchronizes() {
  // Noise before the first flag, a frame split byte by byte, back to back
  // frames whose stop and start flags touch, and repeated flags.
  Sfa30UartParser parser;
  CHECK(feed(parser, {0x00, 0x11, 0xFF, 0x13}).empty());
  CHECK(parser.framing_failures() == 0);
  const auto frames = feed(
      parser, join({{0x7E}, kStartReply, kValuesReply, {0x7E, 0x7E}, kStopReply}));
  CHECK(frames.size() == 3);
  CHECK(frames[0].command == 0x00 && frames[1].command == 0x03 &&
        frames[2].command == 0x01);
  CHECK(parser.framing_failures() == 0 && parser.checksum_failures() == 0);

  // A bad checksum, then a good frame.
  Bytes bad = kValuesReply;
  bad[12] = 0x1B;
  const auto after_bad = feed(parser, join({bad, kStopReply}));
  CHECK(after_bad.size() == 1 && after_bad[0].command == 0x01);
  CHECK(parser.checksum_failures() == 1);

  // A changed data byte is a checksum failure too.
  Bytes flipped = kValuesReply;
  flipped[6] = 0x64;
  CHECK(feed(parser, flipped).empty());
  CHECK(parser.checksum_failures() == 2);

  // Length byte 7 with 6 data bytes.
  Bytes wrong_length = kValuesReply;
  wrong_length[4] = 0x07;
  CHECK(feed(parser, join({wrong_length, kStartReply})).size() == 1);
  CHECK(parser.framing_failures() == 1);

  // An escape followed by a byte table 9 does not list.
  CHECK(feed(parser, join({{0x7E, 0x00, 0x7D, 0x40, 0x00, 0x7E},
                           kStartReply}))
            .size() == 1);
  CHECK(parser.framing_failures() == 2);

  // A bare 0x11 inside a frame.
  CHECK(feed(parser, join({{0x7E, 0x00, 0x11, 0x00, 0x00, 0xEE, 0x7E},
                           kStartReply}))
            .size() == 1);
  CHECK(parser.framing_failures() == 3);

  // An escape right before the stop flag, and a frame too short to hold a
  // header and a checksum.
  CHECK(feed(parser, {0x7E, 0x00, 0x7D, 0x7E}).empty());
  CHECK(parser.framing_failures() == 4);
  CHECK(feed(parser, {0x00, 0x01, 0x7E}).empty());
  CHECK(parser.framing_failures() == 5);

  // More than a frame can hold, then a good frame.
  Bytes flood{0x7E};
  flood.insert(flood.end(), 300, 0x20);
  const auto after_flood = feed(parser, join({flood, kStartReply}));
  CHECK(after_flood.size() == 1 && after_flood[0].command == 0x00);
  CHECK(parser.framing_failures() == 6);
}

// The same flood in a constant expression. A capacity check that let one
// byte more in would write past the buffer, which is undefined behaviour,
// and the compiler refuses undefined behaviour in a constant expression.
// 261 bytes is one more than the 260 the buffer holds.
constexpr bool flood_is_dropped(std::size_t bytes) {
  Sfa30UartParser parser;
  (void)parser.push(0x7E);
  for (std::size_t i = 0; i < bytes; ++i)
    (void)parser.push(0x20);
  return parser.framing_failures() == 1;
}
static_assert(flood_is_dropped(261));
static_assert(flood_is_dropped(300));
static_assert(!flood_is_dropped(260));

void uart_largest_frame() {
  // 255 data bytes, the most the length byte allows, round trips through
  // the encoder and the parser. A MISO frame has a state byte, so build one
  // by hand from the same rules.
  std::array<std::uint8_t, 255> data{};
  for (std::size_t i = 0; i < data.size(); ++i)
    data[i] = static_cast<std::uint8_t>(i);
  Bytes content{0x00, 0x42, 0x00, 0xFF};
  content.insert(content.end(), data.begin(), data.end());
  content.push_back(Sfa30Uart::checksum(content));
  Bytes wire{0x7E};
  for (const std::uint8_t byte : content) {
    if (Sfa30Uart::needs_stuffing(byte)) {
      wire.push_back(0x7D);
      wire.push_back(static_cast<std::uint8_t>(byte ^ 0x20));
    } else {
      wire.push_back(byte);
    }
  }
  wire.push_back(0x7E);
  Sfa30UartParser parser;
  const auto frames = feed(parser, wire);
  CHECK(frames.size() == 1);
  CHECK(frames[0].length == 255 && frames[0].view().size() == 255);
  CHECK(frames[0].data[0x7E] == 0x7E && frames[0].data[254] == 254);

  const auto request = Sfa30Uart::encode(0x42, data);
  CHECK(request.size <= request.bytes.size());
  CHECK(request.bytes[0] == 0x7E && request.bytes[request.size - 1] == 0x7E);
}

void put_word(Bytes &out, std::uint16_t word) {
  const std::array<std::uint8_t, 2> data{static_cast<std::uint8_t>(word >> 8),
                                         static_cast<std::uint8_t>(word)};
  out.push_back(data[0]);
  out.push_back(data[1]);
  out.push_back(codecs::sensirion_crc8(data));
}

Bytes marking_words(std::string_view text, std::size_t total = 32) {
  Bytes chars(text.begin(), text.end());
  chars.resize(total, 0x00);
  Bytes out;
  for (std::size_t i = 0; i < chars.size(); i += 2)
    put_word(out, static_cast<std::uint16_t>((chars[i] << 8) | chars[i + 1]));
  return out;
}

struct FakeBus {
  std::vector<Bytes> writes;
  std::vector<std::uint32_t> delays;
  std::deque<Bytes> replies;
  int reads = 0;
  bool nack_write = false;
  bool nack_read = false;
  int corrupt_byte = -1;

  Sfa30Io io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }
  void reply(std::initializer_list<std::uint16_t> words) {
    Bytes bytes;
    for (const auto word : words)
      put_word(bytes, word);
    replies.push_back(bytes);
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == 0x5D);
    bus.writes.emplace_back(data.begin(), data.end());
    return !bus.nack_write;
  }
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == 0x5D);
    ++bus.reads;
    if (bus.nack_read)
      return false;
    CHECK(!bus.replies.empty());
    auto bytes = bus.replies.front();
    bus.replies.pop_front();
    if (bytes.size() < data.size())
      return false;
    CHECK(bytes.size() == data.size());
    if (bus.corrupt_byte >= 0) {
      bytes[static_cast<std::size_t>(bus.corrupt_byte)] ^= 0x01;
      bus.corrupt_byte = -1;
    }
    std::memcpy(data.data(), bytes.data(), bytes.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    static_cast<FakeBus *>(context)->delays.push_back(milliseconds);
  }
};

void i2c_identify() {
  FakeBus bus;
  Sfa30 sensor(bus.io());
  bus.replies.push_back(marking_words("20365C629F073BE1"));
  const auto identity = sensor.identify();
  CHECK(identity.has_value());
  CHECK(identity->variant == Sfa30Variant::Sfa30);
  CHECK(identity->marking.view() == "20365C629F073BE1");
  // One read only transaction, I2C note 2.6.4, with the 5 ms wait of 2.4.2.
  CHECK((bus.writes == std::vector<Bytes>{{0xD0, 0x60}}));
  CHECK((bus.delays == std::vector<std::uint32_t>{5}));
  CHECK(bus.reads == 1);

  // A 31 character marking with its NUL fills all 32 bytes.
  bus.replies.push_back(marking_words("ABCDEFGHIJKLMNOPQRSTUVWXYZ01234"));
  const auto longest = sensor.device_marking();
  CHECK(longest && longest->size == 31);
  // 32 characters leave no room for the NUL.
  bus.replies.push_back(marking_words("ABCDEFGHIJKLMNOPQRSTUVWXYZ012345"));
  CHECK(fails_with(sensor.identify(), Sfa30Error::BadText));
  // An empty marking, and a control character.
  bus.replies.push_back(marking_words(""));
  CHECK(fails_with(sensor.identify(), Sfa30Error::BadText));
  bus.replies.push_back(marking_words("AB\x01"));
  CHECK(fails_with(sensor.identify(), Sfa30Error::BadText));
}

void i2c_measurement() {
  FakeBus bus;
  Sfa30 sensor(bus.io());
  CHECK(sensor.start_measurement().has_value());
  bus.reply({0x0063, 0x109A, 0x11BE});
  const auto values = sensor.read_measured_values();
  CHECK(values.has_value());
  CHECK(*values->hcho_ppb == 19.8f);
  CHECK(*values->relative_humidity_percent == 42.5f);
  CHECK(*values->temperature_c == 22.71f);
  CHECK(sensor.stop_measurement().has_value());
  CHECK(sensor.device_reset().has_value());
  CHECK((bus.writes == std::vector<Bytes>{
                           {0x00, 0x06}, {0x03, 0x27}, {0x01, 0x04}, {0xD3, 0x04}}));
  CHECK((bus.delays == std::vector<std::uint32_t>{5}));
  // HCHO reads 0 during the first 10 s after power up. That is a value.
  bus.reply({0x0000, 0x109A, 0x11BE});
  const auto early = sensor.read_measured_values();
  CHECK(early && early->hcho_ppb.has_value() && *early->hcho_ppb == 0.0f);
}

void i2c_failures() {
  {
    FakeBus bus;
    Sfa30 sensor(bus.io());
    bus.nack_write = true;
    CHECK(fails_with(sensor.identify(), Sfa30Error::WriteNack));
    CHECK(fails_with(sensor.start_measurement(), Sfa30Error::WriteNack));
    CHECK(bus.reads == 0 && bus.delays.empty());
  }
  {
    FakeBus bus;
    Sfa30 sensor(bus.io());
    bus.nack_read = true;
    CHECK(fails_with(sensor.read_measured_values(), Sfa30Error::ReadNack));
  }
  {
    FakeBus bus;
    Sfa30 sensor(bus.io());
    bus.reply({0x0063, 0x109A}); // short read
    CHECK(fails_with(sensor.read_measured_values(), Sfa30Error::ReadNack));
  }
  for (const int byte : {2, 4, 8, 47}) {
    FakeBus bus;
    Sfa30 sensor(bus.io());
    if (byte == 47) {
      bus.replies.push_back(marking_words("20365C629F073BE1"));
    } else {
      bus.reply({0x0063, 0x109A, 0x11BE});
    }
    bus.corrupt_byte = byte;
    if (byte == 47)
      CHECK(fails_with(sensor.identify(), Sfa30Error::Crc));
    else
      CHECK(fails_with(sensor.read_measured_values(), Sfa30Error::Crc));
  }
  {
    Sfa30 sensor(Sfa30Io{});
    CHECK(fails_with(sensor.identify(), Sfa30Error::IoUnset));
    CHECK(fails_with(sensor.stop_measurement(), Sfa30Error::IoUnset));
  }
  CHECK(std::strcmp(codecs::sfa30_error_name(Sfa30Error::NoData), "no-data") ==
        0);
  CHECK(std::strcmp(codecs::sfa30_error_name(static_cast<Sfa30Error>(0)),
                    "unknown") == 0);
}

} // namespace

int main() {
  uart_values_and_marking();
  uart_acks_and_states();
  uart_stream_resynchronizes();
  uart_largest_frame();
  i2c_identify();
  i2c_measurement();
  i2c_failures();
  return 0;
}
