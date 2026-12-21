// identify_sensirion_0x69 on a fake bus. Neither datasheet says how a sensor
// reacts to a command id it does not know, so each case is run under the
// reactions a sensor could plausibly show, a NACK of the command write, a
// NACK of the read, and a reply with other data.

#include "embedded_sensor_codecs/sensirion_0x69.h"

#include "check.h"
#include "fake_sensirion_bus.h"

#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Sen5xIo;
using codecs::Sen5xVariant;
using codecs::Sensirion0x69Error;
using codecs::Sensirion0x69Family;
using codecs::Sps30Io;
using codecs::Sps30Variant;
using embedded_sensor_codecs_test::FakeSensirionBus;
using embedded_sensor_codecs_test::text_words;

static_assert(std::to_underlying(Sensirion0x69Family::Sen5x) == 1);
static_assert(std::to_underlying(Sensirion0x69Family::Sps30) == 2);
static_assert(std::to_underlying(Sps30Variant::Sps30) == 1);
static_assert(codecs::sensirion_0x69_family_name(Sensirion0x69Family::Sps30) ==
              "sps30");

// The pure steps run at compile time.
static_assert(*codecs::classify_sen5x_product_name("SEN54")->sen5x ==
              Sen5xVariant::Sen54);
static_assert(!codecs::classify_sen5x_product_name("SEN54")->sps30);
// An unpublished name of the SEN5x form is the family with no member.
static_assert(codecs::classify_sen5x_product_name("SEN57")->family ==
              Sensirion0x69Family::Sen5x);
static_assert(!codecs::classify_sen5x_product_name("SEN57")->sen5x);
static_assert(!codecs::classify_sen5x_product_name("SEN5").has_value());
static_assert(!codecs::classify_sen5x_product_name("SEN66").has_value());
static_assert(!codecs::classify_sen5x_product_name("00080000").has_value());
static_assert(!codecs::classify_sen5x_product_name("").has_value());
static_assert(codecs::classify_sps30_product_type("00080000")->family ==
              Sensirion0x69Family::Sps30);
static_assert(*codecs::classify_sps30_product_type("00080000")->sps30 ==
              Sps30Variant::Sps30);
static_assert(!codecs::classify_sps30_product_type("SEN55").has_value());
static_assert(!codecs::classify_sps30_product_type("0008000").has_value());

constexpr auto kSps30Type = text_words<4>("00080000");

// Ten float words an SPS30 might send for a pointer it kept, 20 words.
std::array<std::uint16_t, 20> stale_floats() {
  std::array<std::uint16_t, 20> words{};
  for (std::size_t i = 0; i < 10; ++i) {
    const auto bits = std::bit_cast<std::uint32_t>(1.5f + static_cast<float>(i));
    words[i * 2] = static_cast<std::uint16_t>(bits >> 16);
    words[i * 2 + 1] = static_cast<std::uint16_t>(bits & 0xFFFFu);
  }
  return words;
}

void sen5x_members_in_one_pair() {
  for (const auto variant : codecs::Sen5x::kVariants) {
    FakeSensirionBus bus;
    bus.reply_text(codecs::sen5x_variant_name(variant));
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sen5xIo>());
    CHECK(answer.has_value());
    CHECK(answer->family == Sensirion0x69Family::Sen5x);
    CHECK(answer->sen5x && *answer->sen5x == variant && !answer->sps30);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD014}));
    CHECK((bus.delays == std::vector<std::uint32_t>{50}));
    CHECK(bus.reads == 1 && bus.replies.empty());
  }
}

void sps30_under_each_reaction() {
  // It NACKs the unknown command write.
  {
    FakeSensirionBus bus;
    bus.nack_commands = {0xD014};
    bus.reply(kSps30Type);
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sps30Io>());
    CHECK(answer && answer->family == Sensirion0x69Family::Sps30);
    CHECK(answer->sps30 && !answer->sen5x);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD014, 0xD002}));
    CHECK(bus.reads == 1 && bus.delays.empty());
  }
  // It takes the write but NACKs the read.
  {
    FakeSensirionBus bus;
    bus.replies.push_back({});
    bus.reply(kSps30Type);
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sps30Io>());
    CHECK(answer && answer->family == Sensirion0x69Family::Sps30);
    CHECK(bus.reads == 2);
  }
  // It answers with the data of a pointer it kept, good CRCs, not text.
  {
    FakeSensirionBus bus;
    const auto stale = stale_floats();
    bus.reply(stale);
    bus.reply(kSps30Type);
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sps30Io>());
    CHECK(answer && answer->family == Sensirion0x69Family::Sps30);
  }
  // It answers with its own product type, printable but not a SEN5x name.
  {
    FakeSensirionBus bus;
    bus.reply_text("00080000");
    bus.reply(kSps30Type);
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sps30Io>());
    CHECK(answer && answer->family == Sensirion0x69Family::Sps30);
    CHECK(bus.replies.empty());
  }
}

void refusals() {
  // Nothing at 0x69, or a sleeping SPS30 with its interface off.
  {
    FakeSensirionBus bus;
    bus.nack_write = true;
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sen5xIo>());
    CHECK(!answer && answer.error() == Sensirion0x69Error::NoAnswer);
    CHECK(bus.reads == 0);
  }
  // A SEN5x member no source publishes is the family with no member. No
  // SPS30 command is sent.
  {
    FakeSensirionBus bus;
    bus.reply_text("SEN53");
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sen5xIo>());
    CHECK(answer && answer->family == Sensirion0x69Family::Sen5x);
    CHECK(!answer->sen5x && !answer->sps30);
    CHECK(bus.commands.size() == 1);
  }
  // Something acknowledges, but both replies fail their CRCs, as a register
  // device would.
  {
    FakeSensirionBus bus;
    bus.replies.push_back(std::vector<std::uint8_t>(48, 0x00));
    bus.replies.push_back(std::vector<std::uint8_t>(12, 0x00));
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sen5xIo>());
    CHECK(fails_with(answer, Sensirion0x69Error::Unrecognized));
  }
  // A clean but foreign product type.
  {
    FakeSensirionBus bus;
    bus.nack_commands = {0xD014};
    bus.reply(text_words<4>("00080001"));
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sen5xIo>());
    CHECK(fails_with(answer, Sensirion0x69Error::Unrecognized));
  }
  // A SEN5x name with one flipped CRC is not taken, and no SPS30 type
  // follows.
  {
    FakeSensirionBus bus;
    bus.reply_text("SEN55");
    bus.corrupt_byte = 2;
    bus.nack_commands = {0xD002};
    const auto answer = codecs::identify_sensirion_0x69(bus.io<Sen5xIo>());
    CHECK(fails_with(answer, Sensirion0x69Error::Unrecognized));
  }
  // Missing callbacks, no traffic.
  {
    FakeSensirionBus bus;
    auto io = bus.io<Sen5xIo>();
    io.delay_ms = nullptr;
    CHECK(fails_with(codecs::identify_sensirion_0x69(io),
                     Sensirion0x69Error::IoUnset));
    CHECK(bus.commands.empty());
  }
  CHECK(std::strcmp(codecs::sensirion_0x69_error_name(
                        Sensirion0x69Error::Unrecognized),
                    "unrecognized") == 0);
}

// With `first` set to the sensor present, only commands its datasheet lists
// go on the bus.
void sps30_first() {
  // An SPS30 answers its own product type, one pair, no SEN5x command.
  {
    FakeSensirionBus bus;
    bus.reply(kSps30Type);
    const auto answer = codecs::identify_sensirion_0x69(
        bus.io<Sps30Io>(), Sensirion0x69Family::Sps30);
    CHECK(answer && answer->family == Sensirion0x69Family::Sps30);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD002}));
    CHECK(bus.delays.empty());
  }
  // A SEN5x under the wrong hint, whatever it does with 0xD002.
  for (const int reaction : {0, 1, 2}) {
    FakeSensirionBus bus;
    if (reaction == 0)
      bus.nack_commands.push_back(0xD002);
    else if (reaction == 1)
      bus.replies.push_back({});
    else
      bus.reply_text("SEN55");
    bus.reply_text("SEN55");
    const auto answer = codecs::identify_sensirion_0x69(
        bus.io<Sen5xIo>(), Sensirion0x69Family::Sps30);
    CHECK(answer && answer->family == Sensirion0x69Family::Sen5x);
    CHECK(answer->sen5x == Sen5xVariant::Sen55);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD002, 0xD014}));
    CHECK(bus.replies.empty());
  }
  // Nothing there, either order.
  {
    FakeSensirionBus bus;
    bus.nack_write = true;
    CHECK(fails_with(codecs::identify_sensirion_0x69(
                         bus.io<Sen5xIo>(), Sensirion0x69Family::Sps30),
                     Sensirion0x69Error::NoAnswer));
    CHECK(bus.commands.size() == 2);
  }
  // A hint outside the enum asks the SEN5x first.
  {
    FakeSensirionBus bus;
    bus.reply_text("SEN50");
    const auto answer = codecs::identify_sensirion_0x69(
        bus.io<Sen5xIo>(), static_cast<Sensirion0x69Family>(9));
    CHECK(answer && answer->sen5x == Sen5xVariant::Sen50);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD014}));
  }
}

void io_conversions() {
  FakeSensirionBus bus;
  const auto sen5x = bus.io<Sen5xIo>();
  const auto sps30 = codecs::to_sps30_io(sen5x);
  CHECK(sps30.context == sen5x.context && sps30.write == sen5x.write);
  CHECK(sps30.read == sen5x.read && sps30.delay_ms == sen5x.delay_ms);
  const auto back = codecs::to_sen5x_io(sps30);
  CHECK(back.context == sen5x.context && back.delay_ms == sen5x.delay_ms);
}
} // namespace

int main() {
  sen5x_members_in_one_pair();
  sps30_under_each_reaction();
  refusals();
  sps30_first();
  io_conversions();
  return 0;
}
