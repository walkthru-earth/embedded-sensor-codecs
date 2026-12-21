#include "embedded_sensor_codecs/climate_identify.h"

#include "check.h"
#include "climate_fake_bus.h"

#include <cstdint>
#include <string_view>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using climate_test::FakeBus;
using climate_test::sensirion_words;
using codecs::ClimateFamily;
using codecs::ClimateIdentifyError;
using Bytes = std::vector<std::uint8_t>;

static_assert(codecs::climate_family_name(ClimateFamily::Hdc1080) == "HDC1080");

std::uint8_t crc0(std::initializer_list<std::uint8_t> bytes) {
  std::uint8_t crc = 0x00;
  for (const auto b : bytes)
    crc = codecs::climate_crc8_step(crc, b);
  return crc;
}

void names() {
  for (int f = 1; f <= 4; ++f)
    CHECK(codecs::climate_family_name(static_cast<ClimateFamily>(f)) !=
          "unknown");
  CHECK(codecs::climate_family_name(static_cast<ClimateFamily>(0)) ==
        "unknown");
  for (int e = 1; e <= 3; ++e)
    CHECK(std::string_view(codecs::climate_identify_error_name(
              static_cast<ClimateIdentifyError>(e))) != "unknown");
}

void sht3x_first() {
  for (const std::uint8_t address : {std::uint8_t{0x44}, std::uint8_t{0x45}}) {
    FakeBus bus;
    bus.reply(address, sensirion_words({0x0102, 0x0304}));
    bus.reply(address, sensirion_words({0x0102, 0x0304}));
    const auto identity = address == 0x44 ? codecs::identify_0x44(bus.io())
                                          : codecs::identify_0x45(bus.io());
    CHECK(identity);
    CHECK(identity->family == ClimateFamily::Sht3x);
    CHECK(identity->address == address);
    CHECK(identity->sht3x && identity->sht3x->serial == 0x01020304u);
    CHECK(!identity->sht4x && !identity->sht2x && !identity->hdc1080);
    for (const auto &write : bus.writes)
      CHECK((write.bytes == Bytes{0x36, 0x82})); // never 0x89
  }
}

void sht4x_second() {
  // The SHT4x does not list 0x36 0x82. Either it NACKs the write, or it
  // ACKs and has nothing to read. Both lead to the SHT4x step.
  for (const bool write_nack : {true, false}) {
    FakeBus bus;
    if (write_nack)
      bus.nack_next_write();
    else
      bus.nack_next_read();
    bus.reply(0x44, sensirion_words({0xAAAA, 0x5555}));
    bus.reply(0x44, sensirion_words({0xAAAA, 0x5555}));
    const auto identity = codecs::identify_0x44(bus.io());
    CHECK(identity);
    CHECK(identity->family == ClimateFamily::Sht4x);
    CHECK(identity->sht4x && identity->sht4x->serial == 0xAAAA5555u);
    CHECK(identity->sht4x->variant == codecs::Sht4xVariant::Sht4x);
    CHECK(!identity->sht3x);
    CHECK((bus.writes[0].bytes == Bytes{0x36, 0x82}));
    CHECK((bus.writes[1].bytes == Bytes{0x89}));
    CHECK(bus.writes.size() == 3);
  }

  // 0x46 asks only the SHT4x.
  FakeBus c_part;
  c_part.reply(0x46, sensirion_words({0x0000, 0x0001}));
  c_part.reply(0x46, sensirion_words({0x0000, 0x0001}));
  const auto c = codecs::identify_0x46(c_part.io());
  CHECK(c && c->family == ClimateFamily::Sht4x && c->address == 0x46);
  CHECK((c_part.writes[0].bytes == Bytes{0x89}));
}

void sht_pair_failures() {
  FakeBus empty;
  empty.absent = {0x44, 0x45, 0x46};
  CHECK(fails_with(codecs::identify_0x44(empty.io()),
                   ClimateIdentifyError::NoDevice));
  CHECK(empty.writes.size() == 2);
  CHECK(fails_with(codecs::identify_0x45(empty.io()),
                   ClimateIdentifyError::NoDevice));
  CHECK(fails_with(codecs::identify_0x46(empty.io()),
                   ClimateIdentifyError::NoDevice));

  // Something ACKs and returns bytes that fit neither family.
  FakeBus noise;
  noise.reply(0x44, {1, 2, 3, 4, 5, 6});
  noise.reply(0x44, {1, 2, 3, 4, 5, 6});
  CHECK(fails_with(codecs::identify_0x44(noise.io()),
                   ClimateIdentifyError::Unrecognized));
  FakeBus quiet;
  CHECK(fails_with(codecs::identify_0x46(quiet.io()),
                   ClimateIdentifyError::Unrecognized));

  // NoDevice needs both writes NACKed. One NACK with the other family
  // failing another way is Unrecognized.
  {
    // SHT3x write NACK, SHT4x write ACK and read NACK.
    FakeBus bus;
    bus.nack_next_write();
    const auto id = codecs::identify_0x44(bus.io());
    CHECK(!id && id.error() == ClimateIdentifyError::Unrecognized);
    CHECK(bus.writes.size() == 2);
  }
  {
    // SHT3x write NACK, SHT4x reply with a bad CRC.
    FakeBus bus;
    bus.nack_next_write();
    auto bad = sensirion_words({0x1234, 0x5678});
    bad[5] ^= 0x01;
    bus.reply(0x45, bad);
    const auto id = codecs::identify_0x45(bus.io());
    CHECK(!id && id.error() == ClimateIdentifyError::Unrecognized);
  }
  {
    // SHT3x write ACK and read NACK, SHT4x write NACK.
    FakeBus bus;
    bus.ack_next_write();
    bus.nack_next_write();
    const auto id = codecs::identify_0x44(bus.io());
    CHECK(!id && id.error() == ClimateIdentifyError::Unrecognized);
    CHECK(bus.writes.size() == 2);
  }

  CHECK(fails_with(codecs::identify_0x44(codecs::ClimateIo{}),
                   ClimateIdentifyError::IoUnset));
  CHECK(fails_with(codecs::identify_0x46(codecs::ClimateIo{}),
                   ClimateIdentifyError::IoUnset));
}

void at_0x40() {
  // Si7021: the SHT2x step answers, the HDC1080 step never runs.
  FakeBus si;
  si.reply(0x40,
           {0x15, 0xFF, crc0({0x15, 0xFF}), 0x01, 0x02, crc0({0x01, 0x02})});
  si.reply(0x40, {0x0A, crc0({0x0A}), 0x0B, crc0({0x0B}), 0x0C, crc0({0x0C}),
                  0x0D, crc0({0x0D})});
  si.reply(0x40, {0xFF});
  const auto si7021 = codecs::identify_0x40(si.io());
  CHECK(si7021 && si7021->family == ClimateFamily::Sht2x);
  CHECK(si7021->sht2x->variant == codecs::Sht2xVariant::Si7021);
  CHECK(*si7021->sht2x->firmware_revision == 0xFF);
  for (const auto &write : si.writes)
    CHECK(write.bytes[0] != 0xFE && write.bytes[0] != 0xFF);

  // HDC1080: the one-byte write to 0xFC NACKs, then the id registers.
  FakeBus hdc;
  hdc.nack_next_write();
  hdc.reply(0x40, {0x10, 0x50});
  hdc.reply(0x40, {0x54, 0x49});
  hdc.reply(0x40, {0x00, 0x01});
  hdc.reply(0x40, {0x00, 0x02});
  hdc.reply(0x40, {0x00, 0x80});
  const auto hdc1080 = codecs::identify_0x40(hdc.io());
  CHECK(hdc1080 && hdc1080->family == ClimateFamily::Hdc1080);
  CHECK(hdc1080->hdc1080->serial ==
        codecs::Hdc1080::serial_from_registers(0x0001, 0x0002, 0x0080));
  CHECK((hdc.writes[0].bytes == Bytes{0xFC, 0xC9}));
  CHECK((hdc.writes[1].bytes == Bytes{0xFF}));
  CHECK(hdc.writes.size() == 6);

  // Nothing at 0x40.
  FakeBus empty;
  empty.absent = {0x40};
  CHECK(fails_with(codecs::identify_0x40(empty.io()),
                   ClimateIdentifyError::NoDevice));
  CHECK(empty.writes.size() == 2);

  // A part that ACKs 0xFC 0xC9 but answers garbage, such as an INA219.
  FakeBus ina;
  ina.reply(0x40, {0x39, 0x9F, 0x00, 0x00, 0x00, 0x00});
  CHECK(fails_with(codecs::identify_0x40(ina.io()),
                   ClimateIdentifyError::Unrecognized));
  CHECK(ina.writes.size() == 1); // no 0xFF, no 0xFE

  // A part that ACKs every write and reads 0x00. Every CRC with init 0x00
  // passes, and only the ZeroId check keeps it from reading as an SHT2x
  // with serial 0.
  FakeBus zeros;
  zeros.reply(0x40, Bytes(6, 0x00));
  zeros.reply(0x40, Bytes(8, 0x00));
  const auto zero_id = codecs::identify_0x40(zeros.io());
  CHECK(!zero_id.has_value());
  CHECK(!zero_id && zero_id.error() == ClimateIdentifyError::Unrecognized);
  CHECK(zeros.writes.size() == 2); // no 0x84 0xB8, no 0xFF, no 0xFE
  CHECK(zeros.pending() == 0);

  // The same with 0xFF, which fails the first CRC.
  FakeBus ones;
  ones.reply(0x40, Bytes(6, 0xFF));
  const auto ones_id = codecs::identify_0x40(ones.io());
  CHECK(!ones_id && ones_id.error() == ClimateIdentifyError::Unrecognized);
  CHECK(ones.writes.size() == 1);

  // A part that NACKs 0xFC 0xC9 and is not an HDC1080.
  FakeBus other;
  other.nack_next_write();
  other.reply(0x40, {0x12, 0x34});
  CHECK(fails_with(codecs::identify_0x40(other.io()),
                   ClimateIdentifyError::Unrecognized));
  CHECK(other.writes.size() == 2); // no 0xFE

  CHECK(fails_with(codecs::identify_0x40(codecs::ClimateIo{}),
                   ClimateIdentifyError::IoUnset));
}

} // namespace

int main() {
  names();
  sht3x_first();
  sht4x_second();
  sht_pair_failures();
  at_0x40();
  return 0;
}
