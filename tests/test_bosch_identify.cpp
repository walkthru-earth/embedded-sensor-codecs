// Identification of every Bosch part on a fake bus, the collision rules and
// what the reads leave behind in a TI TCA9548A switch at the same address.

#include "embedded_sensor_codecs/bosch_identify.h"

#include "bosch_fake_bus.h"
#include "check.h"

#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::BoschFamily;
using codecs::BoschIdentifyError;
using codecs::BoschVariant;
using codecs::classify_bosch;
using codecs::identify_bosch;
using embedded_sensor_codecs_test::BoschFakeBus;

// The classification needs no bus.
static_assert(classify_bosch(0x76, 0x58, 0x00, std::nullopt)->variant ==
              BoschVariant::Bmp280);
static_assert(classify_bosch(0x76, 0x60, 0x00, std::nullopt)->variant ==
              BoschVariant::Bme280);
static_assert(classify_bosch(0x76, 0x61, 0x28, 0x00)->variant ==
              BoschVariant::Bme680);
static_assert(classify_bosch(0x76, 0x61, 0x28, 0x01)->variant ==
              BoschVariant::Bme688);
static_assert(classify_bosch(0x76, 0x00, 0x50, std::nullopt)->variant ==
              BoschVariant::Bmp388);
static_assert(classify_bosch(0x76, 0x00, 0x60, std::nullopt)->variant ==
              BoschVariant::Bmp390);
// 0x60 is the BME280 id at 0xD0 and the BMP390 id at 0x00.
static_assert(classify_bosch(0x76, 0x60, 0x60, std::nullopt).error() ==
              BoschIdentifyError::Ambiguous);
static_assert(classify_bosch(0x77, 0x61, 0x50, 0x00).error() ==
              BoschIdentifyError::Ambiguous);
static_assert(classify_bosch(0x77, 0x61, 0x00, 0x07).error() ==
              BoschIdentifyError::UnknownVariant);
static_assert(classify_bosch(0x77, 0x61, 0x00, std::nullopt).error() ==
              BoschIdentifyError::UnknownVariant);
static_assert(classify_bosch(0x77, 0x00, 0x00, std::nullopt).error() ==
              BoschIdentifyError::UnknownChipId);
static_assert(classify_bosch(0x77, 0xD0, 0x00, std::nullopt).error() ==
              BoschIdentifyError::UnknownChipId);

static_assert(codecs::bosch_family_name(BoschFamily::Bmp5xx) == "bmp5xx");
static_assert(codecs::bosch_variant_name(BoschVariant::Bmp585) == "bmp585");
static_assert(codecs::bosch_variant_name(BoschVariant::Bme688) == "bme688");
static_assert(std::string_view{codecs::bosch_identify_error_name(
                  BoschIdentifyError::Ambiguous)} == "ambiguous");
static_assert(std::string_view{codecs::bosch_identify_error_name(
                  BoschIdentifyError::UnknownRevision)} == "unknown-revision");
// A BME68x whose res_heat_val is 0x50 or 0x60 is always Ambiguous.
static_assert(classify_bosch(0x76, 0x61, 0x60, 0x01).error() ==
              BoschIdentifyError::Ambiguous);

struct Case {
  std::uint8_t address;
  std::uint8_t reg;
  std::uint8_t value;
  std::uint8_t f0;
  BoschFamily family;
  BoschVariant variant;
};

void identify_every_part() {
  const std::array<Case, 8> cases{{
      {0x76, 0xD0, 0x58, 0, BoschFamily::Bme280, BoschVariant::Bmp280},
      {0x77, 0xD0, 0x60, 0, BoschFamily::Bme280, BoschVariant::Bme280},
      {0x76, 0xD0, 0x61, 0x00, BoschFamily::Bme68x, BoschVariant::Bme680},
      {0x77, 0xD0, 0x61, 0x01, BoschFamily::Bme68x, BoschVariant::Bme688},
      {0x76, 0x00, 0x50, 0, BoschFamily::Bmp3xx, BoschVariant::Bmp388},
      {0x77, 0x00, 0x60, 0, BoschFamily::Bmp3xx, BoschVariant::Bmp390},
      {0x46, 0x01, 0x50, 0, BoschFamily::Bmp5xx, BoschVariant::Bmp581},
      {0x47, 0x01, 0x51, 0, BoschFamily::Bmp5xx, BoschVariant::Bmp585},
  }};
  for (const auto &c : cases) {
    BoschFakeBus bus;
    bus.add(c.address);
    bus.registers[c.address][c.reg] = c.value;
    bus.registers[c.address][0xF0] = c.f0;
    if (c.family == BoschFamily::Bmp5xx)
      bus.registers[c.address][0x02] = 0x32; // REV_ID
    if (c.variant == BoschVariant::Bmp390)
      bus.registers[c.address][0x01] = 0x01; // REV_ID
    const auto result = identify_bosch(bus.read_only(), c.address);
    CHECK(result.identity.has_value());
    CHECK(result.identity->family == c.family &&
          result.identity->variant == c.variant &&
          result.identity->address == c.address &&
          result.identity->chip_id == c.value);
    CHECK(bus.writes.empty());
    for (const auto &read : bus.reads)
      CHECK(read.size == 1 && read.address == c.address);
    if (c.family == BoschFamily::Bmp5xx) {
      CHECK(bus.reads.size() == 2 && bus.reads[0].reg == 0x01 &&
            bus.reads[1].reg == 0x02);
      CHECK(result.bytes.reg_01 == c.value && result.bytes.reg_02 == 0x32 &&
            !result.bytes.reg_d0);
      CHECK(result.identity->rev_id == 0x32);
    } else if (c.variant == BoschVariant::Bmp390) {
      CHECK(bus.reads.size() == 3 && bus.reads[0].reg == 0xD0 &&
            bus.reads[1].reg == 0x00 && bus.reads[2].reg == 0x01);
      CHECK(result.identity->rev_id == 0x01 && result.bytes.reg_01 == 0x01);
    } else if (c.family == BoschFamily::Bme68x) {
      CHECK(bus.reads.size() == 3 && bus.reads[0].reg == 0xD0 &&
            bus.reads[1].reg == 0x00 && bus.reads[2].reg == 0xF0);
      CHECK(result.identity->variant_id == c.f0 && result.bytes.reg_f0 == c.f0);
    } else {
      CHECK(bus.reads.size() == 2 && bus.reads[0].reg == 0xD0 &&
            bus.reads[1].reg == 0x00);
      CHECK(!result.identity->variant_id && !result.bytes.reg_f0 &&
            !result.identity->rev_id);
    }
  }
}

void collisions_and_unknowns() {
  BoschFakeBus bus;
  bus.add(0x76);
  // A BME280 whose undocumented 0x00 happens to read 0x60.
  bus.registers[0x76][0xD0] = 0x60;
  bus.registers[0x76][0x00] = 0x60;
  auto result = identify_bosch(bus.read_only(), 0x76);
  CHECK(fails_with(result.identity, BoschIdentifyError::Ambiguous));
  CHECK(result.bytes.reg_d0 == 0x60 && result.bytes.reg_00 == 0x60);
  // A BME68x whose res_heat_val at 0x00 reads 0x50. 0xF0 is not read.
  bus.registers[0x76][0xD0] = 0x61;
  bus.registers[0x76][0x00] = 0x50;
  bus.reads.clear();
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(fails_with(result.identity, BoschIdentifyError::Ambiguous));
  CHECK(bus.reads.size() == 2 && !result.bytes.reg_f0);
  // The same with res_heat_val 0x60.
  bus.registers[0x76][0x00] = 0x60;
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(fails_with(result.identity, BoschIdentifyError::Ambiguous));
  // A BME68x variant_id the datasheets do not list.
  bus.registers[0x76][0x00] = 0x28;
  bus.registers[0x76][0xF0] = 0x02;
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(fails_with(result.identity, BoschIdentifyError::UnknownVariant));
  CHECK(result.bytes.reg_f0 == 0x02);
  // Nothing known.
  bus.registers[0x76][0xD0] = 0x55;
  bus.registers[0x76][0x00] = 0x00;
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(fails_with(result.identity, BoschIdentifyError::UnknownChipId));
  // A BMP5xx still booting reads 0 at 0x01. REV_ID is not read.
  bus.add(0x46);
  bus.reads.clear();
  result = identify_bosch(bus.read_only(), 0x46);
  CHECK(fails_with(result.identity, BoschIdentifyError::UnknownChipId) &&
        result.bytes.reg_01 == 0x00 && !result.bytes.reg_02);
  CHECK(bus.reads.size() == 1);
  // A BMP5xx CHIP_ID with another REV_ID names no part.
  bus.registers[0x46][0x01] = 0x51;
  bus.registers[0x46][0x02] = 0x33;
  result = identify_bosch(bus.read_only(), 0x46);
  CHECK(fails_with(result.identity, BoschIdentifyError::UnknownRevision) &&
        result.bytes.reg_02 == 0x33);
  // A BMP390 whose REV_ID read fails is still named, without rev_id.
  bus.add(0x77);
  bus.registers[0x77][0x00] = 0x60;
  bus.fail_read_reg = 0x01;
  result = identify_bosch(bus.read_only(), 0x77);
  CHECK(result.identity && result.identity->variant == BoschVariant::Bmp390 &&
        !result.identity->rev_id && !result.bytes.reg_01);
}

void failures() {
  BoschFakeBus bus;
  bus.add(0x77);
  bus.registers[0x77][0xD0] = 0x61;
  bus.registers[0x77][0xF0] = 0x01;
  // Each of the three reads can fail. The bytes read so far come back.
  bus.fail_read_reg = 0xD0;
  auto result = identify_bosch(bus.read_only(), 0x77);
  CHECK(fails_with(result.identity, BoschIdentifyError::ReadFailed) &&
        !result.bytes.reg_d0);
  bus.fail_read_reg = 0x00;
  result = identify_bosch(bus.read_only(), 0x77);
  CHECK(fails_with(result.identity, BoschIdentifyError::ReadFailed) &&
        result.bytes.reg_d0 == 0x61 && !result.bytes.reg_00);
  bus.fail_read_reg = 0xF0;
  result = identify_bosch(bus.read_only(), 0x77);
  CHECK(fails_with(result.identity, BoschIdentifyError::ReadFailed) &&
        result.bytes.reg_00 == 0x00 && !result.bytes.reg_f0);
  bus.fail_read_reg = 0x01;
  bus.add(0x47);
  result = identify_bosch(bus.read_only(), 0x47);
  CHECK(fails_with(result.identity, BoschIdentifyError::ReadFailed));
  bus.registers[0x47][0x01] = 0x50;
  bus.fail_read_reg = 0x02;
  result = identify_bosch(bus.read_only(), 0x47);
  CHECK(fails_with(result.identity, BoschIdentifyError::ReadFailed) &&
        result.bytes.reg_01 == 0x50 && !result.bytes.reg_02);
  // Nothing answers at 0x76.
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(fails_with(result.identity, BoschIdentifyError::ReadFailed));
  // No bus traffic for a wrong address or a missing callback.
  bus.reads.clear();
  CHECK(fails_with(identify_bosch(bus.read_only(), 0x48).identity,
                   BoschIdentifyError::InvalidAddress));
  CHECK(fails_with(identify_bosch(bus.read_only(), 0x75).identity,
                   BoschIdentifyError::InvalidAddress));
  CHECK(bus.reads.empty());
  CHECK(fails_with(identify_bosch({}, 0x76).identity,
                   BoschIdentifyError::IoUnset));
}

// A TCA9548A stores the last byte written as its control register, one bit
// per channel, and answers a read with it (TCA9548A 7.5.3.2 and 7.5.4). The
// board selected channel 0 before the probe. These tests record what each
// identify leaves behind. They show the effect, they do not hide it.
struct Tca9548a {
  std::uint8_t control = 0x01;
  std::vector<std::uint8_t> history;
  static bool read(void *context, std::uint8_t, std::uint8_t reg,
                   std::span<std::uint8_t> data) {
    auto &tca = *static_cast<Tca9548a *>(context);
    tca.control = reg;
    tca.history.push_back(reg);
    for (auto &byte : data)
      byte = tca.control;
    return true;
  }
  [[nodiscard]] codecs::BoschIo io() {
    return {.context = this, .read = read, .write = nullptr};
  }
};

void switch_at_the_same_address() {
  // identify_bosch() leaves every channel off. The board's channel 0 is lost.
  Tca9548a tca;
  const auto result = identify_bosch(tca.io(), 0x77);
  CHECK(fails_with(result.identity, BoschIdentifyError::UnknownChipId));
  CHECK(result.bytes.reg_d0 == 0xD0 && result.bytes.reg_00 == 0x00);
  CHECK(tca.history.size() == 2 && tca.history[0] == 0xD0 &&
        tca.history[1] == 0x00 && tca.control == 0x00);
  // Bme280::identify() leaves channels 4, 6 and 7 on together.
  Tca9548a bmx280;
  CHECK(fails_with(codecs::Bme280::identify(bmx280.io(), 0x76),
                   codecs::Bme280Error::UnknownChipId));
  CHECK(bmx280.history.size() == 1 && bmx280.control == 0xD0);
  // Bme68x::identify() reads 0xD0 back, stops, and leaves the same.
  Tca9548a bme68x;
  CHECK(fails_with(codecs::Bme68x::identify(bme68x.io(), 0x76),
                   codecs::Bme68xError::UnknownChipId));
  CHECK(bme68x.history.size() == 1 && bme68x.control == 0xD0);
  // Bmp3xx::identify() leaves every channel off, and never reads REV_ID.
  Tca9548a bmp3xx;
  CHECK(fails_with(codecs::Bmp3xx::identify(bmp3xx.io(), 0x77),
                   codecs::Bmp3xxError::UnknownChipId));
  CHECK(bmp3xx.history.size() == 1 && bmp3xx.control == 0x00);
}

// An SHT4x at 0x46 with a finished result waiting. It hands the bytes out
// once, after the first acknowledged read header, and then NACKs (SHT4x 4.1).
// What it does with the pointer bytes 0x01 and 0x02 is not in its datasheet,
// so this model ignores them. A temperature MSB of 0x50 is about 9.7 °C.
struct Sht4xWithResult {
  std::array<std::uint8_t, 6> result{0x50, 0x12, 0x00, 0x66, 0x66, 0x00};
  bool pending = true;
  int reads = 0;
  static bool read(void *context, std::uint8_t address, std::uint8_t,
                   std::span<std::uint8_t> data) {
    auto &sht = *static_cast<Sht4xWithResult *>(context);
    if (address != 0x46)
      return false;
    ++sht.reads;
    if (!sht.pending)
      return false;
    sht.pending = false;
    for (std::size_t i = 0; i < data.size() && i < sht.result.size(); ++i)
      data[i] = sht.result[i];
    return true;
  }
  [[nodiscard]] codecs::BoschIo io() {
    return {.context = this, .read = read, .write = nullptr};
  }
};

void sht4x_at_0x46() {
  // CHIP_ID reads 0x50, the result is gone, and the REV_ID read gets a NACK.
  Sht4xWithResult sht;
  const auto result = identify_bosch(sht.io(), 0x46);
  CHECK(fails_with(result.identity, BoschIdentifyError::ReadFailed));
  CHECK(result.bytes.reg_01 == 0x50 && !result.bytes.reg_02);
  CHECK(sht.reads == 2 && !sht.pending);
  Sht4xWithResult again;
  again.result[0] = 0x51;
  CHECK(fails_with(codecs::Bmp5xx::identify(again.io(), 0x46),
                   codecs::Bmp5xxError::ReadFailed));
  CHECK(!again.pending);
  // A device that answers 0x50 or 0x51 at 0x01 and something else at 0x02
  // is not a BMP5xx.
  BoschFakeBus bus;
  bus.add(0x46);
  bus.registers[0x46][0x01] = 0x51;
  bus.registers[0x46][0x02] = 0x12;
  CHECK(fails_with(identify_bosch(bus.read_only(), 0x46).identity,
                   BoschIdentifyError::UnknownRevision));
  bus.registers[0x46][0x01] = 0x50;
  CHECK(fails_with(codecs::Bmp5xx::identify(bus.read_only(), 0x46),
                   codecs::Bmp5xxError::UnknownRevision));
}

} // namespace

int main() {
  identify_every_part();
  collisions_and_unknowns();
  failures();
  switch_at_the_same_address();
  sht4x_at_0x46();
  return 0;
}
