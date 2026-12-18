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
      CHECK(bus.reads.size() == 1 && bus.reads[0].reg == 0x01);
      CHECK(result.bytes.reg_01 == c.value && !result.bytes.reg_d0);
    } else if (c.family == BoschFamily::Bme68x) {
      CHECK(bus.reads.size() == 3 && bus.reads[0].reg == 0xD0 &&
            bus.reads[1].reg == 0x00 && bus.reads[2].reg == 0xF0);
      CHECK(result.identity->variant_id == c.f0 && result.bytes.reg_f0 == c.f0);
    } else {
      CHECK(bus.reads.size() == 2 && bus.reads[0].reg == 0xD0 &&
            bus.reads[1].reg == 0x00);
      CHECK(!result.identity->variant_id && !result.bytes.reg_f0);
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
  CHECK(result.identity.error() == BoschIdentifyError::Ambiguous);
  CHECK(result.bytes.reg_d0 == 0x60 && result.bytes.reg_00 == 0x60);
  // A BME68x whose res_heat_val at 0x00 reads 0x50. 0xF0 is not read.
  bus.registers[0x76][0xD0] = 0x61;
  bus.registers[0x76][0x00] = 0x50;
  bus.reads.clear();
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(result.identity.error() == BoschIdentifyError::Ambiguous);
  CHECK(bus.reads.size() == 2 && !result.bytes.reg_f0);
  // A BME68x variant_id the datasheets do not list.
  bus.registers[0x76][0x00] = 0x28;
  bus.registers[0x76][0xF0] = 0x02;
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(result.identity.error() == BoschIdentifyError::UnknownVariant);
  CHECK(result.bytes.reg_f0 == 0x02);
  // Nothing known.
  bus.registers[0x76][0xD0] = 0x55;
  bus.registers[0x76][0x00] = 0x00;
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(result.identity.error() == BoschIdentifyError::UnknownChipId);
  // A BMP5xx still booting reads 0 at 0x01.
  bus.add(0x46);
  result = identify_bosch(bus.read_only(), 0x46);
  CHECK(result.identity.error() == BoschIdentifyError::UnknownChipId &&
        result.bytes.reg_01 == 0x00);
}

void failures() {
  BoschFakeBus bus;
  bus.add(0x77);
  bus.registers[0x77][0xD0] = 0x61;
  bus.registers[0x77][0xF0] = 0x01;
  // Each of the three reads can fail. The bytes read so far come back.
  bus.fail_read_reg = 0xD0;
  auto result = identify_bosch(bus.read_only(), 0x77);
  CHECK(result.identity.error() == BoschIdentifyError::ReadFailed &&
        !result.bytes.reg_d0);
  bus.fail_read_reg = 0x00;
  result = identify_bosch(bus.read_only(), 0x77);
  CHECK(result.identity.error() == BoschIdentifyError::ReadFailed &&
        result.bytes.reg_d0 == 0x61 && !result.bytes.reg_00);
  bus.fail_read_reg = 0xF0;
  result = identify_bosch(bus.read_only(), 0x77);
  CHECK(result.identity.error() == BoschIdentifyError::ReadFailed &&
        result.bytes.reg_00 == 0x00 && !result.bytes.reg_f0);
  bus.fail_read_reg = 0x01;
  bus.add(0x47);
  result = identify_bosch(bus.read_only(), 0x47);
  CHECK(result.identity.error() == BoschIdentifyError::ReadFailed);
  // Nothing answers at 0x76.
  result = identify_bosch(bus.read_only(), 0x76);
  CHECK(result.identity.error() == BoschIdentifyError::ReadFailed);
  // No bus traffic for a wrong address or a missing callback.
  bus.reads.clear();
  CHECK(identify_bosch(bus.read_only(), 0x48).identity.error() ==
        BoschIdentifyError::InvalidAddress);
  CHECK(identify_bosch(bus.read_only(), 0x75).identity.error() ==
        BoschIdentifyError::InvalidAddress);
  CHECK(bus.reads.empty());
  CHECK(identify_bosch({}, 0x76).identity.error() ==
        BoschIdentifyError::IoUnset);
}

// A TCA9548A stores the register byte as its control register and answers a
// read with it (TCA9548A 7.5.3.2 and 7.5.4).
struct Tca9548a {
  std::uint8_t control = 0x00;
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
};

void switch_at_the_same_address() {
  Tca9548a tca;
  const codecs::BoschIo io{.context = &tca, .read = Tca9548a::read,
                           .write = nullptr};
  const auto result = identify_bosch(io, 0x77);
  CHECK(result.identity.error() == BoschIdentifyError::UnknownChipId);
  CHECK(result.bytes.reg_d0 == 0xD0 && result.bytes.reg_00 == 0x00);
  // 0xD0 first and 0x00 last, so the switch ends with every channel off.
  CHECK(tca.history.size() == 2 && tca.history[0] == 0xD0 &&
        tca.control == 0x00);
}

} // namespace

int main() {
  identify_every_part();
  collisions_and_unknowns();
  failures();
  switch_at_the_same_address();
  return 0;
}
