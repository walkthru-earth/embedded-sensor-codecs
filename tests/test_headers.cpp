// Every public header together, compiled the way the device builds them,
// with -fno-exceptions and -fno-rtti (see CMakeLists.txt). Nothing here may
// need exceptions, RTTI or the heap.

#include "embedded_sensor_codecs/aht2x.h"
#include "embedded_sensor_codecs/bme280.h"
#include "embedded_sensor_codecs/bme68x.h"
#include "embedded_sensor_codecs/bmp3xx.h"
#include "embedded_sensor_codecs/bmp5xx.h"
#include "embedded_sensor_codecs/bosch_common.h"
#include "embedded_sensor_codecs/bosch_identify.h"
#include "embedded_sensor_codecs/climate_common.h"
#include "embedded_sensor_codecs/climate_identify.h"
#include "embedded_sensor_codecs/ens160.h"
#include "embedded_sensor_codecs/hdc1080.h"
#include "embedded_sensor_codecs/i2c_scan.h"
#include "embedded_sensor_codecs/ltr553.h"
#include "embedded_sensor_codecs/max17048.h"
#include "embedded_sensor_codecs/mhz19.h"
#include "embedded_sensor_codecs/module.h"
#include "embedded_sensor_codecs/pms_frame.h"
#include "embedded_sensor_codecs/pms_status.h"
#include "embedded_sensor_codecs/scd30.h"
#include "embedded_sensor_codecs/scd4x.h"
#include "embedded_sensor_codecs/sen5x.h"
#include "embedded_sensor_codecs/sen6x.h"
#include "embedded_sensor_codecs/senseair_s8.h"
#include "embedded_sensor_codecs/sensirion_0x69.h"
#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/sfa30.h"
#include "embedded_sensor_codecs/sgp4x.h"
#include "embedded_sensor_codecs/sht2x.h"
#include "embedded_sensor_codecs/sht3x.h"
#include "embedded_sensor_codecs/sht4x.h"
#include "embedded_sensor_codecs/sps30.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace codecs = embedded_sensor_codecs;

static_assert(codecs::kVersion == EMBEDDED_SENSOR_CODECS_VERSION_STRING);
static_assert(codecs::kVersionMajor == EMBEDDED_SENSOR_CODECS_VERSION_MAJOR);
// The decoders run at compile time.
static_assert(codecs::Max17048::decode(0xd200, 0x6400).millivolts == 4200);
static_assert(*codecs::Sen6x::decode_sen63c({1, 2, 3, 4, 5, 6, 7}).co2_ppm ==
              7);
static_assert(*codecs::Sen6x::decode_measured<codecs::Sen6xVariant::Sen66>(
                   {1, 2, 3, 4, 5, 6, 7, 8, 9})
                   .co2_ppm == 9);
static_assert(!codecs::Sen6x::decode_measured<codecs::Sen6xVariant::Sen66>(
                   {1, 2, 3, 4, 5, 6, 7, 8, 0xFFFF})
                   .co2_ppm);
static_assert(codecs::sensirion_crc8(std::array<std::uint8_t, 2>{0xBE, 0xEF}) ==
              0x92);
static_assert(*codecs::Sps30::decode_measured_values({0x3F80, 0}).pm1_ug_m3 ==
              1.0f);
static_assert(*codecs::Sen5x::decode_measured_values(
                   {10, 0, 0, 0, 0, 0, 0, 0}, codecs::Sen5xVariant::Sen55)
                   .pm1_ug_m3 == 1.0f);
static_assert(codecs::classify_sps30_product_type("00080000").has_value());
static_assert(codecs::plantower::classify({.present = true}, 0) ==
              codecs::plantower::Reading::Valid);
static_assert(codecs::plantower::pms_capabilities(
                  codecs::plantower::PmsVariant::Pms5003st)
                  .formaldehyde);
static_assert(codecs::plantower::check_variant(std::nullopt, {}) ==
              codecs::plantower::VariantCheck::Pending);
static_assert(*codecs::Sgp4x::decode_sgp41({1, 2}).nox_raw_ticks == 2);
static_assert(*codecs::Sfa30::decode_values({5, 100, 200}).hcho_ppb == 1.0f);
static_assert(*codecs::Ens160::decode_values(std::array<std::uint8_t, 6>{
                                                 0x00, 0x01, 0x00, 0x00, 0x90,
                                                 0x01})
                   .eco2_ppm == 400);
static_assert(*codecs::Scd4x::decode_measurement({500, 0, 0}).co2_ppm == 500);
static_assert(*codecs::Scd30::decode_measurement({0x43C8, 0, 0, 0, 0, 0})
                   .co2_ppm == 400.0f);
static_assert(codecs::Mhz19::decode_reading(codecs::Mhz19::encode_read_co2())
                  .co2_ppm.has_value());
static_assert(codecs::SenseairS8::encode_read_co2().has_value());
static_assert(codecs::Sht4x::temperature_c(65535) == 130.0f);
static_assert(codecs::Sht3x::relative_humidity_percent(65535) == 100.0f);
static_assert(codecs::Sht2x::relative_humidity_percent(0x8000) == 56.5f);
static_assert(codecs::Hdc1080::temperature_c(0x6000) == 21.875f);
static_assert(codecs::Aht2x::temperature_c(0x80000) == 50.0f);
static_assert(codecs::climate_family_name(codecs::ClimateFamily::Sht2x) ==
              "SHT2x");
static_assert(codecs::climate_crc8(std::span<const std::uint8_t, 2>(
                                       std::array<std::uint8_t, 2>{0x68, 0x3A}),
                                   0x00) == 0x7C);
// BMP280 3.12, 25.08 °C.
static_assert(codecs::Bme280::compensate_temperature(
                  {.t1 = 27504, .t2 = 26435, .t3 = -1000}, 519888)
                  ->centi_c == 2508);
static_assert(codecs::Bme68x::bme688_gas_resistance_ohm(512, 0) == 64000000);
static_assert(*codecs::Bmp5xx::decode({.temperature = 0x190000,
                                       .pressure = 0x62F340})
                   .temperature_c == 25.0f);
static_assert(codecs::Bmp3xx::measurement_time_us(codecs::Bmp3xxVariant::Bmp390,
                                                  {}) == 4829);
static_assert(codecs::classify_bosch(0x76, 0x60, 0x60, std::nullopt).error() ==
              codecs::BoschIdentifyError::Ambiguous);
// The scan planner runs at compile time.
// Every address has a hazard, so an empty board probes nothing.
static_assert(codecs::plan_scan(codecs::ScanBoard{})->step_count == 0);
static_assert(codecs::plan_scan(codecs::ScanBoard{
                                    .absent = {codecs::ScanHazard::ByteRegisterPart}})
                  ->step_count == 3);

int main() {
  codecs::plantower::Parser parser{codecs::plantower::Model::Pmsa003};
  codecs::plantower::Parser automatic{};
  automatic.note_wake(0);
  codecs::Sfa30UartParser shdlc;
  codecs::SenseairS8Parser s8;
  codecs::Mhz19Parser mhz19;
  if (s8.push(0xFE).has_value() || mhz19.push(0xFF).has_value())
    return 1;
  return parser.push(0x42).has_value() || automatic.push(0x42).has_value() ||
                 shdlc.push(0x7E).has_value()
             ? 1
             : 0;
}
