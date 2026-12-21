// BME680 and BME688 on a fake bus. The datasheets print no worked example.
// The trim words are invented, and every expected value comes from an
// independent transcription of the BME680 3.3.1 to 3.4.1 and BME688 3.7
// integer formulas. The float formulas of the same sections agree within
// 0.01 °C, 0.4 Pa, 0.03 %RH, 1 heater step and 1 ohm. The par_h3 and
// pressure branch vectors also match bme68x.c of the Bosch BME68x Sensor API
// at commit 80ea120 (integer build), compiled in a scratch harness that is
// not shipped.

#include "embedded_sensor_codecs/bme68x.h"

#include "bosch_fake_bus.h"
#include "check.h"

#include <array>
#include <cstdint>
#include <string_view>
#include <utility>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Bme68x;
using codecs::Bme68xError;
using codecs::Bme68xVariant;
using embedded_sensor_codecs_test::BoschFakeBus;
using embedded_sensor_codecs_test::near;
using Write = std::pair<std::uint8_t, std::uint8_t>;

// 0x8A to 0xA0. par_t2 26519, t3 3, p1 36477, p2 -10433, p3 88, p4 6328,
// p5 -140, p6 30, p7 36, p8 -3010, p9 -2105, p10 30.
constexpr std::array<std::uint8_t, 23> kBlock0{
    0x97, 0x67, 0x03, 0x00, 0x7D, 0x8E, 0x3F, 0xD7, 0x58, 0x00, 0xB8, 0x18,
    0x74, 0xFF, 0x24, 0x1E, 0x00, 0x00, 0x3E, 0xF4, 0xC7, 0xF7, 0x1E};
// 0xE1 to 0xEE. par_h1 757, h2 1014, h3 0, h4 45, h5 20, h6 120, h7 -100,
// t1 26203, g2 -12234, g1 -30, g3 18.
constexpr std::array<std::uint8_t, 14> kBlock1{0x3F, 0x65, 0x2F, 0x00, 0x2D,
                                               0x14, 0x78, 0x9C, 0x5B, 0x66,
                                               0x36, 0xD0, 0xE2, 0x12};
// 0x00 to 0x04. res_heat_val 40, res_heat_range 1, range_switching_error -1.
constexpr std::array<std::uint8_t, 5> kBlock2{0x28, 0x00, 0x10, 0x00, 0xF0};

constexpr auto kCalibration =
    *Bme68x::parse_calibration(kBlock0, kBlock1, kBlock2);

// Calibration that no real part holds is refused. par_t1 (0xE9, block1) and
// par_p1 (0x8E, block0) at 0 or 0xFFFF, which also covers a blank block0 or
// block1. block2 is not judged.
constexpr bool refused(const std::array<std::uint8_t, 23> &block0,
                       const std::array<std::uint8_t, 14> &block1) {
  const auto c = Bme68x::parse_calibration(block0, block1, kBlock2);
  return !c && c.error() == Bme68xError::InvalidCalibration;
}
constexpr auto with_t1 = [](std::uint16_t word) {
  auto block = kBlock1;
  block[8] = static_cast<std::uint8_t>(word & 0xFF);
  block[9] = static_cast<std::uint8_t>(word >> 8);
  return block;
};
constexpr auto with_p1 = [](std::uint16_t word) {
  auto block = kBlock0;
  block[4] = static_cast<std::uint8_t>(word & 0xFF);
  block[5] = static_cast<std::uint8_t>(word >> 8);
  return block;
};
static_assert(refused(kBlock0, with_t1(0x0000)));
static_assert(refused(kBlock0, with_t1(0xFFFF)));
static_assert(refused(with_p1(0x0000), kBlock1));
static_assert(refused(with_p1(0xFFFF), kBlock1));
static_assert(refused(std::array<std::uint8_t, 23>{}, kBlock1));
static_assert(Bme68x::parse_calibration(with_p1(0x0001), with_t1(0xFFFE),
                                        kBlock2)
                  .has_value());
static_assert(Bme68x::parse_calibration(kBlock0, kBlock1,
                                        std::array<std::uint8_t, 5>{})
                  .has_value());
static_assert(kCalibration.t1 == 26203 && kCalibration.t2 == 26519 &&
              kCalibration.t3 == 3);
static_assert(kCalibration.p1 == 36477 && kCalibration.p2 == -10433 &&
              kCalibration.p3 == 88 && kCalibration.p4 == 6328 &&
              kCalibration.p5 == -140 && kCalibration.p6 == 30 &&
              kCalibration.p7 == 36 && kCalibration.p8 == -3010 &&
              kCalibration.p9 == -2105 && kCalibration.p10 == 30);
static_assert(kCalibration.h1 == 757 && kCalibration.h2 == 1014 &&
              kCalibration.h3 == 0 && kCalibration.h4 == 45 &&
              kCalibration.h5 == 20 && kCalibration.h6 == 120 &&
              kCalibration.h7 == -100);
static_assert(kCalibration.g1 == -30 && kCalibration.g2 == -12234 &&
              kCalibration.g3 == 18);
static_assert(kCalibration.res_heat_val == 40 &&
              kCalibration.res_heat_range == 1 &&
              kCalibration.range_switching_error == -1);

// One field from 0x1D. temp_adc 500000, press_adc 400000, hum_adc 25000.
// BME680 gas at 0x2A and 0x2B, BME688 gas at 0x2C and 0x2D, both gas_adc
// 300, range 5, gas_valid and heat_stab set.
constexpr std::array<std::uint8_t, 17> kField{
    0x80, 0x00, 0x61, 0xA8, 0x00, 0x7A, 0x12, 0x00, 0x61,
    0xA8, 0x00, 0x00, 0x00, 0x4B, 0x35, 0x4B, 0x35};

constexpr auto kRaw680 = Bme68x::parse_raw(Bme68xVariant::Bme680, kField);
static_assert(kRaw680.new_data() && !kRaw680.measuring());
static_assert(kRaw680.pressure == 400000 && kRaw680.temperature == 500000 &&
              kRaw680.humidity == 25000);
static_assert(kRaw680.gas_adc == 300 && kRaw680.gas_range == 5 &&
              kRaw680.gas_valid && kRaw680.heater_stable);
// The BME688 gas bytes sit two bytes later.
constexpr auto kNoGas688 = [] {
  auto field = kField;
  field[16] = 0x05;
  return field;
}();
static_assert(!Bme68x::parse_raw(Bme68xVariant::Bme688, kNoGas688).gas_valid);
static_assert(Bme68x::parse_raw(Bme68xVariant::Bme680, kNoGas688).gas_valid);

static_assert(Bme68x::compensate_temperature(kCalibration, 500000)->t_fine ==
              130722);
static_assert(Bme68x::compensate_temperature(kCalibration, 500000)->centi_c ==
              2553);
static_assert(*Bme68x::compensate_pressure_pa(kCalibration, 130722, 400000) ==
              93776);
// Both orders of the pressure division. press_adc 600000 takes the
// "press >= 2^30" branch, where the other order gives 59474, and 650000 the
// other branch, where the first order gives 50940.
static_assert(*Bme68x::compensate_pressure_pa(kCalibration, 130722, 600000) ==
              59473);
static_assert(*Bme68x::compensate_pressure_pa(kCalibration, 130722, 650000) ==
              50941);
// From about 1065 hPa with par_p10 30, where (pressure >> 8) reaches 416,
// the cube term of bme68x.c lines 891 to 893 (Bosch BME68x Sensor API at
// commit 80ea120) overflows int32 and the API reads 2048 Pa low, 104518 Pa
// at press_adc 326000. The checked 64-bit
// math keeps the value, which matches a 64-bit transcription of the same
// formula. At 330000 both agree.
static_assert(*Bme68x::compensate_pressure_pa(kCalibration, 130722, 330000) ==
              105871);
static_assert(*Bme68x::compensate_pressure_pa(kCalibration, 130722, 326000) ==
              106566);
static_assert(*Bme68x::compensate_humidity_milli_percent(kCalibration, 2553,
                                                         25000) == 71729);
static_assert(*Bme68x::compensate_humidity_milli_percent(kCalibration, 2553,
                                                         0) == -35014);
// par_h3 is 0 above. Nonzero values, the same as the Bosch Sensor API.
constexpr auto with_h3 = [](std::int8_t h3) {
  auto c = kCalibration;
  c.h3 = h3;
  return c;
};
static_assert(*Bme68x::compensate_humidity_milli_percent(with_h3(-7), 2553,
                                                         25000) == 72350);
static_assert(*Bme68x::compensate_humidity_milli_percent(with_h3(20), 2553,
                                                         25000) == 69966);
static_assert(*Bme68x::compensate_humidity_milli_percent(kCalibration, 2553,
                                                         0xFFFF) == 529028);
static_assert(*Bme68x::bme680_gas_resistance_ohm(-1, 300, 5) == 295693);
static_assert(Bme68x::bme688_gas_resistance_ohm(300, 5) == 2367600);
// The 64 MOhm and 8 MOhm corners match the float formulas exactly.
static_assert(Bme68x::bme688_gas_resistance_ohm(512, 0) == 64000000);
static_assert(*Bme68x::bme680_gas_resistance_ohm(0, 512, 0) == 8000000);
// Skipped channels (BME680 5.3.4).
static_assert(!Bme68x::compensate_temperature(kCalibration, 0x80000));
static_assert(!Bme68x::compensate_pressure_pa(kCalibration, 130722, 0x80000));
static_assert(!Bme68x::compensate_humidity_milli_percent(kCalibration, 2553,
                                                         0x8000));
// p1 = 0 would divide by zero.
constexpr auto kZeroP1 = [] {
  auto c = kCalibration;
  c.p1 = 0;
  return c;
}();
static_assert(!Bme68x::compensate_pressure_pa(kZeroP1, 130722, 400000));

// Heater, BME680 3.3.5. 300 °C at 25 °C ambient is code 111, the float
// formula gives 111.8.
static_assert(*Bme68x::heater_resistance_code(kCalibration, 300, 25) == 111);
// Targets above 400 °C are refused, where the Bosch Sensor API caps them.
// Without the cap 800 °C gives code 239.
static_assert(
    Bme68x::heater_resistance_code(kCalibration, 400, 25).has_value());
static_assert(!Bme68x::heater_resistance_code(kCalibration, 401, 25));
static_assert(!Bme68x::heater_resistance_code(kCalibration, 800, 25));
// A code past the 8-bit register is refused, not wrapped. These words give
// 299 at 400 °C, which would wrap to 43.
constexpr auto kHotHeater = [] {
  auto c = kCalibration;
  c.g1 = 127;
  c.g2 = 32767;
  c.res_heat_range = 0;
  c.res_heat_val = 40;
  return c;
}();
static_assert(!Bme68x::heater_resistance_code(kHotHeater, 400, 25));
static_assert(*Bme68x::heater_resistance_code(kHotHeater, 200, 25) == 196);
// gas_wait_0, BME680 5.3.3.3. 100 ms is 25 times 4, code 0x59.
static_assert(*Bme68x::encode_gas_wait(100) == 0x59);
static_assert(Bme68x::gas_wait_ms(0x59) == 100);
static_assert(*Bme68x::encode_gas_wait(63) == 0x3F);
static_assert(*Bme68x::encode_gas_wait(4032) == 0xFF);
static_assert(Bme68x::gas_wait_ms(0xFF) == 4032);
static_assert(!Bme68x::encode_gas_wait(0));
static_assert(!Bme68x::encode_gas_wait(4033));

constexpr codecs::Bme68xConfig kConfig{};
static_assert(Bme68x::encode_forced(Bme68xVariant::Bme680, kConfig,
                                    kCalibration, 25)
                  ->ctrl_gas_1 == 0x10);
static_assert(Bme68x::encode_forced(Bme68xVariant::Bme688, kConfig,
                                    kCalibration, 25)
                  ->ctrl_gas_1 == 0x20);
static_assert(Bme68x::encode_forced(Bme68xVariant::Bme688, kConfig,
                                    kCalibration, 25)
                  ->ctrl_meas == 0x55);
constexpr codecs::Bme68xConfig kNoHeater{.heater = std::nullopt};
static_assert(Bme68x::encode_forced(Bme68xVariant::Bme688, kNoHeater,
                                    kCalibration, 25)
                  ->ctrl_gas_1 == 0x00);
constexpr codecs::Bme68xConfig kLongHeater{
    .heater = codecs::Bme68xHeater{.target_c = 300, .duration_ms = 5000}};
static_assert(Bme68x::encode_forced(Bme68xVariant::Bme680, kLongHeater,
                                    kCalibration, 25)
                  .error() == Bme68xError::InvalidHeater);
constexpr codecs::Bme68xConfig kHotTarget{
    .heater = codecs::Bme68xHeater{.target_c = 401, .duration_ms = 100}};
static_assert(Bme68x::encode_forced(Bme68xVariant::Bme680, kHotTarget,
                                    kCalibration, 25)
                  .error() == Bme68xError::HeaterTargetTooHigh);
constexpr codecs::Bme68xConfig kMaxTarget{
    .heater = codecs::Bme68xHeater{.target_c = 400, .duration_ms = 100}};
static_assert(Bme68x::encode_forced(Bme68xVariant::Bme680, kMaxTarget,
                                    kCalibration, 25)
                  .has_value());

// The range rule of bosch_common.h. With this calibration the temperature
// edges are temp_adc 276856 (-45.00 °C) and 703823 (90.00 °C), and at
// t_fine 130722 the pressure edges are press_adc 277371 (115000 Pa) and
// 802271 (25000 Pa).
constexpr auto decode_at = [](std::uint32_t temp_adc, std::uint32_t press_adc) {
  return Bme68x::decode(Bme68xVariant::Bme680, kCalibration,
                        {.pressure = press_adc, .temperature = temp_adc,
                         .humidity = 25000});
};
static_assert(*decode_at(276856, 400000).temperature_c == -45.0f);
static_assert(*decode_at(703823, 400000).temperature_c == 90.0f);
static_assert(decode_at(276855, 400000).out_of_range);
static_assert(!decode_at(276855, 400000).temperature_c);
static_assert(!decode_at(276855, 400000).pressure_hpa);
static_assert(!decode_at(276855, 400000).relative_humidity_percent);
static_assert(decode_at(703824, 400000).out_of_range);
static_assert(!decode_at(703824, 400000).temperature_c);
static_assert(*decode_at(500000, 277371).pressure_hpa == 1150.0f);
static_assert(*decode_at(500000, 802271).pressure_hpa == 250.0f);
static_assert(!decode_at(500000, 802271).out_of_range);
static_assert(decode_at(500000, 277370).out_of_range);
static_assert(!decode_at(500000, 277370).pressure_hpa);
static_assert(decode_at(500000, 277370).temperature_c.has_value());
static_assert(decode_at(500000, 802272).out_of_range);
static_assert(!decode_at(500000, 802272).pressure_hpa);

static_assert(codecs::bme68x_variant_name(Bme68xVariant::Bme680) == "bme680");
static_assert(codecs::bme68x_variant_name(Bme68xVariant::Bme688) == "bme688");
static_assert(codecs::bme68x_capabilities(Bme68xVariant::Bme680).data_fields ==
              1);
static_assert(codecs::bme68x_capabilities(Bme68xVariant::Bme688).data_fields ==
              3);
static_assert(std::string_view{codecs::bme68x_error_name(
                  Bme68xError::UnknownVariant)} == "unknown-variant");
static_assert(std::string_view{codecs::bme68x_error_name(
                  Bme68xError::InvalidCalibration)} == "invalid-calibration");
static_assert(std::string_view{codecs::bme68x_error_name(
                  Bme68xError::HeaterTargetTooHigh)} ==
              "heater-target-too-high");

void identify_each_variant() {
  BoschFakeBus bus;
  bus.add(0x76);
  bus.add(0x77);
  bus.registers[0x76][0xD0] = 0x61;
  bus.registers[0x76][0xF0] = 0x00;
  bus.registers[0x77][0xD0] = 0x61;
  bus.registers[0x77][0xF0] = 0x01;
  const auto bme680 = Bme68x::identify(bus.read_only(), 0x76);
  CHECK(bme680 && bme680->variant == Bme68xVariant::Bme680 &&
        bme680->variant_id == 0x00 && bme680->chip_id == 0x61);
  const auto bme688 = Bme68x::identify(bus.read_only(), 0x77);
  CHECK(bme688 && bme688->variant == Bme68xVariant::Bme688 &&
        bme688->address == 0x77);
  CHECK(bus.reads.size() == 4 && bus.writes.empty());
  CHECK(bus.reads[0].reg == 0xD0 && bus.reads[1].reg == 0xF0);

  // An unknown variant_id is an error, never a guess.
  bus.registers[0x77][0xF0] = 0x02;
  CHECK(fails_with(Bme68x::identify(bus.read_only(), 0x77),
                   Bme68xError::UnknownVariant));
  // A BME280 is not a BME68x, and 0xF0 is not read.
  bus.registers[0x77][0xD0] = 0x60;
  bus.reads.clear();
  CHECK(fails_with(Bme68x::identify(bus.read_only(), 0x77),
                   Bme68xError::UnknownChipId));
  CHECK(bus.reads.size() == 1);
  bus.fail_read_reg = 0xF0;
  CHECK(fails_with(Bme68x::identify(bus.read_only(), 0x76),
                   Bme68xError::ReadFailed));
  CHECK(fails_with(Bme68x::identify(bus.read_only(), 0x46),
                   Bme68xError::InvalidAddress));
  CHECK(fails_with(Bme68x::identify({}, 0x76), Bme68xError::IoUnset));
}

void read_full_measurement() {
  BoschFakeBus bus;
  bus.add(0x76);
  bus.set(0x76, Bme68x::kRegCalibration0, kBlock0);
  bus.set(0x76, Bme68x::kRegCalibration1, kBlock1);
  bus.set(0x76, Bme68x::kRegCalibration2, kBlock2);
  bus.set(0x76, Bme68x::kRegField0, kField);
  const Bme68x bme680(bus.read_only(),
                      {.variant = Bme68xVariant::Bme680, .address = 0x76,
                       .chip_id = 0x61, .variant_id = 0x00});
  const auto calibration = bme680.read_calibration();
  CHECK(calibration && calibration->g2 == -12234 &&
        calibration->range_switching_error == -1);
  const auto values = bme680.read(*calibration);
  CHECK(values.has_value());
  CHECK(bus.reads.back().reg == 0x1D && bus.reads.back().size == 17);
  CHECK(values->temperature_c && *values->temperature_c == 25.53f);
  CHECK(values->pressure_hpa && near(*values->pressure_hpa, 937.76, 1e-3));
  CHECK(values->relative_humidity_percent &&
        near(*values->relative_humidity_percent, 71.729, 1e-4));
  CHECK(values->gas_resistance_ohm == 295693u);

  const Bme68x bme688(bus.read_only(),
                      {.variant = Bme68xVariant::Bme688, .address = 0x76,
                       .chip_id = 0x61, .variant_id = 0x01});
  const auto values688 = bme688.read(*calibration);
  CHECK(values688 && values688->gas_resistance_ohm == 2367600u);
  // Field 2 of the BME688 is at 0x3F. The BME680 has one field only.
  CHECK(bme688.read_raw(2).has_value() && bus.reads.back().reg == 0x3F);
  CHECK(fails_with(bme688.read_raw(3), Bme68xError::InvalidField));
  CHECK(fails_with(bme680.read_raw(1), Bme68xError::InvalidField));

  // No gas value without gas_valid and heat_stab.
  auto unstable = kField;
  unstable[14] = 0x25; // gas_valid, no heat_stab
  bus.set(0x76, Bme68x::kRegField0, unstable);
  const auto no_gas = bme680.read(*calibration);
  CHECK(no_gas && !no_gas->gas_resistance_ohm && no_gas->temperature_c &&
        !no_gas->raw.heater_stable);
  // Nor with heat_stab alone.
  unstable[14] = 0x15; // heat_stab, no gas_valid
  bus.set(0x76, Bme68x::kRegField0, unstable);
  const auto invalid_gas = bme680.read(*calibration);
  CHECK(invalid_gas && !invalid_gas->gas_resistance_ohm &&
        invalid_gas->raw.heater_stable && !invalid_gas->raw.gas_valid);
  // Humidity is clamped to 0 and 100 %RH, a project choice.
  auto dry = kField;
  dry[8] = 0x00;
  dry[9] = 0x00;
  bus.set(0x76, Bme68x::kRegField0, dry);
  CHECK(bme680.read(*calibration)->relative_humidity_percent == 0.0f);
  auto wet = kField;
  wet[8] = 0xFF;
  wet[9] = 0xFF;
  bus.set(0x76, Bme68x::kRegField0, wet);
  CHECK(bme680.read(*calibration)->relative_humidity_percent == 100.0f);
  // A skipped temperature leaves T, P and H empty.
  auto skipped = kField;
  skipped[5] = 0x80;
  skipped[6] = 0x00;
  skipped[7] = 0x00;
  bus.set(0x76, Bme68x::kRegField0, skipped);
  const auto empty = bme680.read(*calibration);
  CHECK(empty && !empty->temperature_c && !empty->pressure_hpa &&
        !empty->relative_humidity_percent && empty->gas_resistance_ohm);
}

void bus_failures() {
  BoschFakeBus bus;
  bus.add(0x77);
  const Bme68x sensor(bus.read_only(),
                      {.variant = Bme68xVariant::Bme688, .address = 0x77,
                       .chip_id = 0x61, .variant_id = 0x01});
  bus.fail_read_reg = Bme68x::kRegCalibration2;
  CHECK(fails_with(sensor.read_calibration(), Bme68xError::ReadFailed));
  bus.fail_read_reg = Bme68x::kRegField0;
  CHECK(fails_with(sensor.read(kCalibration), Bme68xError::ReadFailed));
  CHECK(fails_with(sensor.configure_forced(kConfig, kCalibration, 25),
                   Bme68xError::WriteUnset));
  CHECK(fails_with(sensor.soft_reset(), Bme68xError::WriteUnset));
  const Bme68x unset({}, {.variant = Bme68xVariant::Bme680, .address = 0x76,
                          .chip_id = 0x61, .variant_id = 0x00});
  CHECK(fails_with(unset.read_raw(), Bme68xError::IoUnset));
}

void configure_order() {
  BoschFakeBus bus;
  bus.add(0x77);
  const Bme68x sensor(bus.read_write(),
                      {.variant = Bme68xVariant::Bme688, .address = 0x77,
                       .chip_id = 0x61, .variant_id = 0x01});
  CHECK(sensor.configure_forced(kConfig, kCalibration, 25).has_value());
  const std::array<Write, 7> expected{{{0x72, 0x01},
                                       {0x74, 0x54},
                                       {0x75, 0x00},
                                       {0x64, 0x59},
                                       {0x5A, 111},
                                       {0x71, 0x20},
                                       {0x74, 0x55}}};
  CHECK(bus.writes.size() == expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i)
    CHECK(bus.writes[i] == expected[i]);
  // An invalid heater writes nothing.
  bus.writes.clear();
  CHECK(fails_with(sensor.configure_forced(kLongHeater, kCalibration, 25),
                   Bme68xError::InvalidHeater));
  CHECK(fails_with(sensor.configure_forced(kHotTarget, kCalibration, 25),
                   Bme68xError::HeaterTargetTooHigh));
  CHECK(bus.writes.empty());
  // A NACK stops the sequence.
  bus.fail_write_reg = 0x64;
  CHECK(fails_with(sensor.configure_forced(kConfig, kCalibration, 25),
                   Bme68xError::WriteFailed));
  CHECK(bus.writes.size() == 4);
  bus.fail_write_reg = -1;
  bus.writes.clear();
  CHECK(sensor.soft_reset().has_value());
  CHECK(bus.writes.size() == 1 && (bus.writes[0] == Write{0xE0, 0xB6}));
}

} // namespace

int main() {
  identify_each_variant();
  read_full_measurement();
  bus_failures();
  configure_order();
  return 0;
}
