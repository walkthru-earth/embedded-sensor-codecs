// BMP280 and BME280 on a fake bus. The temperature and pressure vector is
// the worked example of BMP280 3.12. The humidity vector uses invented trim
// words, checked against an independent transcription of the BME280 4.2.3
// integer formula and its 8.1 double formula, which give 54.997 and 55.001
// %RH. The dig_H3 vectors match bme280.c of the Bosch BME280 Sensor API at
// commit c90d419 (64-bit build), compiled in a scratch harness that is not
// shipped.

#include "embedded_sensor_codecs/bme280.h"

#include "bosch_fake_bus.h"
#include "check.h"

#include <array>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>
#include <utility>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Bme280;
using codecs::Bme280Error;
using codecs::Bme280Variant;
using embedded_sensor_codecs_test::BoschFakeBus;
using embedded_sensor_codecs_test::near;
using Write = std::pair<std::uint8_t, std::uint8_t>;

// 0x88 to 0xA1. The BMP280 3.12 trim words, then reserved 0xA0 and dig_H1
// at 0xA1.
constexpr std::array<std::uint8_t, 26> kBlock0{
    0x70, 0x6B, 0x43, 0x67, 0x18, 0xFC, 0x7D, 0x8E, 0x43, 0xD6, 0xD0, 0x0B, 0x27,
    0x0B, 0x8C, 0x00, 0xF9, 0xFF, 0x8C, 0x3C, 0xF8, 0xC6, 0x70, 0x17, 0x00, 0x4B};
// 0xE1 to 0xE7. dig_H2 362, H3 0, H4 313, H5 50, H6 30.
constexpr std::array<std::uint8_t, 7> kBlock1{0x6A, 0x01, 0x00, 0x13,
                                              0x29, 0x03, 0x1E};
// 0xF7 to 0xFE. adc_P 415148, adc_T 519888, adc_H 30000.
constexpr std::array<std::uint8_t, 8> kData{0x65, 0x5A, 0xC0, 0x7E,
                                            0xED, 0x00, 0x75, 0x30};

constexpr auto kCalibration =
    *Bme280::parse_calibration(Bme280Variant::Bme280, kBlock0, kBlock1);

// The trim words of BMP280 3.12 come back from the register bytes.
static_assert(kCalibration.t1 == 27504 && kCalibration.t2 == 26435 &&
              kCalibration.t3 == -1000);
static_assert(kCalibration.p1 == 36477 && kCalibration.p2 == -10685 &&
              kCalibration.p3 == 3024 && kCalibration.p4 == 2855 &&
              kCalibration.p5 == 140 && kCalibration.p6 == -7 &&
              kCalibration.p7 == 15500 && kCalibration.p8 == -14600 &&
              kCalibration.p9 == 6000);
static_assert(kCalibration.h1 == 75 && kCalibration.h2 == 362 &&
              kCalibration.h3 == 0 && kCalibration.h4 == 313 &&
              kCalibration.h5 == 50 && kCalibration.h6 == 30);
// Negative dig_H4 and dig_H5 carry the sign in the high byte.
constexpr std::array<std::uint8_t, 7> kNegativeBlock1{0, 0, 0, 0xFE,
                                                      0x3A, 0xFD, 0};
static_assert(Bme280::parse_calibration(Bme280Variant::Bme280, kBlock0,
                                        kNegativeBlock1)
                  ->h4 == -32 + 0x0A);
static_assert(Bme280::parse_calibration(Bme280Variant::Bme280, kBlock0,
                                        kNegativeBlock1)
                  ->h5 == -48 + 0x03);
// The BMP280 has no humidity words.
static_assert(Bme280::parse_calibration(Bme280Variant::Bmp280, kBlock0,
                                        kBlock1)
                  ->h2 == 0);

// Calibration that no real part holds is refused. par_t1 and par_p1 at 0 or
// 0xFFFF, which also covers a blank block0, and a blank BME280 block1.
constexpr auto with_word = [](std::size_t at, std::uint16_t word) {
  auto block = kBlock0;
  block[at] = static_cast<std::uint8_t>(word & 0xFF);
  block[at + 1] = static_cast<std::uint8_t>(word >> 8);
  return block;
};
constexpr bool refused(const std::array<std::uint8_t, 26> &block0,
                       const std::array<std::uint8_t, 7> &block1,
                       Bme280Variant variant = Bme280Variant::Bme280) {
  const auto c = Bme280::parse_calibration(variant, block0, block1);
  return !c && c.error() == Bme280Error::InvalidCalibration;
}
static_assert(refused(with_word(0, 0x0000), kBlock1));
static_assert(refused(with_word(0, 0xFFFF), kBlock1));
static_assert(refused(with_word(6, 0x0000), kBlock1));
static_assert(refused(with_word(6, 0xFFFF), kBlock1));
static_assert(refused(with_word(6, 0xFFFF), kBlock1, Bme280Variant::Bmp280));
static_assert(refused(std::array<std::uint8_t, 26>{}, kBlock1));
constexpr std::array<std::uint8_t, 7> kZeros1{};
constexpr std::array<std::uint8_t, 7> kOnes1{0xFF, 0xFF, 0xFF, 0xFF,
                                             0xFF, 0xFF, 0xFF};
static_assert(refused(kBlock0, kZeros1));
static_assert(refused(kBlock0, kOnes1));
// The BMP280 ignores block1, so a blank one is fine there.
static_assert(Bme280::parse_calibration(Bme280Variant::Bmp280, kBlock0,
                                        kOnes1)
                  .has_value());
// The words next to the extremes pass.
static_assert(Bme280::parse_calibration(Bme280Variant::Bme280,
                                        with_word(0, 0x0001), kBlock1)
                  .has_value());
static_assert(Bme280::parse_calibration(Bme280Variant::Bme280,
                                        with_word(6, 0xFFFE), kBlock1)
                  .has_value());

constexpr auto kRaw = Bme280::parse_raw(Bme280Variant::Bme280, kData);
static_assert(kRaw.pressure == 415148 && kRaw.temperature == 519888 &&
              kRaw.humidity == 30000);
static_assert(Bme280::parse_raw(Bme280Variant::Bmp280, kData).humidity ==
              Bme280::kSkippedHumidity);

// BMP280 3.12. The table prints 25767236 for the int64 pressure. The exact
// integer result of the printed formula is 25767233, which an independent
// transcription confirms. The table footnote says integer results may
// deviate slightly.
static_assert(Bme280::compensate_temperature(kCalibration, 519888)->centi_c ==
              2508);
static_assert(Bme280::compensate_temperature(kCalibration, 519888)->t_fine ==
              128422);
static_assert(*Bme280::compensate_pressure_q24_8(kCalibration, 128422,
                                                 415148) == 25767233);
static_assert(*Bme280::compensate_humidity_q22_10(kCalibration, 128422,
                                                  30000) == 56317);
// dig_H3 is 0 above. Nonzero values, the same as the Bosch Sensor API.
constexpr auto with_h3 = [](std::uint8_t h3) {
  auto c = kCalibration;
  c.h3 = h3;
  return c;
};
static_assert(*Bme280::compensate_humidity_q22_10(with_h3(25), 128422,
                                                  30000) == 56342);
static_assert(*Bme280::compensate_humidity_q22_10(with_h3(255), 128422,
                                                  30000) == 56565);

// Skipped channels read 0x80000 and 0x8000 (BMP280 3.3, BME280 5.4.3).
static_assert(!Bme280::compensate_temperature(kCalibration, 0x80000));
static_assert(!Bme280::compensate_pressure_q24_8(kCalibration, 128422,
                                                 0x80000));
static_assert(!Bme280::compensate_humidity_q22_10(kCalibration, 128422,
                                                  0x8000));
// p1 = 0 makes the datasheet return 0, here it is empty.
constexpr auto kZeroP1 = [] {
  auto c = kCalibration;
  c.p1 = 0;
  return c;
}();
static_assert(!Bme280::compensate_pressure_q24_8(kZeroP1, 128422, 415148));
// A 64-bit product overflows in the pressure formula with these random
// words, found by a random search. bosch_detail::Checked turns that into an
// empty value. Without the check the wrapped product gives 11988162, a
// plausible 468.3 hPa.
constexpr codecs::Bme280Calibration kOverflow{
    .t1 = 62404, .t2 = 29096, .t3 = -19234, .p1 = 41075, .p2 = 22056,
    .p3 = -1247, .p4 = 7902, .p5 = 20771, .p6 = 10457, .p7 = -19695,
    .p8 = 1630, .p9 = 16962};
static_assert(!Bme280::compensate_pressure_q24_8(kOverflow, -2652665, 105834));
// Checked itself, for the products, sums and differences of every formula.
constexpr bool checked_fails(auto operation) {
  codecs::bosch_detail::Checked k;
  (void)operation(k);
  return !k.ok();
}
constexpr std::int64_t kMax64 = std::numeric_limits<std::int64_t>::max();
constexpr std::int64_t kMin64 = std::numeric_limits<std::int64_t>::min();
static_assert(checked_fails([](auto &k) { return k.mul(kMax64 / 2 + 1, 2); }));
static_assert(checked_fails([](auto &k) { return k.mul(kMin64, -1); }));
static_assert(!checked_fails([](auto &k) { return k.mul(kMax64 / 2, 2); }));
static_assert(checked_fails([](auto &k) { return k.add(kMax64, 1); }));
static_assert(checked_fails([](auto &k) { return k.add(kMin64, -1); }));
static_assert(!checked_fails([](auto &k) { return k.add(kMax64 - 1, 1); }));
static_assert(checked_fails([](auto &k) { return k.sub(kMin64, 1); }));
static_assert(!checked_fails([](auto &k) { return k.sub(kMin64 + 1, 1); }));
static_assert(checked_fails([](auto &k) { return k.shl(1, 63); }));
static_assert(checked_fails([](auto &k) { return k.div(1, 0); }));
static_assert(checked_fails([](auto &k) { return k.div(kMin64, -1); }));
// After a failure every call returns 0.
static_assert([] {
  codecs::bosch_detail::Checked k;
  (void)k.add(kMax64, 1);
  return k.add(1, 1) == 0 && k.mul(2, 3) == 0 && !k.ok();
}());

// The range rule of bosch_common.h. The temperature edges with this
// calibration are adc_T 297984 (-45.00 °C) and 728687 (90.00 °C). At
// t_fine 128422 the pressure edges are adc_P 332241 (1149.998 hPa) and 859274
// (250.001 hPa).
constexpr auto decode_at = [](std::uint32_t adc_t, std::uint32_t adc_p) {
  return Bme280::decode(Bme280Variant::Bme280, kCalibration,
                        {.pressure = adc_p, .temperature = adc_t,
                         .humidity = 30000});
};
static_assert(*decode_at(297984, 415148).temperature_c == -45.0f);
static_assert(*decode_at(728687, 415148).temperature_c == 90.0f);
static_assert(!decode_at(728687, 415148).out_of_range);
// A temperature out of range drops all three values.
static_assert(decode_at(297983, 415148).out_of_range);
static_assert(!decode_at(297983, 415148).temperature_c);
static_assert(!decode_at(297983, 415148).pressure_hpa);
static_assert(!decode_at(297983, 415148).relative_humidity_percent);
static_assert(decode_at(728688, 415148).out_of_range);
static_assert(!decode_at(728688, 415148).temperature_c);
// The ADC extremes give -140.88 °C and 187.55 °C, never reported.
static_assert(Bme280::compensate_temperature(kCalibration, 0)->centi_c ==
              -14088);
static_assert(Bme280::compensate_temperature(kCalibration, 0xFFFFF)->centi_c ==
              18755);
static_assert(decode_at(0, 415148).out_of_range);
static_assert(decode_at(0xFFFFF, 415148).out_of_range);
// Pressure keeps the temperature and humidity when it alone is out of range.
static_assert(decode_at(519888, 332241).pressure_hpa.has_value());
static_assert(decode_at(519888, 859274).pressure_hpa.has_value());
static_assert(decode_at(519888, 332240).out_of_range);
static_assert(!decode_at(519888, 332240).pressure_hpa);
static_assert(decode_at(519888, 332240).temperature_c.has_value());
static_assert(decode_at(519888, 332240).relative_humidity_percent.has_value());
static_assert(decode_at(519888, 859275).out_of_range);
static_assert(!decode_at(519888, 859275).pressure_hpa);
// A real reading sets nothing.
static_assert(!decode_at(519888, 415148).out_of_range);

// Humidity is clamped to 0 and 100 %RH as the datasheet does.
static_assert(*Bme280::compensate_humidity_q22_10(kCalibration, 128422, 0) ==
              0);
static_assert(*Bme280::compensate_humidity_q22_10(kCalibration, 128422,
                                                  0xFFFF) == 102400);

// BME280 9.1 and table 13 of BMP280 3.8.1.
constexpr codecs::Bme280Config kUltraLow{
    .temperature = codecs::Bme280Oversampling::X1,
    .pressure = codecs::Bme280Oversampling::X1,
    .humidity = codecs::Bme280Oversampling::Skipped,
    .filter = codecs::Bme280Filter::Off,
    .standby = codecs::Bme280Standby::Ms0p5};
static_assert(Bme280::measurement_time(Bme280Variant::Bmp280, kUltraLow)
                  .typical_us == 5500);
static_assert(Bme280::measurement_time(Bme280Variant::Bmp280, kUltraLow)
                  .max_us == 6425);
constexpr codecs::Bme280Config kUltraHigh{
    .temperature = codecs::Bme280Oversampling::X2,
    .pressure = codecs::Bme280Oversampling::X16,
    .humidity = codecs::Bme280Oversampling::X1,
    .filter = codecs::Bme280Filter::Coefficient16,
    .standby = codecs::Bme280Standby::Ms62p5};
static_assert(Bme280::measurement_time(Bme280Variant::Bmp280, kUltraHigh)
                  .typical_us == 37500);
static_assert(Bme280::measurement_time(Bme280Variant::Bmp280, kUltraHigh)
                  .max_us == 43225);
static_assert(Bme280::measurement_time(Bme280Variant::Bme280, kUltraHigh)
                  .typical_us == 37500 + 2500);
// Standby code 6 is 10 ms on the BME280 and 2000 ms on the BMP280.
constexpr codecs::Bme280Config kCode6{.standby = codecs::Bme280Standby::Code6};
static_assert(Bme280::normal_period(Bme280Variant::Bme280, kCode6).typical_us ==
              Bme280::measurement_time(Bme280Variant::Bme280, kCode6)
                      .typical_us +
                  10000);
static_assert(Bme280::normal_period(Bme280Variant::Bmp280, kCode6).typical_us ==
              Bme280::measurement_time(Bme280Variant::Bmp280, kCode6)
                      .typical_us +
                  2000000);
static_assert(Bme280::oversampling_factor(codecs::Bme280Oversampling::X16) ==
              16);
static_assert(Bme280::oversampling_factor(codecs::Bme280Oversampling::Skipped) ==
              0);

// osrs_t 010, osrs_p 101, mode 11, t_sb 001, filter 100.
static_assert(Bme280::encode(Bme280Variant::Bme280, kUltraHigh,
                             codecs::Bme280Mode::Normal)
                  .ctrl_meas == 0x57);
static_assert(Bme280::encode(Bme280Variant::Bme280, kUltraHigh,
                             codecs::Bme280Mode::Normal)
                  .config == 0x30);
static_assert(Bme280::encode(Bme280Variant::Bme280, kUltraHigh,
                             codecs::Bme280Mode::Forced)
                  .ctrl_hum == 0x01);
static_assert(Bme280::encode(Bme280Variant::Bmp280, kUltraHigh,
                             codecs::Bme280Mode::Forced)
                  .ctrl_hum == 0x00);

static_assert(codecs::bme280_variant_name(Bme280Variant::Bmp280) == "bmp280");
static_assert(codecs::bme280_variant_name(Bme280Variant::Bme280) == "bme280");
// The datasheet ids, so a changed constant fails here.
static_assert(codecs::Bme280::kChipIdBmp280 == 0x58 &&
              codecs::Bme280::kChipIdBme280 == 0x60);
static_assert(codecs::bme280_capabilities(Bme280Variant::Bme280).humidity);
static_assert(!codecs::bme280_capabilities(Bme280Variant::Bmp280).humidity);
static_assert(std::string_view{codecs::bme280_error_name(
                  Bme280Error::UnknownChipId)} == "unknown-chip-id");
static_assert(std::string_view{codecs::bme280_error_name(
                  Bme280Error::InvalidCalibration)} == "invalid-calibration");
static_assert(std::string_view{codecs::bme280_error_name(
                  Bme280Error::NvmCopying)} == "nvm-copying");

void identify_each_variant() {
  BoschFakeBus bus;
  bus.add(0x76);
  bus.add(0x77);
  bus.registers[0x76][0xD0] = 0x58;
  bus.registers[0x77][0xD0] = 0x60;
  const auto bmp = Bme280::identify(bus.read_only(), 0x76);
  CHECK(bmp && bmp->variant == Bme280Variant::Bmp280 && bmp->address == 0x76 &&
        bmp->chip_id == 0x58);
  const auto bme = Bme280::identify(bus.read_only(), 0x77);
  CHECK(bme && bme->variant == Bme280Variant::Bme280 && bme->chip_id == 0x60);
  // One single-byte read of 0xD0 per call and nothing written.
  CHECK(bus.reads.size() == 2 && bus.writes.empty());
  CHECK(bus.reads[0].reg == 0xD0 && bus.reads[0].size == 1);

  // A BME680 at 0xD0 is not a BMx280.
  bus.registers[0x76][0xD0] = 0x61;
  CHECK(fails_with(Bme280::identify(bus.read_only(), 0x76),
                   Bme280Error::UnknownChipId));
  // Wrong address, no callback and NACK.
  bus.reads.clear();
  CHECK(fails_with(Bme280::identify(bus.read_only(), 0x75),
                   Bme280Error::InvalidAddress));
  CHECK(bus.reads.empty());
  CHECK(fails_with(Bme280::identify({}, 0x76), Bme280Error::IoUnset));
  bus.present[0x77] = false;
  CHECK(fails_with(Bme280::identify(bus.read_only(), 0x77),
                   Bme280Error::ReadFailed));
}

void read_full_measurement() {
  BoschFakeBus bus;
  bus.add(0x77);
  bus.set(0x77, Bme280::kRegCalibration0, kBlock0);
  bus.set(0x77, Bme280::kRegCalibration1, kBlock1);
  bus.set(0x77, Bme280::kRegData, kData);
  const Bme280 sensor(bus.read_only(),
                      {.variant = Bme280Variant::Bme280, .address = 0x77,
                       .chip_id = 0x60});
  const auto calibration = sensor.read_calibration();
  CHECK(calibration && calibration->h4 == 313 && calibration->t1 == 27504);
  bus.reads.clear();
  const auto values = sensor.read(*calibration);
  CHECK(values.has_value());
  // One burst of 8 bytes from 0xF7.
  CHECK(bus.reads.size() == 1 && bus.reads[0].reg == 0xF7 &&
        bus.reads[0].size == 8);
  CHECK(values->temperature_c && *values->temperature_c == 25.08f);
  CHECK(values->pressure_hpa &&
        near(*values->pressure_hpa, 25767233.0 / 25600.0, 1e-3));
  CHECK(values->relative_humidity_percent &&
        near(*values->relative_humidity_percent, 56317.0 / 1024.0, 1e-4));
  CHECK(values->raw.humidity == 30000);

  // The BMP280 reads 6 bytes, 0xA1 to 0xE7 are not touched, no humidity.
  // The calibration read starts with the status register.
  const Bme280 bmp(bus.read_only(),
                   {.variant = Bme280Variant::Bmp280, .address = 0x77,
                    .chip_id = 0x58});
  bus.reads.clear();
  const auto bmp_cal = bmp.read_calibration();
  CHECK(bmp_cal && bus.reads.size() == 2 && bus.reads[0].reg == 0xF3 &&
        bus.reads[0].size == 1 && bus.reads[1].reg == 0x88 &&
        bus.reads[1].size == 26);
  const auto bmp_values = bmp.read(*bmp_cal);
  CHECK(bmp_values && bus.reads.back().size == 6);
  CHECK(bmp_values->temperature_c && *bmp_values->temperature_c == 25.08f);
  CHECK(!bmp_values->relative_humidity_percent);
}

void skipped_channels() {
  BoschFakeBus bus;
  bus.add(0x76);
  bus.set(0x76, Bme280::kRegCalibration0, kBlock0);
  bus.set(0x76, Bme280::kRegCalibration1, kBlock1);
  // Pressure and humidity skipped. 0x80000 is 80 00 00, 0x8000 is 80 00.
  constexpr std::array<std::uint8_t, 8> skipped{0x80, 0x00, 0x00, 0x7E,
                                                0xED, 0x00, 0x80, 0x00};
  bus.set(0x76, Bme280::kRegData, skipped);
  const Bme280 sensor(bus.read_only(),
                      {.variant = Bme280Variant::Bme280, .address = 0x76,
                       .chip_id = 0x60});
  const auto values = sensor.read(kCalibration);
  CHECK(values && values->temperature_c && !values->pressure_hpa &&
        !values->relative_humidity_percent);
  // A skipped temperature leaves every value empty.
  constexpr std::array<std::uint8_t, 8> no_temperature{
      0x65, 0x5A, 0xC0, 0x80, 0x00, 0x00, 0x75, 0x30};
  bus.set(0x76, Bme280::kRegData, no_temperature);
  const auto empty = sensor.read(kCalibration);
  CHECK(empty && !empty->temperature_c && !empty->pressure_hpa &&
        !empty->relative_humidity_percent);
}

void bus_failures() {
  BoschFakeBus bus;
  bus.add(0x76);
  const Bme280 sensor(bus.read_only(),
                      {.variant = Bme280Variant::Bme280, .address = 0x76,
                       .chip_id = 0x60});
  // A short read or NACK in the second calibration block or the status.
  bus.fail_read_reg = Bme280::kRegCalibration1;
  CHECK(fails_with(sensor.read_calibration(), Bme280Error::ReadFailed));
  bus.fail_read_reg = Bme280::kRegStatus;
  bus.reads.clear();
  CHECK(fails_with(sensor.read_calibration(), Bme280Error::ReadFailed));
  CHECK(bus.reads.size() == 1);
  bus.fail_read_reg = Bme280::kRegData;
  CHECK(fails_with(sensor.read(kCalibration), Bme280Error::ReadFailed));
  bus.fail_read_reg = Bme280::kRegStatus;
  CHECK(fails_with(sensor.read_status(), Bme280Error::ReadFailed));
  bus.fail_read_reg = -1;
  bus.registers[0x76][Bme280::kRegStatus] = 0x09;
  const auto status = sensor.read_status();
  CHECK(status && status->measuring() && status->im_update());
  // While im_update is set the trimming words are not read at all.
  bus.reads.clear();
  CHECK(fails_with(sensor.read_calibration(), Bme280Error::NvmCopying));
  CHECK(bus.reads.size() == 1 && bus.reads[0].reg == 0xF3);
  // measuring alone does not block it. The blank NVM of this fake bus then
  // reads as calibration no part holds.
  bus.registers[0x76][Bme280::kRegStatus] = 0x08;
  CHECK(fails_with(sensor.read_calibration(), Bme280Error::InvalidCalibration));
  bus.set(0x76, Bme280::kRegCalibration0, kBlock0);
  bus.set(0x76, Bme280::kRegCalibration1, kBlock1);
  CHECK(sensor.read_calibration().has_value());
  // Writes need a write callback.
  CHECK(fails_with(sensor.configure({}, codecs::Bme280Mode::Forced),
                   Bme280Error::WriteUnset));
  CHECK(fails_with(sensor.soft_reset(), Bme280Error::WriteUnset));
  const Bme280 unset({}, {.variant = Bme280Variant::Bme280, .address = 0x76,
                          .chip_id = 0x60});
  CHECK(fails_with(unset.read_raw(), Bme280Error::IoUnset));
}

void configure_order() {
  BoschFakeBus bus;
  bus.add(0x76);
  const Bme280 bme(bus.read_write(),
                   {.variant = Bme280Variant::Bme280, .address = 0x76,
                    .chip_id = 0x60});
  CHECK(bme.configure(kUltraHigh, codecs::Bme280Mode::Normal).has_value());
  // ctrl_meas in sleep, ctrl_hum, config, then ctrl_meas with the mode.
  CHECK(bus.writes.size() == 4);
  CHECK((bus.writes[0] == Write{0xF4, 0x54}));
  CHECK((bus.writes[1] == Write{0xF2, 0x01}));
  CHECK((bus.writes[2] == Write{0xF5, 0x30}));
  CHECK((bus.writes[3] == Write{0xF4, 0x57}));

  // The BMP280 has no ctrl_hum.
  bus.writes.clear();
  const Bme280 bmp(bus.read_write(),
                   {.variant = Bme280Variant::Bmp280, .address = 0x76,
                    .chip_id = 0x58});
  CHECK(bmp.configure(kUltraLow, codecs::Bme280Mode::Forced).has_value());
  CHECK(bus.writes.size() == 3 && bus.writes[0].first == 0xF4 &&
        bus.writes[1].first == 0xF5 && bus.writes[2].first == 0xF4 &&
        bus.writes[2].second == 0x25);

  // A NACK stops the sequence at once.
  bus.writes.clear();
  bus.fail_write_reg = 0xF2;
  CHECK(fails_with(bme.configure(kUltraHigh, codecs::Bme280Mode::Normal),
                   Bme280Error::WriteFailed));
  CHECK(bus.writes.size() == 2);
  bus.fail_write_reg = -1;
  bus.writes.clear();
  CHECK(bme.soft_reset().has_value());
  CHECK(bus.writes.size() == 1 && (bus.writes[0] == Write{0xE0, 0xB6}));
}

} // namespace

int main() {
  identify_each_variant();
  read_full_measurement();
  skipped_channels();
  bus_failures();
  configure_order();
  return 0;
}
