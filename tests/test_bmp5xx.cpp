// BMP581 and BMP585 on a fake bus. The parts compensate on chip, so the
// decode is the fixed point scaling of BMP581 7.11 to 7.16.

#include "embedded_sensor_codecs/bmp5xx.h"

#include "bosch_fake_bus.h"
#include "check.h"

#include <array>
#include <cstdint>
#include <string_view>
#include <utility>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Bmp5xx;
using codecs::Bmp5xxError;
using codecs::Bmp5xxMode;
using codecs::Bmp5xxVariant;
using embedded_sensor_codecs_test::BoschFakeBus;
using Write = std::pair<std::uint8_t, std::uint8_t>;

// 0x1D to 0x22. 25.0 °C is 25 * 2^16 = 0x190000. 101325 Pa is
// 101325 * 2^6 = 0x62F340.
constexpr std::array<std::uint8_t, 6> kData{0x00, 0x00, 0x19,
                                            0x40, 0xF3, 0x62};
static_assert(Bmp5xx::parse_raw(kData).temperature == 0x190000);
static_assert(Bmp5xx::parse_raw(kData).pressure == 0x62F340);
static_assert(*Bmp5xx::decode(Bmp5xx::parse_raw(kData)).temperature_c ==
              25.0f);
static_assert(*Bmp5xx::decode(Bmp5xx::parse_raw(kData)).pressure_hpa ==
              1013.25f);
// Temperature is signed. -10 °C is 0xF60000.
constexpr std::array<std::uint8_t, 6> kCold{0x00, 0x00, 0xF6,
                                            0x40, 0xF3, 0x62};
static_assert(Bmp5xx::parse_raw(kCold).temperature == -655360);
static_assert(*Bmp5xx::decode(Bmp5xx::parse_raw(kCold)).temperature_c ==
              -10.0f);
// 1/2^16 °C and 1/2^6 Pa steps. 0x62F341 is 101325 Pa plus one step.
constexpr std::array<std::uint8_t, 6> kSteps{0x01, 0x00, 0x00,
                                             0x41, 0xF3, 0x62};
static_assert(*Bmp5xx::decode(Bmp5xx::parse_raw(kSteps)).temperature_c ==
              1.0f / 65536.0f);
static_assert(*Bmp5xx::decode(Bmp5xx::parse_raw(kSteps)).pressure_hpa ==
              6484801.0f / 6400.0f);

// The range rule of bosch_common.h, -45 to 90 °C and 250 to 1300 hPa, in the
// raw units. Each channel is judged on its own.
constexpr auto decode_at = [](std::int32_t temperature, std::int32_t pressure) {
  return Bmp5xx::decode({.temperature = temperature, .pressure = pressure});
};
static_assert(*decode_at(-45 * 65536, 101325 * 64).temperature_c == -45.0f);
static_assert(*decode_at(90 * 65536, 101325 * 64).temperature_c == 90.0f);
static_assert(*decode_at(25 * 65536, 25000 * 64).pressure_hpa == 250.0f);
static_assert(*decode_at(25 * 65536, 130000 * 64).pressure_hpa == 1300.0f);
static_assert(!decode_at(90 * 65536, 130000 * 64).out_of_range);
static_assert(decode_at(-45 * 65536 - 1, 101325 * 64).out_of_range);
static_assert(!decode_at(-45 * 65536 - 1, 101325 * 64).temperature_c);
static_assert(decode_at(-45 * 65536 - 1, 101325 * 64).pressure_hpa.has_value());
static_assert(decode_at(90 * 65536 + 1, 101325 * 64).out_of_range);
static_assert(!decode_at(90 * 65536 + 1, 101325 * 64).temperature_c);
static_assert(decode_at(25 * 65536, 25000 * 64 - 1).out_of_range);
static_assert(!decode_at(25 * 65536, 25000 * 64 - 1).pressure_hpa);
static_assert(decode_at(25 * 65536, 25000 * 64 - 1).temperature_c.has_value());
static_assert(decode_at(25 * 65536, 130000 * 64 + 1).out_of_range);
static_assert(!decode_at(25 * 65536, 130000 * 64 + 1).pressure_hpa);
// Raw 0x800000 is -1310.72 hPa. The datasheet defines no marker there, so it
// is an impossible negative pressure.
constexpr std::array<std::uint8_t, 6> kNegative{0x00, 0x00, 0x19,
                                                0x00, 0x00, 0x80};
static_assert(Bmp5xx::parse_raw(kNegative).pressure == -8388608);
static_assert(Bmp5xx::decode(Bmp5xx::parse_raw(kNegative)).out_of_range);
static_assert(!Bmp5xx::decode(Bmp5xx::parse_raw(kNegative)).pressure_hpa);
static_assert(*Bmp5xx::decode(Bmp5xx::parse_raw(kNegative)).temperature_c ==
              25.0f);
// The reset value 0x7F7F7F of every data byte reads as no data.
constexpr std::array<std::uint8_t, 6> kReset{0x7F, 0x7F, 0x7F,
                                             0x7F, 0x7F, 0x7F};
static_assert(!Bmp5xx::decode(Bmp5xx::parse_raw(kReset)).temperature_c);
static_assert(!Bmp5xx::decode(Bmp5xx::parse_raw(kReset)).pressure_hpa);
static_assert(Bmp5xx::decode(Bmp5xx::parse_raw(kReset)).raw.pressure ==
              0x7F7F7F);
// The reset value is no data, not a value out of range.
static_assert(!Bmp5xx::decode(Bmp5xx::parse_raw(kReset)).out_of_range);

// BMP581 table 4, tconv_t plus tconv_p, and 5 % more for the maximum.
static_assert(Bmp5xx::measurement_time({}).typical_us == 2000);
static_assert(Bmp5xx::measurement_time({}).max_us == 2100);
constexpr codecs::Bmp5xxConfig kHighest{
    .pressure_enabled = true,
    .pressure = codecs::Bmp5xxOversampling::X128,
    .temperature = codecs::Bmp5xxOversampling::X8,
    .pressure_filter = codecs::Bmp5xxFilter::Coefficient3,
    .temperature_filter = codecs::Bmp5xxFilter::Coefficient1,
    .odr = codecs::Bmp5xxOdr::Hz10,
    .deep_standby = false};
static_assert(Bmp5xx::measurement_time(kHighest).typical_us == 80400 + 2100);
constexpr codecs::Bmp5xxConfig kTemperatureOnly{
    .pressure_enabled = false,
    .temperature = codecs::Bmp5xxOversampling::X128};
static_assert(Bmp5xx::measurement_time(kTemperatureOnly).typical_us == 20800);
// Table 7. x128 and x8 allow 10 Hz, not 15 Hz.
static_assert(Bmp5xx::odr_allowed(kHighest));
constexpr auto kTooFast = [] {
  auto config = kHighest;
  config.odr = codecs::Bmp5xxOdr::Hz15;
  return config;
}();
static_assert(!Bmp5xx::odr_allowed(kTooFast));
// Table 8. Temperature only at x128 allows 40 Hz.
constexpr auto kTemperature40 = [] {
  auto config = kTemperatureOnly;
  config.odr = codecs::Bmp5xxOdr::Hz40;
  return config;
}();
static_assert(Bmp5xx::odr_allowed(kTemperature40));
static_assert(!Bmp5xx::odr_allowed([] {
  auto config = kTemperatureOnly;
  config.odr = codecs::Bmp5xxOdr::Hz45;
  return config;
}()));
// Table 7 lists whole Hz and the odr codes have exact rates (BMP581 7.34).
// Each limit admits the code whose rate rounds to it and refuses the next
// faster code.
constexpr auto with = [](codecs::Bmp5xxOversampling pressure,
                         codecs::Bmp5xxOversampling temperature,
                         codecs::Bmp5xxOdr odr) {
  codecs::Bmp5xxConfig config{};
  config.pressure = pressure;
  config.temperature = temperature;
  config.odr = odr;
  return config;
};
using O = codecs::Bmp5xxOversampling;
using R = codecs::Bmp5xxOdr;
static_assert(Bmp5xx::kMaxOdrHz[5][0] == 45);
static_assert(Bmp5xx::odr_allowed(with(O::X32, O::X1, R::Hz45))); // 45.025
static_assert(!Bmp5xx::odr_allowed(with(O::X32, O::X1, R::Hz50p1)));
static_assert(Bmp5xx::odr_allowed(with(O::X16, O::X64, R::Hz45))); // 45
static_assert(Bmp5xx::kMaxOdrHz[4][5] == 50);
static_assert(Bmp5xx::odr_allowed(with(O::X16, O::X32, R::Hz50p1))); // 50.056
static_assert(!Bmp5xx::odr_allowed(with(O::X16, O::X32, R::Hz60)));
static_assert(Bmp5xx::odr_allowed(with(O::X8, O::X64, R::Hz50p1))); // 50
static_assert(Bmp5xx::kMaxOdrHz[3][4] == 100);
static_assert(Bmp5xx::odr_allowed(with(O::X8, O::X16, R::Hz100p3))); // 100.299
static_assert(!Bmp5xx::odr_allowed(with(O::X8, O::X16, R::Hz110p2)));
static_assert(Bmp5xx::odr_allowed(with(O::X4, O::X32, R::Hz100p3))); // 100
static_assert(Bmp5xx::kMaxOdrHz[1][3] == 220);
static_assert(Bmp5xx::odr_allowed(with(O::X2, O::X8, R::Hz218p5))); // 218.537
static_assert(!Bmp5xx::odr_allowed(with(O::X2, O::X8, R::Hz240)));
static_assert(Bmp5xx::kMaxOdrHz[0][5] == 130);
static_assert(Bmp5xx::odr_allowed(with(O::X1, O::X32, R::Hz129p9))); // 129.855
static_assert(!Bmp5xx::odr_allowed(with(O::X1, O::X32, R::Hz140)));
static_assert(Bmp5xx::kMaxOdrHz[0][4] == 200);
static_assert(Bmp5xx::odr_allowed(with(O::X1, O::X16, R::Hz199p1))); // 199.111
static_assert(!Bmp5xx::odr_allowed(with(O::X1, O::X16, R::Hz218p5)));

// DSP_CONFIG resets to 0x03 (BMP581 7.27). A set filter sets its shadow
// select bit, shdw_sel_iir_t 0x08 and shdw_sel_iir_p 0x20, and every other
// bit is kept.
static_assert(Bmp5xx::dsp_config(0x03, kHighest) == 0x2B);
static_assert(Bmp5xx::dsp_config(0x03, {}) == 0x03);
static_assert(Bmp5xx::dsp_config(0xFF, {}) == 0xD7);
static_assert(Bmp5xx::dsp_config(0x03, [] {
                codecs::Bmp5xxConfig config{};
                config.temperature_filter =
                    codecs::Bmp5xxFilter::Coefficient127;
                return config;
              }()) == 0x0B);
static_assert(Bmp5xx::dsp_config(0x03, [] {
                codecs::Bmp5xxConfig config{};
                config.pressure_filter = codecs::Bmp5xxFilter::Coefficient1;
                return config;
              }()) == 0x23);

// The datasheet ids, so a changed constant fails here.
static_assert(Bmp5xx::kChipIdBmp581 == 0x50 && Bmp5xx::kChipIdBmp585 == 0x51);
static_assert(Bmp5xx::kRevId == 0x32);

// set_iir_p 010 at bit 3, set_iir_t 001. press_en, osr_p 111, osr_t 011.
// deep_dis, odr 0x17, normal.
static_assert(Bmp5xx::encode(kHighest, Bmp5xxMode::Normal).dsp_iir == 0x11);
static_assert(Bmp5xx::encode(kHighest, Bmp5xxMode::Normal).osr_config ==
              0x7B);
static_assert(Bmp5xx::encode(kHighest, Bmp5xxMode::Normal).odr_config ==
              0xDD);
static_assert(Bmp5xx::encode(kHighest, Bmp5xxMode::Standby).odr_config ==
              0xDC);
// The reset value of ODR_CONFIG, 0x70, is odr 0x1C (1 Hz), deep standby on.
static_assert(Bmp5xx::encode({.deep_standby = true}, Bmp5xxMode::Standby)
                  .odr_config == 0x70);
static_assert(Bmp5xx::encode({}, Bmp5xxMode::Continuous).odr_config == 0xF3);

static_assert(codecs::bmp5xx_variant_name(Bmp5xxVariant::Bmp581) == "bmp581");
static_assert(codecs::bmp5xx_variant_name(Bmp5xxVariant::Bmp585) == "bmp585");
static_assert(std::string_view{codecs::bmp5xx_error_name(
                  Bmp5xxError::NotStandby)} == "not-standby");
static_assert(std::string_view{
                  codecs::bmp5xx_error_name(Bmp5xxError::UnknownRevision)} ==
              "unknown-revision");

void identify_each_variant() {
  BoschFakeBus bus;
  bus.add(0x46);
  bus.add(0x47);
  bus.registers[0x46][0x01] = 0x50;
  bus.registers[0x47][0x01] = 0x51;
  bus.registers[0x46][0x02] = 0x32;
  bus.registers[0x47][0x02] = 0x32;
  const auto bmp581 = Bmp5xx::identify(bus.read_only(), 0x46);
  CHECK(bmp581 && bmp581->variant == Bmp5xxVariant::Bmp581 &&
        bmp581->chip_id == 0x50 && bmp581->rev_id == 0x32);
  const auto bmp585 = Bmp5xx::identify(bus.read_only(), 0x47);
  CHECK(bmp585 && bmp585->variant == Bmp5xxVariant::Bmp585 &&
        bmp585->address == 0x47 && bmp585->rev_id == 0x32);
  // CHIP_ID and then REV_ID, one byte each.
  CHECK(bus.reads.size() == 4 && bus.reads[0].reg == 0x01 &&
        bus.reads[1].reg == 0x02 && bus.reads[0].size == 1 &&
        bus.reads[1].size == 1 && bus.writes.empty());
  // A matching CHIP_ID alone names no part.
  bus.registers[0x47][0x02] = 0x00;
  CHECK(fails_with(Bmp5xx::identify(bus.read_only(), 0x47),
                   Bmp5xxError::UnknownRevision));
  bus.registers[0x47][0x02] = 0x32;
  bus.fail_read_reg = 0x02;
  CHECK(fails_with(Bmp5xx::identify(bus.read_only(), 0x47),
                   Bmp5xxError::ReadFailed));
  bus.fail_read_reg = -1;
  // REV_ID is not read when CHIP_ID names no part.
  bus.reads.clear();
  // 0 while booting (BMP581 4.3.9).
  bus.registers[0x47][0x01] = 0x00;
  CHECK(fails_with(Bmp5xx::identify(bus.read_only(), 0x47),
                   Bmp5xxError::UnknownChipId));
  CHECK(bus.reads.size() == 1);
  bus.present[0x47] = false;
  CHECK(fails_with(Bmp5xx::identify(bus.read_only(), 0x47),
                   Bmp5xxError::ReadFailed));
  CHECK(fails_with(Bmp5xx::identify(bus.read_only(), 0x76),
                   Bmp5xxError::InvalidAddress));
  CHECK(fails_with(Bmp5xx::identify({}, 0x46), Bmp5xxError::IoUnset));
}

void read_values_and_status() {
  BoschFakeBus bus;
  bus.add(0x46);
  bus.set(0x46, Bmp5xx::kRegData, kData);
  bus.registers[0x46][Bmp5xx::kRegStatus] = 0x02;    // nvm_rdy
  bus.registers[0x46][Bmp5xx::kRegIntStatus] = 0x10; // por
  bus.registers[0x46][Bmp5xx::kRegOsrEff] = 0x80;
  const Bmp5xx sensor(bus.read_only(), {.variant = Bmp5xxVariant::Bmp581,
                                        .address = 0x46,
                                        .chip_id = 0x50,
                                        .rev_id = {}});
  const auto values = sensor.read();
  CHECK(values && values->temperature_c == 25.0f &&
        values->pressure_hpa == 1013.25f);
  CHECK(bus.reads.back().reg == 0x1D && bus.reads.back().size == 6);
  const auto status = sensor.read_power_up_status();
  CHECK(status && status->ok() && status->nvm_ready() && !status->nvm_error() &&
        status->por());
  // STATUS is read before INT_STATUS, which clears on read.
  CHECK(bus.reads[bus.reads.size() - 2].reg == 0x28 &&
        bus.reads.back().reg == 0x27);
  bus.registers[0x46][Bmp5xx::kRegStatus] = 0x06; // nvm_err
  CHECK(!sensor.read_power_up_status()->ok());
  bus.registers[0x46][Bmp5xx::kRegStatus] = 0x02;
  bus.registers[0x46][Bmp5xx::kRegIntStatus] = 0x11; // por and drdy
  CHECK(!sensor.read_power_up_status()->ok());
  const auto effective = sensor.read_effective_osr();
  CHECK(effective && *effective == 0x80);
}

void bus_failures() {
  BoschFakeBus bus;
  bus.add(0x47);
  const Bmp5xx sensor(bus.read_only(), {.variant = Bmp5xxVariant::Bmp585,
                                        .address = 0x47,
                                        .chip_id = 0x51,
                                        .rev_id = {}});
  bus.fail_read_reg = Bmp5xx::kRegData;
  CHECK(fails_with(sensor.read(), Bmp5xxError::ReadFailed));
  bus.fail_read_reg = Bmp5xx::kRegIntStatus;
  CHECK(fails_with(sensor.read_power_up_status(), Bmp5xxError::ReadFailed));
  bus.fail_read_reg = Bmp5xx::kRegOsrEff;
  CHECK(fails_with(sensor.read_effective_osr(), Bmp5xxError::ReadFailed));
  CHECK(fails_with(sensor.configure({}, Bmp5xxMode::Forced),
                   Bmp5xxError::WriteUnset));
  CHECK(fails_with(sensor.standby({}), Bmp5xxError::WriteUnset));
  CHECK(fails_with(sensor.soft_reset(), Bmp5xxError::WriteUnset));
  const Bmp5xx unset({}, {.variant = Bmp5xxVariant::Bmp581,
                          .address = 0x46,
                          .chip_id = 0x50,
                          .rev_id = {}});
  CHECK(fails_with(unset.read_raw(), Bmp5xxError::IoUnset));
}

void configure_order() {
  BoschFakeBus bus;
  bus.add(0x47);
  bus.registers[0x47][Bmp5xx::kRegOdrConfig] = 0x70; // reset value, standby
  bus.registers[0x47][Bmp5xx::kRegDspConfig] = 0x03; // reset value
  const Bmp5xx sensor(bus.read_write(), {.variant = Bmp5xxVariant::Bmp585,
                                         .address = 0x47,
                                         .chip_id = 0x51,
                                         .rev_id = {}});
  CHECK(sensor.configure(kHighest, Bmp5xxMode::Normal).has_value());
  // pwr_mode is read first and DSP_CONFIG second. Then DSP_CONFIG with both
  // shadow select bits, DSP_IIR, OSR_CONFIG and ODR_CONFIG last.
  CHECK(bus.reads.size() == 2 && bus.reads[0].reg == 0x37 &&
        bus.reads[1].reg == 0x30);
  const std::array<Write, 4> expected{
      {{0x30, 0x2B}, {0x31, 0x11}, {0x36, 0x7B}, {0x37, 0xDD}}};
  CHECK(bus.writes.size() == expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i)
    CHECK(bus.writes[i] == expected[i]);
  // The part is now measuring. configure() refuses and writes nothing.
  bus.writes.clear();
  CHECK(sensor.read_mode() == Bmp5xxMode::Normal);
  CHECK(fails_with(sensor.configure(kHighest, Bmp5xxMode::Forced),
                   Bmp5xxError::NotStandby));
  CHECK(bus.writes.empty());
  CHECK(sensor.standby(kHighest).has_value());
  CHECK(bus.writes.size() == 1 && (bus.writes[0] == Write{0x37, 0xDC}));
  CHECK(sensor.read_mode() == Bmp5xxMode::Standby);
  // An ODR above table 7 is refused before any bus traffic.
  bus.writes.clear();
  bus.reads.clear();
  CHECK(fails_with(sensor.configure(kTooFast, Bmp5xxMode::Normal),
                   Bmp5xxError::OdrTooFast));
  CHECK(bus.writes.empty() && bus.reads.empty());
  // Forced mode ignores the ODR.
  CHECK(sensor.configure(kTooFast, Bmp5xxMode::Forced).has_value());
  CHECK(bus.writes.back() == (Write{0x37, 0xDA}));
  // Bypass filters clear the shadow select bits and keep the other bits of
  // DSP_CONFIG.
  bus.registers[0x47][Bmp5xx::kRegOdrConfig] = 0x70;
  bus.registers[0x47][Bmp5xx::kRegDspConfig] = 0xFF;
  bus.writes.clear();
  CHECK(sensor.configure({}, Bmp5xxMode::Forced).has_value());
  CHECK(bus.writes.front() == (Write{0x30, 0xD7}));
  // A failed mode read, DSP_CONFIG read or write stops the sequence.
  bus.registers[0x47][Bmp5xx::kRegOdrConfig] = 0x70;
  bus.writes.clear();
  bus.fail_read_reg = 0x37;
  CHECK(fails_with(sensor.configure(kHighest, Bmp5xxMode::Forced),
                   Bmp5xxError::ReadFailed));
  bus.fail_read_reg = 0x30;
  CHECK(fails_with(sensor.configure(kHighest, Bmp5xxMode::Forced),
                   Bmp5xxError::ReadFailed));
  CHECK(bus.writes.empty());
  bus.fail_read_reg = -1;
  bus.fail_write_reg = 0x36;
  CHECK(fails_with(sensor.configure(kHighest, Bmp5xxMode::Forced),
                   Bmp5xxError::WriteFailed));
  CHECK(bus.writes.size() == 3);
  bus.fail_write_reg = -1;
  bus.writes.clear();
  CHECK(sensor.soft_reset().has_value());
  CHECK(bus.writes.size() == 1 && (bus.writes[0] == Write{0x7E, 0xB6}));
}

} // namespace

int main() {
  identify_each_variant();
  read_values_and_status();
  bus_failures();
  configure_order();
  return 0;
}
