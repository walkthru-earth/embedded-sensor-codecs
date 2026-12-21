// BMP388 and BMP390 on a fake bus. The datasheets print no worked example.
// The trim words are invented, and the expected values come from an
// independent double precision transcription of BMP390 8.4 to 8.6, which
// gives 25.312914 °C and 96565.08 Pa. The header computes in float as the
// datasheet prints it. The PAR_P4 vectors come from bmp3.c of the Bosch BMP3
// Sensor API at commit db4cf8e (double build), compiled in a scratch harness
// that is not shipped.

#include "embedded_sensor_codecs/bmp3xx.h"

#include "bosch_fake_bus.h"
#include "check.h"

#include <array>
#include <cstdint>
#include <limits>
#include <string_view>
#include <utility>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Bmp3xx;
using codecs::Bmp3xxError;
using codecs::Bmp3xxVariant;
using embedded_sensor_codecs_test::BoschFakeBus;
using embedded_sensor_codecs_test::near;
using Write = std::pair<std::uint8_t, std::uint8_t>;

// 0x31 to 0x45. T1 27819, T2 19518, T3 -7, P1 -1268, P2 -3536, P3 35, P4 0,
// P5 25307, P6 30616, P7 3, P8 -6, P9 2786, P10 7, P11 -60.
constexpr std::array<std::uint8_t, 21> kTrim{
    0xAB, 0x6C, 0x3E, 0x4C, 0xF9, 0x0C, 0xFB, 0x30, 0xF2, 0x23, 0x00,
    0xDB, 0x62, 0x98, 0x77, 0x03, 0xFA, 0xE2, 0x0A, 0x07, 0xC4};
// 0x03 to 0x09. STATUS with cmd_rdy, drdy_press and drdy_temp, then
// pressure 6640640 and temperature 8516864.
constexpr std::array<std::uint8_t, 7> kData{0x70, 0x00, 0x54, 0x65,
                                            0x00, 0xF5, 0x81};

constexpr auto kCalibration = *Bmp3xx::parse_calibration(kTrim);

// Calibration that no real part holds is refused. NVM_PAR_T1 and NVM_PAR_T2
// at 0 or 0xFFFF, which also covers a blank block.
constexpr auto with_word = [](std::size_t at, std::uint16_t word) {
  auto block = kTrim;
  block[at] = static_cast<std::uint8_t>(word & 0xFF);
  block[at + 1] = static_cast<std::uint8_t>(word >> 8);
  return block;
};
constexpr bool refused(const std::array<std::uint8_t, 21> &block) {
  const auto c = Bmp3xx::parse_calibration(block);
  return !c && c.error() == Bmp3xxError::InvalidCalibration;
}
static_assert(refused(with_word(0, 0x0000)));
static_assert(refused(with_word(0, 0xFFFF)));
static_assert(refused(with_word(2, 0x0000)));
static_assert(refused(with_word(2, 0xFFFF)));
static_assert(refused(std::array<std::uint8_t, 21>{}));
static_assert(Bmp3xx::parse_calibration(with_word(0, 0xFFFE)).has_value());
static_assert(Bmp3xx::parse_calibration(with_word(2, 0x0001)).has_value());
static_assert(kCalibration.t1 == 27819 && kCalibration.t2 == 19518 &&
              kCalibration.t3 == -7);
static_assert(kCalibration.p1 == -1268 && kCalibration.p2 == -3536 &&
              kCalibration.p3 == 35 && kCalibration.p4 == 0 &&
              kCalibration.p5 == 25307 && kCalibration.p6 == 30616 &&
              kCalibration.p7 == 3 && kCalibration.p8 == -6 &&
              kCalibration.p9 == 2786 && kCalibration.p10 == 7 &&
              kCalibration.p11 == -60);
// Every scale is a power of two and exact in float.
constexpr auto kCoefficients = Bmp3xx::coefficients(kCalibration);
static_assert(kCoefficients.t1 == 27819.0f * 256.0f);
static_assert(kCoefficients.p1 == (-1268.0f - 16384.0f) / 1048576.0f);
static_assert(kCoefficients.p5 == 25307.0f * 8.0f);
// PAR_P4 is 0 above. With -20 and 50 the Bosch Sensor API gives 96549.4022
// and 96604.2582 Pa, where the float formula lands within 0.01 Pa.
constexpr auto pressure_with_p4 = [](std::uint8_t p4) {
  auto trim = kTrim;
  trim[10] = p4;
  const auto c = Bmp3xx::coefficients(*Bmp3xx::parse_calibration(trim));
  return Bmp3xx::compensate_pressure(
      c, Bmp3xx::compensate_temperature(c, 8516864), 6640640);
};

constexpr auto kRaw = Bmp3xx::parse_raw(kData);
static_assert(kRaw.pressure == 6640640 && kRaw.temperature == 8516864);
static_assert(kRaw.cmd_ready() && kRaw.pressure_ready() &&
              kRaw.temperature_ready());

// 3.9.2 of each datasheet. x1 and x1 give 4829 us on the BMP390 and 4939 us
// on the BMP388, whose table 22 prints 4.82 ms.
constexpr codecs::Bmp3xxConfig kLowPower{};
static_assert(Bmp3xx::measurement_time_us(Bmp3xxVariant::Bmp390, kLowPower) ==
              4829);
static_assert(Bmp3xx::measurement_time_us(Bmp3xxVariant::Bmp388, kLowPower) ==
              4939);
constexpr codecs::Bmp3xxConfig kTemperatureOnly{.pressure_enabled = false};
static_assert(Bmp3xx::measurement_time_us(Bmp3xxVariant::Bmp390,
                                          kTemperatureOnly) == 234 + 163 + 2020);
// Table 23 "ultra high resolution", x32 and x2, 66.42 ms typical.
constexpr codecs::Bmp3xxConfig kUltraHigh{
    .pressure = codecs::Bmp3xxOversampling::X32,
    .temperature = codecs::Bmp3xxOversampling::X2,
    .filter = codecs::Bmp3xxFilter::Coefficient3,
    .odr = codecs::Bmp3xxOdr::Hz12p5};
static_assert(Bmp3xx::measurement_time_us(Bmp3xxVariant::Bmp390, kUltraHigh) ==
              234 + 392 + 32 * 2020 + 163 + 2 * 2020);
static_assert(Bmp3xx::fastest_odr(Bmp3xxVariant::Bmp390, kUltraHigh) ==
              codecs::Bmp3xxOdr::Hz12p5);
static_assert(Bmp3xx::fastest_odr(Bmp3xxVariant::Bmp390, kLowPower) ==
              codecs::Bmp3xxOdr::Hz200);
// A period equal to the conversion time does not hold it, as in the Bosch
// Sensor API, which accepts only meas_t < odr_duration.
static_assert(!Bmp3xx::period_holds_conversion(5000, 5000));
static_assert(Bmp3xx::period_holds_conversion(5001, 5000));
static_assert(!Bmp3xx::period_holds_conversion(4999, 5000));
static_assert(Bmp3xx::sampling_period_us(codecs::Bmp3xxOdr::Hz1p5) == 640000);
static_assert(Bmp3xx::sampling_period_us(codecs::Bmp3xxOdr::Hz0p0015) ==
              655360000);
// press_en, temp_en, mode 11. osr_t 001, osr_p 101. odr 4. iir 010.
static_assert(Bmp3xx::encode(kUltraHigh, codecs::Bmp3xxMode::Normal).pwr_ctrl ==
              0x33);
static_assert(Bmp3xx::encode(kUltraHigh, codecs::Bmp3xxMode::Forced).pwr_ctrl ==
              0x13);
static_assert(Bmp3xx::encode(kUltraHigh, codecs::Bmp3xxMode::Normal).osr ==
              0x0D);
static_assert(Bmp3xx::encode(kUltraHigh, codecs::Bmp3xxMode::Normal).odr ==
              0x04);
static_assert(Bmp3xx::encode(kUltraHigh, codecs::Bmp3xxMode::Normal).config ==
              0x04);
static_assert(Bmp3xx::encode(kTemperatureOnly, codecs::Bmp3xxMode::Sleep)
                  .pwr_ctrl == 0x02);

static_assert(codecs::bmp3xx_variant_name(Bmp3xxVariant::Bmp388) == "bmp388");
static_assert(codecs::bmp3xx_variant_name(Bmp3xxVariant::Bmp390) == "bmp390");
static_assert(codecs::bmp3xx_capabilities(Bmp3xxVariant::Bmp390).rev_id);
static_assert(!codecs::bmp3xx_capabilities(Bmp3xxVariant::Bmp388).rev_id);
// The datasheet ids, so a changed constant fails here.
static_assert(Bmp3xx::kChipIdBmp388 == 0x50 && Bmp3xx::kChipIdBmp390 == 0x60);
static_assert(std::string_view{codecs::bmp3xx_error_name(
                  Bmp3xxError::OdrTooFast)} == "odr-too-fast");
static_assert(std::string_view{codecs::bmp3xx_error_name(
                  Bmp3xxError::InvalidCalibration)} == "invalid-calibration");

// The range rule of bosch_common.h. With this trim the temperature edges sit
// near uncomp_temp 4654412 (-45 °C) and 12106826 (90 °C), and at 25.31 °C
// the pressure edges near uncomp_press 4763144 (130000 Pa) and 10626092
// (25000 Pa). The values below stay 1000 counts, about 0.02 °C or 18 Pa, off
// each edge so float rounding cannot move them across.
constexpr auto decode_at = [](std::uint32_t temperature,
                              std::uint32_t pressure) {
  return Bmp3xx::decode(kCoefficients,
                        {.pressure = pressure, .temperature = temperature});
};
static_assert(decode_at(4655412, 6640640).temperature_c.has_value());
static_assert(decode_at(12105826, 6640640).temperature_c.has_value());
static_assert(decode_at(4653412, 6640640).out_of_range);
static_assert(!decode_at(4653412, 6640640).temperature_c);
static_assert(!decode_at(4653412, 6640640).pressure_hpa);
static_assert(decode_at(12107826, 6640640).out_of_range);
static_assert(!decode_at(12107826, 6640640).temperature_c);
static_assert(decode_at(8516864, 4764144).pressure_hpa.has_value());
static_assert(decode_at(8516864, 10625092).pressure_hpa.has_value());
static_assert(!decode_at(8516864, 10625092).out_of_range);
static_assert(decode_at(8516864, 4762144).out_of_range);
static_assert(!decode_at(8516864, 4762144).pressure_hpa);
static_assert(decode_at(8516864, 4762144).temperature_c.has_value());
static_assert(decode_at(8516864, 10627092).out_of_range);
static_assert(!decode_at(8516864, 10627092).pressure_hpa);
// The top of the pressure ADC gives a negative pressure, never reported.
static_assert(Bmp3xx::compensate_pressure(
                  kCoefficients,
                  Bmp3xx::compensate_temperature(kCoefficients, 8516864),
                  0xFFFFFF) < 0.0f);
static_assert(decode_at(8516864, 0xFFFFFF).out_of_range);

void identify_each_variant() {
  BoschFakeBus bus;
  bus.add(0x76);
  bus.add(0x77);
  bus.registers[0x76][0x00] = 0x50;
  bus.registers[0x77][0x00] = 0x60;
  bus.registers[0x76][0x01] = 0x07; // reserved on the BMP388, never read
  bus.registers[0x77][0x01] = 0x01; // BMP390 REV_ID
  const auto bmp388 = Bmp3xx::identify(bus.read_only(), 0x76);
  CHECK(bmp388 && bmp388->variant == Bmp3xxVariant::Bmp388 &&
        bmp388->chip_id == 0x50 && !bmp388->rev_id);
  CHECK(bus.reads.size() == 1 && bus.reads[0].reg == 0x00);
  const auto bmp390 = Bmp3xx::identify(bus.read_only(), 0x77);
  CHECK(bmp390 && bmp390->variant == Bmp3xxVariant::Bmp390 &&
        bmp390->address == 0x77 && bmp390->rev_id == 0x01);
  // CHIP_ID, then REV_ID on the BMP390 only, one byte each.
  CHECK(bus.reads.size() == 3 && bus.reads[1].reg == 0x00 &&
        bus.reads[2].reg == 0x01 && bus.reads[2].size == 1 &&
        bus.writes.empty());
  // A failed REV_ID read leaves it empty and still names the part.
  bus.fail_read_reg = 0x01;
  const auto no_rev = Bmp3xx::identify(bus.read_only(), 0x77);
  CHECK(no_rev && no_rev->variant == Bmp3xxVariant::Bmp390 && !no_rev->rev_id);
  bus.fail_read_reg = -1;
  bus.registers[0x77][0x00] = 0x58;
  CHECK(fails_with(Bmp3xx::identify(bus.read_only(), 0x77),
                   Bmp3xxError::UnknownChipId));
  bus.present[0x77] = false;
  CHECK(fails_with(Bmp3xx::identify(bus.read_only(), 0x77),
                   Bmp3xxError::ReadFailed));
  CHECK(fails_with(Bmp3xx::identify(bus.read_only(), 0x47),
                   Bmp3xxError::InvalidAddress));
  CHECK(fails_with(Bmp3xx::identify({}, 0x76), Bmp3xxError::IoUnset));
}

void read_full_measurement() {
  BoschFakeBus bus;
  bus.add(0x77);
  bus.set(0x77, Bmp3xx::kRegCalibration, kTrim);
  bus.set(0x77, Bmp3xx::kRegStatus, kData);
  bus.registers[0x77][Bmp3xx::kRegErr] = 0x04;
  const Bmp3xx sensor(bus.read_only(), {.variant = Bmp3xxVariant::Bmp390,
                                        .address = 0x77,
                                        .chip_id = 0x60,
                                        .rev_id = {}});
  const auto calibration = sensor.read_calibration();
  CHECK(calibration && calibration->p11 == -60 && bus.reads.back().size == 21);
  const auto values = sensor.read(Bmp3xx::coefficients(*calibration));
  CHECK(values.has_value());
  CHECK(bus.reads.back().reg == 0x03 && bus.reads.back().size == 7);
  CHECK(values->temperature_c && near(*values->temperature_c, 25.312914, 1e-4));
  CHECK(values->pressure_hpa && near(*values->pressure_hpa, 965.6508, 2e-3));
  CHECK(!values->out_of_range);
  CHECK(near(pressure_with_p4(static_cast<std::uint8_t>(-20)), 96549.4022,
             0.02));
  CHECK(near(pressure_with_p4(50), 96604.2582, 0.02));
  const auto error = sensor.read_error_register();
  CHECK(error && *error == 0x04);
  // A coefficient that is not finite gives no value instead of inf or NaN.
  auto broken = Bmp3xx::coefficients(*calibration);
  broken.t2 = std::numeric_limits<float>::infinity();
  const auto empty = Bmp3xx::decode(broken, kRaw);
  CHECK(!empty.temperature_c && !empty.pressure_hpa);
  broken = Bmp3xx::coefficients(*calibration);
  broken.p11 = std::numeric_limits<float>::max();
  const auto no_pressure = Bmp3xx::decode(broken, kRaw);
  CHECK(no_pressure.temperature_c && !no_pressure.pressure_hpa);
}

void bus_failures() {
  BoschFakeBus bus;
  bus.add(0x76);
  const Bmp3xx sensor(bus.read_only(), {.variant = Bmp3xxVariant::Bmp388,
                                        .address = 0x76,
                                        .chip_id = 0x50,
                                        .rev_id = {}});
  bus.fail_read_reg = Bmp3xx::kRegCalibration;
  CHECK(fails_with(sensor.read_calibration(), Bmp3xxError::ReadFailed));
  bus.fail_read_reg = Bmp3xx::kRegStatus;
  CHECK(fails_with(sensor.read_raw(), Bmp3xxError::ReadFailed));
  bus.fail_read_reg = Bmp3xx::kRegErr;
  CHECK(fails_with(sensor.read_error_register(), Bmp3xxError::ReadFailed));
  CHECK(fails_with(sensor.configure({}, codecs::Bmp3xxMode::Forced),
                   Bmp3xxError::WriteUnset));
  CHECK(fails_with(sensor.soft_reset(), Bmp3xxError::WriteUnset));
  const Bmp3xx unset({}, {.variant = Bmp3xxVariant::Bmp388,
                          .address = 0x76,
                          .chip_id = 0x50,
                          .rev_id = {}});
  CHECK(fails_with(unset.read_raw(), Bmp3xxError::IoUnset));
}

void configure_order() {
  BoschFakeBus bus;
  bus.add(0x76);
  const Bmp3xx sensor(bus.read_write(), {.variant = Bmp3xxVariant::Bmp390,
                                         .address = 0x76,
                                         .chip_id = 0x60,
                                         .rev_id = {}});
  CHECK(sensor.configure(kUltraHigh, codecs::Bmp3xxMode::Normal).has_value());
  const std::array<Write, 5> expected{
      {{0x1B, 0x00}, {0x1C, 0x0D}, {0x1D, 0x04}, {0x1F, 0x04}, {0x1B, 0x33}}};
  CHECK(bus.writes.size() == expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i)
    CHECK(bus.writes[i] == expected[i]);
  // 25 Hz is too fast for x32 and x2 in normal mode. Nothing is written.
  bus.writes.clear();
  auto fast = kUltraHigh;
  fast.odr = codecs::Bmp3xxOdr::Hz25;
  CHECK(fails_with(sensor.configure(fast, codecs::Bmp3xxMode::Normal),
                   Bmp3xxError::OdrTooFast));
  CHECK(bus.writes.empty());
  // The fastest rate fastest_odr() names is accepted, the next one is not.
  auto fastest = kUltraHigh;
  fastest.odr = Bmp3xx::fastest_odr(Bmp3xxVariant::Bmp390, kUltraHigh);
  CHECK(sensor.configure(fastest, codecs::Bmp3xxMode::Normal).has_value());
  bus.writes.clear();
  fastest.odr = static_cast<codecs::Bmp3xxOdr>(
      std::to_underlying(fastest.odr) - 1);
  CHECK(fails_with(sensor.configure(fastest, codecs::Bmp3xxMode::Normal),
                   Bmp3xxError::OdrTooFast));
  CHECK(bus.writes.empty());
  // Forced mode ignores odr.
  CHECK(sensor.configure(fast, codecs::Bmp3xxMode::Forced).has_value());
  CHECK(bus.writes.back() == (Write{0x1B, 0x13}));
  bus.writes.clear();
  bus.fail_write_reg = 0x1C;
  CHECK(fails_with(sensor.configure(kUltraHigh, codecs::Bmp3xxMode::Normal),
                   Bmp3xxError::WriteFailed));
  CHECK(bus.writes.size() == 2);
  bus.fail_write_reg = -1;
  bus.writes.clear();
  CHECK(sensor.soft_reset().has_value());
  CHECK(bus.writes.size() == 1 && (bus.writes[0] == Write{0x7E, 0xB6}));
}

} // namespace

int main() {
  identify_each_variant();
  read_full_measurement();
  bus_failures();
  configure_order();
  return 0;
}
