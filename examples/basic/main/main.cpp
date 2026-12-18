// Decodes fixed bytes with each codec and prints the result. No sensor and no
// bus are needed. A real board passes its own I2C or UART callbacks instead
// of the stubs below.

#include <array>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <span>

#include <embedded_sensor_codecs/ltr553.h>
#include <embedded_sensor_codecs/max17048.h>
#include <embedded_sensor_codecs/pms_frame.h>
#include <embedded_sensor_codecs/pms_status.h>
#include <embedded_sensor_codecs/sen6x.h>
#include <embedded_sensor_codecs/sps30.h>

namespace codecs = embedded_sensor_codecs;

namespace {
// A PMS5003T frame with PM2.5 atmospheric 12 ug/m3, 25.1 C and 63.4 %RH.
constexpr std::array<std::uint8_t, 32> kPmsFrame = [] {
  std::array<std::uint8_t, 32> bytes{0x42, 0x4d, 0x00, 28};
  bytes[13] = 12;
  bytes[24] = 0x00;
  bytes[25] = 251;
  bytes[26] = 0x02;
  bytes[27] = 0x7a;
  std::uint16_t sum = 0;
  for (std::size_t i = 0; i < 30; ++i)
    sum = static_cast<std::uint16_t>(sum + bytes[i]);
  bytes[30] = static_cast<std::uint8_t>(sum >> 8);
  bytes[31] = static_cast<std::uint8_t>(sum);
  return bytes;
}();

// A bus that never answers, so every SEN6x and SPS30 call reports its error.
bool no_write(void *, std::uint8_t, std::span<const std::uint8_t>) {
  return false;
}
bool no_read(void *, std::uint8_t, std::span<std::uint8_t>) { return false; }
void no_delay(void *, std::uint32_t) {}
} // namespace

extern "C" void app_main(void) {
  codecs::plantower::Parser parser{codecs::plantower::Model::Pms5003t};
  for (const std::uint8_t byte : kPmsFrame) {
    if (const auto frame = parser.push(byte))
      std::printf("pms pm25=%u t=%d rh=%u\n",
                  static_cast<unsigned>(frame->atmospheric_pm25),
                  static_cast<int>(frame->temperature_deci_c),
                  static_cast<unsigned>(frame->humidity_deci_percent));
  }

  const auto values =
      codecs::Sen6x::decode_sen63c({52, 85, 101, 112, 5123, 4321, 612});
  std::printf("sen63c co2=%d\n",
              static_cast<int>(values.co2_ppm.value_or(-1)));

  codecs::Sen6x sensor{{.context = nullptr,
                        .write = no_write,
                        .read = no_read,
                        .delay_ms = no_delay}};
  if (const auto ready = sensor.data_ready(); !ready)
    std::printf("sen6x %s\n", codecs::sen6x_error_name(ready.error()));

  // SPS30 PM2.5 of 12.5 ug/m3 is the float 0x41480000, datasheet 4.3.
  std::array<std::uint16_t, 20> sps_words{};
  sps_words[2] = 0x4148;
  const auto sps = codecs::Sps30::decode_measured_values(sps_words);
  std::printf("sps30 pm25=%.1f\n",
              static_cast<double>(sps.pm25_ug_m3.value_or(-1.0f)));
  codecs::Sps30 particles{{.context = nullptr,
                           .write = no_write,
                           .read = no_read,
                           .delay_ms = no_delay}};
  if (const auto woke = particles.wake_up(); !woke)
    std::printf("sps30 %s\n", codecs::sps30_error_name(woke.error()));

  const auto gauge = codecs::Max17048::decode(0xd200, 0x3280);
  std::printf("max17048 mv=%" PRId32 " percent=%" PRId32 " valid=%d\n",
              gauge.millivolts, gauge.percent, gauge.valid() ? 1 : 0);

  codecs::Ltr553 light{codecs::Ltr553Io{}};
  if (const auto started = light.begin(); !started)
    std::printf("ltr553 %s\n", codecs::ltr553_error_name(started.error()));

  const auto status = codecs::plantower::classify(
      {.present = true, .warming = false, .age_ms = 1000, .sensor_error = 0},
      5000);
  std::printf("pms status=%d\n", static_cast<int>(status));
}
