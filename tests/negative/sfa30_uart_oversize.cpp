// Must not compile. The SHDLC length byte holds at most 255 data bytes
// (SFA30 datasheet 4.2, figure 3), so Sfa30Uart::encode refuses a longer
// payload at build time.

#include "embedded_sensor_codecs/sfa30.h"

#include <array>
#include <cstdint>

int main() {
  constexpr std::array<std::uint8_t, 256> data{};
  const auto request = embedded_sensor_codecs::Sfa30Uart::encode(0x00, data);
  return static_cast<int>(request.size);
}
