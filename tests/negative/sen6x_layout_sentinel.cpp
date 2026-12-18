// Must not compile. SEN66 CO2 is uint16 with the 0xFFFF sentinel
// (table 34). A descriptor giving it the int16 sentinel 0x7FFF is refused.

#include "embedded_sensor_codecs/sen6x.h"

namespace codecs = embedded_sensor_codecs;

consteval codecs::Sen6xLayout broken() {
  codecs::Sen6xLayout layout = codecs::Sen6x::kLayouts[3];
  layout.value_fields[8].sentinel = 0x7FFF;
  return codecs::sen6x_checked_layout(layout);
}

constexpr codecs::Sen6xLayout kBroken = broken();

int main() { return static_cast<int>(kBroken.value_words); }
