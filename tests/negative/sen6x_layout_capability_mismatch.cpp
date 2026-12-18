// Must not compile. A SEN65 descriptor that claims the CO2
// command group without a CO2 field is refused.

#include "embedded_sensor_codecs/sen6x.h"

namespace codecs = embedded_sensor_codecs;

consteval codecs::Sen6xLayout broken() {
  codecs::Sen6xLayout layout = codecs::Sen6x::kLayouts[2];
  layout.groups.co2 = true;
  return codecs::sen6x_checked_layout(layout);
}

constexpr codecs::Sen6xLayout kBroken = broken();

int main() { return static_cast<int>(kBroken.value_words); }
