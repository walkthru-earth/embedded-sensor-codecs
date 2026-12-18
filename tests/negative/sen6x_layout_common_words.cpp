// Must not compile. A SEN66 descriptor with RH and T swapped is
// refused, words 0 to 5 are PM1, PM2.5, PM4, PM10, RH and T in every layout.

#include "embedded_sensor_codecs/sen6x.h"

#include <utility>

namespace codecs = embedded_sensor_codecs;

consteval codecs::Sen6xLayout broken() {
  codecs::Sen6xLayout layout = codecs::Sen6x::kLayouts[3];
  std::swap(layout.value_fields[4], layout.value_fields[5]);
  return codecs::sen6x_checked_layout(layout);
}

constexpr codecs::Sen6xLayout kBroken = broken();

int main() { return static_cast<int>(kBroken.value_words); }
