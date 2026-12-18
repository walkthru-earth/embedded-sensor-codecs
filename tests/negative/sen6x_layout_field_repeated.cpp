// Must not compile. A SEN66 descriptor that lists the raw NOx field twice
// in its raw values is refused.

#include "embedded_sensor_codecs/sen6x.h"

namespace codecs = embedded_sensor_codecs;

consteval codecs::Sen6xLayout broken() {
  codecs::Sen6xLayout layout = codecs::Sen6x::kLayouts[3];
  layout.raw_fields[4] = layout.raw_fields[3];
  return codecs::sen6x_checked_layout(layout);
}

constexpr codecs::Sen6xLayout kBroken = broken();

int main() { return static_cast<int>(kBroken.value_words); }
