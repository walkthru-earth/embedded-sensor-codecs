// Must not compile. A SEN65 descriptor, 8 words, that also lists an HCHO
// field in word 8 past its reply is refused.

#include "embedded_sensor_codecs/sen6x.h"

namespace codecs = embedded_sensor_codecs;

consteval codecs::Sen6xLayout broken() {
  codecs::Sen6xLayout layout = codecs::Sen6x::kLayouts[2];
  layout.value_fields[8] = codecs::Sen6x::kLayouts[4].value_fields[8];
  return codecs::sen6x_checked_layout(layout);
}

constexpr codecs::Sen6xLayout kBroken = broken();

int main() { return static_cast<int>(kBroken.value_words); }
