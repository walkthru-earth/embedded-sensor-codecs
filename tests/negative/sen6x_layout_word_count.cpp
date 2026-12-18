// Must not compile. A SEN66 descriptor with 6 raw words, one more than the
// longest raw reply (4.8.12), is refused. Every other field stays valid, so
// only the word count guard can refuse it.

#include "embedded_sensor_codecs/sen6x.h"

namespace codecs = embedded_sensor_codecs;

consteval codecs::Sen6xLayout broken() {
  codecs::Sen6xLayout layout = codecs::Sen6x::kLayouts[3];
  layout.raw_words = 6;
  return codecs::sen6x_checked_layout(layout);
}

constexpr codecs::Sen6xLayout kBroken = broken();

int main() { return static_cast<int>(kBroken.value_words); }
