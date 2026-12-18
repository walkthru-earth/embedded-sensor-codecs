// Must not compile. value_words is consteval and a number outside
// Sen6xVariant has no layout, so its word count is refused at build time.

#include "embedded_sensor_codecs/sen6x.h"

#include <cstddef>

int main() {
  namespace codecs = embedded_sensor_codecs;
  constexpr std::size_t words =
      codecs::Sen6x::value_words(static_cast<codecs::Sen6xVariant>(0));
  return static_cast<int>(words);
}
