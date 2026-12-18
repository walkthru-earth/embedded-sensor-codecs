// Must not compile. A module column the consumer table lacks stops the build
// with module_column_missing_from_board_fields in the diagnostic.

#include "embedded_sensor_codecs/module.h"

#include <array>
#include <span>
#include <string_view>

namespace {
struct Field {
  const char *name;
};
constexpr std::array<std::string_view, 2> kColumns{"temperature_c",
                                                   "pressure_hpa"};
constexpr std::array<Field, 1> kTable{{{.name = "temperature_c"}}};
[[maybe_unused]] constexpr auto kSlots =
    embedded_sensor_codecs::resolve(kColumns, std::span{kTable});
} // namespace

int main() { return 0; }
