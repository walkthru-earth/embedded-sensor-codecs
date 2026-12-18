// Must not compile. Two renames of one module column stop the build with
// module_rename_column_repeated in the diagnostic.

#include "embedded_sensor_codecs/module.h"

#include <array>
#include <span>
#include <string_view>

namespace {
struct Field {
  const char *name;
};
constexpr std::array<std::string_view, 1> kColumns{"ambient_temperature_c"};
constexpr std::array<Field, 2> kTable{
    {{.name = "pms_temperature_c"}, {.name = "pms_ambient_temperature_c"}}};
constexpr std::array<embedded_sensor_codecs::Rename, 2> kRenames{{
    {.column = "ambient_temperature_c", .board_name = "pms_temperature_c"},
    {.column = "ambient_temperature_c",
     .board_name = "pms_ambient_temperature_c"},
}};
[[maybe_unused]] constexpr auto kSlots =
    embedded_sensor_codecs::resolve(kColumns, kRenames, std::span{kTable});
} // namespace

int main() { return 0; }
