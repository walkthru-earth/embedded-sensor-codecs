// Must not compile. A rename whose column the module does not have stops
// the build with module_rename_column_unknown in the diagnostic.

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
    {{.name = "ambient_temperature_c"}, {.name = "pms_temperature_c"}}};
// A typo, the module column is ambient_temperature_c.
constexpr std::array<embedded_sensor_codecs::Rename, 1> kRenames{
    {{.column = "ambient_temp_c", .board_name = "pms_temperature_c"}}};
[[maybe_unused]] constexpr auto kSlots =
    embedded_sensor_codecs::resolve(kColumns, kRenames, std::span{kTable});
} // namespace

int main() { return 0; }
