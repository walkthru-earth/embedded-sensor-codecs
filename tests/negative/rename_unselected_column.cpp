// Must not compile. In the segment form a rename of a column whose segment
// the board does not select stops the build with
// module_rename_column_not_selected in the diagnostic.

#include "embedded_sensor_codecs/module.h"

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace {
enum class Segment : std::uint8_t { particles, climate };
struct Field {
  const char *name;
};
constexpr std::array<std::string_view, 2> kColumns{"pm25_ug_m3",
                                                   "ambient_temperature_c"};
constexpr std::array<Segment, 2> kColumnSegments{Segment::particles,
                                                 Segment::climate};
constexpr std::array<Field, 1> kTable{{{.name = "pm25_ug_m3"}}};
constexpr std::array<embedded_sensor_codecs::Rename, 1> kRenames{
    {{.column = "ambient_temperature_c",
      .board_name = "pms_ambient_temperature_c"}}};
[[maybe_unused]] constexpr auto kSlots = embedded_sensor_codecs::resolve(
    kColumns, kColumnSegments, std::array{Segment::particles}, kRenames,
    std::span{kTable});
} // namespace

int main() { return 0; }
