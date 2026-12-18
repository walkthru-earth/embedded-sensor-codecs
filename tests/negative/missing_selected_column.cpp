// Must not compile. A column of a selected segment that the consumer table
// lacks stops the build, even when other segments are left out.

#include "embedded_sensor_codecs/module.h"

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace {
enum class Segment : std::uint8_t { core, extra };
struct Field {
  const char *name;
};
constexpr std::array<std::string_view, 2> kColumns{"temperature_c",
                                                   "pressure_hpa"};
constexpr std::array<Segment, 2> kColumnSegments{Segment::core,
                                                 Segment::extra};
constexpr std::array<Field, 1> kTable{{{.name = "temperature_c"}}};
[[maybe_unused]] constexpr auto kSlots = embedded_sensor_codecs::resolve(
    kColumns, kColumnSegments, std::array{Segment::core, Segment::extra},
    std::span{kTable});
} // namespace

int main() { return 0; }
