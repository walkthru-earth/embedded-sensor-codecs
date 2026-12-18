// Must not compile. Two modules that write one board column, here because
// the board forgot a rename, fail the slots_disjoint static_assert.

#include "embedded_sensor_codecs/module.h"

#include <array>
#include <span>
#include <string_view>

namespace {
namespace codecs = embedded_sensor_codecs;
struct Field {
  const char *name;
};
constexpr std::array<std::string_view, 2> kPmsColumns{"pm25_ug_m3",
                                                      "ambient_temperature_c"};
constexpr std::array<std::string_view, 2> kSenColumns{"ambient_temperature_c",
                                                      "co2_ppm"};
constexpr std::array<Field, 3> kTable{{{.name = "pm25_ug_m3"},
                                       {.name = "ambient_temperature_c"},
                                       {.name = "co2_ppm"}}};
constexpr auto kPmsSlots = codecs::resolve(kPmsColumns, std::span{kTable});
constexpr auto kSenSlots = codecs::resolve(kSenColumns, std::span{kTable});
static_assert(codecs::slots_disjoint(kPmsSlots, kSenSlots),
              "two modules write one board column");
} // namespace

int main() { return 0; }
