// resolve() and init_error() against a made up module and column table, in
// the shape of an OpenSensor generated module header. Ported from the
// board-neutral parts of the firmware sensor-module-test. The negative
// compiles in tests/negative prove that a missing column stops the build.

#include "embedded_sensor_codecs/module.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <expected>
#include <span>
#include <string_view>

namespace {
namespace codecs = embedded_sensor_codecs;

// What a generated <id>_module.h declares.
namespace bme {
enum class [[nodiscard]] InitError : std::uint8_t { bus_unavailable, bad_chip_id };
enum class Column : std::uint8_t { temperature, humidity, pressure };
inline constexpr std::array<std::string_view, 3> kColumns{
    "temperature_c", "relative_humidity_percent", "pressure_hpa"};
enum class Segment : std::uint8_t { core, pressure };
inline constexpr std::array<Segment, 3> kColumnSegments{
    Segment::core, Segment::core, Segment::pressure};
} // namespace bme

// A consumer column table. Only `name` matters to resolve().
struct Field {
  const char *name;
  int type;
};
constexpr std::array<Field, 5> kTable{{
    {.name = "event_time_utc_us", .type = 0},
    {.name = "temperature_c", .type = 1},
    {.name = "battery_mv", .type = 2},
    {.name = "pressure_hpa", .type = 1},
    {.name = "relative_humidity_percent", .type = 1},
}};

// Every column found, in kColumns order.
constexpr auto kSlots = codecs::resolve(bme::kColumns, std::span{kTable});
static_assert(kSlots == codecs::Slots<3>{1, 4, 3});
// The first match wins.
constexpr std::array<Field, 4> kFirst{{
    {.name = "pressure_hpa", .type = 1},
    {.name = "temperature_c", .type = 1},
    {.name = "temperature_c", .type = 1},
    {.name = "relative_humidity_percent", .type = 1},
}};
static_assert(codecs::resolve(bme::kColumns, std::span{kFirst}) ==
              codecs::Slots<3>{1, 3, 0});

// Selecting only the core segment leaves pressure at kNoSlot, so a table
// without pressure_hpa still resolves.
constexpr std::array<Field, 2> kCoreOnly{{
    {.name = "relative_humidity_percent", .type = 1},
    {.name = "temperature_c", .type = 1},
}};
static_assert(codecs::resolve(bme::kColumns, bme::kColumnSegments,
                              std::array{bme::Segment::core},
                              std::span{kCoreOnly}) ==
              codecs::Slots<3>{1, 0, codecs::kNoSlot});
// Both segments selected is the plain resolve.
static_assert(codecs::resolve(bme::kColumns, bme::kColumnSegments,
                              std::array{bme::Segment::core,
                                         bme::Segment::pressure},
                              std::span{kTable}) == kSlots);
// No segment selected maps every column to kNoSlot.
static_assert(codecs::resolve(bme::kColumns, bme::kColumnSegments,
                              std::array<bme::Segment, 0>{},
                              std::span{kCoreOnly}) ==
              codecs::Slots<3>{codecs::kNoSlot, codecs::kNoSlot,
                               codecs::kNoSlot});
// A dynamic extent span works too.
static_assert(codecs::resolve(bme::kColumns,
                              std::span<const Field>{kTable}) == kSlots);

// Each Column value is its kColumns index, so kSlots[Column] is its slot.
static_assert(kSlots[std::to_underlying(bme::Column::pressure)] == 3);

// init_error keeps the module's own value.
static_assert(std::to_underlying(codecs::init_error(
                  bme::InitError::bad_chip_id)) == 1);
static_assert(std::to_underlying(codecs::init_error(
                  bme::InitError::bus_unavailable)) == 0);

// An init in the shape a consumer module table holds.
std::expected<void, codecs::InitErrorCode> init(void *context) {
  if (context == nullptr)
    return std::unexpected(codecs::init_error(bme::InitError::bus_unavailable));
  if (*static_cast<int *>(context) != 0x60)
    return std::unexpected(codecs::init_error(bme::InitError::bad_chip_id));
  return {};
}

void init_results() {
  const auto no_bus = init(nullptr);
  CHECK(!no_bus && no_bus.error() ==
                       codecs::init_error(bme::InitError::bus_unavailable));
  int wrong = 0x58;
  const auto bad = init(&wrong);
  CHECK(!bad && static_cast<bme::InitError>(std::to_underlying(bad.error())) ==
                    bme::InitError::bad_chip_id);
  int right = 0x60;
  CHECK(init(&right).has_value());
}
} // namespace

int main() {
  init_results();
  return 0;
}
