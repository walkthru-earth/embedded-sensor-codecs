#pragma once

// Board-neutral part of the OpenSensor sensor module contract. A sensor module
// has a generated header with a `Column` enum, a `kColumns` array of column
// names in manifest order, optional `Segment` and `kColumnSegments`, and an
// error only `InitError` enum with std::uint8_t underneath. This header maps
// those names to a consumer's column table at build time and carries any
// module's init error as one type.
//
// The row type, the module table and the typed row writes stay with the
// consumer, because they depend on its own row and field types.

#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

namespace embedded_sensor_codecs {

// One column index of the consumer's table. A byte holds every index below
// kNoSlot, so a consumer with more than 254 columns cannot use Slot.
using Slot = std::uint8_t;
template <std::size_t N> using Slots = std::array<Slot, N>;
// A column of a segment the consumer does not select.
inline constexpr Slot kNoSlot = 0xFF;

// The init error of any module, as the underlying value of that module's
// InitError. Error only, it has no Ok value.
enum class [[nodiscard]] InitErrorCode : std::uint8_t {};

template <class Error>
  requires std::is_enum_v<Error> &&
           std::is_same_v<std::underlying_type_t<Error>, std::uint8_t>
[[nodiscard]] constexpr InitErrorCode init_error(Error error) noexcept {
  return static_cast<InitErrorCode>(std::to_underlying(error));
}

namespace detail {
// Never defined and never constexpr. resolve() calls it only for a module
// column the consumer table does not carry, which ends constant evaluation,
// so the build stops with this name in the diagnostic.
void module_column_missing_from_board_fields();
// Same, for a column found at or past kNoSlot.
void module_column_index_over_slot();

template <class Field, std::size_t Extent>
consteval Slot find(std::string_view column, std::span<Field, Extent> fields) {
  std::size_t found = fields.size();
  for (std::size_t j = 0; j < fields.size(); ++j) {
    if (std::string_view{fields[j].name} == column) {
      found = j;
      break;
    }
  }
  if (found == fields.size())
    module_column_missing_from_board_fields();
  if (found >= kNoSlot)
    module_column_index_over_slot();
  return static_cast<Slot>(found);
}
} // namespace detail

// The consumer column index of each module column, in kColumns order. Field
// is any table row with a `name` that converts to std::string_view. Every
// column must be in the table, or the build stops.
template <std::size_t N, class Field, std::size_t Extent>
[[nodiscard]] consteval Slots<N>
resolve(const std::array<std::string_view, N> &columns,
        std::span<Field, Extent> fields) {
  Slots<N> out{};
  for (std::size_t i = 0; i < N; ++i)
    out[i] = detail::find(columns[i], fields);
  return out;
}

// The same for a consumer that selects only some of the module's segments.
// Each column of a selected segment must be in the table. Each column of
// another segment maps to kNoSlot.
template <std::size_t N, class Segment, std::size_t S, class Field,
          std::size_t Extent>
  requires std::is_enum_v<Segment>
[[nodiscard]] consteval Slots<N>
resolve(const std::array<std::string_view, N> &columns,
        const std::array<Segment, N> &column_segments,
        const std::array<Segment, S> &selected,
        std::span<Field, Extent> fields) {
  Slots<N> out{};
  for (std::size_t i = 0; i < N; ++i) {
    bool wanted = false;
    for (const Segment segment : selected)
      wanted = wanted || segment == column_segments[i];
    out[i] = wanted ? detail::find(columns[i], fields) : kNoSlot;
  }
  return out;
}

} // namespace embedded_sensor_codecs
