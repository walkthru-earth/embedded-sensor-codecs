#pragma once

// Board-neutral part of the OpenSensor sensor module contract. A sensor module
// has a generated header with a `Column` enum, a `kColumns` array of column
// names in manifest order, optional `Segment` and `kColumnSegments`, and an
// error only `InitError` enum with std::uint8_t underneath. This header maps
// those names to a consumer's column table at build time, with optional board
// renames, checks that no two modules write one consumer column, and carries
// any module's init error as one type.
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

// Never defined and never constexpr, like the two above. A rename whose
// `column` is not a column of the module stops the build with this name.
void module_rename_column_unknown();
// A rename whose `column` is in a segment the consumer does not select.
void module_rename_column_not_selected();
// Two renames for the same module column.
void module_rename_column_repeated();
} // namespace detail

// A board column name for one module column. Two modules that write the
// same quantity, such as ambient_temperature_c from a PMS5003T and from a
// SEN63C, can share one board when the board gives one of them another
// column name. `column` is the module's own name from its kColumns,
// `board_name` the name in the consumer table.
struct Rename {
  std::string_view column;
  std::string_view board_name;
};

namespace detail {
template <std::size_t N>
consteval bool is_column(std::string_view column,
                         const std::array<std::string_view, N> &columns) {
  for (const std::string_view own : columns)
    if (own == column)
      return true;
  return false;
}

// Stops the build on a rename of an unknown column and on two renames of
// one column.
template <std::size_t N, std::size_t R>
consteval void check_renames(const std::array<std::string_view, N> &columns,
                             const std::array<Rename, R> &renames) {
  for (std::size_t r = 0; r < R; ++r) {
    if (!is_column(renames[r].column, columns))
      module_rename_column_unknown();
    for (std::size_t other = r + 1; other < R; ++other)
      if (renames[other].column == renames[r].column)
        module_rename_column_repeated();
  }
}

// The consumer table name of one module column.
template <std::size_t R>
consteval std::string_view board_name(std::string_view column,
                                      const std::array<Rename, R> &renames) {
  for (const Rename &rename : renames)
    if (rename.column == column)
      return rename.board_name;
  return column;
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

// resolve() with board renames. A renamed module column is looked up under
// its board name, every other column under its own name. A rename of a
// column the module does not have, or two renames of one column, stop the
// build.
template <std::size_t N, std::size_t R, class Field, std::size_t Extent>
[[nodiscard]] consteval Slots<N>
resolve(const std::array<std::string_view, N> &columns,
        const std::array<Rename, R> &renames,
        std::span<Field, Extent> fields) {
  detail::check_renames(columns, renames);
  Slots<N> out{};
  for (std::size_t i = 0; i < N; ++i)
    out[i] = detail::find(detail::board_name(columns[i], renames), fields);
  return out;
}

// The segment form with board renames. A rename must name a column of a
// selected segment, or the build stops, because a rename the board never
// uses hides a mistake.
template <std::size_t N, class Segment, std::size_t S, std::size_t R,
          class Field, std::size_t Extent>
  requires std::is_enum_v<Segment>
[[nodiscard]] consteval Slots<N>
resolve(const std::array<std::string_view, N> &columns,
        const std::array<Segment, N> &column_segments,
        const std::array<Segment, S> &selected,
        const std::array<Rename, R> &renames,
        std::span<Field, Extent> fields) {
  detail::check_renames(columns, renames);
  std::array<bool, N> wanted{};
  for (std::size_t i = 0; i < N; ++i)
    for (const Segment segment : selected)
      wanted[i] = wanted[i] || segment == column_segments[i];
  for (const Rename &rename : renames) {
    bool used = false;
    for (std::size_t i = 0; i < N; ++i)
      used = used || (wanted[i] && columns[i] == rename.column);
    if (!used)
      detail::module_rename_column_not_selected();
  }
  Slots<N> out{};
  for (std::size_t i = 0; i < N; ++i)
    out[i] = wanted[i] ? detail::find(detail::board_name(columns[i], renames),
                                      fields)
                       : kNoSlot;
  return out;
}

// True when no consumer column appears twice in the tables, apart from
// kNoSlot. That covers two tables and also one table on its own. Two modules
// that write one board column, such as a forgotten rename, make it false. A
// board checks its modules with
// static_assert(slots_disjoint(kPmsSlots, kSenSlots), "...").
template <std::size_t... N>
[[nodiscard]] consteval bool slots_disjoint(const Slots<N> &...tables) {
  std::array<bool, kNoSlot> seen{};
  bool disjoint = true;
  // Unused when no table is given.
  [[maybe_unused]] const auto mark = [&](const auto &table) {
    for (const Slot slot : table) {
      if (slot == kNoSlot)
        continue;
      disjoint = disjoint && !seen[slot];
      seen[slot] = true;
    }
  };
  (mark(tables), ...);
  return disjoint;
}

} // namespace embedded_sensor_codecs
