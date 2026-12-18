#pragma once

// Row status rule for a Plantower sensor, pure and constexpr. The caller
// passes its own warm-up, staleness and rewake numbers, so policy stays with
// the caller. The Reading values are the pms_status classes of the OpenSensor
// pmsa003 and pms5003t plugin modules. A caller that can tell a model
// mismatch adds its own value after Valid, and check_variant() below tells
// it when.

#include "embedded_sensor_codecs/pms_frame.h"
#include "embedded_sensor_codecs/version.h"

#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace embedded_sensor_codecs::plantower {

enum class [[nodiscard]] Reading : std::int32_t {
  Missing = 0,
  Warming = 1,
  Stale = 2,
  SensorError = 3,
  Valid = 4,
};

// Milliseconds from the frame to `now_us`, saturated to uint32. A frame that
// has not arrived for 2^32 ms stays at the maximum and never wraps back to
// fresh. A frame stamped after `now_us` is 0 ms old.
[[nodiscard]] constexpr std::uint32_t
frame_age_ms(std::int64_t now_us, std::int64_t received_us) noexcept {
  if (now_us <= received_us)
    return 0;
  const auto age = (static_cast<std::uint64_t>(now_us) -
                    static_cast<std::uint64_t>(received_us)) /
                   1000U;
  constexpr auto most = std::numeric_limits<std::uint32_t>::max();
  return age > most ? most : static_cast<std::uint32_t>(age);
}

// True inside the warm-up window after the last sensor wake. A clock reading
// earlier than the wake counts as warming, so a row never reads valid before
// the window.
[[nodiscard]] constexpr bool warming(std::int64_t now_us, std::int64_t wake_us,
                                     std::int64_t warmup_us) noexcept {
  return now_us < wake_us || now_us - wake_us < warmup_us;
}

// The wake stamp after a checksum-valid frame that arrives at `frame_us`. A
// frame that ends a silence of more than `rewake_after_ms` since the previous
// frame at `previous_us` starts a new wake at `frame_us`. Nothing on the UART
// tells that a sensor lost and regained its own power while the host kept
// running, so the silence stands in for it and the sensor warms up again.
// Pass the stale limit as `rewake_after_ms`, so a gap that made rows stale
// always reads warming next and never jumps straight back to valid. The first
// frame since boot (`seen` false) keeps the boot wake. The stamp never moves
// back.
[[nodiscard]] constexpr std::int64_t
wake_after_frame(std::int64_t wake_us, bool seen, std::int64_t previous_us,
                 std::int64_t frame_us, std::uint32_t rewake_after_ms) noexcept {
  const bool rewake =
      seen && frame_age_ms(frame_us, previous_us) > rewake_after_ms;
  return rewake && frame_us > wake_us ? frame_us : wake_us;
}

struct Sighting {
  bool present = false; // a checksum-valid frame arrived since boot
  bool warming = false;
  std::uint32_t age_ms = 0; // frame_age_ms at the row time
  std::uint8_t sensor_error = 0;
};

// Missing, then warming, then stale, then the sensor error byte.
[[nodiscard]] constexpr Reading classify(const Sighting &sighting,
                                         std::uint32_t stale_after_ms) noexcept {
  return !sighting.present                  ? Reading::Missing
         : sighting.warming                 ? Reading::Warming
         : sighting.age_ms > stale_after_ms ? Reading::Stale
         : sighting.sensor_error != 0       ? Reading::SensorError
                                            : Reading::Valid;
}

// The model check for a board that lists the variants it supports. A
// variant the parser has not locked yet (Frame::variant empty) is Pending,
// never Unsupported, so a supported sensor still being detected is never a
// model mismatch. Only a locked variant missing from the list is
// Unsupported. In the Fault state Frame::variant is also empty, so this
// stays Pending for as long as the fault lasts. A board reads
// Parser::evidence().state to see Fault.
enum class [[nodiscard]] VariantCheck : std::uint8_t {
  Supported = 1,
  Pending = 2,
  Unsupported = 3,
};

[[nodiscard]] constexpr VariantCheck
check_variant(std::optional<PmsVariant> variant,
              std::span<const PmsVariant> supported) noexcept {
  if (!variant)
    return VariantCheck::Pending;
  for (const auto listed : supported)
    if (listed == *variant)
      return VariantCheck::Supported;
  return VariantCheck::Unsupported;
}

} // namespace embedded_sensor_codecs::plantower
