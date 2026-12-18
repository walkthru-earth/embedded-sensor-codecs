// Must not compile. A candidate table with two rows swapped is refused,
// because the planner relies on rows sorted by address and family.

#include "embedded_sensor_codecs/i2c_scan.h"

#include <utility>

namespace codecs = embedded_sensor_codecs;

consteval auto broken() {
  auto rows = codecs::kScanTable;
  std::swap(rows[3], rows[4]);
  return codecs::scan_checked_table(rows);
}

constexpr auto kBroken = broken();

int main() { return static_cast<int>(kBroken.size()); }
