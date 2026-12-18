// Must not compile. A layout table that puts two quantities on one word,
// here temperature and humidity both on word 11, fails the table check.

#include "embedded_sensor_codecs/pms_frame.h"

#include <array>

namespace plantower = embedded_sensor_codecs::plantower;

constexpr std::array<plantower::PmsLayout, 1> kMalformed{{
    {.variant = plantower::PmsVariant::Pmsx003, .length = 28, .data_words = 13,
     .count_bins = 4, .formaldehyde_word = plantower::kNoWord,
     .temperature_word = 11, .humidity_word = 11, .version_error_word = 13},
}};
static_assert(plantower::detail::layouts_consistent(kMalformed),
              "pms_layout_table_inconsistent");

int main() { return 0; }
