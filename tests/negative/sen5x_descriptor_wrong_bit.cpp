// Must not compile. A SEN5x descriptor table that swaps the SEN50 and SEN54
// bits fails the table check, though the bits still add up to
// kSen5xAllMembers, since sen5x_supports() reads bit n as the member whose
// variant number is n.

#include "embedded_sensor_codecs/sen5x.h"

#include <array>

namespace codecs = embedded_sensor_codecs;

constexpr std::array<codecs::Sen5xDescriptor, 3> kWrongBit{{
    {.variant = codecs::Sen5xVariant::Sen50, .product_name = "SEN50",
     .bit = 0b0100, .capabilities = {}},
    {.variant = codecs::Sen5xVariant::Sen54, .product_name = "SEN54",
     .bit = 0b0010, .capabilities = {}},
    {.variant = codecs::Sen5xVariant::Sen55, .product_name = "SEN55",
     .bit = 0b1000, .capabilities = {}},
}};
static_assert(codecs::detail::sen5x_descriptors_consistent(
                  kWrongBit, codecs::kSen5xAllMembers),
              "sen5x_descriptor_table_inconsistent");

int main() { return 0; }
