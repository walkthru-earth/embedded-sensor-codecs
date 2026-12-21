// Must not compile. A SEN5x descriptor table without SEN55 no longer adds up
// to kSen5xAllMembers, so a command that lists every member would name one
// the table does not have.

#include "embedded_sensor_codecs/sen5x.h"

#include <array>

namespace codecs = embedded_sensor_codecs;

constexpr std::array<codecs::Sen5xDescriptor, 2> kMissing{{
    {.variant = codecs::Sen5xVariant::Sen50, .product_name = "SEN50",
     .bit = 0b0010, .capabilities = {}},
    {.variant = codecs::Sen5xVariant::Sen54, .product_name = "SEN54",
     .bit = 0b0100, .capabilities = {}},
}};
static_assert(codecs::detail::sen5x_descriptors_consistent(
                  kMissing, codecs::kSen5xAllMembers),
              "sen5x_descriptor_table_inconsistent");

int main() { return 0; }
