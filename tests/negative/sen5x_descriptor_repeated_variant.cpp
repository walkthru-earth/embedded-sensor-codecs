// Must not compile. A SEN5x descriptor table that lists SEN54 twice fails
// the table check, even though each row's bit matches its variant.

#include "embedded_sensor_codecs/sen5x.h"

#include <array>

namespace codecs = embedded_sensor_codecs;

constexpr std::array<codecs::Sen5xDescriptor, 3> kRepeated{{
    {.variant = codecs::Sen5xVariant::Sen54, .product_name = "SEN54",
     .bit = 0b0100, .capabilities = {}},
    {.variant = codecs::Sen5xVariant::Sen54, .product_name = "SEN54",
     .bit = 0b0100, .capabilities = {}},
    {.variant = codecs::Sen5xVariant::Sen55, .product_name = "SEN55",
     .bit = 0b1000, .capabilities = {}},
}};
static_assert(codecs::detail::sen5x_descriptors_consistent(
                  kRepeated, 0b1100),
              "sen5x_descriptor_table_inconsistent");

int main() { return 0; }
