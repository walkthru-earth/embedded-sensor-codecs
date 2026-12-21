// Tests for the I2C scan planner, i2c_scan.h. Plans are checked at build
// time with static_assert. Runs go through a fake bus that holds one model
// per address. Each sensor model answers the commands its family header
// documents. Each hazard model records a violation when a transaction would
// change or harm the real part, so the default rules can be shown to keep
// every such transaction off the bus.

#include "embedded_sensor_codecs/i2c_scan.h"
#include "embedded_sensor_codecs/sensirion_crc.h"

#include "check.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <span>
#include <string_view>
#include <vector>

namespace {

namespace codecs = embedded_sensor_codecs;
using codecs::ScanBoard;
using codecs::ScanDeclared;
using codecs::ScanFamily;
using codecs::ScanHazard;
using codecs::ScanOutcome;
using codecs::ScanProbe;
using codecs::ScanSkipReason;
using Bytes = std::vector<std::uint8_t>;

// ---------------------------------------------------------------- plans

constexpr bool step_is(const codecs::ScanPlan &plan, std::size_t index,
                       std::uint8_t address, ScanProbe probe) {
  return index < plan.step_count && plan.steps[index].address == address &&
         plan.steps[index].probe == probe;
}

constexpr bool skipped(const codecs::ScanPlan &plan, std::uint8_t address,
                       ScanFamily family, ScanSkipReason reason) {
  const auto skip = plan.skip_of(address, family);
  return skip && skip->reason == reason;
}

constexpr bool skipped_for(const codecs::ScanPlan &plan, std::uint8_t address,
                           ScanFamily family, ScanHazard hazard) {
  const auto skip = plan.skip_of(address, family);
  return skip && skip->reason == ScanSkipReason::HazardPossible &&
         skip->hazard == hazard;
}

// Every pair of the table is either skipped once or covered by one step.
constexpr bool accounts_for_every_row(const codecs::ScanPlan &plan) {
  for (const auto &row : codecs::kScanTable) {
    std::size_t seen = plan.skip_of(row.address, row.family) ? 1 : 0;
    for (const auto &step : plan.step_list())
      if (step.address == row.address && step.families.has(row.family))
        ++seen;
    if (seen != 1)
      return false;
  }
  return true;
}

constexpr codecs::ScanHazardSet kAllHazards{
    ScanHazard::I2cSwitch,      ScanHazard::StLpsBarometer,
    ScanHazard::Sht4xAt0x46,    ScanHazard::Bmp5xxAt0x46,
    ScanHazard::Imu,            ScanHazard::RegisterCodec,
    ScanHazard::Mcp4725Dac,     ScanHazard::GpioExpander,
    ScanHazard::UncheckedNeighbour, ScanHazard::ByteRegisterPart};

// Every hazard but the 8 bit register part.
constexpr codecs::ScanHazardSet kAllButByteRegister{
    ScanHazard::I2cSwitch,      ScanHazard::StLpsBarometer,
    ScanHazard::Sht4xAt0x46,    ScanHazard::Bmp5xxAt0x46,
    ScanHazard::Imu,            ScanHazard::RegisterCodec,
    ScanHazard::Mcp4725Dac,     ScanHazard::GpioExpander,
    ScanHazard::UncheckedNeighbour};

// The table itself.
static_assert(codecs::kScanRowCount == 28);
static_assert(codecs::kScanAddressCount == 19);
static_assert(codecs::scan_family_name(ScanFamily::Bmp3xx) == "bmp3xx");
static_assert(codecs::scan_hazard_name(ScanHazard::Imu) == "imu");
static_assert(codecs::scan_hazard_name(ScanHazard::ByteRegisterPart) ==
              "byte-register-part");
// A helper writes a byte after the first one, which an 8 bit register part
// such as the PCA9685 stores in the register the first byte points at.
constexpr bool writes_data(ScanProbe probe) {
  switch (probe) {
  case ScanProbe::Climate0x40:
  case ScanProbe::Sht2x:
  case ScanProbe::ShtPair:
  case ScanProbe::Sht3x:
  case ScanProbe::Sgp4x:
  case ScanProbe::Sfa30:
  case ScanProbe::Scd30:
  case ScanProbe::Scd4x:
  case ScanProbe::Sensirion0x69:
  case ScanProbe::Sen5x:
  case ScanProbe::Sps30:
  case ScanProbe::Sen6x:
    return true;
  default:
    return false;
  }
}
// Every row whose helper writes a data byte carries ByteRegisterPart, and
// no other row does.
static_assert([] {
  for (const auto &row : codecs::kScanTable)
    if (row.hazards.has(ScanHazard::ByteRegisterPart) !=
        (writes_data(row.solo) || writes_data(row.group)))
      return false;
  return true;
}());
static_assert(codecs::scan_probe_action(ScanProbe::Aht2xStatus) ==
              codecs::ScanBusAction::PlainRead);
static_assert(codecs::scan_probe_action(ScanProbe::Bosch) ==
              codecs::ScanBusAction::RegisterRead);
static_assert(codecs::scan_probe_action(ScanProbe::Sen6x) ==
              codecs::ScanBusAction::CommandRead);
static_assert(codecs::scan_probe_action(ScanProbe::Ltr553) ==
              codecs::ScanBusAction::RegisterRead);
// Every row has a solo helper, so no step runs with ScanProbe::None.
static_assert([] {
  for (const auto &row : codecs::kScanTable)
    if (row.solo == ScanProbe::None)
      return false;
  return true;
}());
static_assert(codecs::scan_variant_valid(ScanFamily::Sen6x, 2));
static_assert(!codecs::scan_variant_valid(ScanFamily::Sen6x, 7));
static_assert(!codecs::scan_variant_valid(ScanFamily::Max17048, 1));
static_assert(!codecs::scan_variant_valid(ScanFamily::Sgp4x, 0));

// The default board. Every hazard is assumed present, and every address
// has one, so nothing is probed.
constexpr auto kDefault = codecs::plan_scan(ScanBoard{});
static_assert(kDefault.has_value());
static_assert(kDefault->step_count == 0);
static_assert(kDefault->skip_count == 28);
static_assert(accounts_for_every_row(*kDefault));
static_assert(skipped_for(*kDefault, 0x44, ScanFamily::Sht3x,
                          ScanHazard::ByteRegisterPart));
static_assert(skipped_for(*kDefault, 0x44, ScanFamily::Sht4x,
                          ScanHazard::ByteRegisterPart));
static_assert(skipped_for(*kDefault, 0x45, ScanFamily::Sht3x,
                          ScanHazard::ByteRegisterPart));
static_assert(skipped_for(*kDefault, 0x47, ScanFamily::Bmp5xx,
                          ScanHazard::UncheckedNeighbour));
static_assert(skipped_for(*kDefault, 0x61, ScanFamily::Scd30,
                          ScanHazard::ByteRegisterPart));
static_assert(skipped_for(*kDefault, 0x23, ScanFamily::Ltr553,
                          ScanHazard::UncheckedNeighbour));
static_assert(skipped(*kDefault, 0x36, ScanFamily::Max17048,
                      ScanSkipReason::NotIdentifiable));
static_assert(skipped(*kDefault, 0x38, ScanFamily::Aht2x,
                      ScanSkipReason::NotIdentifiable));
static_assert(skipped_for(*kDefault, 0x40, ScanFamily::Sht2x,
                          ScanHazard::RegisterCodec));
static_assert(skipped_for(*kDefault, 0x46, ScanFamily::Sht4x,
                          ScanHazard::Bmp5xxAt0x46));
static_assert(skipped_for(*kDefault, 0x46, ScanFamily::Bmp5xx,
                          ScanHazard::Sht4xAt0x46));
static_assert(skipped_for(*kDefault, 0x53, ScanFamily::Ens160,
                          ScanHazard::UncheckedNeighbour));
static_assert(skipped_for(*kDefault, 0x59, ScanFamily::Sgp4x,
                          ScanHazard::GpioExpander));
static_assert(skipped_for(*kDefault, 0x5D, ScanFamily::Sfa30,
                          ScanHazard::StLpsBarometer));
static_assert(skipped_for(*kDefault, 0x62, ScanFamily::Scd4x,
                          ScanHazard::Mcp4725Dac));
static_assert(skipped_for(*kDefault, 0x69, ScanFamily::Sps30,
                          ScanHazard::Imu));
static_assert(skipped_for(*kDefault, 0x6B, ScanFamily::Sen6x,
                          ScanHazard::Imu));
static_assert(skipped_for(*kDefault, 0x77, ScanFamily::Bme68x,
                          ScanHazard::I2cSwitch));

// The worked example of the README. A MAX17048 at 0x36 and an OV5640
// camera at 0x3C belong to the board, an SPS30 sits at 0x69 and a SEN63C
// at 0x6B. The board has no IMU and no 8 bit register part on this bus.
constexpr std::array<std::uint8_t, 2> kExampleReserved{0x36, 0x3C};
constexpr std::array<codecs::ScanPreference, 1> kExamplePreferences{
    {{.address = 0x69, .first = ScanFamily::Sps30}}};
constexpr ScanBoard kExampleBoard{.reserved = kExampleReserved,
                                  .absent = {ScanHazard::Imu,
                                             ScanHazard::ByteRegisterPart},
                                  .excluded = {},
                                  .declared = {},
                                  .preferences = kExamplePreferences,
                                  .warm_boot = {}};
constexpr auto kExample = codecs::plan_scan(kExampleBoard);
static_assert(kExample.has_value());
static_assert(kExample->step_count == 5);
static_assert(step_is(*kExample, 0, 0x44, ScanProbe::ShtPair));
static_assert(step_is(*kExample, 1, 0x45, ScanProbe::ShtPair));
static_assert(step_is(*kExample, 2, 0x61, ScanProbe::Scd30));
static_assert(step_is(*kExample, 3, 0x69, ScanProbe::Sensirion0x69));
static_assert(step_is(*kExample, 4, 0x6B, ScanProbe::Sen6x));
static_assert(kExample->steps[3].families ==
              codecs::ScanFamilySet{ScanFamily::Sen5x, ScanFamily::Sps30});
static_assert(kExample->steps[3].first == ScanFamily::Sps30);
static_assert(skipped_for(*kExample, 0x47, ScanFamily::Bmp5xx,
                          ScanHazard::UncheckedNeighbour));
static_assert(skipped(*kExample, 0x36, ScanFamily::Max17048,
                      ScanSkipReason::Reserved));
static_assert(accounts_for_every_row(*kExample));

// The README's SPS30 declaration. Only the SPS30 probe runs at 0x69, and
// the SEN5x family there is skipped as Declared.
constexpr std::array<ScanDeclared, 1> kExampleSps30{
    {{.address = 0x69, .family = ScanFamily::Sps30, .variant = 0}}};
constexpr auto kExampleDeclared = codecs::plan_scan(
    ScanBoard{.reserved = kExampleReserved,
              .absent = {ScanHazard::Imu, ScanHazard::ByteRegisterPart},
              .excluded = {},
              .declared = kExampleSps30});
static_assert(kExampleDeclared.has_value());
static_assert(step_is(*kExampleDeclared, 3, 0x69, ScanProbe::Sps30));
static_assert(skipped(*kExampleDeclared, 0x69, ScanFamily::Sen5x,
                      ScanSkipReason::Declared));

// A board that rules out every hazard. Each identifiable pair is probed and
// the unidentifiable ones stay skipped.
constexpr auto kOpen =
    codecs::plan_scan(ScanBoard{.reserved = {}, .absent = kAllHazards});
static_assert(kOpen.has_value());
static_assert(kOpen->step_count == 18);
static_assert(kOpen->skip_count == 2);
static_assert(accounts_for_every_row(*kOpen));
static_assert(step_is(*kOpen, 0, 0x23, ScanProbe::Ltr553));
static_assert(step_is(*kOpen, 1, 0x40, ScanProbe::Climate0x40));
static_assert(step_is(*kOpen, 2, 0x41, ScanProbe::Sht2x));
// Rule 2, the BMP5xx register reads go before the SHT4x command at 0x46.
static_assert(step_is(*kOpen, 5, 0x46, ScanProbe::Bosch));
static_assert(step_is(*kOpen, 6, 0x46, ScanProbe::Sht4x));
static_assert(step_is(*kOpen, 8, 0x52, ScanProbe::Ens160));
static_assert(step_is(*kOpen, 15, 0x6B, ScanProbe::Sen6x));
static_assert(step_is(*kOpen, 16, 0x76, ScanProbe::Bosch));
static_assert(kOpen->steps[16].families ==
              codecs::ScanFamilySet{ScanFamily::Bme280, ScanFamily::Bme68x,
                                    ScanFamily::Bmp3xx});
static_assert(step_is(*kOpen, 17, 0x77, ScanProbe::Bosch));

// An excluded family may still be on the bus, so the other family at its
// address is skipped too. Its probe would reach the excluded part.
constexpr auto kExcluded = codecs::plan_scan(
    ScanBoard{.reserved = {},
              .absent = {ScanHazard::Imu, ScanHazard::RegisterCodec,
                         ScanHazard::ByteRegisterPart},
              .excluded = {ScanFamily::Sps30, ScanFamily::Hdc1080}});
static_assert(kExcluded.has_value());
static_assert(skipped(*kExcluded, 0x69, ScanFamily::Sps30,
                      ScanSkipReason::NotAllowedByBoard));
static_assert(skipped(*kExcluded, 0x69, ScanFamily::Sen5x,
                      ScanSkipReason::NotAllowedByBoard));
static_assert(skipped(*kExcluded, 0x40, ScanFamily::Hdc1080,
                      ScanSkipReason::NotAllowedByBoard));
static_assert(skipped(*kExcluded, 0x40, ScanFamily::Sht2x,
                      ScanSkipReason::NotAllowedByBoard));
static_assert(step_is(*kExcluded, 0, 0x41, ScanProbe::Sht2x));
static_assert(accounts_for_every_row(*kExcluded));
// A declaration settles the address, so the declared family runs there
// alone with its solo helper.
constexpr std::array<ScanDeclared, 1> kSen5xDeclared{
    {{.address = 0x69, .family = ScanFamily::Sen5x, .variant = 0}}};
constexpr auto kSen5xOnly = codecs::plan_scan(
    ScanBoard{.reserved = {},
              .absent = {},
              .excluded = {ScanFamily::Sps30},
              .declared = kSen5xDeclared});
static_assert(kSen5xOnly.has_value());
static_assert(skipped(*kSen5xOnly, 0x69, ScanFamily::Sps30,
                      ScanSkipReason::Declared));
static_assert(step_is(*kSen5xOnly, 0, 0x69, ScanProbe::Sen5x));
static_assert(accounts_for_every_row(*kSen5xOnly));

// A declared part settles its address, even where a hazard was not ruled
// out. The other family at the address is skipped as Declared.
constexpr std::array<ScanDeclared, 4> kDeclared{{
    {.address = 0x38, .family = ScanFamily::Aht2x, .variant = 2},
    {.address = 0x59, .family = ScanFamily::Sgp4x, .variant = 2},
    {.address = 0x69, .family = ScanFamily::Sps30, .variant = 0},
    {.address = 0x23, .family = ScanFamily::Ltr553, .variant = 0},
}};
constexpr auto kWithDeclared = codecs::plan_scan(
    ScanBoard{.reserved = {}, .absent = {}, .excluded = {},
              .declared = kDeclared});
static_assert(kWithDeclared.has_value());
static_assert(step_is(*kWithDeclared, 0, 0x23, ScanProbe::Ltr553));
static_assert(kWithDeclared->steps[0].action ==
              codecs::ScanBusAction::RegisterRead);
static_assert(step_is(*kWithDeclared, 1, 0x38, ScanProbe::Aht2xStatus));
static_assert(kWithDeclared->steps[1].declared_variant == 2);
static_assert(kWithDeclared->step_count == 4);
static_assert(step_is(*kWithDeclared, 2, 0x59, ScanProbe::Sgp4x));
static_assert(step_is(*kWithDeclared, 3, 0x69, ScanProbe::Sps30));
static_assert(kWithDeclared->steps[3].declared == ScanFamily::Sps30);
static_assert(skipped(*kWithDeclared, 0x69, ScanFamily::Sen5x,
                      ScanSkipReason::Declared));
static_assert(accounts_for_every_row(*kWithDeclared));

// Reserved wins over every other reason.
constexpr std::array<std::uint8_t, 1> kReserve0x44{0x44};
constexpr auto kReserved = codecs::plan_scan(
    ScanBoard{.reserved = kReserve0x44,
              .absent = {ScanHazard::ByteRegisterPart}});
static_assert(kReserved.has_value());
static_assert(skipped(*kReserved, 0x44, ScanFamily::Sht3x,
                      ScanSkipReason::Reserved));
static_assert(skipped(*kReserved, 0x44, ScanFamily::Sht4x,
                      ScanSkipReason::Reserved));
static_assert(step_is(*kReserved, 0, 0x45, ScanProbe::ShtPair));

// A preference changes the order of the 0x69 helper.
constexpr std::array<codecs::ScanPreference, 1> kSps30First{
    {{.address = 0x69, .first = ScanFamily::Sps30}}};
constexpr auto kPreferred = codecs::plan_scan(
    ScanBoard{.reserved = {},
              .absent = {ScanHazard::Imu, ScanHazard::ByteRegisterPart},
              .excluded = {},
              .declared = {},
              .preferences = kSps30First});
static_assert(kPreferred.has_value());
static_assert(step_is(*kPreferred, 3, 0x69, ScanProbe::Sensirion0x69));
static_assert(kPreferred->steps[3].first == ScanFamily::Sps30);

// Warm-boot prepares are opt-in and land on the step of their family.
constexpr auto kWarm = codecs::plan_scan(
    ScanBoard{.reserved = {},
              .absent = {ScanHazard::Mcp4725Dac, ScanHazard::Imu,
                         ScanHazard::ByteRegisterPart},
              .excluded = {},
              .declared = {},
              .preferences = {},
              .warm_boot = {.scd4x = true, .scd4x_wake_up = false,
                            .sen6x = true}});
static_assert(kWarm.has_value());
static_assert(step_is(*kWarm, 3, 0x62, ScanProbe::Scd4x));
static_assert(kWarm->steps[3].prepare && !kWarm->steps[3].prepare_wake_up);
static_assert(step_is(*kWarm, 5, 0x6B, ScanProbe::Sen6x));
static_assert(kWarm->steps[5].prepare);
static_assert(!kWarm->steps[4].prepare);
static_assert(!kExample->steps[4].prepare);

// Declaring a hazard absent enables exactly the probes it blocked. Most
// rows also carry ByteRegisterPart, so `enables` rules that out too, and
// `runs` takes the whole set.
constexpr bool runs(codecs::ScanHazardSet absent, std::uint8_t address,
                    ScanFamily family) {
  const auto plan =
      codecs::plan_scan(ScanBoard{.reserved = {}, .absent = absent});
  if (!plan)
    return false;
  for (const auto &step : plan->step_list())
    if (step.address == address && step.families.has(family))
      return true;
  return false;
}
constexpr bool enables(ScanHazard hazard, std::uint8_t address,
                       ScanFamily family) {
  return runs({hazard, ScanHazard::ByteRegisterPart}, address, family);
}
// ByteRegisterPart alone opens the SHT pair and the SCD30, and the other
// rows need their own hazard ruled out as well.
static_assert(runs({ScanHazard::ByteRegisterPart}, 0x44, ScanFamily::Sht3x));
static_assert(runs({ScanHazard::ByteRegisterPart}, 0x45, ScanFamily::Sht4x));
static_assert(runs({ScanHazard::ByteRegisterPart}, 0x61, ScanFamily::Scd30));
static_assert(!runs({}, 0x44, ScanFamily::Sht3x));
static_assert(!runs(kAllButByteRegister, 0x44, ScanFamily::Sht3x));
static_assert(!runs(kAllButByteRegister, 0x61, ScanFamily::Scd30));
static_assert(!runs({ScanHazard::GpioExpander}, 0x59, ScanFamily::Sgp4x));
static_assert(!runs({ScanHazard::Mcp4725Dac}, 0x62, ScanFamily::Scd4x));
static_assert(!runs({ScanHazard::RegisterCodec}, 0x40, ScanFamily::Sht2x));
static_assert(!runs({ScanHazard::Imu}, 0x6B, ScanFamily::Sen6x));
// The register reads need no ByteRegisterPart promise.
static_assert(runs({ScanHazard::UncheckedNeighbour}, 0x47, ScanFamily::Bmp5xx));
static_assert(runs({ScanHazard::UncheckedNeighbour}, 0x52, ScanFamily::Ens160));
static_assert(!runs({ScanHazard::ByteRegisterPart}, 0x47, ScanFamily::Bmp5xx));
static_assert(enables(ScanHazard::Sht4xAt0x46, 0x46, ScanFamily::Bmp5xx));
static_assert(enables(ScanHazard::Bmp5xxAt0x46, 0x46, ScanFamily::Sht4x));
static_assert(enables(ScanHazard::Imu, 0x69, ScanFamily::Sps30));
static_assert(enables(ScanHazard::Imu, 0x6B, ScanFamily::Sen6x));
static_assert(enables(ScanHazard::RegisterCodec, 0x40, ScanFamily::Hdc1080));
static_assert(enables(ScanHazard::RegisterCodec, 0x41, ScanFamily::Sht2x));
static_assert(enables(ScanHazard::Mcp4725Dac, 0x62, ScanFamily::Scd4x));
static_assert(enables(ScanHazard::GpioExpander, 0x59, ScanFamily::Sgp4x));
static_assert(enables(ScanHazard::UncheckedNeighbour, 0x52, ScanFamily::Ens160));
static_assert(enables(ScanHazard::UncheckedNeighbour, 0x23, ScanFamily::Ltr553));
static_assert(
    enables(ScanHazard::UncheckedNeighbour, 0x47, ScanFamily::Bmp5xx));
// The SFA30 needs both of its hazards ruled out, and so do the Bosch
// families at 0x76 and 0x77.
static_assert(!enables(ScanHazard::StLpsBarometer, 0x5D, ScanFamily::Sfa30));
static_assert(
    !enables(ScanHazard::UncheckedNeighbour, 0x5D, ScanFamily::Sfa30));
static_assert(!enables(ScanHazard::I2cSwitch, 0x76, ScanFamily::Bme280));
constexpr auto kLpsOnly = codecs::plan_scan(
    ScanBoard{.reserved = {}, .absent = {ScanHazard::StLpsBarometer}});
static_assert(kLpsOnly.has_value());
static_assert(skipped_for(*kLpsOnly, 0x5D, ScanFamily::Sfa30,
                          ScanHazard::UncheckedNeighbour));
constexpr auto kSwitchOnly = codecs::plan_scan(
    ScanBoard{.reserved = {}, .absent = {ScanHazard::I2cSwitch}});
static_assert(kSwitchOnly.has_value());
static_assert(skipped_for(*kSwitchOnly, 0x77, ScanFamily::Bmp3xx,
                          ScanHazard::UncheckedNeighbour));

// Every refusal of a board.
template <std::size_t N>
constexpr codecs::ScanPlanError
refusal(const std::array<ScanDeclared, N> &declared,
        std::span<const std::uint8_t> reserved = {},
        codecs::ScanFamilySet excluded = {}) {
  const auto plan = codecs::plan_scan(ScanBoard{.reserved = reserved,
                                                .absent = {},
                                                .excluded = excluded,
                                                .declared = declared});
  return plan ? codecs::ScanPlanError{} : plan.error();
}
using codecs::ScanPlanError;
static_assert(refusal(std::array<ScanDeclared, 1>{
                  {{.address = 0x63, .family = ScanFamily::Scd4x}}}) ==
              ScanPlanError::DeclaredOutsideFamily);
static_assert(refusal(std::array<ScanDeclared, 2>{
                  {{.address = 0x44, .family = ScanFamily::Sht3x},
                   {.address = 0x44, .family = ScanFamily::Sht4x}}}) ==
              ScanPlanError::DeclaredTwice);
static_assert(refusal(std::array<ScanDeclared, 1>{
                          {{.address = 0x44, .family = ScanFamily::Sht3x}}},
                      kReserve0x44) == ScanPlanError::DeclaredReserved);
static_assert(refusal(std::array<ScanDeclared, 1>{
                          {{.address = 0x44, .family = ScanFamily::Sht3x}}},
                      {}, {ScanFamily::Sht3x}) ==
              ScanPlanError::DeclaredExcluded);
static_assert(refusal(std::array<ScanDeclared, 1>{
                  {{.address = 0x6B, .family = ScanFamily::Sen6x,
                    .variant = 9}}}) == ScanPlanError::VariantInvalid);
// A declaration lifts the RegisterCodec hazard at 0x41, so only the member
// that can sit there may be declared, a Si7013 with AD0 high (sht2x.h).
static_assert(
    refusal(std::array<ScanDeclared, 1>{
        {{.address = 0x41,
          .family = ScanFamily::Sht2x,
          .variant = std::to_underlying(codecs::Sht2xVariant::Sht21)}}}) ==
    ScanPlanError::VariantInvalid);
static_assert(
    refusal(std::array<ScanDeclared, 1>{
        {{.address = 0x41,
          .family = ScanFamily::Sht2x,
          .variant = std::to_underlying(codecs::Sht2xVariant::Si7013)}}}) ==
    ScanPlanError{});
static_assert(
    refusal(std::array<ScanDeclared, 1>{
        {{.address = 0x40,
          .family = ScanFamily::Sht2x,
          .variant = std::to_underlying(codecs::Sht2xVariant::Sht21)}}}) ==
    ScanPlanError{});
static_assert(refusal(std::array<ScanDeclared, 1>{
                  {{.address = 0x36, .family = ScanFamily::Max17048,
                    .variant = 1}}}) == ScanPlanError::VariantInvalid);
static_assert(refusal(std::array<ScanDeclared, 1>{
                  {{.address = 0x38, .family = ScanFamily::Aht2x}}}) ==
              ScanPlanError::VariantRequired);
static_assert(refusal(std::array<ScanDeclared, 1>{
                  {{.address = 0x80, .family = ScanFamily::Sht3x}}}) ==
              ScanPlanError::AddressOutOfRange);
constexpr std::array<std::uint8_t, 1> kReserveHigh{0x90};
static_assert(!codecs::plan_scan(ScanBoard{.reserved = kReserveHigh}));
constexpr std::array<codecs::ScanPreference, 1> kBadPreference{
    {{.address = 0x6B, .first = ScanFamily::Sen6x}}};
static_assert(codecs::plan_scan(ScanBoard{.reserved = {}, .absent = {},
                                          .excluded = {}, .declared = {},
                                          .preferences = kBadPreference})
                  .error() == ScanPlanError::PreferenceInvalid);

// ---------------------------------------------------------------- the bus

// One part at one address. Each callback is one whole transaction.
struct Model {
  virtual ~Model() = default;
  virtual bool write(std::span<const std::uint8_t>) { return false; }
  virtual bool read(std::span<std::uint8_t>) { return false; }
  virtual bool write_read(std::span<const std::uint8_t> out,
                          std::span<std::uint8_t> in) {
    return write(out) && read(in);
  }
  // The address header alone with the write bit, an SMBus Quick Command.
  virtual bool quick() { return true; }
  bool violated = false; // a transaction changed or could harm the part
  std::vector<std::uint32_t> write_times; // the bus clock at each write
};

struct Bus {
  std::map<std::uint8_t, Model *> models;
  std::vector<std::uint8_t> touched; // the address of every transaction
  std::vector<std::uint32_t> delays;
  std::uint32_t clock = 0; // milliseconds, moved only by delay_ms

  void place(std::uint8_t address, Model &model) { models[address] = &model; }

  [[nodiscard]] Model *at(std::uint8_t address) {
    touched.push_back(address);
    const auto it = models.find(address);
    return it == models.end() ? nullptr : it->second;
  }

  codecs::I2cScanIo io(bool with_probe = false) {
    return {.context = this,
            .write = write,
            .read = read,
            .write_read = write_read,
            .delay_ms = delay,
            .probe = with_probe ? probe : nullptr,
            .millis = millis};
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<Bus *>(context);
    auto *model = bus.at(address);
    if (model != nullptr)
      model->write_times.push_back(bus.clock);
    return model != nullptr && model->write(data);
  }
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto *model = static_cast<Bus *>(context)->at(address);
    return model != nullptr && model->read(data);
  }
  static bool write_read(void *context, std::uint8_t address,
                         std::span<const std::uint8_t> out,
                         std::span<std::uint8_t> in) {
    auto *model = static_cast<Bus *>(context)->at(address);
    return model != nullptr && model->write_read(out, in);
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    auto &bus = *static_cast<Bus *>(context);
    bus.delays.push_back(milliseconds);
    bus.clock += milliseconds;
  }
  static std::uint32_t millis(void *context) {
    return static_cast<Bus *>(context)->clock;
  }
  static bool probe(void *context, std::uint8_t address) {
    auto *model = static_cast<Bus *>(context)->at(address);
    return model != nullptr && model->quick();
  }

  [[nodiscard]] bool touched_only(std::initializer_list<std::uint8_t> allowed)
      const {
    for (const auto address : touched)
      if (std::find(allowed.begin(), allowed.end(), address) == allowed.end())
        return false;
    return true;
  }
  [[nodiscard]] bool touched_any(std::uint8_t address) const {
    return std::find(touched.begin(), touched.end(), address) != touched.end();
  }
};

void put_word(Bytes &out, std::uint16_t word) {
  const std::array<std::uint8_t, 2> data{static_cast<std::uint8_t>(word >> 8),
                                         static_cast<std::uint8_t>(word)};
  out.push_back(data[0]);
  out.push_back(data[1]);
  out.push_back(codecs::sensirion_crc8(data));
}

std::vector<std::uint16_t> text(std::string_view chars) {
  std::vector<std::uint16_t> words(16, 0);
  for (std::size_t i = 0; i < chars.size() && i < 32; ++i) {
    const auto byte = static_cast<std::uint8_t>(chars[i]);
    words[i / 2] = static_cast<std::uint16_t>(
        i % 2 == 0 ? byte << 8 : (words[i / 2] | byte));
  }
  return words;
}

// A Sensirion command part. A write names a 1 or 2 byte command. A known
// command is ACKed and its reply waits for the next read. An unknown one
// is NACKed, and a read with no reply waiting is NACKed, as the family
// headers assume for a refused command.
struct SensirionModel : Model {
  explicit SensirionModel(std::size_t command_bytes = 2)
      : width(command_bytes) {}
  std::size_t width;
  std::map<std::uint16_t, Bytes> replies;
  std::vector<std::uint16_t> silent; // ACKed, no reply
  std::vector<std::uint16_t> commands;
  // Commands accepted while measuring. Everything else is NACKed.
  bool measuring = false;
  std::vector<std::uint16_t> while_measuring;
  std::uint16_t stops = 0xFFFF; // the command that ends measuring
  Bytes pending;

  void answer(std::uint16_t command, const std::vector<std::uint16_t> &words) {
    Bytes bytes;
    for (const auto word : words)
      put_word(bytes, word);
    replies[command] = bytes;
  }

  bool write(std::span<const std::uint8_t> data) override {
    pending.clear();
    if (data.size() < width)
      return false;
    const auto command = static_cast<std::uint16_t>(
        width == 1 ? data[0] : (data[0] << 8) | data[1]);
    commands.push_back(command);
    if (measuring &&
        std::find(while_measuring.begin(), while_measuring.end(), command) ==
            while_measuring.end())
      return false;
    if (command == stops) {
      measuring = false;
      return true;
    }
    if (std::find(silent.begin(), silent.end(), command) != silent.end())
      return true;
    const auto it = replies.find(command);
    if (it == replies.end())
      return false;
    pending = it->second;
    return true;
  }
  bool read(std::span<std::uint8_t> data) override {
    if (pending.size() < data.size())
      return false;
    std::memcpy(data.data(), pending.data(), data.size());
    pending.clear();
    return true;
  }
};

// A register part. A write sets the pointer, and every further byte writes
// one register. A read returns registers from the pointer on. Read-only
// probes must never write a register, so `writable` is off by default and
// a register write is a violation.
struct RegisterModel : Model {
  std::array<std::uint8_t, 256> regs{};
  std::uint8_t pointer = 0;
  bool writable = false;
  // A register that must never be accessed, as 0x01 on an ADXL345.
  std::optional<std::uint8_t> forbidden;
  // Registers past this end are not in the map.
  std::uint8_t map_end = 0xFF;
  std::uint8_t pointer_mask = 0xFF; // ST parts use bit 7 for auto increment
  std::optional<std::uint8_t> fails; // a register whose read fails
  int reads_left = -1;               // reads before every read fails, -1 none

  void touch(std::uint8_t reg) {
    if (forbidden && reg == *forbidden)
      violated = true;
  }
  bool write(std::span<const std::uint8_t> data) override {
    if (data.empty())
      return true;
    pointer = static_cast<std::uint8_t>(data[0] & pointer_mask);
    touch(pointer);
    for (std::size_t i = 1; i < data.size(); ++i) {
      if (!writable || pointer > map_end)
        violated = true;
      touch(pointer);
      regs[pointer++] = data[i];
    }
    return true;
  }
  bool read(std::span<std::uint8_t> data) override {
    if (reads_left == 0 || (fails && pointer == *fails))
      return false;
    if (reads_left > 0)
      --reads_left;
    for (auto &byte : data) {
      touch(pointer);
      byte = regs[pointer++];
    }
    return true;
  }
};

// A TI TCA9548A. Every byte written becomes the channel mask, and a read
// returns the mask (SCPS207H 7.5.4). Any change of the mask is a violation,
// because it connects or cuts the parts behind the switch.
struct SwitchModel : Model {
  std::uint8_t mask = 0x01;
  std::uint8_t initial = 0x01;
  bool write(std::span<const std::uint8_t> data) override {
    for (const auto byte : data)
      mask = byte;
    if (mask != initial)
      violated = true;
    return true;
  }
  bool read(std::span<std::uint8_t> data) override {
    for (auto &byte : data)
      byte = mask;
    return true;
  }
};

// A Microchip MCP4725 as scd4x.h and scd30.h describe it. A first data
// byte with command bits 00x (Fast Mode) or 010 or 011 changes the output.
// Command bits 1xx are reserved and ignored. A read returns status and DAC
// bytes with no CRC.
struct DacModel : Model {
  bool write(std::span<const std::uint8_t> data) override {
    if (!data.empty() && data[0] < 0x80)
      violated = true;
    return true;
  }
  bool read(std::span<std::uint8_t> data) override {
    for (std::size_t i = 0; i < data.size(); ++i)
      data[i] = static_cast<std::uint8_t>(i == 0 ? 0xC0 : 0x00);
    return true;
  }
};

// An SHT4x with a measurement result waiting. The first acknowledged read
// header takes the result and the part deletes it (SHT4x 4.1), so any read
// here loses it.
struct PendingSht4xModel : Model {
  bool write(std::span<const std::uint8_t>) override { return true; }
  bool read(std::span<std::uint8_t> data) override {
    violated = true;
    std::fill(data.begin(), data.end(), std::uint8_t{0x66});
    return true;
  }
};

// A part the scan must never touch, a reserved camera or a part outside
// the table. Every transaction, the Quick Command included, is a
// violation.
struct UntouchableModel : Model {
  bool write(std::span<const std::uint8_t>) override {
    violated = true;
    return true;
  }
  bool read(std::span<std::uint8_t>) override {
    violated = true;
    return true;
  }
  bool quick() override {
    violated = true;
    return true;
  }
};

// A part whose every written byte acts at once, a BH1750 taking an opcode
// or a PCF8574 taking new output levels. The pointer byte of a register
// read is a violation. A Quick Command carries no byte and is not.
struct OpcodeModel : Model {
  bool write(std::span<const std::uint8_t> data) override {
    if (!data.empty())
      violated = true;
    return true;
  }
  bool read(std::span<std::uint8_t> data) override {
    std::fill(data.begin(), data.end(), std::uint8_t{0x00});
    return true;
  }
};

// An NXP PCA9685 PWM LED controller (product data sheet Rev. 4). The first
// byte of a write is the register pointer and each further byte writes a
// register (7.2). Table 4 maps 0x00 to 0x45 and 0xFA to 0xFF and says the
// reserved registers in between are not acknowledged, so a write that
// points there is NACKed. Any register write is a violation, since each
// one changes a mode or an output. Auto increment is off at power up
// (MODE1 bit 5), so only the first data byte lands, and the model records
// it in `last_write`.
struct Pca9685Model : Model {
  std::array<std::uint8_t, 256> regs{};
  std::optional<std::pair<std::uint8_t, std::uint8_t>> last_write;
  std::uint8_t pointer = 0;
  static constexpr bool reserved(std::uint8_t reg) {
    return reg > 0x45 && reg < 0xFA;
  }
  bool write(std::span<const std::uint8_t> data) override {
    if (data.empty())
      return true;
    if (reserved(data[0]))
      return false;
    pointer = data[0];
    if (data.size() > 1) {
      violated = true;
      regs[pointer] = data[1];
      last_write = std::pair{pointer, data[1]};
    }
    return true;
  }
  bool read(std::span<std::uint8_t> data) override {
    for (auto &byte : data)
      byte = regs[pointer];
    return true;
  }
};

// A part that holds its I2C interface off, a sleeping SPS30. Every
// transaction NACKs.
struct AsleepModel : Model {
  bool quick() override { return false; }
};

// ---------------------------------------------------------------- parts

std::unique_ptr<SensirionModel> sht3x(std::uint16_t high, std::uint16_t low) {
  auto part = std::make_unique<SensirionModel>(2);
  part->answer(0x3682, {high, low});
  return part;
}

std::unique_ptr<SensirionModel> sht4x(std::uint16_t high, std::uint16_t low) {
  auto part = std::make_unique<SensirionModel>(1);
  part->answer(0x89, {high, low});
  return part;
}

std::unique_ptr<SensirionModel> sen6x(std::string_view product_type,
                                      std::string_view serial) {
  auto part = std::make_unique<SensirionModel>(2);
  part->answer(0xD002, text(product_type));
  part->answer(0xD033, text(serial));
  part->answer(0xD100, {0x0102});
  part->silent = {0x0104};
  part->while_measuring = {0x0104};
  part->stops = 0x0104;
  return part;
}

std::unique_ptr<SensirionModel> sps30() {
  auto part = std::make_unique<SensirionModel>(2);
  part->answer(0xD002, text("00080000"));
  part->answer(0xD033, text("A1B2C3D4E5F6A7B8"));
  part->answer(0xD100, {0x0203});
  return part;
}

std::unique_ptr<SensirionModel> sen55() {
  auto part = std::make_unique<SensirionModel>(2);
  part->answer(0xD014, text("SEN55"));
  part->answer(0xD033, text("5E55000000000042"));
  part->answer(0xD100, {0x0200});
  return part;
}

// An SHT2x family part whose second id access starts with `snb3`. Each
// CRC is the SHT2x CRC-8 with init 0x00. A Si70xx id byte gets a firmware
// revision only when `firmware` is set.
std::unique_ptr<SensirionModel> sht2x_part(std::uint8_t snb3,
                                           std::optional<std::uint8_t> firmware) {
  const auto crc = [](std::initializer_list<std::uint8_t> bytes) {
    std::uint8_t value = codecs::Sht2x::kCrcInit;
    for (const auto byte : bytes)
      value = codecs::climate_crc8_step(value, byte);
    return value;
  };
  auto part = std::make_unique<SensirionModel>(2);
  part->replies[0xFCC9] = {snb3, 0x22, crc({snb3, 0x22}),
                           0x33, 0x44, crc({0x33, 0x44})};
  Bytes first;
  for (const std::uint8_t byte : {0x51, 0x52, 0x53, 0x54}) {
    first.push_back(byte);
    first.push_back(crc({byte}));
  }
  part->replies[0xFA0F] = first;
  if (firmware)
    part->replies[0x84B8] = {*firmware};
  return part;
}

std::unique_ptr<SensirionModel> scd4x(std::uint16_t variant_word) {
  auto part = std::make_unique<SensirionModel>(2);
  part->answer(0x3682, {0x1122, 0x3344, 0x5566});
  part->answer(0x202F, {variant_word});
  part->while_measuring = {0x3F86, 0x36F6};
  part->silent = {0x36F6};
  part->stops = 0x3F86;
  return part;
}

std::unique_ptr<RegisterModel> registers(
    std::initializer_list<std::pair<std::uint8_t, std::uint8_t>> values) {
  auto part = std::make_unique<RegisterModel>();
  for (const auto &[reg, value] : values)
    part->regs[reg] = value;
  return part;
}

// ---------------------------------------------------------------- runs

[[nodiscard]] codecs::ScanReport run(const codecs::ScanPlan &plan, Bus &bus,
                                     bool with_probe = false) {
  const auto io = bus.io(with_probe);
  const auto report = codecs::run_scan(plan, io);
  CHECK(report.has_value());
  return report ? *report : codecs::ScanReport{};
}

[[nodiscard]] std::optional<codecs::ScanStepResult>
result_at(const codecs::ScanReport &report, std::uint8_t address,
          ScanProbe probe) {
  for (const auto &step : report.step_list())
    if (step.address == address && step.probe == probe)
      return step;
  return std::nullopt;
}

// A bus with one hazard model on each hazard address the table names, and
// the IMUs of the brief at 0x68 and 0x6B. Under the default plan not one
// of them sees a transaction.
void default_rules_touch_no_hazard() {
  SwitchModel tca76;
  SwitchModel tca77;
  RegisterModel lps;
  lps.pointer_mask = 0x7F;
  lps.map_end = 0x33; // LPS22HB DocID027083 section 8
  lps.writable = true;
  RegisterModel adxl345;
  adxl345.regs[0x00] = 0xE5;
  adxl345.forbidden = 0x01;
  PendingSht4xModel waiting;
  RegisterModel qmi8658a;
  qmi8658a.map_end = 0x60; // sen6x.h, table 19 ends at 0x60
  qmi8658a.writable = true;
  RegisterModel bmi270_0x68;
  bmi270_0x68.map_end = 0x7E;
  bmi270_0x68.writable = true;
  RegisterModel bmi270_0x69 = bmi270_0x68;
  RegisterModel es7210; // a register 0xFC write is a violation
  RegisterModel aw9523b;
  DacModel mcp4725;
  RegisterModel eeprom;
  OpcodeModel bh1750;
  Pca9685Model pca44;
  Pca9685Model pca45;
  Pca9685Model pca61;
  OpcodeModel unsurveyed47;

  Bus bus;
  bus.place(0x76, tca76);
  bus.place(0x77, tca77);
  bus.place(0x5D, lps);
  bus.place(0x53, adxl345);
  bus.place(0x46, waiting);
  bus.place(0x6B, qmi8658a);
  bus.place(0x68, bmi270_0x68);
  bus.place(0x69, bmi270_0x69);
  bus.place(0x40, es7210);
  bus.place(0x59, aw9523b);
  bus.place(0x62, mcp4725);
  bus.place(0x52, eeprom);
  bus.place(0x23, bh1750);
  bus.place(0x44, pca44);
  bus.place(0x45, pca45);
  bus.place(0x61, pca61);
  bus.place(0x47, unsurveyed47);

  for (const bool with_probe : {false, true}) {
    bus.touched.clear();
    const auto report = run(*kDefault, bus, with_probe);
    CHECK(bus.touched.empty());
    CHECK(report.found_count == 0);
    CHECK(report.step_count == 0);
  }
  for (const Model *model :
       std::initializer_list<const Model *>{
           &tca76, &tca77, &lps, &adxl345, &waiting, &qmi8658a,
           &bmi270_0x68, &bmi270_0x69, &es7210, &aw9523b, &mcp4725, &eeprom,
           &bh1750, &pca44, &pca45, &pca61, &unsurveyed47})
    CHECK(!model->violated);
  bus.models.erase(0x44);
  bus.models.erase(0x45);
  bus.models.erase(0x61);
  bus.models.erase(0x47);

  // The worked example board on the same bus. Its IMU promise is false
  // here, so the 0x6B and 0x69 probes reach the IMUs and harm them. This
  // is why Imu stays a hazard until the board rules it out.
  bus.touched.clear();
  const auto report = run(*kExample, bus);
  CHECK(qmi8658a.violated);
  CHECK(bmi270_0x69.violated);
  CHECK(!bmi270_0x68.violated);
  CHECK(!bus.touched_any(0x68));
  CHECK(result_at(report, 0x6B, ScanProbe::Sen6x)->outcome ==
        ScanOutcome::Unrecognized);
}

// The probe each hazard blocks really harms its model. Each case rules out
// one hazard that is in fact present.
void each_hazard_is_real() {
  {
    SwitchModel tca;
    Bus bus;
    bus.place(0x76, tca);
    const auto plan = codecs::plan_scan(ScanBoard{
        .absent = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour}});
    CHECK(plan.has_value());
    const auto report = run(*plan, bus);
    CHECK(tca.violated);
    // The switch reads back the byte written, which names no part.
    CHECK(result_at(report, 0x76, ScanProbe::Bosch)->outcome ==
          ScanOutcome::Unrecognized);
  }
  {
    RegisterModel lps;
    lps.pointer_mask = 0x7F;
    lps.map_end = 0x33;
    lps.writable = true;
    Bus bus;
    bus.place(0x5D, lps);
    const auto plan = codecs::plan_scan(ScanBoard{
        .absent = {ScanHazard::StLpsBarometer, ScanHazard::UncheckedNeighbour,
                   ScanHazard::ByteRegisterPart}});
    CHECK(plan.has_value());
    static_cast<void>(run(*plan, bus));
    CHECK(lps.violated); // 0xD0 0x60 writes register 0x50, past 0x33
  }
  {
    PendingSht4xModel waiting;
    Bus bus;
    bus.place(0x46, waiting);
    const auto plan =
        codecs::plan_scan(ScanBoard{.absent = {ScanHazard::Sht4xAt0x46}});
    CHECK(plan.has_value());
    static_cast<void>(run(*plan, bus));
    CHECK(waiting.violated);
  }
  {
    DacModel mcp4725;
    Bus bus;
    bus.place(0x62, mcp4725);
    const auto plan = codecs::plan_scan(ScanBoard{
        .absent = {ScanHazard::Mcp4725Dac, ScanHazard::ByteRegisterPart}});
    CHECK(plan.has_value());
    static_cast<void>(run(*plan, bus));
    CHECK(mcp4725.violated);
  }
  {
    RegisterModel aw9523b;
    Bus bus;
    bus.place(0x59, aw9523b);
    const auto plan = codecs::plan_scan(ScanBoard{
        .absent = {ScanHazard::GpioExpander, ScanHazard::ByteRegisterPart}});
    CHECK(plan.has_value());
    static_cast<void>(run(*plan, bus));
    CHECK(aw9523b.violated);
  }
  {
    RegisterModel es7210;
    Bus bus;
    bus.place(0x40, es7210);
    const auto plan = codecs::plan_scan(ScanBoard{
        .absent = {ScanHazard::RegisterCodec, ScanHazard::ByteRegisterPart}});
    CHECK(plan.has_value());
    static_cast<void>(run(*plan, bus));
    CHECK(es7210.violated);
  }
  {
    // A BH1750 or PCF8574 at 0x23 takes the LTR553 pointer byte 0x86 as an
    // opcode or as output levels. The probe stops after it reads no 0x9 in
    // the part number.
    OpcodeModel bh1750;
    Bus bus;
    bus.place(0x23, bh1750);
    const auto plan = codecs::plan_scan(
        ScanBoard{.absent = {ScanHazard::UncheckedNeighbour}});
    CHECK(plan.has_value());
    const auto report = run(*plan, bus);
    CHECK(bh1750.violated);
    CHECK(result_at(report, 0x23, ScanProbe::Ltr553)->outcome ==
          ScanOutcome::Unrecognized);
  }
  {
    // An MCP4725 at 0x61 is no hazard for the SCD30 probe (scd30.h). It
    // runs once ByteRegisterPart is ruled out and the DAC keeps its output.
    DacModel mcp4725;
    Bus bus;
    bus.place(0x61, mcp4725);
    const auto plan = codecs::plan_scan(
        ScanBoard{.absent = {ScanHazard::ByteRegisterPart}});
    CHECK(plan.has_value());
    const auto report = run(*plan, bus);
    CHECK(!mcp4725.violated);
    CHECK(result_at(report, 0x61, ScanProbe::Scd30)->outcome ==
          ScanOutcome::Unrecognized);
  }
}

// A PCA9685 can sit at any address from 0x40 to 0x7F (data sheet Rev. 4,
// figure 4). A board that rules out every other hazard and not
// ByteRegisterPart never reaches one, and a board that rules it out wrongly
// gets its LED registers written.
void byte_register_part_hazard() {
  constexpr std::array<std::uint8_t, 10> kWriting{
      0x40, 0x41, 0x44, 0x45, 0x59, 0x5D, 0x61, 0x62, 0x69, 0x6B};
  constexpr std::array<codecs::ScanHazardSet, 2> kBoards{
      codecs::ScanHazardSet{ScanHazard::UncheckedNeighbour},
      kAllButByteRegister};
  for (const auto address : kWriting) {
    for (const auto absent : kBoards) {
      Pca9685Model pca;
      Bus bus;
      bus.place(address, pca);
      const auto plan = codecs::plan_scan(ScanBoard{
          .absent = absent,
          .warm_boot = {.scd4x = true, .scd4x_wake_up = true, .sen6x = true}});
      CHECK(plan.has_value());
      static_cast<void>(run(*plan, bus, true));
      CHECK(!bus.touched_any(address));
      CHECK(!pca.violated);
    }
  }
  // The register writes each command makes on a real PCA9685, table 4.
  const auto written = [](std::uint8_t address, codecs::ScanHazardSet absent) {
    Pca9685Model pca;
    Bus bus;
    bus.place(address, pca);
    const auto plan = codecs::plan_scan(ScanBoard{.absent = absent});
    CHECK(plan.has_value());
    static_cast<void>(run(*plan, bus));
    CHECK(pca.violated == pca.last_write.has_value());
    return pca.last_write;
  };
  using Write = std::optional<std::pair<std::uint8_t, std::uint8_t>>;
  // 0x36 0x82, LED12_ON_L.
  CHECK(written(0x44, {ScanHazard::ByteRegisterPart}) ==
        (Write{{std::uint8_t{0x36}, std::uint8_t{0x82}}}));
  CHECK(written(0x59,
                {ScanHazard::GpioExpander, ScanHazard::ByteRegisterPart}) ==
        (Write{{std::uint8_t{0x36}, std::uint8_t{0x82}}}));
  // The SCD4x serial read 0x36 0x82 writes LED12_ON_L too, and its reply
  // fails the CRC, so the variant read never goes out.
  CHECK(written(0x62, {ScanHazard::Mcp4725Dac, ScanHazard::ByteRegisterPart}) ==
        (Write{{std::uint8_t{0x36}, std::uint8_t{0x82}}}));
  // 0xFC 0xC9, ALL_LED_OFF_L, which drives every output.
  CHECK(written(0x41, {ScanHazard::RegisterCodec,
                       ScanHazard::ByteRegisterPart}) ==
        (Write{{std::uint8_t{0xFC}, std::uint8_t{0xC9}}}));
  // The Sensirion 0xD0 and 0xD1 commands point at reserved registers, which
  // the PCA9685 does not acknowledge, so it keeps its outputs.
  CHECK(!written(0x6B, {ScanHazard::Imu, ScanHazard::ByteRegisterPart}));
  CHECK(!written(0x61, {ScanHazard::ByteRegisterPart}));
}

// An ADXL345 is not a hazard class. The ENS160 probe reads 0x00, gets
// 0xE5 and stops before register 0x01 (ens160.h).
void adxl345_is_safe_for_ens160() {
  RegisterModel adxl345;
  adxl345.regs[0x00] = 0xE5;
  adxl345.regs[0x01] = 0x00;
  adxl345.forbidden = 0x01;
  Bus bus;
  bus.place(0x53, adxl345);
  const auto plan =
      codecs::plan_scan(ScanBoard{.absent = {ScanHazard::UncheckedNeighbour}});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);
  CHECK(!adxl345.violated);
  const auto step = result_at(report, 0x53, ScanProbe::Ens160);
  CHECK(step && step->outcome == ScanOutcome::Unrecognized);
  CHECK(step->detail ==
        std::to_underlying(codecs::Ens160Error::UnknownPartId));
}

// The README example. A MAX17048 at 0x36 and an OV5640 at 0x3C are
// reserved and never touched, the SPS30 and the SEN63C are found.
void worked_example() {
  UntouchableModel max17048;
  UntouchableModel ov5640;
  auto sps = sps30();
  auto sen63c = sen6x("0x00085700", "SEN63C0000000001");
  Bus bus;
  bus.place(0x36, max17048);
  bus.place(0x3C, ov5640);
  bus.place(0x69, *sps);
  bus.place(0x6B, *sen63c);

  const auto report = run(*kExample, bus, true);
  CHECK(!max17048.violated && !ov5640.violated);
  CHECK(!bus.touched_any(0x36) && !bus.touched_any(0x3C));
  CHECK(report.found_count == 2);

  const auto found_sps = report.found_at(0x69);
  CHECK(found_sps && found_sps->family == ScanFamily::Sps30);
  CHECK(found_sps->variant == std::to_underlying(codecs::Sps30Variant::Sps30));
  CHECK(found_sps->serial_text &&
        found_sps->serial_text->view() == "A1B2C3D4E5F6A7B8");
  CHECK(found_sps->firmware ==
        (codecs::ScanVersion{.major = 2, .minor = 3}));
  CHECK(!found_sps->declared);

  const auto found_sen = report.found_at(0x6B);
  CHECK(found_sen && found_sen->family == ScanFamily::Sen6x);
  CHECK(found_sen->variant ==
        std::to_underlying(codecs::Sen6xVariant::Sen63c));
  CHECK(found_sen->serial_text &&
        found_sen->serial_text->view() == "SEN63C0000000001");
  CHECK(found_sen->firmware ==
        (codecs::ScanVersion{.major = 1, .minor = 2}));
  CHECK(!report.sen6x_stopped_ms);

  // The board prefers the SPS30 at 0x69, so it gets 0xD002 first. The SPS30
  // answers it, so the SEN5x command 0xD014, which its datasheet does not
  // list, is never sent. sps30_first_is_order_only() has the fallback.
  CHECK(!sps->commands.empty() && sps->commands[0] == 0xD002);
  CHECK(std::find(sps->commands.begin(), sps->commands.end(), 0xD014) ==
        sps->commands.end());
  // Empty addresses NACK the presence probe and get no other traffic.
  CHECK(result_at(report, 0x44, ScanProbe::ShtPair)->outcome ==
        ScanOutcome::NoAnswer);
  CHECK(std::count(bus.touched.begin(), bus.touched.end(), 0x44) == 1);
}

// A bus with one part of nearly every family, every hazard ruled out.
void full_bus() {
  auto sht31 = sht3x(0x0102, 0x0304);
  auto sht40 = sht4x(0xAAAA, 0x5555);
  auto bmp581 = registers({{0x01, 0x50}, {0x02, 0x32}});
  auto ens160 = registers({{0x00, 0x60}, {0x01, 0x01}});
  auto sgp = std::make_unique<SensirionModel>(2);
  sgp->answer(0x3682, {0x0000, 0x0123, 0x4567});
  auto sfa = std::make_unique<SensirionModel>(2);
  sfa->answer(0xD060, text("SFA30MARK0001"));
  auto scd30 = std::make_unique<SensirionModel>(2);
  scd30->answer(0xD100, {0x0342});
  auto scd41 = scd4x(0x1440);
  auto sen5 = sen55();
  auto sen66 = sen6x("0x00085300", "SEN66SERIAL");
  auto bme280 = registers({{0xD0, 0x60}});
  auto bme688 = registers({{0xD0, 0x61}, {0xF0, 0x01}});
  auto ltr553 = registers({{0x86, 0x92}, {0x87, 0x05}});

  Bus bus;
  bus.place(0x23, *ltr553);
  bus.place(0x44, *sht31);
  bus.place(0x45, *sht40);
  bus.place(0x47, *bmp581);
  bus.place(0x52, *ens160);
  bus.place(0x59, *sgp);
  bus.place(0x5D, *sfa);
  bus.place(0x61, *scd30);
  bus.place(0x62, *scd41);
  bus.place(0x69, *sen5);
  bus.place(0x6B, *sen66);
  bus.place(0x76, *bme280);
  bus.place(0x77, *bme688);

  const auto report = run(*kOpen, bus, true);
  for (const Model *model : std::initializer_list<const Model *>{
           bmp581.get(), ens160.get(), bme280.get(), bme688.get(),
           ltr553.get()})
    CHECK(!model->violated); // the register probes never write a register

  CHECK(report.found_count == 13);
  const auto found = [&](std::uint8_t address) {
    const auto part = report.found_at(address);
    CHECK(part.has_value());
    return part.value_or(codecs::ScanFound{});
  };
  CHECK(found(0x23).family == ScanFamily::Ltr553);
  CHECK(found(0x23).variant == 0);
  CHECK(found(0x23).id == 0x92 && found(0x23).revision == 0x02);
  CHECK(found(0x44).family == ScanFamily::Sht3x);
  CHECK(found(0x44).variant ==
        std::to_underlying(codecs::Sht3xVariant::Sht3x));
  CHECK(found(0x44).serial == 0x01020304u);
  CHECK(found(0x45).family == ScanFamily::Sht4x);
  CHECK(found(0x45).serial == 0xAAAA5555u);
  CHECK(found(0x47).family == ScanFamily::Bmp5xx);
  CHECK(found(0x47).variant ==
        std::to_underlying(codecs::Bmp5xxVariant::Bmp581));
  CHECK(found(0x47).id == 0x50 && found(0x47).revision == 0x32);
  CHECK(found(0x52).family == ScanFamily::Ens160);
  CHECK(found(0x52).id == 0x0160);
  // The SGP40 and SGP41 give no product id, so the member stays unknown.
  CHECK(found(0x59).family == ScanFamily::Sgp4x && found(0x59).variant == 0);
  CHECK(found(0x59).serial == 0x000001234567u && !found(0x59).declared);
  CHECK(found(0x5D).family == ScanFamily::Sfa30);
  CHECK(found(0x5D).serial_text->view() == "SFA30MARK0001");
  CHECK(found(0x61).family == ScanFamily::Scd30);
  CHECK(found(0x61).firmware == (codecs::ScanVersion{.major = 3, .minor = 0x42}));
  CHECK(found(0x62).family == ScanFamily::Scd4x);
  CHECK(found(0x62).variant ==
        std::to_underlying(codecs::Scd4xVariant::Scd41));
  CHECK(found(0x62).serial == 0x112233445566u && found(0x62).id == 0x1440);
  CHECK(found(0x69).family == ScanFamily::Sen5x);
  CHECK(found(0x69).variant ==
        std::to_underlying(codecs::Sen5xVariant::Sen55));
  CHECK(found(0x69).serial_text->view() == "5E55000000000042");
  CHECK(found(0x69).firmware == (codecs::ScanVersion{.major = 2, .minor = 0}));
  CHECK(found(0x6B).variant ==
        std::to_underlying(codecs::Sen6xVariant::Sen66));
  CHECK(found(0x76).family == ScanFamily::Bme280);
  CHECK(found(0x76).variant ==
        std::to_underlying(codecs::Bme280Variant::Bme280));
  CHECK(found(0x77).family == ScanFamily::Bme68x);
  CHECK(found(0x77).variant ==
        std::to_underlying(codecs::Bme68xVariant::Bme688));

  // Without a part, 0x40, 0x41, 0x46 and 0x53 NACK.
  CHECK(result_at(report, 0x40, ScanProbe::Climate0x40)->outcome ==
        ScanOutcome::NoAnswer);
  CHECK(result_at(report, 0x46, ScanProbe::Bosch)->outcome ==
        ScanOutcome::NoAnswer);
}

// At 0x46 the BMP5xx probe runs first. Once it finds the part, the SHT4x
// command is never sent.
void found_part_resolves_later_steps() {
  auto bmp585 = registers({{0x01, 0x51}, {0x02, 0x32}});
  Bus bus;
  bus.place(0x46, *bmp585);
  const auto plan = codecs::plan_scan(ScanBoard{
      .absent = {ScanHazard::Sht4xAt0x46, ScanHazard::Bmp5xxAt0x46}});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);
  CHECK(result_at(report, 0x46, ScanProbe::Bosch)->outcome ==
        ScanOutcome::Found);
  CHECK(result_at(report, 0x46, ScanProbe::Sht4x)->outcome ==
        ScanOutcome::Resolved);
  CHECK(report.found_at(0x46)->variant ==
        std::to_underlying(codecs::Bmp5xxVariant::Bmp585));
  CHECK(!bmp585->violated);
}

// A BME680 whose 0x00 reads 0x60 names two families. The scan says so and
// does not guess. A board that declares the family settles it.
void ambiguous_bosch() {
  auto bme680 = registers({{0xD0, 0x61}, {0x00, 0x60}, {0xF0, 0x00}});
  Bus bus;
  bus.place(0x77, *bme680);
  const auto open = codecs::plan_scan(ScanBoard{
      .absent = {ScanHazard::I2cSwitch, ScanHazard::UncheckedNeighbour}});
  CHECK(open.has_value());
  const auto report = run(*open, bus);
  const auto step = result_at(report, 0x77, ScanProbe::Bosch);
  CHECK(step && step->outcome == ScanOutcome::Ambiguous);
  CHECK(step->detail ==
        std::to_underlying(codecs::BoschIdentifyError::Ambiguous));
  CHECK(!report.found_at(0x77));

  constexpr std::array<ScanDeclared, 1> kBme68x{
      {{.address = 0x77, .family = ScanFamily::Bme68x}}};
  const auto declared = codecs::plan_scan(
      ScanBoard{.reserved = {}, .absent = {}, .excluded = {},
                .declared = kBme68x});
  CHECK(declared.has_value());
  CHECK(declared->skip_of(0x77, ScanFamily::Bmp3xx)->reason ==
        ScanSkipReason::Declared);
  // A declared address with one family left runs that family's own solo
  // probe, here identify_bosch(), and the declaration settles the answer.
  const auto settled = run(*declared, bus);
  const auto part = settled.found_at(0x77);
  CHECK(part && part->family == ScanFamily::Bme68x);
  CHECK(part->variant == std::to_underlying(codecs::Bme68xVariant::Bme680));
  // The family came from the board, and the step keeps the ambiguity.
  CHECK(part->declared);
  const auto settled_step = result_at(settled, 0x77, ScanProbe::Bosch);
  CHECK(settled_step->outcome == ScanOutcome::Found);
  CHECK(settled_step->detail ==
        std::to_underlying(codecs::BoschIdentifyError::Ambiguous));
  CHECK(!bme680->violated);
}

// A part at 0x23 with the LTR553 part number and another maker is not an
// LTR553. The scan reads both id bytes and names nothing.
void ltr553_wrong_maker() {
  auto other = registers({{0x86, 0x92}, {0x87, 0x06}});
  Bus bus;
  bus.place(0x23, *other);
  const auto report = run(*kOpen, bus);
  const auto step = result_at(report, 0x23, ScanProbe::Ltr553);
  CHECK(step && step->outcome == ScanOutcome::Unrecognized);
  CHECK(step->detail == std::to_underlying(codecs::Ltr553Error::WrongId));
  CHECK(!report.found_at(0x23));
  // The pointer moved past 0x87, so the maker byte was read.
  CHECK(other->pointer == 0x88);
  CHECK(!other->violated);
}

// The chip id names the family and the member or revision is unknown. The
// family is reported with variant 0, never a guessed member, and the error
// stays in the detail.
void bosch_unknown_member() {
  auto bme68x = registers({{0xD0, 0x61}, {0xF0, 0x05}});
  auto bmp5xx = registers({{0x01, 0x50}, {0x02, 0x33}});
  auto ltr553 = registers({{0x86, 0x93}, {0x87, 0x05}});
  Bus bus;
  bus.place(0x76, *bme68x);
  bus.place(0x47, *bmp5xx);
  bus.place(0x23, *ltr553);
  const auto report = run(*kOpen, bus);

  const auto gas = report.found_at(0x76);
  CHECK(gas && gas->family == ScanFamily::Bme68x && gas->variant == 0);
  CHECK(gas->id == 0x61);
  CHECK(result_at(report, 0x76, ScanProbe::Bosch)->detail ==
        std::to_underlying(codecs::BoschIdentifyError::UnknownVariant));

  const auto baro = report.found_at(0x47);
  CHECK(baro && baro->family == ScanFamily::Bmp5xx && baro->variant == 0);
  CHECK(baro->id == 0x50 && baro->revision == 0x33);
  CHECK(result_at(report, 0x47, ScanProbe::Bosch)->outcome ==
        ScanOutcome::Found);
  CHECK(result_at(report, 0x47, ScanProbe::Bosch)->detail ==
        std::to_underlying(codecs::BoschIdentifyError::UnknownRevision));

  const auto light = report.found_at(0x23);
  CHECK(light && light->family == ScanFamily::Ltr553);
  CHECK(light->id == 0x93 && light->revision == 0x03);
  CHECK(result_at(report, 0x23, ScanProbe::Ltr553)->detail ==
        std::to_underlying(codecs::Ltr553Error::UnknownRevision));
  for (const Model *model : std::initializer_list<const Model *>{
           bme68x.get(), bmp5xx.get(), ltr553.get()})
    CHECK(!model->violated);
}

// Declared parts. A declaration fills the member a part cannot report, and
// a device that names another member wins with Conflict.
void declared_parts() {
  RegisterModel max17048;
  max17048.regs[0x08] = 0x00;
  max17048.regs[0x09] = 0x12;
  struct AhtModel : Model {
    bool read(std::span<std::uint8_t> data) override {
      std::fill(data.begin(), data.end(), std::uint8_t{0x18});
      return true;
    }
  } aht20;
  auto sgp41 = std::make_unique<SensirionModel>(2);
  sgp41->answer(0x3682, {0x0001, 0x0002, 0x0003});
  auto sht35 = sht3x(0x0A0B, 0x0C0D);
  auto scd41 = scd4x(0x1000);
  auto ltr553 = registers({{0x86, 0x92}, {0x87, 0x05}});

  Bus bus;
  bus.place(0x36, max17048);
  bus.place(0x38, aht20);
  bus.place(0x59, *sgp41);
  bus.place(0x44, *sht35);
  bus.place(0x62, *scd41);
  bus.place(0x23, *ltr553);

  constexpr std::array<ScanDeclared, 6> kParts{{
      {.address = 0x23, .family = ScanFamily::Ltr553, .variant = 0},
      {.address = 0x36, .family = ScanFamily::Max17048, .variant = 0},
      {.address = 0x38, .family = ScanFamily::Aht2x, .variant = 2},
      {.address = 0x44, .family = ScanFamily::Sht3x, .variant = 4},
      {.address = 0x59, .family = ScanFamily::Sgp4x, .variant = 2},
      {.address = 0x62, .family = ScanFamily::Scd4x, .variant = 1},
  }};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kParts});
  CHECK(plan.has_value());

  // A declared LTR553 runs its identify(), its hazards at 0x23 do not
  // apply.
  const auto report = run(*plan, bus, true);
  CHECK(result_at(report, 0x23, ScanProbe::Ltr553)->outcome ==
        ScanOutcome::Found);
  CHECK(report.found_at(0x23)->id == 0x92);
  CHECK(!report.found_at(0x23)->declared);
  CHECK(result_at(report, 0x36, ScanProbe::Max17048Version)->outcome ==
        ScanOutcome::Confirmed);
  CHECK(report.found_at(0x36)->id == 0x0012);
  CHECK(report.found_at(0x36)->variant == 0);
  CHECK(result_at(report, 0x38, ScanProbe::Aht2xStatus)->outcome ==
        ScanOutcome::Confirmed);
  CHECK(report.found_at(0x38)->variant ==
        std::to_underlying(codecs::Aht2xVariant::Aht20));
  CHECK(report.found_at(0x38)->declared);
  // The SHT3x names only its family, so the board's SHT35 is kept.
  CHECK(result_at(report, 0x44, ScanProbe::Sht3x)->outcome ==
        ScanOutcome::Found);
  CHECK(report.found_at(0x44)->variant ==
        std::to_underlying(codecs::Sht3xVariant::Sht35));
  CHECK(report.found_at(0x44)->declared);
  // The SGP4x takes the member from the board.
  CHECK(report.found_at(0x59)->variant ==
        std::to_underlying(codecs::Sgp4xVariant::Sgp41));
  CHECK(report.found_at(0x59)->declared);
  // The board said SCD40, the part says SCD41. The device wins.
  CHECK(result_at(report, 0x62, ScanProbe::Scd4x)->outcome ==
        ScanOutcome::Conflict);
  CHECK(report.found_at(0x62)->variant ==
        std::to_underlying(codecs::Scd4xVariant::Scd41));
  CHECK(!max17048.violated && !ltr553->violated);

  // A declared part that is not there.
  Bus empty;
  const auto missing = run(*plan, empty, true);
  CHECK(missing.found_count == 0);
  for (const auto &step : missing.step_list())
    CHECK(step.outcome == ScanOutcome::NoAnswer);
}

// The device names another member of the declared family. The device wins.
void declared_variant_conflict() {
  auto sen63c = sen6x("0x00085700", "X");
  Bus bus;
  bus.place(0x6B, *sen63c);
  constexpr std::array<ScanDeclared, 1> kSen66{
      {{.address = 0x6B, .family = ScanFamily::Sen6x, .variant = 4}}};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kSen66});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);
  CHECK(result_at(report, 0x6B, ScanProbe::Sen6x)->outcome ==
        ScanOutcome::Conflict);
  CHECK(report.found_at(0x6B)->variant ==
        std::to_underlying(codecs::Sen6xVariant::Sen63c));
  CHECK(!report.found_at(0x6B)->declared);
}

// The device names another family than the board declared. A BMP390 at
// 0x76 reads 0x60 at 0x00 and 0x00 at 0xD0, and the board said BME280.
void declared_family_conflict() {
  auto bmp390 = registers({{0x00, 0x60}, {0xD0, 0x00}});
  Bus bus;
  bus.place(0x76, *bmp390);
  constexpr std::array<ScanDeclared, 1> kBme280{
      {{.address = 0x76, .family = ScanFamily::Bme280, .variant = 0}}};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kBme280});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);
  CHECK(result_at(report, 0x76, ScanProbe::Bosch)->outcome ==
        ScanOutcome::Conflict);
  const auto part = report.found_at(0x76);
  CHECK(part && part->family == ScanFamily::Bmp3xx);
  CHECK(part->variant == std::to_underlying(codecs::Bmp3xxVariant::Bmp390));
  CHECK(!part->declared);
  CHECK(!bmp390->violated);
}

// Sensors left measuring by an earlier boot. The prepares are opt-in.
void warm_boot() {
  auto scd41 = scd4x(0x1000);
  scd41->measuring = true;
  auto sen63c = sen6x("0x00085700", "W");
  sen63c->measuring = true;
  Bus bus;
  bus.place(0x62, *scd41);
  bus.place(0x6B, *sen63c);

  const auto cold = codecs::plan_scan(
      ScanBoard{.absent = {ScanHazard::Mcp4725Dac, ScanHazard::Imu,
                           ScanHazard::ByteRegisterPart}});
  CHECK(cold.has_value());
  const auto refused = run(*cold, bus);
  CHECK(result_at(refused, 0x62, ScanProbe::Scd4x)->outcome ==
        ScanOutcome::NoAnswer);
  CHECK(result_at(refused, 0x6B, ScanProbe::Sen6x)->outcome ==
        ScanOutcome::NoAnswer);

  scd41->commands.clear();
  sen63c->commands.clear();
  sen63c->write_times.clear();
  bus.clock = 12345;
  const auto report = run(*kWarm, bus, true);
  CHECK(report.found_at(0x62).has_value());
  CHECK(report.found_at(0x6B).has_value());
  // wake_up was turned off, so only the stop is sent before identify().
  CHECK(scd41->commands.size() >= 2 && scd41->commands[0] == 0x3F86 &&
        scd41->commands[1] == 0x3682);
  CHECK(sen63c->commands.size() >= 2 && sen63c->commands[0] == 0x0104 &&
        sen63c->commands[1] == 0xD002);
  // The stop time is the clock right before the stop, after the SCD4x
  // prepare and identify() waited, not the time the scan began.
  CHECK(!sen63c->write_times.empty());
  CHECK(report.sen6x_stopped_ms == sen63c->write_times[0]);
  CHECK(*report.sen6x_stopped_ms > 12345u + 500u);
  CHECK(std::find(bus.delays.begin(), bus.delays.end(), 1400u) !=
        bus.delays.end());
}

// The SCD4x serial is read but its variant command NACKs. The family is
// known and the member is not.
void scd4x_variant_unavailable() {
  auto scd = std::make_unique<SensirionModel>(2);
  scd->answer(0x3682, {0x0001, 0x0002, 0x0003});
  Bus bus;
  bus.place(0x62, *scd);
  const auto plan = codecs::plan_scan(ScanBoard{
      .absent = {ScanHazard::Mcp4725Dac, ScanHazard::ByteRegisterPart}});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);
  const auto step = result_at(report, 0x62, ScanProbe::Scd4x);
  CHECK(step && step->outcome == ScanOutcome::Found);
  CHECK(step->detail ==
        std::to_underlying(codecs::Scd4xError::VariantUnavailable));
  CHECK(report.found_at(0x62)->variant == 0);
}

// A sleeping SPS30 NACKs everything, which reads as an empty address.
void asleep_sps30() {
  AsleepModel sleeping;
  Bus bus;
  bus.place(0x69, sleeping);
  const auto report = run(*kExample, bus, true);
  CHECK(result_at(report, 0x69, ScanProbe::Sensirion0x69)->outcome ==
        ScanOutcome::NoAnswer);
  CHECK(std::count(bus.touched.begin(), bus.touched.end(), 0x69) == 1);
}

// Something answers 0x44 with replies that fit no family.
void unrecognized_answer() {
  auto noise = std::make_unique<SensirionModel>(2);
  noise->replies[0x3682] = Bytes{1, 2, 3, 4, 5, 6};
  Bus bus;
  bus.place(0x44, *noise);
  const auto report = run(*kExample, bus);
  CHECK(result_at(report, 0x44, ScanProbe::ShtPair)->outcome ==
        ScanOutcome::Unrecognized);
}

void io_unset() {
  codecs::I2cScanIo io{};
  CHECK(fails_with(codecs::run_scan(*kDefault, io),
                   codecs::ScanRunError::IoUnset));
  Bus bus;
  io = bus.io();
  io.write_read = nullptr;
  CHECK(!codecs::run_scan(*kDefault, io).has_value());
  CHECK(bus.touched.empty());

  // A plan that stops a SEN6x needs the clock, since 0 is a valid time.
  io = bus.io(true);
  io.millis = nullptr;
  CHECK(fails_with(codecs::run_scan(*kWarm, io),
                   codecs::ScanRunError::ClockUnset));
  CHECK(bus.touched.empty());
  // Without that prepare the clock is not needed.
  CHECK(codecs::run_scan(*kDefault, io).has_value());
}

// A part that answered and then failed a later transaction is
// Unrecognized, with the helper's error kept. NoAnswer stays for a step
// where nothing succeeded.
void later_failure() {
  // An ENS160 that gives 0x60 and then fails the read of 0x01.
  auto ens160 = registers({{0x00, 0x60}, {0x01, 0x01}});
  ens160->reads_left = 1;
  // A SEN6x whose product type names no member and that NACKs the
  // product name command.
  auto sen6x_part = sen6x("0x99999999", "X");
  Bus bus;
  bus.place(0x52, *ens160);
  bus.place(0x6B, *sen6x_part);
  const auto report = run(*kOpen, bus);
  const auto gas = result_at(report, 0x52, ScanProbe::Ens160);
  CHECK(gas && gas->outcome == ScanOutcome::Unrecognized);
  CHECK(gas->detail == std::to_underlying(codecs::Ens160Error::ReadFailed));
  const auto pm = result_at(report, 0x6B, ScanProbe::Sen6x);
  CHECK(pm && pm->outcome == ScanOutcome::Unrecognized);
  CHECK(pm->detail == std::to_underlying(codecs::Sen6xError::WriteNack));
  // An empty address is still NoAnswer.
  CHECK(result_at(report, 0x53, ScanProbe::Ens160)->outcome ==
        ScanOutcome::NoAnswer);
  CHECK(!report.found_at(0x52) && !report.found_at(0x6B));

  // Only a write succeeded. A SEN6x that ACKs the product type command,
  // has nothing to read, and NACKs the product name command. Its helper
  // ends on WriteNack, and the ACKed write makes the step Unrecognized.
  SensirionModel write_only(2);
  write_only.silent = {0xD002};
  Bus write_bus;
  write_bus.place(0x6B, write_only);
  const auto written = run(*kOpen, write_bus);
  const auto acked = result_at(written, 0x6B, ScanProbe::Sen6x);
  CHECK(acked && acked->outcome == ScanOutcome::Unrecognized);
  CHECK(acked->detail == std::to_underlying(codecs::Sen6xError::WriteNack));
  CHECK(std::find(write_only.commands.begin(), write_only.commands.end(),
                  0xD014) != write_only.commands.end());
  CHECK(!written.found_at(0x6B));
}

// A declared Bosch family runs its own identify() when the shared sequence
// fails on a read, so a BME280 with a good 0xD0 is found while 0x00 fails.
void declared_bosch_read_failed() {
  auto bme280 = registers({{0xD0, 0x60}});
  bme280->fails = 0x00;
  Bus bus;
  bus.place(0x76, *bme280);
  const auto undeclared = run(*kOpen, bus);
  CHECK(result_at(undeclared, 0x76, ScanProbe::Bosch)->outcome ==
        ScanOutcome::Unrecognized);
  CHECK(!undeclared.found_at(0x76));

  constexpr std::array<ScanDeclared, 1> kBme280{
      {{.address = 0x76, .family = ScanFamily::Bme280, .variant = 0}}};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kBme280});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);
  const auto step = result_at(report, 0x76, ScanProbe::Bosch);
  CHECK(step && step->outcome == ScanOutcome::Found);
  CHECK(step->detail ==
        std::to_underlying(codecs::BoschIdentifyError::ReadFailed));
  const auto part = report.found_at(0x76);
  CHECK(part && part->family == ScanFamily::Bme280);
  CHECK(part->variant == std::to_underlying(codecs::Bme280Variant::Bme280));
  CHECK(part->id == 0x60);
  // The device's own 0xD0 named the family, so it is not the board's.
  CHECK(!part->declared);
  CHECK(!bme280->violated);

  // A chip id of another family is no evidence for the declared one. A
  // declared BME68x at 0x76 reads 0x60 from 0xD0 and names nothing.
  constexpr std::array<ScanDeclared, 1> kBme68x{
      {{.address = 0x76, .family = ScanFamily::Bme68x, .variant = 0}}};
  const auto other = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kBme68x});
  CHECK(other.has_value());
  const auto mismatch = run(*other, bus);
  CHECK(result_at(mismatch, 0x76, ScanProbe::Bosch)->outcome ==
        ScanOutcome::Unrecognized);
  CHECK(!mismatch.found_at(0x76));
  // A failed chip id read is no evidence either.
  bme280->fails = 0xD0;
  const auto silent = run(*other, bus);
  CHECK(!silent.found_at(0x76));

  // A declared BME68x with 0xD0 0x61, a failing 0x00 and variant_id 0x05.
  // The step keeps UnknownVariant, not ReadFailed.
  auto unknown = registers({{0xD0, 0x61}, {0xF0, 0x05}});
  unknown->fails = 0x00;
  Bus unknown_bus;
  unknown_bus.place(0x76, *unknown);
  const auto kept = run(*other, unknown_bus);
  const auto kept_part = kept.found_at(0x76);
  CHECK(kept_part && kept_part->family == ScanFamily::Bme68x);
  CHECK(kept_part->variant == 0);
  CHECK(result_at(kept, 0x76, ScanProbe::Bosch)->detail ==
        std::to_underlying(codecs::BoschIdentifyError::UnknownVariant));
}

// A member the part reports as unknown stays variant 0 with its error,
// also when the board declared a member. Never guessed.
void declared_unknown_member() {
  // 0xD0 is 0x61 and variant_id 0x05 names no BME68x member.
  auto bme68x = registers({{0xD0, 0x61}, {0x00, 0x00}, {0xF0, 0x05}});
  // CHIP_ID 0x50 is a BMP581 and REV_ID 0x33 is not 0x32.
  auto bmp581 = registers({{0x01, 0x50}, {0x02, 0x33}});
  Bus bus;
  bus.place(0x76, *bme68x);
  bus.place(0x47, *bmp581);
  constexpr std::array<ScanDeclared, 2> kMembers{{
      {.address = 0x47,
       .family = ScanFamily::Bmp5xx,
       .variant = std::to_underlying(codecs::Bmp5xxVariant::Bmp581)},
      {.address = 0x76,
       .family = ScanFamily::Bme68x,
       .variant = std::to_underlying(codecs::Bme68xVariant::Bme680)},
  }};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kMembers});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);

  const auto gas = report.found_at(0x76);
  CHECK(gas && gas->family == ScanFamily::Bme68x);
  CHECK(gas->variant == 0);
  CHECK(!gas->declared);
  const auto gas_step = result_at(report, 0x76, ScanProbe::Bosch);
  CHECK(gas_step->outcome == ScanOutcome::Found);
  CHECK(gas_step->detail ==
        std::to_underlying(codecs::BoschIdentifyError::UnknownVariant));

  const auto pressure = report.found_at(0x47);
  CHECK(pressure && pressure->family == ScanFamily::Bmp5xx);
  CHECK(pressure->variant == 0);
  CHECK(pressure->revision == 0x33);
  CHECK(!pressure->declared);
  CHECK(result_at(report, 0x47, ScanProbe::Bosch)->detail ==
        std::to_underlying(codecs::BoschIdentifyError::UnknownRevision));
  CHECK(!bme68x->violated && !bmp581->violated);
}

// Ambiguous id registers and a declared BME68x whose own identify() reads
// 0x61 and an unknown variant_id. The family is the board's, the member is
// unknown, and the step keeps UnknownVariant.
void declared_bme68x_unknown_variant() {
  auto part = registers({{0xD0, 0x61}, {0x00, 0x60}, {0xF0, 0x05}});
  Bus bus;
  bus.place(0x77, *part);
  for (const std::uint8_t variant :
       {std::uint8_t{0},
        std::to_underlying(codecs::Bme68xVariant::Bme680)}) {
    const std::array<ScanDeclared, 1> declared{
        {{.address = 0x77, .family = ScanFamily::Bme68x, .variant = variant}}};
    const auto plan = codecs::plan_scan(ScanBoard{
        .reserved = {}, .absent = {}, .excluded = {}, .declared = declared});
    CHECK(plan.has_value());
    const auto report = run(*plan, bus);
    const auto found_part = report.found_at(0x77);
    CHECK(found_part && found_part->family == ScanFamily::Bme68x);
    CHECK(found_part->variant == 0);
    CHECK(found_part->id == 0x61);
    CHECK(found_part->declared);
    const auto step = result_at(report, 0x77, ScanProbe::Bosch);
    CHECK(step->outcome == ScanOutcome::Found);
    CHECK(step->detail ==
          std::to_underlying(codecs::BoschIdentifyError::UnknownVariant));
  }
  CHECK(!part->violated);
}

// B6. A SEN6x whose product type read cleanly and names no member keeps
// variant 0 under a declared SEN63C. With both product type reads failed,
// the name gives the family only and the declared member fills it in.
void declared_sen6x_unknown_member() {
  constexpr std::array<ScanDeclared, 1> kSen63c{
      {{.address = 0x6B,
        .family = ScanFamily::Sen6x,
        .variant = std::to_underlying(codecs::Sen6xVariant::Sen63c)}}};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kSen63c});
  CHECK(plan.has_value());

  auto unknown = sen6x("SEN99", "SEN990000000001");
  unknown->answer(0xD014, text("SEN6x"));
  Bus bus;
  bus.place(0x6B, *unknown);
  const auto report = run(*plan, bus);
  const auto part = report.found_at(0x6B);
  CHECK(part && part->family == ScanFamily::Sen6x);
  CHECK(part->variant == 0);
  CHECK(!part->declared);
  CHECK(result_at(report, 0x6B, ScanProbe::Sen6x)->detail ==
        std::to_underlying(codecs::Sen6xError::UnknownVariant));

  auto family_only = sen6x("unused", "SEN630000000001");
  family_only->replies.erase(0xD002);
  family_only->answer(0xD014, text("SEN63C"));
  Bus family_bus;
  family_bus.place(0x6B, *family_only);
  const auto filled = run(*plan, family_bus);
  const auto filled_part = filled.found_at(0x6B);
  CHECK(filled_part && filled_part->variant ==
                           std::to_underlying(codecs::Sen6xVariant::Sen63c));
  CHECK(filled_part->declared);
}

// A SEN5x product name of the "SEN5x" form that names no member keeps
// variant 0 under a declared SEN55. Both 0x69 paths flag it, the solo
// SEN5x probe and identify_sensirion_0x69(), since both go through
// from_0x69().
void declared_sen5x_unknown_member() {
  auto sen56 = std::make_unique<SensirionModel>(2);
  sen56->answer(0xD014, text("SEN56"));
  sen56->answer(0xD033, text("5E56000000000042"));
  sen56->answer(0xD100, {0x0200});
  Bus combined_bus;
  combined_bus.place(0x69, *sen56);
  const auto io = combined_bus.io();
  const auto combined = codecs::identify_sensirion_0x69(
      codecs::scan_detail::command_io<codecs::Sen5xIo>(io));
  CHECK(combined && combined->family == codecs::Sensirion0x69Family::Sen5x);
  CHECK(!combined->sen5x);
  const auto mapped = codecs::scan_detail::from_0x69(io, 0x69, *combined);
  CHECK(mapped.member_unknown);
  CHECK(mapped.part && mapped.part->variant == 0);
  const auto open_report = run(*kOpen, combined_bus);
  const auto open_part = open_report.found_at(0x69);
  CHECK(open_part && open_part->family == ScanFamily::Sen5x);
  CHECK(open_part->variant == 0);

  auto part = std::make_unique<SensirionModel>(2);
  part->answer(0xD014, text("SEN59"));
  part->answer(0xD033, text("5E59000000000042"));
  part->answer(0xD100, {0x0200});
  Bus bus;
  bus.place(0x69, *part);
  constexpr std::array<ScanDeclared, 1> kSen55{
      {{.address = 0x69,
        .family = ScanFamily::Sen5x,
        .variant = std::to_underlying(codecs::Sen5xVariant::Sen55)}}};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kSen55});
  CHECK(plan.has_value());
  const auto report = run(*plan, bus);
  const auto found_part = report.found_at(0x69);
  CHECK(found_part && found_part->family == ScanFamily::Sen5x);
  CHECK(found_part->variant == 0);
  CHECK(!found_part->declared);
  CHECK(result_at(report, 0x69, ScanProbe::Sen5x)->outcome ==
        ScanOutcome::Found);
}

// A Si70xx names itself in SNB_3. A declared Si7021 does not replace an
// Sht2xCompatible answer whose SNB_3 is another byte, here 0x06. It does
// fill in one whose SNB_3 is 0x15 and whose firmware read failed. A
// declared SHT21 fills in any Sht2xCompatible answer, since those parts
// do not name themselves.
void declared_sht2x_member() {
  const auto scan = [](codecs::Sht2xVariant declared, SensirionModel &model) {
    const std::array<ScanDeclared, 1> entry{
        {{.address = 0x40,
          .family = ScanFamily::Sht2x,
          .variant = std::to_underlying(declared)}}};
    const auto plan = codecs::plan_scan(ScanBoard{
        .reserved = {}, .absent = {}, .excluded = {}, .declared = entry});
    CHECK(plan.has_value());
    Bus bus;
    bus.place(0x40, model);
    const auto report = run(*plan, bus);
    const auto part = report.found_at(0x40);
    CHECK(part && part->family == ScanFamily::Sht2x);
    return *part;
  };
  using codecs::Sht2xVariant;
  const auto si7006 = sht2x_part(0x06, std::nullopt);
  const auto other = scan(Sht2xVariant::Si7021, *si7006);
  CHECK(other.variant == std::to_underlying(Sht2xVariant::Sht2xCompatible));
  CHECK(!other.declared);

  const auto no_firmware = sht2x_part(codecs::Sht2x::kIdSi7021, std::nullopt);
  const auto own = scan(Sht2xVariant::Si7021, *no_firmware);
  CHECK(own.variant == std::to_underlying(Sht2xVariant::Si7021));
  CHECK(own.declared);

  const auto sht21 = scan(Sht2xVariant::Sht21, *si7006);
  CHECK(sht21.variant == std::to_underlying(Sht2xVariant::Sht21));
  CHECK(sht21.declared);
}

// An SPS30 preference changes the order only. A SEN55 at 0x69 fails the
// SPS30 probe and gets the SEN5x command. A declared SPS30 never sends it.
void sps30_first_is_order_only() {
  auto preferred_bus_part = sen55();
  Bus bus;
  bus.place(0x69, *preferred_bus_part);
  const auto report = run(*kExample, bus);
  CHECK(!preferred_bus_part->commands.empty() &&
        preferred_bus_part->commands[0] == 0xD002);
  CHECK(std::find(preferred_bus_part->commands.begin(),
                  preferred_bus_part->commands.end(),
                  0xD014) != preferred_bus_part->commands.end());
  const auto sen = report.found_at(0x69);
  CHECK(sen && sen->family == ScanFamily::Sen5x);

  auto declared_bus_part = sen55();
  Bus declared_bus;
  declared_bus.place(0x69, *declared_bus_part);
  constexpr std::array<ScanDeclared, 1> kSps30{
      {{.address = 0x69, .family = ScanFamily::Sps30, .variant = 0}}};
  const auto plan = codecs::plan_scan(ScanBoard{
      .reserved = {}, .absent = {}, .excluded = {}, .declared = kSps30});
  CHECK(plan.has_value());
  const auto declared = run(*plan, declared_bus);
  CHECK(std::find(declared_bus_part->commands.begin(),
                  declared_bus_part->commands.end(),
                  0xD014) == declared_bus_part->commands.end());
  CHECK(!declared.found_at(0x69));
}

void names() {
  CHECK(codecs::scan_skip_reason_name(ScanSkipReason::Declared) == "declared");
  CHECK(codecs::scan_outcome_name(ScanOutcome::Ambiguous) == "ambiguous");
  CHECK(std::string_view(codecs::scan_plan_error_name(
            ScanPlanError::VariantRequired)) == "variant-required");
  CHECK(std::string_view(codecs::scan_run_error_name(
            codecs::ScanRunError::IoUnset)) == "io-unset");
  CHECK(codecs::scan_bus_action_name(codecs::ScanBusAction::ModeWrite) ==
        "mode-write");
  CHECK(codecs::scan_probe_name(ScanProbe::Sensirion0x69) == "sensirion-0x69");
  CHECK(codecs::scan_probe_name(ScanProbe::Ltr553) == "ltr553");
  CHECK(std::string_view(codecs::scan_run_error_name(
            codecs::ScanRunError::ClockUnset)) == "clock-unset");
  CHECK(codecs::scan_hazard_name(ScanHazard::UncheckedNeighbour) ==
        "unchecked-neighbour");
  for (std::uint8_t value = 1; value <= codecs::kScanHazardCount; ++value)
    CHECK(codecs::scan_hazard_name(static_cast<ScanHazard>(value)) !=
          "unknown");
  CHECK(codecs::scan_hazard_name(
            static_cast<ScanHazard>(codecs::kScanHazardCount + 1)) ==
        "unknown");
}

} // namespace

int main() {
  default_rules_touch_no_hazard();
  each_hazard_is_real();
  byte_register_part_hazard();
  adxl345_is_safe_for_ens160();
  worked_example();
  full_bus();
  found_part_resolves_later_steps();
  ambiguous_bosch();
  declared_parts();
  declared_variant_conflict();
  declared_family_conflict();
  bosch_unknown_member();
  ltr553_wrong_maker();
  later_failure();
  declared_bosch_read_failed();
  declared_unknown_member();
  declared_bme68x_unknown_variant();
  sps30_first_is_order_only();
  declared_sen6x_unknown_member();
  declared_sen5x_unknown_member();
  declared_sht2x_member();
  warm_boot();
  scd4x_variant_unavailable();
  asleep_sps30();
  unrecognized_answer();
  io_unset();
  names();
  return 0;
}
