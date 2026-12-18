// MAX17048 driver on a fake bus. Ported from the firmware max17048-test,
// with the span callbacks and the std::expected results of this library.

#include "embedded_sensor_codecs/max17048.h"

#include "check.h"

#include <array>
#include <span>
#include <cstdint>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;

struct FakeBus {
  std::array<std::uint16_t, 32> registers{};
  std::vector<std::uint8_t> reads;
  std::vector<std::pair<std::uint8_t, std::uint16_t>> writes;
  int fail_reg = -1;
  std::uint32_t fail_mask = 0; // one bit per register
  bool fail_write = false;
  bool ignore_write = false; // the device ACKs but keeps the old value
  int fail_read_after_write = -1;

  codecs::Max17048Io callbacks() { return {this, read}; }
  codecs::Max17048Io read_write() { return {this, read, write}; }
  static bool read(void *context, std::uint8_t address, std::uint8_t reg,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == codecs::Max17048::kAddress);
    CHECK(data.size() == 2 && reg < bus.registers.size());
    bus.reads.push_back(reg);
    if (reg == bus.fail_reg || (bus.fail_mask & (1u << reg)) != 0)
      return false;
    if (!bus.writes.empty() && reg == bus.fail_read_after_write)
      return false;
    data[0] = static_cast<std::uint8_t>(bus.registers[reg] >> 8);
    data[1] = static_cast<std::uint8_t>(bus.registers[reg] & 0xff);
    return true;
  }
  static bool write(void *context, std::uint8_t address, std::uint8_t reg,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == codecs::Max17048::kAddress);
    CHECK(data.size() == 2 && reg < bus.registers.size());
    const auto value = static_cast<std::uint16_t>((data[0] << 8) | data[1]);
    bus.writes.emplace_back(reg, value);
    if (bus.fail_write)
      return false;
    if (!bus.ignore_write)
      bus.registers[reg] = value;
    return true;
  }
};

// Decoding is usable at compile time.
static_assert(codecs::Max17048::decode(0xd200, 0x6400).millivolts == 4200);
static_assert(codecs::Max17048::decode(0xd200, 0x6400).percent == 100);
static_assert(codecs::Max17048::decode(0xd200, 0x6400).valid());
static_assert(!codecs::Max17048::decode(0, 0x5000).valid());
static_assert(!codecs::Max17048::decode(0, 0x5000).vcell_valid());
static_assert(codecs::Max17048::decode(0, 0x5000).soc_valid());
static_assert(codecs::Max17048::decode(0xd200, 0xffff).vcell_valid());
static_assert(!codecs::Max17048::decode(0xd200, 0xffff).soc_valid());

void decode_bounds() {
  using codecs::Max17048;
  const auto nominal = Max17048::decode(0xc800, 0x4b80);
  CHECK(nominal.valid() && nominal.millivolts == 4000 &&
         nominal.percent == 75 && nominal.raw_vcell == 0xc800 &&
         nominal.raw_soc == 0x4b80);
  // 2500 and 4500 mV are both accepted, just outside is not.
  CHECK(Max17048::decode(32000, 0).valid());
  CHECK(!Max17048::decode(31999, 0).valid());
  CHECK(Max17048::decode(57600, 0).valid());
  CHECK(!Max17048::decode(57613, 0).valid());
  // Above 100% is capped, above 120% raw SOC is implausible.
  const auto over_full = Max17048::decode(0xd5c0, 0x6bc9);
  CHECK(over_full.valid() && over_full.percent == 100 &&
         over_full.millivolts == 4275);
  CHECK(Max17048::decode(0xd200, 120 * 256).valid());
  CHECK(!Max17048::decode(0xd200, 120 * 256 + 1).valid());
  CHECK(!Max17048::decode(0xd200, 0xffff).valid());
  CHECK(Max17048::decode(0xd200, 0x00ff).percent == 0); // truncated
  const auto both = Max17048::decode(0xd200, 0x6400);
  CHECK(both.vcell_ok && both.soc_ok && both.vcell_plausible &&
         both.soc_plausible);
  // Plausibility is per field. A bad SOC keeps a good VCELL and the reverse.
  const auto bad_soc = Max17048::decode(0xa500, 0xffff); // 3300 mV
  CHECK(bad_soc.vcell_valid() && bad_soc.millivolts == 3300 &&
         !bad_soc.soc_valid() && bad_soc.soc_ok && !bad_soc.soc_plausible &&
         !bad_soc.valid());
  const auto bad_vcell = Max17048::decode(57613, 0x4b80);
  CHECK(!bad_vcell.vcell_valid() && bad_vcell.vcell_ok &&
         bad_vcell.soc_valid() && bad_vcell.percent == 75 &&
         !bad_vcell.valid());
}

void bus_reads() {
  FakeBus bus;
  bus.registers[codecs::Max17048::kRegVcell] = 0xd200;
  bus.registers[codecs::Max17048::kRegSoc] = 0x3280;
  bus.registers[codecs::Max17048::kRegVersion] = 0x0012;
  const codecs::Max17048 gauge{bus.callbacks()};
  const auto reading = gauge.read();
  CHECK(reading.valid() && reading.millivolts == 4200 &&
         reading.percent == 50);
  CHECK((bus.reads == std::vector<std::uint8_t>{0x02, 0x04}));
  const auto version = gauge.read_version();
  CHECK(version && *version == 0x0012);

  // Each basic register fails on its own. SOC is still read after a failed
  // VCELL, and a failed SOC keeps the decoded VCELL.
  bus.reads.clear();
  bus.fail_reg = codecs::Max17048::kRegVcell;
  const auto no_vcell = gauge.read();
  CHECK(!no_vcell.vcell_ok && !no_vcell.vcell_valid() && !no_vcell.valid());
  CHECK(no_vcell.raw_vcell == 0 && no_vcell.millivolts == 0);
  CHECK(no_vcell.soc_valid() && no_vcell.raw_soc == 0x3280 &&
         no_vcell.percent == 50);
  CHECK((bus.reads == std::vector<std::uint8_t>{0x02, 0x04}));
  bus.fail_reg = codecs::Max17048::kRegSoc;
  const auto no_soc = gauge.read();
  CHECK(no_soc.vcell_valid() && no_soc.raw_vcell == 0xd200 &&
         no_soc.millivolts == 4200);
  CHECK(!no_soc.soc_ok && !no_soc.soc_valid() && !no_soc.valid() &&
         no_soc.raw_soc == 0 && no_soc.percent == 0);
  bus.fail_reg = -1;
  bus.fail_mask = (1u << codecs::Max17048::kRegVcell) |
                  (1u << codecs::Max17048::kRegSoc);
  const auto neither = gauge.read();
  CHECK(!neither.vcell_ok && !neither.soc_ok && !neither.valid());
  bus.fail_mask = 0;
  // SOC 0xFFFF reads fine but is implausible. VCELL stays valid.
  bus.registers[codecs::Max17048::kRegSoc] = 0xffff;
  const auto wild_soc = gauge.read();
  CHECK(wild_soc.vcell_valid() && wild_soc.millivolts == 4200 &&
         wild_soc.soc_ok && !wild_soc.soc_valid() &&
         wild_soc.raw_soc == 0xffff);
  bus.registers[codecs::Max17048::kRegSoc] = 0x3280;
  // A VCELL word outside the range keeps a good SOC.
  bus.registers[codecs::Max17048::kRegVcell] = 0xffff;
  const auto wild_vcell = gauge.read();
  CHECK(wild_vcell.vcell_ok && !wild_vcell.vcell_valid() &&
         wild_vcell.soc_valid() && wild_vcell.percent == 50);
  bus.registers[codecs::Max17048::kRegVcell] = 0xd200;
  bus.fail_reg = codecs::Max17048::kRegVersion;
  const auto no_version = gauge.read_version();
  CHECK(!no_version &&
        no_version.error() == codecs::Max17048Error::ReadFailed);

  // Unset IO never dereferences a null callback.
  const codecs::Max17048 unwired{codecs::Max17048Io{}};
  const auto none = unwired.read();
  CHECK(!none.vcell_ok && !none.soc_ok && !none.valid());
  const auto unwired_version = unwired.read_version();
  CHECK(!unwired_version &&
        unwired_version.error() == codecs::Max17048Error::ReadFailed);
}
void extended_reads() {
  using codecs::Max17048;
  using Ext = codecs::Max17048Extended;
  FakeBus bus;
  bus.registers[Max17048::kRegMode] = 0x1000;
  bus.registers[Max17048::kRegVersion] = 0x0012;
  bus.registers[Max17048::kRegHibrt] = 0x8030;
  bus.registers[Max17048::kRegConfig] = 0x971c;
  bus.registers[Max17048::kRegValrt] = 0x00ff;
  bus.registers[Max17048::kRegCrate] = 0x0005;
  bus.registers[Max17048::kRegStatus] = 0x0102;
  bus.registers[Max17048::kRegVcell] = 0xd200;
  bus.registers[Max17048::kRegSoc] = 0x3280;
  const Max17048 gauge{bus.callbacks()};
  auto ext = gauge.read_extended();
  CHECK((bus.reads ==
          std::vector<std::uint8_t>{0x06, 0x08, 0x0a, 0x0c, 0x14, 0x16, 0x1a}));
  CHECK(ext.mode.ok && ext.hibernating() && ext.version.raw == 0x0012 &&
         ext.hibrt.raw == 0x8030 && ext.config.raw == 0x971c &&
         ext.valrt.raw == 0x00ff && ext.status.raw == 0x0102);
  CHECK(ext.crate_milli_percent_per_hour() == 1040);
  CHECK(ext.status_bit(Ext::kStatusRi) && !ext.status_bit(Ext::kStatusVh));
  CHECK(ext.status_flags() == 0x01);

  // CRATE is signed, 0.208 %/h per LSB.
  bus.registers[Max17048::kRegCrate] = 0xfffb;
  CHECK(gauge.read_extended().crate_milli_percent_per_hour() == -1040);
  bus.registers[Max17048::kRegCrate] = 0x8000;
  CHECK(gauge.read_extended().crate_milli_percent_per_hour() == -6815744);
  bus.registers[Max17048::kRegCrate] = 0x7fff;
  CHECK(gauge.read_extended().crate_milli_percent_per_hour() == 6815536);
  bus.registers[Max17048::kRegCrate] = 0;
  CHECK(gauge.read_extended().crate_milli_percent_per_hour() == 0);

  // Every STATUS bit decodes on its own.
  const std::uint16_t bits[] = {Ext::kStatusRi,  Ext::kStatusVh, Ext::kStatusVl,
                                Ext::kStatusVr,  Ext::kStatusHd, Ext::kStatusSc,
                                Ext::kStatusEnVr};
  for (const auto bit : bits) {
    bus.registers[Max17048::kRegStatus] = bit;
    const auto one = gauge.read_extended();
    for (const auto other : bits)
      CHECK(one.status_bit(other) == (other == bit));
    CHECK(one.status_flags() == (bit >> 8));
  }
  bus.registers[Max17048::kRegMode] = 0x0000;
  CHECK(!gauge.read_extended().hibernating());

  // Raw SOC stays uncapped.
  CHECK(Max17048::raw_soc_percent(0x6bc9) > 107.7 &&
         Max17048::raw_soc_percent(0x6bc9) < 107.8);
  CHECK(Max17048::raw_soc_percent(0x0080) == 0.5);

  // Each register fails on its own and the rest are still read.
  const std::uint8_t regs[] = {0x06, 0x08, 0x0a, 0x0c, 0x14, 0x16, 0x1a};
  bus.registers[Max17048::kRegMode] = 0x1000;
  bus.registers[Max17048::kRegStatus] = 0x0100;
  for (const auto reg : regs) {
    bus.reads.clear();
    bus.fail_mask = 1u << reg;
    const auto partial = gauge.read_extended();
    CHECK(bus.reads.size() == 7);
    const codecs::Max17048Word *words[] = {
        &partial.mode,  &partial.version, &partial.hibrt, &partial.config,
        &partial.valrt, &partial.crate,   &partial.status};
    for (std::size_t i = 0; i < 7; ++i)
      CHECK(words[i]->ok == (regs[i] != reg));
    if (reg == Max17048::kRegMode)
      CHECK(!partial.hibernating() && partial.mode.raw == 0);
    if (reg == Max17048::kRegStatus)
      CHECK(!partial.status_bit(Ext::kStatusRi));
    // A failed diagnostic register never nulls mV or percent.
    const auto basic = gauge.read();
    CHECK(basic.valid() && basic.millivolts == 4200 && basic.percent == 50);
  }
  bus.fail_mask = 0;

  // The basic read still touches only VCELL and SOC.
  bus.reads.clear();
  (void)gauge.read();
  CHECK((bus.reads == std::vector<std::uint8_t>{0x02, 0x04}));

  const codecs::Max17048 unwired{codecs::Max17048Io{}};
  const auto none = unwired.read_extended();
  CHECK(!none.mode.ok && !none.status.ok && !none.crate.ok);
}

void reset_indicator_clear() {
  using codecs::Max17048;
  using codecs::Max17048Error;
  using codecs::Max17048ResetIndicator;
  {
    // RI is cleared and every other bit survives.
    FakeBus bus;
    bus.registers[Max17048::kRegStatus] = 0x7f00 | 0x00a5;
    const Max17048 gauge{bus.read_write()};
    const auto cleared = gauge.clear_reset_indicator();
    CHECK(cleared && *cleared == Max17048ResetIndicator::Cleared);
    CHECK(bus.writes.size() == 1 && bus.writes[0].first == 0x1a &&
           bus.writes[0].second == 0x7ea5);
    CHECK(bus.registers[Max17048::kRegStatus] == 0x7ea5);
    CHECK((bus.reads == std::vector<std::uint8_t>{0x1a, 0x1a}));
    // A second call writes nothing.
    bus.reads.clear();
    const auto again = gauge.clear_reset_indicator();
    CHECK(again && *again == Max17048ResetIndicator::AlreadyClear);
    CHECK(bus.writes.size() == 1);
    CHECK((bus.reads == std::vector<std::uint8_t>{0x1a}));
  }
  {
    // No write callback means no bus traffic at all.
    FakeBus bus;
    bus.registers[Max17048::kRegStatus] = 0x0100;
    const Max17048 gauge{bus.callbacks()};
    const auto result = gauge.clear_reset_indicator();
    CHECK(!result && result.error() == Max17048Error::WriteUnset);
    CHECK(bus.reads.empty() && bus.writes.empty());
  }
  {
    FakeBus bus;
    bus.registers[Max17048::kRegStatus] = 0x0100;
    bus.fail_reg = Max17048::kRegStatus;
    const Max17048 gauge{bus.read_write()};
    const auto result = gauge.clear_reset_indicator();
    CHECK(!result && result.error() == Max17048Error::ReadFailed);
    CHECK(bus.writes.empty());
  }
  {
    FakeBus bus;
    bus.registers[Max17048::kRegStatus] = 0x0300;
    bus.fail_write = true;
    const Max17048 gauge{bus.read_write()};
    const auto result = gauge.clear_reset_indicator();
    CHECK(!result && result.error() == Max17048Error::WriteFailed);
    CHECK(bus.registers[Max17048::kRegStatus] == 0x0300);
  }
  {
    FakeBus bus;
    bus.registers[Max17048::kRegStatus] = 0x0100;
    bus.ignore_write = true;
    const Max17048 gauge{bus.read_write()};
    const auto result = gauge.clear_reset_indicator();
    CHECK(!result && result.error() == Max17048Error::VerifyFailed);
  }
  {
    FakeBus bus;
    bus.registers[Max17048::kRegStatus] = 0x0100;
    bus.fail_read_after_write = Max17048::kRegStatus;
    const Max17048 gauge{bus.read_write()};
    const auto result = gauge.clear_reset_indicator();
    CHECK(!result && result.error() == Max17048Error::VerifyFailed);
    CHECK(bus.writes.size() == 1);
  }
}

// The names match the firmware log words of the old result enum.
constexpr bool same(const char *a, const char *b) {
  while (*a != '\0' && *a == *b) {
    ++a;
    ++b;
  }
  return *a == *b;
}
static_assert(same(codecs::clear_result_name(
                       codecs::Max17048ResetIndicator::Cleared),
                   "cleared"));
static_assert(same(codecs::clear_result_name(
                       codecs::Max17048ResetIndicator::AlreadyClear),
                   "already-clear"));
static_assert(same(codecs::clear_result_name(std::unexpected(
                       codecs::Max17048Error::ReadFailed)),
                   "read-failed"));
static_assert(same(codecs::clear_result_name(std::unexpected(
                       codecs::Max17048Error::WriteFailed)),
                   "write-failed"));
static_assert(same(codecs::clear_result_name(std::unexpected(
                       codecs::Max17048Error::WriteUnset)),
                   "write-unset"));
static_assert(same(codecs::clear_result_name(std::unexpected(
                       codecs::Max17048Error::VerifyFailed)),
                   "verify-failed"));

// The calibration entry point carries the default model only.
static_assert(codecs::Max17048ModelCalibration{}.rcomp0 == 0x97);
static_assert(!codecs::Max17048ModelCalibration{}.loaded);
} // namespace

static_assert(codecs::Max17048::kAddresses.size() == 1 &&
              codecs::Max17048::kAddresses[0] == 0x36 &&
              codecs::Max17048::kAddress == 0x36);

int main() {
  decode_bounds();
  bus_reads();
  extended_reads();
  reset_indicator_clear();
  return 0;
}
