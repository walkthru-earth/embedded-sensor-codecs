// The SCD4x driver on a fake bus. Byte values come from the SCD4x
// datasheet version 1.7, sections 3.6 to 3.10, CRC bytes included.

#include "embedded_sensor_codecs/scd4x.h"

#include "check.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <expected>
#include <span>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Scd4x;
using codecs::Scd4xError;
using codecs::Scd4xIo;
using codecs::Scd4xValues;
using codecs::Scd4xVariant;
using Bytes = std::vector<std::uint8_t>;

// The enum numbers are part of the contract.
static_assert(static_cast<int>(Scd4xVariant::Scd40) == 1);
static_assert(static_cast<int>(Scd4xVariant::Scd41) == 2);
static_assert(static_cast<int>(Scd4xVariant::Scd43) == 3);
static_assert(codecs::scd4x_variant_name(Scd4xVariant::Scd43) == "scd43");
static_assert(codecs::scd4x_variant_name(static_cast<Scd4xVariant>(0)) ==
              "unknown");
static_assert(!codecs::scd4x_capabilities(Scd4xVariant::Scd40).single_shot);
static_assert(codecs::scd4x_capabilities(Scd4xVariant::Scd41).single_shot);
static_assert(codecs::scd4x_capabilities(Scd4xVariant::Scd43).single_shot);
static_assert(
    codecs::scd4x_capabilities(Scd4xVariant::Scd40).specified_max_ppm == 2000);
static_assert(Scd4x::kAddresses[0] == 0x62);
static_assert(Scd4x::kWakeUp.id == 0x36F6 && Scd4x::kWakeUp.execution_ms == 30);
static_assert(static_cast<int>(Scd4xError::NotSupported) == 9);

// Datasheet word examples with their CRC.
constexpr std::array<std::uint8_t, 3> kCo2Word{0x01, 0xF4, 0x33};
static_assert(*Scd4x::decode_word(kCo2Word) == 0x01F4);
constexpr std::array<std::uint8_t, 3> kBadWord{0x01, 0xF4, 0x34};
static_assert(Scd4x::decode_word(kBadWord).error() == Scd4xError::Crc);

// Write examples, sections 3.7.1, 3.7.3, 3.7.5, 3.8.1 and 3.8.2.
static_assert(Scd4x::encode_write(0x241D, 0x07E6) ==
              std::array<std::uint8_t, 5>{0x24, 0x1D, 0x07, 0xE6, 0x48});
static_assert(*Scd4x::encode_set_sensor_altitude_m(1950) ==
              std::array<std::uint8_t, 5>{0x24, 0x27, 0x07, 0x9E, 0x09});
static_assert(*Scd4x::encode_set_ambient_pressure_hpa(987) ==
              std::array<std::uint8_t, 5>{0xE0, 0x00, 0x03, 0xDB, 0x42});
static_assert(Scd4x::encode_perform_forced_recalibration(480) ==
              std::array<std::uint8_t, 5>{0x36, 0x2F, 0x01, 0xE0, 0xB4});
static_assert(Scd4x::encode_set_automatic_self_calibration(true) ==
              std::array<std::uint8_t, 5>{0x24, 0x16, 0x00, 0x01, 0xB0});
static_assert(Scd4x::encode_set_automatic_self_calibration(false) ==
              std::array<std::uint8_t, 5>{0x24, 0x16, 0x00, 0x00, 0x81});

// Documented ranges.
static_assert(Scd4x::encode_set_sensor_altitude_m(3000).has_value());
static_assert(Scd4x::encode_set_sensor_altitude_m(3001).error() ==
              Scd4xError::OutOfRange);
static_assert(Scd4x::encode_set_ambient_pressure_hpa(700).has_value());
static_assert(Scd4x::encode_set_ambient_pressure_hpa(1200).has_value());
static_assert(Scd4x::encode_set_ambient_pressure_hpa(699).error() ==
              Scd4xError::OutOfRange);
static_assert(Scd4x::encode_set_ambient_pressure_hpa(1201).error() ==
              Scd4xError::OutOfRange);

// Section 3.10.6 table 31, bits 15 to 12 only.
static_assert(*Scd4x::decode_variant(0x0440) == Scd4xVariant::Scd40);
static_assert(*Scd4x::decode_variant(0x1440) == Scd4xVariant::Scd41);
static_assert(*Scd4x::decode_variant(0x5441) == Scd4xVariant::Scd43);
static_assert(*Scd4x::decode_variant(0x1FFF) == Scd4xVariant::Scd41);
static_assert(Scd4x::decode_variant(0x2440).error() ==
              Scd4xError::UnknownVariant);
static_assert(Scd4x::decode_variant(0xF000).error() ==
              Scd4xError::UnknownVariant);

// Section 3.10.2.
static_assert(Scd4x::decode_serial({0xF896, 0x9F07, 0x3BBE}) ==
              273325796834238ull);

// Section 3.8.1. 0x7FCE is -50 ppm, 0xFFFF failed.
static_assert(*Scd4x::decode_frc_correction(0x7FCE) == -50);
static_assert(*Scd4x::decode_frc_correction(0x8000) == 0);
static_assert(Scd4x::decode_frc_correction(0xFFFF).error() ==
              Scd4xError::FrcFailed);

// Section 3.6.2. 500 ppm, 25 degC, 37 %RH. Decode runs at compile time.
constexpr Scd4xValues kDecoded =
    Scd4x::decode_measurement({0x01F4, 0x6667, 0x5EB9});
static_assert(*kDecoded.co2_ppm == 500);
static_assert(*kDecoded.temperature_c > 24.99f &&
              *kDecoded.temperature_c < 25.01f);
static_assert(*kDecoded.relative_humidity_percent > 36.99f &&
              *kDecoded.relative_humidity_percent < 37.01f);
static_assert(kDecoded.raw[1] == 0x6667);
// The ends of both scales.
static_assert(*Scd4x::decode_measurement({0, 0, 0}).temperature_c == -45.0f);
static_assert(*Scd4x::decode_measurement({0, 0xFFFF, 0xFFFF}).temperature_c ==
              130.0f);
static_assert(*Scd4x::decode_measurement({0, 0xFFFF, 0xFFFF})
                   .relative_humidity_percent == 100.0f);
// After measure_single_shot_rht_only CO2 is not a reading.
static_assert(!Scd4x::decode_rht_only({0, 0x6667, 0x5EB9}).co2_ppm.has_value());

struct FakeBus {
  std::vector<Bytes> writes;
  std::vector<std::uint32_t> delays;
  std::deque<Bytes> replies;
  bool nack_write = false;
  int nack_write_at = -1; // NACK only the write with this index
  bool nack_read = false;

  Scd4xIo io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Scd4x::kAddress);
    bus.writes.emplace_back(data.begin(), data.end());
    if (bus.nack_write_at >= 0 &&
        static_cast<int>(bus.writes.size()) - 1 == bus.nack_write_at)
      return false;
    return !bus.nack_write;
  }
  // A reply shorter than the read is a short read, the bus reports failure.
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Scd4x::kAddress);
    if (bus.nack_read || bus.replies.empty())
      return false;
    const Bytes bytes = bus.replies.front();
    bus.replies.pop_front();
    if (bytes.size() < data.size())
      return false;
    CHECK(bytes.size() == data.size());
    std::memcpy(data.data(), bytes.data(), bytes.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    static_cast<FakeBus *>(context)->delays.push_back(milliseconds);
  }
};

const Bytes kSerialReply{0xF8, 0x96, 0x31, 0x9F, 0x07, 0xC2, 0x3B, 0xBE, 0x89};

void identify_every_variant() {
  const std::array<std::pair<Bytes, Scd4xVariant>, 3> cases{{
      {{0x04, 0x40, 0x3F}, Scd4xVariant::Scd40},
      {{0x14, 0x40, 0x51}, Scd4xVariant::Scd41},
      {{0x54, 0x41, 0xE9}, Scd4xVariant::Scd43},
  }};
  for (const auto &[reply, variant] : cases) {
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.replies.push_back(kSerialReply);
    bus.replies.push_back(reply);
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->variant == variant);
    CHECK(identity->serial_number == 273325796834238ull);
    CHECK(identity->variant_word ==
          static_cast<std::uint16_t>((reply[0] << 8) | reply[1]));
    // Two commands, read only, each followed by its 1 ms execution time.
    CHECK((bus.writes == std::vector<Bytes>{{0x36, 0x82}, {0x20, 0x2F}}));
    CHECK((bus.delays == std::vector<std::uint32_t>{1, 1}));
  }
}

void identify_failures() {
  {
    // An unknown member is not guessed.
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.replies.push_back(kSerialReply);
    bus.replies.push_back(
        {0x24, 0x40,
         codecs::sensirion_crc8(std::array<std::uint8_t, 2>{0x24, 0x40})});
    CHECK(sensor.identify().error() == Scd4xError::UnknownVariant);
  }
  {
    // A sensor that answers the serial but NACKs get_sensor_variant.
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.nack_write_at = 1;
    bus.replies.push_back(kSerialReply);
    CHECK(sensor.identify().error() == Scd4xError::VariantUnavailable);
  }
  {
    // The same when the variant read itself fails.
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.replies.push_back(kSerialReply);
    CHECK(sensor.identify().error() == Scd4xError::VariantUnavailable);
  }
  {
    // A bad CRC in the variant word stays a CRC error.
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.replies.push_back(kSerialReply);
    bus.replies.push_back({0x14, 0x40, 0x52});
    CHECK(sensor.identify().error() == Scd4xError::Crc);
  }
  {
    // Nothing at the address.
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.nack_write = true;
    CHECK(sensor.identify().error() == Scd4xError::WriteNack);
    CHECK(bus.writes.size() == 1);
  }
  {
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.nack_read = true;
    CHECK(sensor.identify().error() == Scd4xError::ReadNack);
  }
  {
    // A short read.
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.replies.push_back({0xF8, 0x96, 0x31});
    CHECK(sensor.identify().error() == Scd4xError::ReadNack);
  }
  {
    // A bad CRC in the last serial word.
    FakeBus bus;
    Scd4x sensor(bus.io());
    Bytes serial = kSerialReply;
    serial[8] ^= 0x01;
    bus.replies.push_back(serial);
    CHECK(sensor.identify().error() == Scd4xError::Crc);
  }
  {
    Scd4x sensor(Scd4xIo{});
    CHECK(sensor.identify().error() == Scd4xError::IoUnset);
  }
}

// A sensor that keeps its mode across an MCU reboot. Table 9 lists which
// commands each mode takes. A refused command NACKs here, which is the most
// likely outcome, the datasheet does not say. wake_up is never
// acknowledged (3.11.4).
struct ModalSensor {
  enum class Mode { Idle, Periodic, Sleep };
  Mode mode = Mode::Idle;
  bool present = true;
  std::uint16_t pending = 0;
  std::vector<Bytes> writes;
  std::vector<std::uint32_t> delays;

  Scd4xIo io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }

  static bool write(void *context, std::uint8_t,
                    std::span<const std::uint8_t> data) {
    auto &s = *static_cast<ModalSensor *>(context);
    s.writes.emplace_back(data.begin(), data.end());
    s.pending = 0;
    if (!s.present || data.size() != 2)
      return false;
    const auto id = static_cast<std::uint16_t>((data[0] << 8) | data[1]);
    switch (s.mode) {
    case Mode::Sleep:
      if (id == 0x36F6)
        s.mode = Mode::Idle;
      return false;
    case Mode::Periodic:
      if (id == 0x3F86) {
        s.mode = Mode::Idle;
        return true;
      }
      return false;
    case Mode::Idle:
      if (id == 0x36F6)
        return false;
      if (id == 0x21B1)
        s.mode = Mode::Periodic;
      else if (id == 0x36E0)
        s.mode = Mode::Sleep;
      s.pending = id;
      return true;
    }
    return false;
  }
  static bool read(void *context, std::uint8_t, std::span<std::uint8_t> data) {
    auto &s = *static_cast<ModalSensor *>(context);
    Bytes reply;
    if (s.pending == 0x3682)
      reply = {0xF8, 0x96, 0x31, 0x9F, 0x07, 0xC2, 0x3B, 0xBE, 0x89};
    else if (s.pending == 0x202F)
      reply = {0x14, 0x40, 0x51};
    s.pending = 0;
    if (reply.size() != data.size())
      return false;
    std::memcpy(data.data(), reply.data(), reply.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    static_cast<ModalSensor *>(context)->delays.push_back(milliseconds);
  }
};

void warm_boot() {
  using Mode = ModalSensor::Mode;
  for (const Mode start : {Mode::Periodic, Mode::Sleep, Mode::Idle}) {
    ModalSensor sensor_state;
    sensor_state.mode = start;
    Scd4x sensor(sensor_state.io());
    // Still measuring or asleep from the last boot, identify alone sees a
    // NACK, the same answer as an empty address.
    if (start != Mode::Idle)
      CHECK(sensor.identify().error() == Scd4xError::WriteNack);
    sensor_state.writes.clear();
    sensor_state.delays.clear();
    CHECK(sensor.prepare_after_warm_boot().has_value());
    CHECK((sensor_state.writes ==
           std::vector<Bytes>{{0x36, 0xF6}, {0x3F, 0x86}}));
    CHECK((sensor_state.delays == std::vector<std::uint32_t>{30, 500}));
    CHECK(sensor_state.mode == Mode::Idle);
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    CHECK(identity->variant == Scd4xVariant::Scd41);
  }
  {
    // An SCD40 that never sleeps. Without wake_up only stop is sent.
    ModalSensor sensor_state;
    sensor_state.mode = Mode::Periodic;
    Scd4x sensor(sensor_state.io());
    CHECK(sensor.prepare_after_warm_boot(false).has_value());
    CHECK((sensor_state.writes == std::vector<Bytes>{{0x3F, 0x86}}));
    CHECK((sensor_state.delays == std::vector<std::uint32_t>{500}));
    CHECK(sensor.identify().has_value());
  }
  {
    // Every write NACKs. The helper does not call that absence, only
    // identify() decides presence.
    ModalSensor sensor_state;
    sensor_state.present = false;
    Scd4x sensor(sensor_state.io());
    CHECK(sensor.prepare_after_warm_boot().has_value());
    CHECK(sensor_state.writes.size() == 2);
    CHECK(sensor.identify().error() == Scd4xError::WriteNack);
  }
  {
    Scd4x sensor(Scd4xIo{});
    CHECK(sensor.prepare_after_warm_boot().error() == Scd4xError::IoUnset);
  }
}

void periodic_measurement() {
  FakeBus bus;
  Scd4x sensor(bus.io());
  CHECK(sensor.start_periodic_measurement().has_value());
  bus.replies.push_back({0x80, 0x00, 0xA2}); // section 3.9.2, not ready
  const auto not_ready = sensor.data_ready();
  CHECK(not_ready && !*not_ready);
  bus.replies.push_back(
      {0x80, 0x06,
       codecs::sensirion_crc8(std::array<std::uint8_t, 2>{0x80, 0x06})});
  const auto ready = sensor.data_ready();
  CHECK(ready && *ready);
  bus.replies.push_back({0x01, 0xF4, 0x33, 0x66, 0x67, 0xA2, 0x5E, 0xB9, 0x3C});
  const auto values = sensor.read_measurement();
  CHECK(values.has_value());
  CHECK(*values->co2_ppm == 500);
  CHECK(*values->temperature_c > 24.99f && *values->temperature_c < 25.01f);
  CHECK(*values->relative_humidity_percent > 36.99f &&
        *values->relative_humidity_percent < 37.01f);
  CHECK((values->raw == std::array<std::uint16_t, 3>{0x01F4, 0x6667, 0x5EB9}));
  // An empty buffer NACKs the read, section 3.6.2.
  CHECK(sensor.read_measurement().error() == Scd4xError::ReadNack);
  CHECK(sensor.stop_periodic_measurement().has_value());
  CHECK((bus.writes == std::vector<Bytes>{{0x21, 0xB1},
                                          {0xE4, 0xB8},
                                          {0xE4, 0xB8},
                                          {0xEC, 0x05},
                                          {0xEC, 0x05},
                                          {0x3F, 0x86}}));
  // start has no execution time, stop waits 500 ms.
  CHECK((bus.delays == std::vector<std::uint32_t>{1, 1, 1, 1, 500}));

  CHECK(sensor.start_low_power_periodic_measurement().has_value());
  CHECK((bus.writes.back() == Bytes{0x21, 0xAC}));
}

void corrupt_measurement() {
  FakeBus bus;
  Scd4x sensor(bus.io());
  bus.replies.push_back({0x01, 0xF4, 0x33, 0x66, 0x67, 0xA2, 0x5E, 0xB9, 0x3D});
  CHECK(sensor.read_measurement().error() == Scd4xError::Crc);
}

void single_shot() {
  FakeBus bus;
  Scd4x sensor(bus.io());
  CHECK(sensor.assume_variant(Scd4xVariant::Scd41).has_value());
  CHECK(sensor.measure_single_shot().has_value());
  CHECK(sensor.measure_single_shot_rht_only().has_value());
  bus.replies.push_back({0x00, 0x00, 0x81, 0x66, 0x67, 0xA2, 0x5E, 0xB9, 0x3C});
  const auto values = sensor.read_rht_only_measurement();
  CHECK(values.has_value() && !values->co2_ppm.has_value());
  CHECK(values->temperature_c.has_value());
  CHECK((bus.writes[0] == Bytes{0x21, 0x9D}));
  CHECK((bus.writes[1] == Bytes{0x21, 0x96}));
  CHECK((bus.delays == std::vector<std::uint32_t>{5000, 50, 1}));
}

template <class T>
bool fails_with(const std::expected<T, Scd4xError> &result, Scd4xError error) {
  return !result.has_value() && result.error() == error;
}

// Table 9 lists the single shot group for the SCD41 and SCD43 only. An
// SCD40, or a sensor whose variant is not known, gets NotSupported and no
// bus traffic.
void single_shot_gated_by_variant() {
  {
    // Before any identification.
    FakeBus bus;
    Scd4x sensor(bus.io());
    CHECK(!sensor.variant().has_value());
    CHECK(fails_with(sensor.measure_single_shot(), Scd4xError::NotSupported));
    CHECK(fails_with(sensor.measure_single_shot_rht_only(),
                     Scd4xError::NotSupported));
    CHECK(bus.writes.empty() && bus.delays.empty());
    // The commands every member lists stay open.
    CHECK(sensor.start_periodic_measurement().has_value());
    CHECK(bus.writes.size() == 1);
  }
  {
    // An identified SCD40.
    FakeBus bus;
    Scd4x sensor(bus.io());
    bus.replies.push_back(kSerialReply);
    bus.replies.push_back({0x04, 0x40, 0x3F});
    CHECK(sensor.identify().has_value());
    CHECK(sensor.variant() == Scd4xVariant::Scd40);
    const auto before = bus.writes.size();
    CHECK(fails_with(sensor.measure_single_shot(), Scd4xError::NotSupported));
    CHECK(fails_with(sensor.measure_single_shot_rht_only(),
                     Scd4xError::NotSupported));
    CHECK(bus.writes.size() == before);
    // prepare_after_warm_boot() no longer sends wake_up to a known SCD40.
    bus.writes.clear();
    bus.delays.clear();
    CHECK(sensor.prepare_after_warm_boot().has_value());
    CHECK((bus.writes == std::vector<Bytes>{{0x3F, 0x86}}));
    CHECK((bus.delays == std::vector<std::uint32_t>{500}));
  }
  {
    // An identified SCD43, and an SCD41 that keeps wake_up.
    for (const auto &[reply, variant] :
         std::array<std::pair<Bytes, Scd4xVariant>, 2>{{
             {{0x54, 0x41, 0xE9}, Scd4xVariant::Scd43},
             {{0x14, 0x40, 0x51}, Scd4xVariant::Scd41},
         }}) {
      FakeBus bus;
      Scd4x sensor(bus.io());
      bus.replies.push_back(kSerialReply);
      bus.replies.push_back(reply);
      CHECK(sensor.identify().has_value());
      CHECK(sensor.variant() == variant);
      bus.writes.clear();
      CHECK(sensor.measure_single_shot_rht_only().has_value());
      CHECK(sensor.prepare_after_warm_boot().has_value());
      CHECK((bus.writes ==
             std::vector<Bytes>{{0x21, 0x96}, {0x36, 0xF6}, {0x3F, 0x86}}));
    }
  }
  {
    // assume_variant gates like identify, refuses a number outside the enum
    // and changes nothing then.
    FakeBus bus;
    Scd4x sensor(bus.io());
    CHECK(sensor.assume_variant(Scd4xVariant::Scd40).has_value());
    CHECK(fails_with(sensor.assume_variant(static_cast<Scd4xVariant>(0)),
                     Scd4xError::OutOfRange));
    CHECK(fails_with(sensor.assume_variant(static_cast<Scd4xVariant>(4)),
                     Scd4xError::OutOfRange));
    CHECK(sensor.variant() == Scd4xVariant::Scd40);
    CHECK(fails_with(sensor.measure_single_shot(), Scd4xError::NotSupported));
    CHECK(bus.writes.empty());
    CHECK(sensor.assume_variant(Scd4xVariant::Scd43).has_value());
    CHECK(sensor.measure_single_shot().has_value());
    CHECK((bus.writes == std::vector<Bytes>{{0x21, 0x9D}}));
  }
  {
    // A failed identify() forgets an earlier variant.
    FakeBus bus;
    Scd4x sensor(bus.io());
    CHECK(sensor.assume_variant(Scd4xVariant::Scd41).has_value());
    bus.replies.push_back(kSerialReply);
    CHECK(fails_with(sensor.identify(), Scd4xError::VariantUnavailable));
    CHECK(!sensor.variant().has_value());
    bus.writes.clear();
    CHECK(fails_with(sensor.measure_single_shot(), Scd4xError::NotSupported));
    CHECK(bus.writes.empty());
  }
  {
    // NotSupported comes before IoUnset, as in Sen6x. With no callbacks a
    // driver without a single shot member gets NotSupported, and one with
    // an SCD41 gets IoUnset.
    Scd4x sensor(Scd4xIo{});
    CHECK(fails_with(sensor.measure_single_shot(), Scd4xError::NotSupported));
    CHECK(sensor.assume_variant(Scd4xVariant::Scd40).has_value());
    CHECK(fails_with(sensor.measure_single_shot_rht_only(),
                     Scd4xError::NotSupported));
    CHECK(sensor.assume_variant(Scd4xVariant::Scd41).has_value());
    CHECK(fails_with(sensor.measure_single_shot(), Scd4xError::IoUnset));
    CHECK(
        fails_with(sensor.measure_single_shot_rht_only(), Scd4xError::IoUnset));
  }
}

void compensation_and_calibration() {
  FakeBus bus;
  Scd4x sensor(bus.io());
  CHECK(sensor.set_ambient_pressure_hpa(987).has_value());
  CHECK(sensor.set_sensor_altitude_m(1950).has_value());
  CHECK(sensor.set_automatic_self_calibration(false).has_value());
  bus.replies.push_back({0x00, 0x00, 0x81}); // section 3.8.3, disabled
  const auto asc = sensor.automatic_self_calibration();
  CHECK(asc && !*asc);
  CHECK((bus.writes[0] == Bytes{0xE0, 0x00, 0x03, 0xDB, 0x42}));
  CHECK((bus.writes[1] == Bytes{0x24, 0x27, 0x07, 0x9E, 0x09}));
  CHECK((bus.writes[2] == Bytes{0x24, 0x16, 0x00, 0x00, 0x81}));
  CHECK((bus.writes[3] == Bytes{0x23, 0x13}));

  // Out of range arguments never reach the bus.
  const auto before = bus.writes.size();
  CHECK(sensor.set_ambient_pressure_hpa(1300).error() ==
        Scd4xError::OutOfRange);
  CHECK(sensor.set_sensor_altitude_m(4000).error() == Scd4xError::OutOfRange);
  CHECK(bus.writes.size() == before);

  // Forced recalibration, section 3.8.1.
  bus.replies.push_back({0x7F, 0xCE, 0x7B});
  const auto correction = sensor.perform_forced_recalibration(480);
  CHECK(correction && *correction == -50);
  CHECK((bus.writes.back() == Bytes{0x36, 0x2F, 0x01, 0xE0, 0xB4}));
  CHECK(bus.delays.back() == 400);
  bus.replies.push_back({0xFF, 0xFF, 0xAC});
  CHECK(sensor.perform_forced_recalibration(480).error() ==
        Scd4xError::FrcFailed);
  bus.nack_write = true;
  CHECK(sensor.perform_forced_recalibration(480).error() ==
        Scd4xError::WriteNack);
}

void error_names() {
  for (int i = 1; i <= 9; ++i)
    CHECK(std::strcmp(codecs::scd4x_error_name(static_cast<Scd4xError>(i)),
                      "unknown") != 0);
  CHECK(std::strcmp(codecs::scd4x_error_name(static_cast<Scd4xError>(10)),
                    "unknown") == 0);
}

} // namespace

int main() {
  identify_every_variant();
  identify_failures();
  warm_boot();
  periodic_measurement();
  corrupt_measurement();
  single_shot();
  single_shot_gated_by_variant();
  compensation_and_calibration();
  error_names();
  return 0;
}
