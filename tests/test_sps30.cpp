// The SPS30 driver on a fake bus. Byte values come from the SPS30 datasheet
// version 2.0, sections 4.3, 4.4 and 6.

#include "embedded_sensor_codecs/sps30.h"

#include "check.h"

#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace {
namespace codecs = embedded_sensor_codecs;
using codecs::Sps30;
using codecs::Sps30Error;
using codecs::Sps30Io;
using codecs::Sps30Values;

// Datasheet 6.2 example, CRC of 0xBEEF is 0x92.
constexpr std::array<std::uint8_t, 2> kBeef{0xBE, 0xEF};
static_assert(codecs::sensirion_crc8(kBeef) == 0x92);
constexpr std::array<std::uint8_t, 2> kZero{0x00, 0x00};
static_assert(codecs::sensirion_crc8(kZero) == 0x81);

constexpr std::array<std::uint8_t, 3> kGoodWord{0xBE, 0xEF, 0x92};
static_assert(*Sps30::decode_word(kGoodWord) == 0xBEEF);
constexpr std::array<std::uint8_t, 3> kBadWord{0xBE, 0xEF, 0x93};
static_assert(Sps30::decode_word(kBadWord).error() == Sps30Error::Crc);

// Start Measurement with the float format, datasheet 6.3.1. Pointer 0x0010,
// then 0x03, the dummy 0x00 and CRC(0x0300), which is 0xAC.
static_assert(Sps30::encode_write(0x0010, std::array<std::uint16_t, 1>{
                                              0x0300}) ==
              std::array<std::uint8_t, 5>{0x00, 0x10, 0x03, 0x00, 0xAC});

// The high and low word of a float, as the sensor sends them.
constexpr std::array<std::uint16_t, 2> float_words(float value) {
  const auto bits = std::bit_cast<std::uint32_t>(value);
  return {static_cast<std::uint16_t>(bits >> 16),
          static_cast<std::uint16_t>(bits & 0xFFFFu)};
}

constexpr std::array<float, 10> kFloats{1.5f,   2.25f,  3.0f,   4.75f, 10.5f,
                                        12.25f, 13.0f,  13.5f,  14.0f, 0.625f};

constexpr std::array<std::uint16_t, 20> words_of(std::array<float, 10> floats) {
  std::array<std::uint16_t, 20> words{};
  for (std::size_t i = 0; i < floats.size(); ++i) {
    const auto pair = float_words(floats[i]);
    words[i * 2] = pair[0];
    words[i * 2 + 1] = pair[1];
  }
  return words;
}

// 12.5 is 0x41480000, MSB word first.
static_assert(float_words(12.5f) == std::array<std::uint16_t, 2>{0x4148, 0});

// Decode runs at compile time.
constexpr Sps30Values kDecoded = Sps30::decode_measured_values(words_of(kFloats));
static_assert(*kDecoded.pm1_ug_m3 == 1.5f && *kDecoded.pm25_ug_m3 == 2.25f);
static_assert(*kDecoded.pm4_ug_m3 == 3.0f && *kDecoded.pm10_ug_m3 == 4.75f);
static_assert(*kDecoded.pm0p5_per_cm3 == 10.5f);
static_assert(*kDecoded.pm1_per_cm3 == 12.25f);
static_assert(*kDecoded.pm2p5_per_cm3 == 13.0f);
static_assert(*kDecoded.pm4_per_cm3 == 13.5f);
static_assert(*kDecoded.pm10_per_cm3 == 14.0f);
static_assert(*kDecoded.typical_particle_size_um == 0.625f);
static_assert(kDecoded.raw[0] == 0x3FC00000u);

// NaN and both infinities are empty, the rest of the row stays.
constexpr Sps30Values kBroken = [] {
  auto words = words_of(kFloats);
  words[2] = 0x7FC0; // quiet NaN in PM2.5
  words[3] = 0x0000;
  words[8] = 0x7F80; // +infinity in PM0.5
  words[9] = 0x0000;
  words[18] = 0xFF80; // -infinity in the typical particle size
  words[19] = 0x0000;
  return Sps30::decode_measured_values(words);
}();
static_assert(!kBroken.pm25_ug_m3.has_value());
static_assert(!kBroken.pm0p5_per_cm3.has_value());
static_assert(!kBroken.typical_particle_size_um.has_value());
static_assert(kBroken.raw[1] == 0x7FC00000u && kBroken.raw[9] == 0xFF800000u);
static_assert(*kBroken.pm1_ug_m3 == 1.5f && *kBroken.pm10_per_cm3 == 14.0f);
// The largest finite float and a negative zero are still values.
static_assert(Sps30::decode_measured_values(
                  words_of({std::numeric_limits<float>::max(), -0.0f}))
                  .pm25_ug_m3.has_value());

void put_word(std::vector<std::uint8_t> &out, std::uint16_t word) {
  const std::array<std::uint8_t, 2> data{static_cast<std::uint8_t>(word >> 8),
                                         static_cast<std::uint8_t>(word)};
  out.push_back(data[0]);
  out.push_back(data[1]);
  out.push_back(codecs::sensirion_crc8(data));
}

struct FakeBus {
  std::vector<std::uint16_t> commands;           // every pointer written
  std::vector<std::vector<std::uint8_t>> writes; // every write, whole
  std::vector<std::uint32_t> delays;             // every delay asked for
  std::deque<std::vector<std::uint8_t>> replies;
  bool nack_write = false;
  bool nack_read = false;
  int corrupt_byte = -1; // flips one byte of the next reply
  bool asleep = false;   // NACKs one write, then wakes, as in 6.3.6

  Sps30Io io() {
    return {.context = this, .write = write, .read = read, .delay_ms = delay};
  }

  void reply(std::span<const std::uint16_t> words) {
    std::vector<std::uint8_t> bytes;
    for (const auto word : words)
      put_word(bytes, word);
    replies.push_back(bytes);
  }
  void reply(std::initializer_list<std::uint16_t> words) {
    reply(std::span<const std::uint16_t>(words.begin(), words.size()));
  }

  static bool write(void *context, std::uint8_t address,
                    std::span<const std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Sps30::kAddress);
    CHECK(data.size() >= 2 && (data.size() - 2) % 3 == 0);
    bus.writes.emplace_back(data.begin(), data.end());
    bus.commands.push_back(
        static_cast<std::uint16_t>((data[0] << 8) | data[1]));
    if (bus.asleep) {
      bus.asleep = false;
      return false;
    }
    return !bus.nack_write;
  }
  // A reply shorter than the read is a short read, the bus reports failure.
  static bool read(void *context, std::uint8_t address,
                   std::span<std::uint8_t> data) {
    auto &bus = *static_cast<FakeBus *>(context);
    CHECK(address == Sps30::kAddress);
    if (bus.nack_read)
      return false;
    CHECK(!bus.replies.empty());
    auto bytes = bus.replies.front();
    bus.replies.pop_front();
    if (bytes.size() < data.size())
      return false;
    CHECK(bytes.size() == data.size());
    if (bus.corrupt_byte >= 0) {
      bytes[static_cast<std::size_t>(bus.corrupt_byte)] ^= 0x01;
      bus.corrupt_byte = -1;
    }
    std::memcpy(data.data(), bytes.data(), bytes.size());
    return true;
  }
  static void delay(void *context, std::uint32_t milliseconds) {
    static_cast<FakeBus *>(context)->delays.push_back(milliseconds);
  }
};

using Bytes = std::vector<std::uint8_t>;

void start_and_stop() {
  FakeBus bus;
  Sps30 sensor(bus.io());
  CHECK(sensor.start_measurement().has_value());
  CHECK(sensor.stop_measurement().has_value());
  CHECK((bus.writes[0] == Bytes{0x00, 0x10, 0x03, 0x00, 0xAC}));
  CHECK((bus.writes[1] == Bytes{0x01, 0x04}));
  CHECK((bus.delays == std::vector<std::uint32_t>{20, 20}));
}

void measured_values() {
  FakeBus bus;
  Sps30 sensor(bus.io());
  bus.reply({0x0001});
  const auto ready = sensor.data_ready();
  CHECK(ready && *ready);
  bus.reply({0x0000});
  const auto not_ready = sensor.data_ready();
  CHECK(not_ready && !*not_ready);

  const auto words = words_of(kFloats);
  bus.reply(words);
  const auto values = sensor.read_measured_values();
  CHECK(values);
  CHECK(*values->pm1_ug_m3 == 1.5f && *values->pm25_ug_m3 == 2.25f);
  CHECK(*values->pm4_ug_m3 == 3.0f && *values->pm10_ug_m3 == 4.75f);
  CHECK(*values->pm0p5_per_cm3 == 10.5f && *values->pm1_per_cm3 == 12.25f);
  CHECK(*values->pm2p5_per_cm3 == 13.0f && *values->pm4_per_cm3 == 13.5f);
  CHECK(*values->pm10_per_cm3 == 14.0f);
  CHECK(*values->typical_particle_size_um == 0.625f);
  CHECK((bus.commands == std::vector<std::uint16_t>{0x0202, 0x0202, 0x0300}));
  // The read commands have no execution time in table 8.
  CHECK(bus.delays.empty());
  CHECK(bus.replies.empty());
}

void crc_nack_and_short_read() {
  FakeBus bus;
  Sps30 sensor(bus.io());
  // A CRC flip in the last word fails the whole read, no partial row.
  bus.reply(words_of(kFloats));
  bus.corrupt_byte = 59;
  const auto crc = sensor.read_measured_values();
  CHECK(!crc && crc.error() == Sps30Error::Crc);
  // A data byte flip is caught too.
  bus.reply({0x0000, 0x0010});
  bus.corrupt_byte = 4;
  const auto status = sensor.read_device_status();
  CHECK(!status && status.error() == Sps30Error::Crc);

  // A short reply, 19 of the 20 words.
  const auto words = words_of(kFloats);
  bus.reply(std::span<const std::uint16_t>(words.data(), 19));
  const auto short_read = sensor.read_measured_values();
  CHECK(!short_read && short_read.error() == Sps30Error::ReadNack);

  // A write NACK reads nothing and waits nothing.
  bus.nack_write = true;
  const auto delays = bus.delays.size();
  const auto busy = sensor.read_measured_values();
  CHECK(!busy && busy.error() == Sps30Error::WriteNack);
  const auto stop = sensor.stop_measurement();
  CHECK(!stop && stop.error() == Sps30Error::WriteNack);
  CHECK(bus.delays.size() == delays);
  bus.nack_write = false;

  bus.nack_read = true;
  const auto silent = sensor.data_ready();
  CHECK(!silent && silent.error() == Sps30Error::ReadNack);
  bus.nack_read = false;
  CHECK(bus.replies.empty());
  CHECK(std::strcmp(codecs::sps30_error_name(Sps30Error::ReadNack),
                    "read-nack") == 0);
}

void status_bits() {
  FakeBus bus;
  Sps30 sensor(bus.io());
  // Speed warning (bit 21), laser (5) and fan (4), with reserved bits set.
  bus.reply({0x8020, 0x0031});
  const auto status = sensor.read_device_status();
  CHECK(status && status->raw == 0x80200031u);
  CHECK(status->fan_speed_warning() && status->laser_error());
  CHECK(status->fan_error() && status->error());
  CHECK(bus.commands.back() == 0xD206);

  // Reserved bits alone are no warning and no error.
  bus.reply({0xFFDF, 0xFFCF});
  const auto reserved = sensor.read_device_status();
  CHECK(reserved && !reserved->fan_speed_warning());
  CHECK(!reserved->laser_error() && !reserved->fan_error());
  CHECK(!reserved->error());

  CHECK(sensor.clear_device_status().has_value());
  CHECK((bus.writes.back() == Bytes{0xD2, 0x10}));
  CHECK(bus.delays.back() == 5);

  constexpr codecs::Sps30Status kWarnOnly{.raw = 1u << 21};
  static_assert(kWarnOnly.fan_speed_warning() && !kWarnOnly.error());
  static_assert(codecs::Sps30Status::kDefined == 0x00200030u);
}

void sleep_and_wake() {
  FakeBus bus;
  Sps30 sensor(bus.io());
  CHECK(sensor.sleep().has_value());
  // The interface is off, so the first wake-up write NACKs and the second
  // one wakes the sensor, datasheet 6.3.6.
  bus.asleep = true;
  CHECK(sensor.wake_up().has_value());
  CHECK((bus.commands == std::vector<std::uint16_t>{0x1001, 0x1103, 0x1103}));
  CHECK((bus.writes[1] == Bytes{0x11, 0x03}));
  // The 5 ms execution time after each wake-up write, far inside the 100 ms
  // window.
  CHECK((bus.delays == std::vector<std::uint32_t>{5, 5, 5}));

  // A sensor that was awake ACKs both writes.
  CHECK(sensor.wake_up().has_value());
  CHECK(bus.commands.size() == 5);

  // The second write must be acknowledged.
  bus.nack_write = true;
  const auto absent = sensor.wake_up();
  CHECK(!absent && absent.error() == Sps30Error::WriteNack);
  CHECK(bus.commands.size() == 7);
}

void cleaning_and_identity() {
  FakeBus bus;
  Sps30 sensor(bus.io());
  CHECK(sensor.start_fan_cleaning().has_value());
  CHECK((bus.delays == std::vector<std::uint32_t>{5}));

  // Default interval 604800 s is 0x00093A80. The read waits the 5 ms of
  // table 8 for firmware 1.0 before it reads.
  bus.delays.clear();
  bus.reply({0x0009, 0x3A80});
  const auto interval = sensor.read_auto_cleaning_interval();
  CHECK(interval && *interval == Sps30::kDefaultAutoCleaningIntervalS);
  CHECK((bus.delays == std::vector<std::uint32_t>{5}));
  CHECK(sensor.write_auto_cleaning_interval(0x00093A80u).has_value());
  const std::array<std::uint8_t, 2> high{0x00, 0x09};
  const std::array<std::uint8_t, 2> low{0x3A, 0x80};
  CHECK((bus.writes.back() == Bytes{0x80, 0x04, 0x00, 0x09,
                                    codecs::sensirion_crc8(high), 0x3A, 0x80,
                                    codecs::sensirion_crc8(low)}));
  CHECK(bus.delays.back() == 20);
  CHECK(sensor.write_auto_cleaning_interval(0).has_value());
  CHECK((bus.writes.back() == Bytes{0x80, 0x04, 0x00, 0x00, 0x81, 0x00, 0x00,
                                    0x81}));

  // "00080000" in 4 words with no NUL, datasheet 6.3.9.
  bus.reply({0x3030, 0x3038, 0x3030, 0x3030});
  const auto type = sensor.product_type();
  CHECK(type && type->view() == Sps30::kProductType);
  CHECK(std::strcmp(type->c_str(), "00080000") == 0);

  // A serial then NUL padding, 16 words.
  bus.reply({0x4142, 0x4344, 0x3132, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
  const auto serial = sensor.serial_number();
  CHECK(serial && serial->view() == "ABCD12");
  // A control byte is refused.
  bus.reply({0x4142, 0x0A00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
  const auto bad = sensor.serial_number();
  CHECK(!bad && bad.error() == Sps30Error::BadText);

  bus.reply({0x0207});
  const auto version = sensor.version();
  CHECK(version && version->major == 2 && version->minor == 7);

  CHECK(sensor.device_reset().has_value());
  CHECK(bus.delays.back() == 100);
  CHECK((bus.commands ==
         std::vector<std::uint16_t>{0x5607, 0x8004, 0x8004, 0x8004, 0xD002,
                                    0xD033, 0xD033, 0xD100, 0xD304}));
}

void unset_io() {
  FakeBus bus;
  Sps30Io io = bus.io();
  io.delay_ms = nullptr;
  Sps30 sensor(io);
  const auto start = sensor.start_measurement();
  CHECK(!start && start.error() == Sps30Error::IoUnset);
  const auto wake = sensor.wake_up();
  CHECK(!wake && wake.error() == Sps30Error::IoUnset);
  CHECK(bus.commands.empty());
  Sps30 empty(Sps30Io{});
  CHECK(fails_with(empty.data_ready(), Sps30Error::IoUnset));
}
void identify_and_variant() {
  static_assert(std::to_underlying(codecs::Sps30Variant::Sps30) == 1);
  static_assert(codecs::sps30_variant_name(codecs::Sps30Variant::Sps30) ==
                "SPS30");
  static_assert(Sps30::kAddresses == std::array<std::uint8_t, 1>{0x69});
  static_assert(codecs::sps30_capabilities(codecs::Sps30Variant::Sps30) ==
                codecs::Sps30Capabilities{.pm_mass = true,
                                          .pm_number = true,
                                          .typical_particle_size = true});
  static_assert(codecs::sps30_capabilities(
                    static_cast<codecs::Sps30Variant>(0)) ==
                codecs::Sps30Capabilities{});

  // Product type, serial, version. Reads only, every write a bare pointer.
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    bus.reply({0x3030, 0x3038, 0x3030, 0x3030});
    bus.reply({0x4142, 0x4344, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    bus.reply({0x0203});
    const auto identity = sensor.identify();
    CHECK(identity && identity->variant == codecs::Sps30Variant::Sps30);
    CHECK(identity->serial.view() == "ABCD");
    CHECK(identity->version.major == 2 && identity->version.minor == 3);
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD002, 0xD033, 0xD100}));
    for (const auto &write : bus.writes)
      CHECK(write.size() == 2);
    CHECK(bus.delays.empty() && bus.replies.empty());
  }
  // Another clean product type, nothing more is read.
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    bus.reply({0x5345, 0x4E35, 0x3500, 0x0000});
    const auto identity = sensor.identify();
    CHECK(!identity && identity.error() == Sps30Error::UnknownProduct);
    CHECK(bus.commands.size() == 1);
  }
  // NACK, CRC and short read on the way.
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    bus.nack_write = true;
    CHECK(fails_with(sensor.identify(), Sps30Error::WriteNack));
  }
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    bus.reply({0x3030, 0x3038, 0x3030, 0x3030});
    bus.corrupt_byte = 11;
    CHECK(fails_with(sensor.identify(), Sps30Error::Crc));
  }
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    bus.reply({0x3030, 0x3038, 0x3030, 0x3030});
    bus.reply({0x4142, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    bus.replies.push_back({});
    CHECK(fails_with(sensor.identify(), Sps30Error::ReadNack));
  }
  CHECK(std::strcmp(codecs::sps30_error_name(Sps30Error::UnknownProduct),
                    "unknown-product") == 0);
}
// Table 8 ties Sleep, Wake-up and Clear Device Status Register to firmware 2.0
// and Read Device Status Register to 2.2. A stored version below that gate
// returns NotSupported with no bus traffic. No stored version leaves these
// calls ungated, and every identify() forgets the version first.
void firmware_gates() {
  static_assert(Sps30::kSleep.min_firmware == codecs::Sps30Version{2, 0});
  static_assert(Sps30::kWakeUp.min_firmware == codecs::Sps30Version{2, 0});
  static_assert(Sps30::kClearDeviceStatus.min_firmware ==
                codecs::Sps30Version{2, 0});
  static_assert(Sps30::kReadDeviceStatus.min_firmware ==
                codecs::Sps30Version{2, 2});
  static_assert(Sps30::kStartMeasurement.min_firmware ==
                codecs::Sps30Version{});
  static_assert(codecs::Sps30Version{1, 9} < codecs::Sps30Version{2, 0});
  static_assert(codecs::Sps30Version{2, 1} < codecs::Sps30Version{2, 2});
  static_assert(codecs::Sps30Version{3, 0} > codecs::Sps30Version{2, 2});

  const auto identify_as = [](FakeBus &bus, Sps30 &sensor,
                              std::uint16_t version) {
    bus.reply({0x3030, 0x3038, 0x3030, 0x3030});
    bus.reply({0x4142, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    bus.reply({version});
    const auto identity = sensor.identify();
    CHECK(identity.has_value());
    bus.commands.clear();
    bus.writes.clear();
    bus.delays.clear();
  };

  // Firmware 1.0 from identify(). Every gated call is refused before the bus.
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    CHECK(!sensor.firmware().has_value());
    identify_as(bus, sensor, 0x0100);
    CHECK((sensor.firmware() == codecs::Sps30Version{1, 0}));
    CHECK(!sensor.supports(Sps30::kSleep));
    CHECK(sensor.supports(Sps30::kStartFanCleaning));
    CHECK(fails_with(sensor.sleep(), Sps30Error::NotSupported));
    CHECK(fails_with(sensor.wake_up(), Sps30Error::NotSupported));
    CHECK(fails_with(sensor.clear_device_status(), Sps30Error::NotSupported));
    CHECK(fails_with(sensor.read_device_status(), Sps30Error::NotSupported));
    CHECK(bus.commands.empty() && bus.writes.empty() && bus.delays.empty());
    // Commands of firmware 1.0 still go out.
    CHECK(sensor.stop_measurement().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x0104}));
    CHECK(std::strcmp(codecs::sps30_error_name(Sps30Error::NotSupported),
                      "not-supported") == 0);
  }
  // Firmware 2.1 from version(). The 2.0 calls go out, 0xD206 does not.
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    bus.reply({0x0201});
    const auto read = sensor.version();
    CHECK(read && read->major == 2 && read->minor == 1);
    CHECK((sensor.firmware() == codecs::Sps30Version{2, 1}));
    bus.commands.clear();
    CHECK(fails_with(sensor.read_device_status(), Sps30Error::NotSupported));
    CHECK(bus.commands.empty());
    CHECK(sensor.clear_device_status().has_value());
    CHECK(sensor.sleep().has_value());
    CHECK(sensor.wake_up().has_value());
    CHECK((bus.commands ==
           std::vector<std::uint16_t>{0xD210, 0x1001, 0x1103, 0x1103}));
  }
  // Firmware 2.2 opens 0xD206.
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    identify_as(bus, sensor, 0x0202);
    bus.reply({0x0000, 0x0010});
    const auto status = sensor.read_device_status();
    CHECK(status && status->fan_error());
    CHECK((bus.commands == std::vector<std::uint16_t>{0xD206}));
  }
  // identify() forgets the version first. One that fails before the version
  // read leaves the calls ungated.
  {
    FakeBus bus;
    Sps30 sensor(bus.io());
    identify_as(bus, sensor, 0x0100);
    bus.reply({0x5345, 0x4E35, 0x3500, 0x0000});
    CHECK(fails_with(sensor.identify(), Sps30Error::UnknownProduct));
    CHECK(!sensor.firmware().has_value());
    bus.commands.clear();
    CHECK(sensor.sleep().has_value());
    CHECK((bus.commands == std::vector<std::uint16_t>{0x1001}));
  }
}
} // namespace

int main() {
  start_and_stop();
  measured_values();
  crc_nack_and_short_read();
  status_bits();
  sleep_and_wake();
  cleaning_and_identity();
  unset_io();
  identify_and_variant();
  firmware_gates();
  return 0;
}
