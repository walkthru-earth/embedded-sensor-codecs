#pragma once

// Sensirion SFA30 formaldehyde sensor module over I2C and UART, header only
// and bus agnostic. Written from the SFA30 datasheet version 1.3 (D1,
// January 2025) and the application note "Description of the SFA30 I2C
// Interface" version 1.0 (D1, July 2022). No Sensirion driver code is
// copied.
//
// The module measures formaldehyde (HCHO) with an electrochemical cell and
// relative humidity and temperature with an on-board SHT sensor (datasheet
// sections 1 and 3.2).
//
// Interface select (datasheet 2.5, I2C note 1). SEL floating or high selects
// UART. SEL pulled to GND before or at power up selects I2C. That wiring is
// the caller's. The datasheet recommends UART for cables longer than 20 cm
// (2.5). The I2C note asks for I2C cables as short as possible, under 10 cm,
// or well shielded, and recommends UART whenever possible (I2C note section
// 1). It also calls the I2C interface preliminary, for R&D only, subject to
// change and only lightly tested.
//
// I2C (I2C note 2). Address 0x5D, standard mode up to 100 kHz. A command is
// a 16-bit id sent MSB first with no CRC. Every data word is two bytes, MSB
// first, followed by a CRC-8 (sensirion_crc.h). Before reading measured
// values or the device marking, wait 5 ms after the command (2.4.2).
//
// UART (datasheet 4). 115200 baud, 8 data bits, no parity, 1 stop bit, with
// Sensirion's SHDLC framing. Sfa30Uart encodes the requests and
// Sfa30UartParser takes reply bytes one at a time.

#include "embedded_sensor_codecs/sensirion_crc.h"
#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs {

// One callback call is one whole I2C transaction to a 7-bit address. `write`
// sends `data` after the address header and `read` fills all of `data`. Both
// return false on any NACK or bus error, and `read` also returns false when
// it got fewer bytes than asked. `delay_ms` blocks the calling task.
struct Sfa30Io {
  void *context = nullptr;
  bool (*write)(void *context, std::uint8_t address,
                std::span<const std::uint8_t> data) = nullptr;
  bool (*read)(void *context, std::uint8_t address,
               std::span<std::uint8_t> data) = nullptr;
  void (*delay_ms)(void *context, std::uint32_t milliseconds) = nullptr;
};

// Family members. The numbers are stored by consumers and never change. 0 is
// reserved for unknown and is never a member.
enum class Sfa30Variant : std::uint8_t {
  Sfa30 = 1,
};

[[nodiscard]] constexpr std::string_view
sfa30_variant_name(Sfa30Variant variant) noexcept {
  switch (variant) {
  case Sfa30Variant::Sfa30:
    return "sfa30";
  }
  return "unknown";
}

// Why an SFA30 call failed. Success is the value side of std::expected.
enum class [[nodiscard]] Sfa30Error : std::uint8_t {
  IoUnset = 1,   // a callback is missing, no bus traffic at all
  WriteNack = 2, // the command write failed, sensor busy or absent
  ReadNack = 3,  // the response read failed or came back short
  Crc = 4,       // a received I2C word failed its CRC-8
  // The device marking holds a byte outside printable ASCII, has no NUL
  // within its 32 bytes, or is empty.
  BadText = 5,
  WrongCommand = 6, // a UART reply that echoes another command
  // A UART reply whose state byte has the error flag or an execution error
  // code other than 0x20. The frame keeps the state byte.
  DeviceError = 7,
  // UART state 0x20, no measurement data yet (datasheet table 11 and 4.3.3).
  NoData = 8,
  BadLength = 9, // a UART reply with a data length the command never sends
  // A UART reply from a slave address other than 0. The SFA30 address is
  // always 0 (datasheet 4.2).
  WrongAddress = 10,
};

[[nodiscard]] constexpr const char *
sfa30_error_name(Sfa30Error error) noexcept {
  switch (error) {
  case Sfa30Error::IoUnset:
    return "io-unset";
  case Sfa30Error::WriteNack:
    return "write-nack";
  case Sfa30Error::ReadNack:
    return "read-nack";
  case Sfa30Error::Crc:
    return "crc";
  case Sfa30Error::BadText:
    return "bad-text";
  case Sfa30Error::WrongCommand:
    return "wrong-command";
  case Sfa30Error::DeviceError:
    return "device-error";
  case Sfa30Error::NoData:
    return "no-data";
  case Sfa30Error::BadLength:
    return "bad-length";
  case Sfa30Error::WrongAddress:
    return "wrong-address";
  }
  return "unknown";
}

// Which fields of Sfa30Values a member fills.
struct Sfa30Capabilities {
  bool hcho_ppb = false;
  bool relative_humidity_percent = false;
  bool temperature_c = false;
};

[[nodiscard]] constexpr Sfa30Capabilities
sfa30_capabilities(Sfa30Variant variant) noexcept {
  switch (variant) {
  case Sfa30Variant::Sfa30:
    return {.hcho_ppb = true,
            .relative_humidity_percent = true,
            .temperature_c = true};
  }
  return {};
}

// Measured values, the same three signed 16-bit words over I2C (I2C note
// 2.6.3) and UART (datasheet 4.3.3). HCHO is raw / 5 in ppb, RH raw / 100 in
// %RH and T raw / 200 in C. The datasheets define no invalid value, so every
// field is filled after a good read. The HCHO output reads 0 for the first
// 10 s after power up (datasheet 3.3, Sfa30::kHchoSuppressedMs). That is a
// real zero from the device, so treating it as missing is caller policy.
// `raw` keeps the words in reply order.
struct Sfa30Values {
  std::array<std::int16_t, 3> raw{};
  std::optional<float> hcho_ppb;
  std::optional<float> relative_humidity_percent;
  std::optional<float> temperature_c;
};

// The device marking, the string on the module's 2D bar code. The module
// sends it as a C string of at most 32 bytes with its NUL, so up to 31
// printable ASCII characters (datasheet 4.3.4, I2C note 2.6.4). `chars` is
// always NUL terminated.
struct Sfa30Text {
  std::array<char, 33> chars{};
  std::size_t size = 0;
  [[nodiscard]] constexpr std::string_view view() const noexcept {
    return {chars.data(), size};
  }
  [[nodiscard]] constexpr const char *c_str() const noexcept {
    return chars.data();
  }
};

// What identify() found. The SFA30 reports only its marking, no product
// name or firmware version (I2C note 2.6, datasheet table 12). The family
// has one member, so a valid marking means Sfa30. A future module that
// answers the same commands could not be told apart.
struct Sfa30Identity {
  Sfa30Variant variant = Sfa30Variant::Sfa30;
  Sfa30Text marking;
};

// Shared by the I2C and UART paths.
namespace sfa30_detail {

[[nodiscard]] constexpr Sfa30Values
decode_values(const std::array<std::int16_t, 3> &raw) noexcept {
  return Sfa30Values{
      .raw = raw,
      .hcho_ppb = static_cast<float>(raw[0]) / 5.0f,
      .relative_humidity_percent = static_cast<float>(raw[1]) / 100.0f,
      .temperature_c = static_cast<float>(raw[2]) / 200.0f};
}

// A C string of up to 32 bytes with its NUL. It must hold at least one
// printable character before the NUL. Bytes after the NUL are padding and
// ignored.
[[nodiscard]] constexpr std::expected<Sfa30Text, Sfa30Error>
decode_text(std::span<const std::uint8_t> bytes) noexcept {
  Sfa30Text text;
  for (const std::uint8_t byte : bytes) {
    if (byte == 0) {
      if (text.size == 0)
        return std::unexpected(Sfa30Error::BadText);
      return text;
    }
    if (byte < 0x20 || byte > 0x7E || text.size == 32)
      return std::unexpected(Sfa30Error::BadText);
    text.chars[text.size++] = static_cast<char>(byte);
  }
  return std::unexpected(Sfa30Error::BadText);
}

} // namespace sfa30_detail

// One I2C command id and its wait before the read, in milliseconds.
struct Sfa30Command {
  std::uint16_t id = 0;
  std::uint16_t wait_ms = 0;
};

class Sfa30 {
public:
  // I2C note 2.1 and 2.3.
  static constexpr std::array<std::uint8_t, 1> kAddresses{0x5D};
  static constexpr std::uint8_t kAddress = kAddresses[0];
  static constexpr std::uint32_t kMaxI2cHz = 100000;

  // Datasheet 3.3. The HCHO output is 0 for the first 10 s after power up.
  // RH and T are available at once.
  static constexpr std::uint32_t kHchoSuppressedMs = 10000;
  // Datasheet 3.1 and table 5. One measurement every 0.5 s (update rate 1.8
  // to 2.2 Hz). No result in the first 0.5 s after a start.
  static constexpr std::uint32_t kUpdateIntervalMs = 500;
  static constexpr std::uint32_t kFirstResultMs = 500;
  // Datasheet table 5. Read out every 0.5 s to 60 s, typically 1 s. Each
  // read returns the mean of the measurements since the last read, then an
  // exponential average with a factor of 0.0167 once that span passes 60 s
  // (3.1).
  static constexpr std::uint32_t kMinReadIntervalMs = 500;
  static constexpr std::uint32_t kReadIntervalMs = 1000;
  static constexpr std::uint32_t kMaxReadIntervalMs = 60000;
  // I2C note 2.4.2. Recommended wait between a read command and the read,
  // with margin.
  static constexpr std::uint32_t kI2cReadWaitMs = 5;
  // The datasheet and the I2C note give no execution time for start, stop
  // and reset, and no time from power up or reset to the first command, so
  // this driver waits 0 ms after those commands.

  // I2C note 2.6.
  static constexpr Sfa30Command kStartMeasurement{.id = 0x0006, .wait_ms = 0};
  static constexpr Sfa30Command kStopMeasurement{.id = 0x0104, .wait_ms = 0};
  static constexpr Sfa30Command kReadMeasuredValues{.id = 0x0327,
                                                    .wait_ms = 5};
  static constexpr Sfa30Command kReadDeviceMarking{.id = 0xD060,
                                                   .wait_ms = 5};
  static constexpr Sfa30Command kDeviceReset{.id = 0xD304, .wait_ms = 0};

  explicit constexpr Sfa30(const Sfa30Io &io) noexcept : io_(io) {}

  // Reads the device marking only, one write of 0xD060, a 5 ms wait and one
  // 48-byte read. It touches no setting and works in any mode.
  //
  // Other devices at 0x5D. An ST LPS22HB or LPS25HB pressure sensor at 0x5D
  // takes the write as data 0x60 for sub-address 0xD0, which is register
  // 0x50 with auto increment. Neither register map lists 0x50 (LPS22HB
  // DocID027083 Rev 6 section 8 ends at 0x33, LPS25HB DocID027112 Rev 4
  // section 7 ends at 0x3A), and both say an unlisted address must not be
  // accessed and that writing a reserved register may cause permanent
  // damage. Never call identify() on a bus where any ST LPS barometer may
  // sit at 0x5D. These parts strap to 0x5C or 0x5D. Only the LPS22HB and
  // LPS25HB were checked, and other LPS parts are assumed to share the
  // hazard. MPR121 touch controllers and GT911 touch controllers can also
  // use 0x5D, and their datasheets were not checked.
  [[nodiscard]] std::expected<Sfa30Identity, Sfa30Error> identify() noexcept {
    const auto marking = device_marking();
    if (!marking)
      return std::unexpected(marking.error());
    return Sfa30Identity{.variant = Sfa30Variant::Sfa30, .marking = *marking};
  }

  // The marking string, 32 characters with CRCs in 48 bytes (I2C note
  // 2.6.4).
  [[nodiscard]] std::expected<Sfa30Text, Sfa30Error> device_marking() noexcept {
    const auto words = read_words<16>(kReadDeviceMarking);
    if (!words)
      return std::unexpected(words.error());
    return decode_marking(*words);
  }

  // Idle mode to continuous measurement (I2C note 2.6.1).
  [[nodiscard]] std::expected<void, Sfa30Error> start_measurement() noexcept {
    return send(kStartMeasurement);
  }

  // Back to idle mode (I2C note 2.6.2).
  [[nodiscard]] std::expected<void, Sfa30Error> stop_measurement() noexcept {
    return send(kStopMeasurement);
  }

  // The averaged values since the last read (I2C note 2.6.3, datasheet 3.1).
  [[nodiscard]] std::expected<Sfa30Values, Sfa30Error>
  read_measured_values() noexcept {
    const auto words = read_words<3>(kReadMeasuredValues);
    if (!words)
      return std::unexpected(words.error());
    return decode_values(*words);
  }

  // Same state as after power up (I2C note 2.6.5).
  [[nodiscard]] std::expected<void, Sfa30Error> device_reset() noexcept {
    return send(kDeviceReset);
  }

  // The two command bytes, MSB first.
  [[nodiscard]] static constexpr std::array<std::uint8_t, 2>
  encode_command(std::uint16_t command) noexcept {
    return {static_cast<std::uint8_t>(command >> 8),
            static_cast<std::uint8_t>(command & 0xFFu)};
  }

  // N received words of 3 bytes each, MSB, LSB and CRC.
  template <std::size_t N>
  [[nodiscard]] static constexpr std::expected<std::array<std::uint16_t, N>,
                                               Sfa30Error>
  decode_words(std::span<const std::uint8_t, N * 3> bytes) noexcept {
    std::array<std::uint16_t, N> words{};
    for (std::size_t i = 0; i < N; ++i) {
      const std::array<std::uint8_t, 2> data{bytes[i * 3], bytes[i * 3 + 1]};
      if (sensirion_crc8(data) != bytes[i * 3 + 2])
        return std::unexpected(Sfa30Error::Crc);
      words[i] = static_cast<std::uint16_t>((data[0] << 8) | data[1]);
    }
    return words;
  }

  // Three two's complement words, HCHO, RH and T (I2C note 2.6.3).
  [[nodiscard]] static constexpr Sfa30Values
  decode_values(const std::array<std::uint16_t, 3> &words) noexcept {
    return sfa30_detail::decode_values(
        {static_cast<std::int16_t>(words[0]),
         static_cast<std::int16_t>(words[1]),
         static_cast<std::int16_t>(words[2])});
  }

  // Two characters per word, MSB first, NUL terminated and NUL padded.
  [[nodiscard]] static constexpr std::expected<Sfa30Text, Sfa30Error>
  decode_marking(const std::array<std::uint16_t, 16> &words) noexcept {
    std::array<std::uint8_t, 32> bytes{};
    for (std::size_t i = 0; i < words.size(); ++i) {
      bytes[i * 2] = static_cast<std::uint8_t>(words[i] >> 8);
      bytes[i * 2 + 1] = static_cast<std::uint8_t>(words[i] & 0xFFu);
    }
    return sfa30_detail::decode_text(bytes);
  }

private:
  [[nodiscard]] constexpr bool io_ready() const noexcept {
    return io_.write != nullptr && io_.read != nullptr &&
           io_.delay_ms != nullptr;
  }

  [[nodiscard]] std::expected<void, Sfa30Error>
  send(Sfa30Command command) noexcept {
    if (!io_ready())
      return std::unexpected(Sfa30Error::IoUnset);
    if (!io_.write(io_.context, kAddress, encode_command(command.id)))
      return std::unexpected(Sfa30Error::WriteNack);
    if (command.wait_ms != 0)
      io_.delay_ms(io_.context, command.wait_ms);
    return {};
  }

  template <std::size_t N>
  [[nodiscard]] std::expected<std::array<std::uint16_t, N>, Sfa30Error>
  read_words(Sfa30Command command) noexcept {
    if (const auto sent = send(command); !sent)
      return std::unexpected(sent.error());
    std::array<std::uint8_t, N * 3> bytes{};
    if (!io_.read(io_.context, kAddress, bytes))
      return std::unexpected(Sfa30Error::ReadNack);
    return decode_words<N>(std::span<const std::uint8_t, N * 3>(bytes));
  }

  Sfa30Io io_;
};

// One SHDLC request with up to N data bytes, after byte stuffing. Every
// content byte may double, so the buffer holds 2 * (N + 4) bytes plus the
// two flags.
template <std::size_t N> struct Sfa30UartRequest {
  std::array<std::uint8_t, 2 + 2 * (N + 4)> bytes{};
  std::size_t size = 0;
  [[nodiscard]] constexpr std::span<const std::uint8_t> view() const noexcept {
    return {bytes.data(), size};
  }
};

// One SHDLC reply (MISO frame, datasheet 4.2) after unstuffing, with a good
// checksum and a length byte that matches its data.
struct Sfa30UartFrame {
  std::uint8_t address = 0;
  std::uint8_t command = 0;
  std::uint8_t state = 0;
  std::uint8_t length = 0;
  std::array<std::uint8_t, 255> data{};
  [[nodiscard]] constexpr std::span<const std::uint8_t> view() const noexcept {
    return {data.data(), length};
  }
};

// SHDLC request encoders and reply decoders for the SFA30 UART interface,
// datasheet 4.2 and 4.3.
class Sfa30Uart {
public:
  static constexpr std::uint32_t kBaud = 115200;
  static constexpr std::uint8_t kFlag = 0x7E;
  static constexpr std::uint8_t kEscape = 0x7D;
  // The slave address is always 0 (datasheet 4.2).
  static constexpr std::uint8_t kSlaveAddress = 0x00;

  // Commands, datasheet table 12, and the subcommand bytes of 4.3.
  static constexpr std::uint8_t kStartMeasurement = 0x00;
  static constexpr std::uint8_t kStopMeasurement = 0x01;
  static constexpr std::uint8_t kReadMeasuredValues = 0x03;
  static constexpr std::uint8_t kReadDeviceInformation = 0xD0;
  static constexpr std::uint8_t kDeviceReset = 0xD3;
  static constexpr std::uint8_t kStartSubcommand = 0x00;
  static constexpr std::uint8_t kReadValuesSubcommand = 0x02;
  static constexpr std::uint8_t kDeviceMarkingSubcommand = 0x06;

  // State byte, datasheet figure 5 and table 11. Bit 7 flags a general
  // device error, bits 6 to 0 hold the execution error code.
  static constexpr std::uint8_t kStateErrorFlag = 0x80;
  static constexpr std::uint8_t kStateCodeMask = 0x7F;
  static constexpr std::uint8_t kCodeWrongLength = 0x01;
  static constexpr std::uint8_t kCodeUnknownCommand = 0x02;
  static constexpr std::uint8_t kCodeNoAccess = 0x03;
  static constexpr std::uint8_t kCodeIllegalParameter = 0x04;
  static constexpr std::uint8_t kCodeNoData = 0x20;
  static constexpr std::uint8_t kCodeNotAllowedNow = 0x43;
  static constexpr std::uint8_t kCodeInternal = 0x44;
  static constexpr std::uint8_t kCodeGeneral = 0x7F;

  // The inverted low byte of the sum of every byte between the flags,
  // before stuffing (datasheet 4.2). The datasheet example, address 0,
  // command 0, length 2 and data 0x01 0x01, gives 0xFB.
  [[nodiscard]] static constexpr std::uint8_t
  checksum(std::span<const std::uint8_t> content) noexcept {
    std::uint32_t sum = 0;
    for (const std::uint8_t byte : content)
      sum += byte;
    return static_cast<std::uint8_t>(~sum & 0xFFu);
  }

  // A MOSI frame for `command` with N data bytes, stuffed and framed
  // (datasheet 4.2, table 9). The length byte allows 0 to 255 data bytes
  // (figure 3), so a longer payload does not compile.
  template <std::size_t N>
    requires(N <= 255)
  [[nodiscard]] static constexpr Sfa30UartRequest<N>
  encode(std::uint8_t command, const std::array<std::uint8_t, N> &data) noexcept {
    std::array<std::uint8_t, N + 4> content{};
    content[0] = kSlaveAddress;
    content[1] = command;
    content[2] = static_cast<std::uint8_t>(N);
    for (std::size_t i = 0; i < N; ++i)
      content[3 + i] = data[i];
    content[N + 3] =
        checksum(std::span<const std::uint8_t>(content.data(), N + 3));
    Sfa30UartRequest<N> request;
    request.bytes[request.size++] = kFlag;
    for (const std::uint8_t byte : content) {
      if (needs_stuffing(byte)) {
        request.bytes[request.size++] = kEscape;
        request.bytes[request.size++] = static_cast<std::uint8_t>(byte ^ 0x20u);
      } else {
        request.bytes[request.size++] = byte;
      }
    }
    request.bytes[request.size++] = kFlag;
    return request;
  }

  // Datasheet 4.3.1. 0x7E 0x00 0x00 0x01 0x00 0xFE 0x7E.
  [[nodiscard]] static constexpr Sfa30UartRequest<1>
  start_measurement() noexcept {
    return encode(kStartMeasurement,
                  std::array<std::uint8_t, 1>{kStartSubcommand});
  }
  // Datasheet 4.3.2. 0x7E 0x00 0x01 0x00 0xFE 0x7E.
  [[nodiscard]] static constexpr Sfa30UartRequest<0>
  stop_measurement() noexcept {
    return encode(kStopMeasurement, std::array<std::uint8_t, 0>{});
  }
  // Datasheet 4.3.3. 0x7E 0x00 0x03 0x01 0x02 0xF9 0x7E.
  [[nodiscard]] static constexpr Sfa30UartRequest<1>
  read_measured_values() noexcept {
    return encode(kReadMeasuredValues,
                  std::array<std::uint8_t, 1>{kReadValuesSubcommand});
  }
  // Datasheet 4.3.4. 0x7E 0x00 0xD0 0x01 0x06 0x28 0x7E. This is the UART
  // identify request. It reads only and works in any mode.
  [[nodiscard]] static constexpr Sfa30UartRequest<1>
  read_device_marking() noexcept {
    return encode(kReadDeviceInformation,
                  std::array<std::uint8_t, 1>{kDeviceMarkingSubcommand});
  }
  // Datasheet 4.3.5. 0x7E 0x00 0xD3 0x00 0x2C 0x7E. The module resets after
  // it sends the reply.
  [[nodiscard]] static constexpr Sfa30UartRequest<0> device_reset() noexcept {
    return encode(kDeviceReset, std::array<std::uint8_t, 0>{});
  }

  // A reply with no data, to start, stop or reset.
  [[nodiscard]] static constexpr std::expected<void, Sfa30Error>
  check_ack(const Sfa30UartFrame &frame, std::uint8_t command) noexcept {
    if (const auto ok = check_reply(frame, command); !ok)
      return std::unexpected(ok.error());
    if (frame.length != 0)
      return std::unexpected(Sfa30Error::BadLength);
    return {};
  }

  // Reply to read_measured_values(), 6 data bytes, each value MSB first
  // (datasheet 4.3.3). NoData before the first measurement after a start.
  [[nodiscard]] static constexpr std::expected<Sfa30Values, Sfa30Error>
  decode_values(const Sfa30UartFrame &frame) noexcept {
    if (const auto ok = check_reply(frame, kReadMeasuredValues); !ok)
      return std::unexpected(ok.error());
    if (frame.length != 6)
      return std::unexpected(Sfa30Error::BadLength);
    std::array<std::int16_t, 3> raw{};
    for (std::size_t i = 0; i < raw.size(); ++i)
      raw[i] = static_cast<std::int16_t>(
          static_cast<std::uint16_t>((frame.data[i * 2] << 8) |
                                     frame.data[i * 2 + 1]));
    return sfa30_detail::decode_values(raw);
  }

  // Reply to read_device_marking(), a C string of up to 32 bytes with its
  // NUL (datasheet 4.3.4).
  [[nodiscard]] static constexpr std::expected<Sfa30Text, Sfa30Error>
  decode_marking(const Sfa30UartFrame &frame) noexcept {
    if (const auto ok = check_reply(frame, kReadDeviceInformation); !ok)
      return std::unexpected(ok.error());
    if (frame.length == 0 || frame.length > 32)
      return std::unexpected(Sfa30Error::BadLength);
    return sfa30_detail::decode_text(frame.view());
  }

  // The UART identify result from the reply to read_device_marking(). The
  // UART link is point to point, so no other device sees the request.
  [[nodiscard]] static constexpr std::expected<Sfa30Identity, Sfa30Error>
  identify(const Sfa30UartFrame &frame) noexcept {
    const auto marking = decode_marking(frame);
    if (!marking)
      return std::unexpected(marking.error());
    return Sfa30Identity{.variant = Sfa30Variant::Sfa30, .marking = *marking};
  }

  // Bytes that table 9 replaces with 0x7D and the byte XOR 0x20.
  [[nodiscard]] static constexpr bool needs_stuffing(std::uint8_t byte) noexcept {
    return byte == 0x7E || byte == 0x7D || byte == 0x11 || byte == 0x13;
  }

private:
  [[nodiscard]] static constexpr std::expected<void, Sfa30Error>
  check_reply(const Sfa30UartFrame &frame, std::uint8_t command) noexcept {
    if (frame.address != kSlaveAddress)
      return std::unexpected(Sfa30Error::WrongAddress);
    if (frame.command != command)
      return std::unexpected(Sfa30Error::WrongCommand);
    if (frame.state == kCodeNoData)
      return std::unexpected(Sfa30Error::NoData);
    if (frame.state != 0)
      return std::unexpected(Sfa30Error::DeviceError);
    return {};
  }
};

// Streaming SHDLC reply parser, datasheet 4.2. It takes split and
// concatenated frames, removes byte stuffing, checks the length byte and
// the checksum, skips bytes before the first flag, and resynchronizes on the
// next 0x7E after a bad frame. A 0x7E right after another one is taken as
// the start of the next frame, so the stop flag of one reply and the start
// flag of the next need no gap. No heap, about 265 bytes of state.
class Sfa30UartParser {
public:
  // Feeds one byte. Returns the frame on the stop flag of a good frame, and
  // nothing on every other byte.
  [[nodiscard]] constexpr std::optional<Sfa30UartFrame>
  push(std::uint8_t byte) noexcept {
    if (byte == Sfa30Uart::kFlag) {
      std::optional<Sfa30UartFrame> frame;
      if (in_frame_ && (used_ != 0 || escape_))
        frame = finish();
      in_frame_ = true;
      used_ = 0;
      escape_ = false;
      return frame;
    }
    if (!in_frame_)
      return std::nullopt;
    if (escape_) {
      escape_ = false;
      switch (byte) {
      case 0x5E:
      case 0x5D:
      case 0x31:
      case 0x33:
        return append(static_cast<std::uint8_t>(byte ^ 0x20u));
      default:
        return drop();
      }
    }
    if (byte == Sfa30Uart::kEscape) {
      escape_ = true;
      return std::nullopt;
    }
    // Table 9 says 0x11 and 0x13 are always stuffed inside a frame.
    if (byte == 0x11 || byte == 0x13)
      return drop();
    return append(byte);
  }

  // Frames dropped for a bad checksum, and for bad stuffing, a length byte
  // that does not match, too few bytes or too many.
  [[nodiscard]] constexpr std::uint32_t checksum_failures() const noexcept {
    return checksum_failures_;
  }
  [[nodiscard]] constexpr std::uint32_t framing_failures() const noexcept {
    return framing_failures_;
  }

private:
  // Address, command, state, length, up to 255 data bytes and the checksum.
  static constexpr std::size_t kHeaderBytes = 4;
  static constexpr std::size_t kCapacity = kHeaderBytes + 255 + 1;

  [[nodiscard]] constexpr std::optional<Sfa30UartFrame>
  append(std::uint8_t byte) noexcept {
    if (used_ == kCapacity)
      return drop();
    buffer_[used_++] = byte;
    return std::nullopt;
  }

  // Counts a framing failure and ignores bytes until the next flag.
  [[nodiscard]] constexpr std::optional<Sfa30UartFrame> drop() noexcept {
    ++framing_failures_;
    in_frame_ = false;
    used_ = 0;
    escape_ = false;
    return std::nullopt;
  }

  [[nodiscard]] constexpr std::optional<Sfa30UartFrame> finish() noexcept {
    if (escape_ || used_ < kHeaderBytes + 1 ||
        used_ != kHeaderBytes + buffer_[3] + 1) {
      ++framing_failures_;
      return std::nullopt;
    }
    const std::size_t content = used_ - 1;
    if (Sfa30Uart::checksum(std::span<const std::uint8_t>(
            buffer_.data(), content)) != buffer_[content]) {
      ++checksum_failures_;
      return std::nullopt;
    }
    Sfa30UartFrame frame{.address = buffer_[0],
                         .command = buffer_[1],
                         .state = buffer_[2],
                         .length = buffer_[3],
                         .data = {}};
    for (std::size_t i = 0; i < frame.length; ++i)
      frame.data[i] = buffer_[kHeaderBytes + i];
    return frame;
  }

  std::array<std::uint8_t, kCapacity> buffer_{};
  std::size_t used_ = 0;
  bool in_frame_ = false;
  bool escape_ = false;
  std::uint32_t checksum_failures_ = 0;
  std::uint32_t framing_failures_ = 0;
};

} // namespace embedded_sensor_codecs
