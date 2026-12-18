#pragma once

// Senseair S8 CO2 sensor over UART Modbus RTU, header only and transport
// agnostic. Written from Senseair TDE2067 "Modbus on Senseair S8", revision
// 3, and checked against revision 6 (2023), the current copy Senseair
// hosts. Sections cited here are the same in both. Also from the Senseair
// S8 LP product specification PSP0126, revision 17 (2024),
// and the Modbus over Serial Line specification V1.02 (2006) for the CRC.
// No Senseair or Modbus library code is copied.
//
// Serial line (TDE2067 section 2). 9600 baud, 8 data bits, no parity. The
// sensor receives with 1 stop bit and sends 2, so a host UART set to 8N1
// reads it. Modbus RTU only, no ASCII mode.
//
// Framing. A Modbus RTU frame is delimited by 3.5 character times of
// silence (TDE2067 section 2, Modbus over Serial Line 2.5.1.1). The parser
// below also finds frames by their content, so a lost byte costs one frame.
// A board that sees a gap of kFrameGapUs or more should still call reset()
// before the next byte.
//
// Address (TDE2067 4.2 table 4). 1 to 247 address one sensor. 0,
// broadcast, is not implemented. 254 (0xFE) is "any sensor", and table 4
// note 2 says of it "So that this address is for production / test
// purposes only. It must not be used in the installed network." Every
// TDE2067 appendix A example still uses it, for a single sensor. The 0xFE
// default of every encoder and of the parser is a choice of this library,
// not a Senseair rule. It suits one S8 alone on a dedicated UART. A board
// with more than one sensor on the line, or that follows note 2 to the
// letter, sets the sensor address and passes it to every call.

#include "embedded_sensor_codecs/version.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace embedded_sensor_codecs {

// The Modbus RTU CRC-16, Modbus over Serial Line V1.02 section 6.2.2.
// Register preloaded with 0xFFFF, reflected polynomial 0xA001, no final XOR.
// It goes on the wire low byte first.
[[nodiscard]] constexpr std::uint16_t
modbus_rtu_crc16(std::span<const std::uint8_t> bytes) noexcept {
  std::uint16_t crc = 0xFFFF;
  for (const std::uint8_t byte : bytes) {
    crc = static_cast<std::uint16_t>(crc ^ byte);
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 1u) != 0 ? static_cast<std::uint16_t>((crc >> 1) ^ 0xA001u)
                            : static_cast<std::uint16_t>(crc >> 1);
    }
  }
  return crc;
}

// Why a reply could not be used. Success is the value side of
// std::expected.
enum class [[nodiscard]] SenseairS8Error : std::uint8_t {
  // The sensor answered with a Modbus exception, see exception_code
  Exception = 1,
  // The reply has a good CRC but is not the answer to the request asked
  // about, another function, register count or register
  UnexpectedReply = 2,
  OutOfRange = 3, // an argument outside the documented range
};

[[nodiscard]] constexpr const char *
senseair_s8_error_name(SenseairS8Error error) noexcept {
  switch (error) {
  case SenseairS8Error::Exception:
    return "exception";
  case SenseairS8Error::UnexpectedReply:
    return "unexpected-reply";
  case SenseairS8Error::OutOfRange:
    return "out-of-range";
  }
  return "unknown";
}

// The family member. The numbers never change once released. 0 is never
// used, the OpenSensor firmware keeps it for unknown.
enum class SenseairS8Variant : std::uint8_t {
  S8 = 1,
};

// What the sensor measures, PSP0126 table 1.
struct SenseairS8Capabilities {
  bool co2_ppm = false;
  // Upper end of the measurement range, PSP0126. Accuracy is specified up
  // to 2500 ppm, see kSpecifiedMaxPpm.
  std::uint16_t max_ppm = 0;
};

struct SenseairS8VariantInfo {
  SenseairS8Variant variant = SenseairS8Variant::S8;
  std::string_view name;
  SenseairS8Capabilities capabilities;
};

// Input registers 26 to 31, TDE2067 table 2 and its notes 3 to 5.
//
// Senseair publishes no Sensor Type ID value for the S8 in any document
// found, so identify() cannot check it. The variant is S8 because the
// register map is the S8 map, which other Senseair sensors may share. The
// TDE2067 appendix A examples warn that a future S8 model may scale CO2 by
// 10, with no way named to tell it apart. Keep sensor_type_id with every
// record so a later reader can. TDE2067 revision 6 appendix B table 6
// lists IR26 to IR31 as reserved on the aSENSE and the K30.
struct SenseairS8Identity {
  SenseairS8Variant variant = SenseairS8Variant::S8;
  std::uint32_t sensor_type_id = 0; // 3 bytes, IR26 low byte and IR27
  std::uint16_t memory_map_version = 0;
  std::uint8_t firmware_main = 0;  // IR29 high byte
  std::uint8_t firmware_sub = 0;   // IR29 low byte
  std::uint32_t serial_number = 0; // IR30 and IR31
};

// Meter status, input register 1, PSP0126 table 6 and TDE2067 table 2.
// Several bits may be set at once. Only out of range clears itself, the
// others stay until a power cycle or a UART overwrite (PSP0126).
enum class SenseairS8Status : std::uint16_t {
  FatalError = 1u << 0,
  OffsetRegulationError = 1u << 1,
  AlgorithmError = 1u << 2,
  OutputError = 1u << 3,
  SelfDiagnosticsError = 1u << 4,
  OutOfRange = 1u << 5,
  MemoryError = 1u << 6,
};

// Input registers 1 to 4, TDE2067 table 2. The documents define no invalid
// CO2 value and do not say whether the reading holds while an error bit is
// set, so co2_ppm is always filled from a decoded reply and the caller
// judges it by meter_status. The raw words are kept for provenance.
struct SenseairS8Values {
  std::array<std::uint16_t, 4> raw{};
  std::uint16_t meter_status = 0;
  std::uint16_t output_status = 0;
  std::optional<std::uint16_t> co2_ppm;
};

// What a reply frame is.
enum class SenseairS8ReplyKind : std::uint8_t {
  Registers = 1, // function 0x03 or 0x04, `registers` holds the values
  WriteEcho = 2, // function 0x06, registers[0] address, registers[1] value
  Exception = 3, // function | 0x80, see exception_code
};

// One reply frame with a good CRC.
struct SenseairS8Reply {
  SenseairS8ReplyKind kind = SenseairS8ReplyKind::Registers;
  std::uint8_t address = 0;
  std::uint8_t function = 0; // without the 0x80 exception bit
  std::uint8_t exception_code = 0;
  std::uint8_t register_count = 0;
  std::array<std::uint16_t, 8> registers{};
};

// A read or write request frame, always 8 bytes.
using SenseairS8Frame = std::array<std::uint8_t, 8>;

class SenseairS8 {
public:
  // TDE2067 section 2.
  static constexpr std::uint32_t kBaud = 9600;
  // 3.5 characters of 11 bits at 9600 baud, rounded up.
  static constexpr std::uint32_t kFrameGapUs = 4011;
  // TDE2067 section 5 table 5. The sensor answers within 180 ms.
  static constexpr std::uint32_t kResponseTimeoutMs = 180;
  // PSP0126 table 1. Warm-up under 60 s and a new reading every 4 s.
  static constexpr std::uint32_t kWarmUpMs = 60000;
  static constexpr std::uint32_t kMeasurementIntervalMs = 4000;
  static constexpr std::uint16_t kMaxPpm = 10000;
  static constexpr std::uint16_t kSpecifiedMaxPpm = 2500;
  // TDE2067 appendix A. Wait at least 2 s, one lamp cycle, after a
  // calibration command before reading the acknowledgement register.
  static constexpr std::uint32_t kCalibrationWaitMs = 2000;

  // TDE2067 4.2 table 4. Production and test only per its note 2, the
  // default here is a project choice, see the top of this file.
  static constexpr std::uint8_t kAnySensorAddress = 0xFE;
  static constexpr std::uint8_t kMinAddress = 1;
  static constexpr std::uint8_t kMaxAddress = 247;

  // TDE2067 section 6.
  static constexpr std::uint8_t kReadHoldingRegisters = 0x03;
  static constexpr std::uint8_t kReadInputRegisters = 0x04;
  static constexpr std::uint8_t kWriteSingleRegister = 0x06;
  static constexpr std::uint8_t kExceptionBit = 0x80;
  // Modbus exception codes the sensor sends, TDE2067 section 6.
  static constexpr std::uint8_t kIllegalFunction = 0x01;
  static constexpr std::uint8_t kIllegalDataAddress = 0x02;
  static constexpr std::uint8_t kIllegalDataValue = 0x03;

  // TDE2067 section 3. The sensor buffer reads at most 6 registers in one
  // command, although section 6 only refuses more than 8.
  static constexpr std::uint8_t kMaxReadRegisters = 6;
  // TDE2067 section 6. A reply never carries more than 8 registers.
  static constexpr std::uint8_t kMaxReplyRegisters = 8;
  // Register addresses are register number - 1, TDE2067 tables 2 and 3.
  static constexpr std::uint16_t kMaxRegisterAddress = 0x1F;

  // Input registers, TDE2067 table 2.
  static constexpr std::uint16_t kMeterStatus = 0;       // IR1
  static constexpr std::uint16_t kAlarmStatus = 1;       // IR2, reserved
  static constexpr std::uint16_t kOutputStatus = 2;      // IR3
  static constexpr std::uint16_t kSpaceCo2 = 3;          // IR4
  static constexpr std::uint16_t kPwmOutput = 21;        // IR22
  static constexpr std::uint16_t kSensorTypeIdHigh = 25; // IR26 to IR31
  // Holding registers, TDE2067 table 3.
  static constexpr std::uint16_t kAcknowledgement = 0; // HR1
  static constexpr std::uint16_t kSpecialCommand = 1;  // HR2, write only
  static constexpr std::uint16_t kAbcPeriod = 31;      // HR32, hours
  // Special command register values, TDE2067 table 3.
  static constexpr std::uint16_t kBackgroundCalibration = 0x7C06;
  static constexpr std::uint16_t kZeroCalibration = 0x7C07;
  // Acknowledgement register bits CI6 and CI7, TDE2067 table 3.
  static constexpr std::uint16_t kAckBackgroundCalibration = 1u << 5;
  static constexpr std::uint16_t kAckZeroCalibration = 1u << 6;

  static constexpr std::array<SenseairS8VariantInfo, 1> kVariants{{
      {.variant = SenseairS8Variant::S8,
       .name = "s8",
       .capabilities = {.co2_ppm = true, .max_ppm = kMaxPpm}},
  }};

  // Read `Count` input registers from `start`. 1 to 6 registers, checked
  // at build time, inside the 32-register map.
  template <std::uint8_t Count>
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_read_input_registers(std::uint8_t address,
                              std::uint16_t start) noexcept {
    static_assert(Count >= 1 && Count <= kMaxReadRegisters,
                  "senseair_s8_read_count must be 1 to 6, TDE2067 section 3");
    return encode_read(address, kReadInputRegisters, start, Count);
  }

  // Read `Count` holding registers from `start`, the same limits.
  template <std::uint8_t Count>
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_read_holding_registers(std::uint8_t address,
                                std::uint16_t start) noexcept {
    static_assert(Count >= 1 && Count <= kMaxReadRegisters,
                  "senseair_s8_read_count must be 1 to 6, TDE2067 section 3");
    return encode_read(address, kReadHoldingRegisters, start, Count);
  }

  // Write one holding register. The sensor echoes the request.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_write_register(std::uint8_t address, std::uint16_t reg,
                        std::uint16_t value) noexcept {
    if (!valid_address(address) || reg > kMaxRegisterAddress)
      return std::unexpected(SenseairS8Error::OutOfRange);
    return seal({address, kWriteSingleRegister,
                 static_cast<std::uint8_t>(reg >> 8),
                 static_cast<std::uint8_t>(reg & 0xFFu),
                 static_cast<std::uint8_t>(value >> 8),
                 static_cast<std::uint8_t>(value & 0xFFu), 0, 0});
  }

  // Input registers 1 to 4, meter status to CO2. TDE2067 appendix A.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_read_values(std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_read_input_registers<4>(address, kMeterStatus);
  }

  // Input register 4 alone, the CO2 reading. TDE2067 appendix A.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_read_co2(std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_read_input_registers<1>(address, kSpaceCo2);
  }

  // Input registers 26 to 31, 6 registers in one request. Read only.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_identify(std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_read_input_registers<6>(address, kSensorTypeIdHigh);
  }

  // Clears the acknowledgement register before a calibration, TDE2067
  // appendix A.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_clear_acknowledgement(
      std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_write_register(address, kAcknowledgement, 0);
  }

  // Background calibration, TDE2067 table 3 and appendix A. The sensor must
  // sit in fresh air, which PSP0126 takes as 400 ppm. Wait
  // kCalibrationWaitMs, then read the acknowledgement register and check
  // kAckBackgroundCalibration. The sensor may skip the calibration, for
  // example when the signal is unstable, and then the bit stays clear.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_background_calibration(
      std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_write_register(address, kSpecialCommand,
                                 kBackgroundCalibration);
  }

  // Zero calibration, which assumes 0 ppm, for example nitrogen. TDE2067
  // table 3. Check kAckZeroCalibration afterwards.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_zero_calibration(std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_write_register(address, kSpecialCommand, kZeroCalibration);
  }

  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_read_acknowledgement(
      std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_read_holding_registers<1>(address, kAcknowledgement);
  }

  // ABC period in hours. 0 suspends ABC and keeps its samples, TDE2067
  // table 3 note 4. The default is 8 days, PSP0126.
  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_set_abc_period_hours(
      std::uint16_t hours, std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_write_register(address, kAbcPeriod, hours);
  }

  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_read_abc_period(std::uint8_t address = kAnySensorAddress) noexcept {
    return encode_read_holding_registers<1>(address, kAbcPeriod);
  }

  // The reply to encode_identify().
  [[nodiscard]] static constexpr std::expected<SenseairS8Identity,
                                               SenseairS8Error>
  identify(const SenseairS8Reply &reply) noexcept {
    const auto regs = expect_registers(reply, kReadInputRegisters, 6);
    if (!regs)
      return std::unexpected(regs.error());
    const auto &r = reply.registers;
    return SenseairS8Identity{
        .variant = SenseairS8Variant::S8,
        .sensor_type_id =
            (static_cast<std::uint32_t>(r[0] & 0xFFu) << 16) | r[1],
        .memory_map_version = r[2],
        .firmware_main = static_cast<std::uint8_t>(r[3] >> 8),
        .firmware_sub = static_cast<std::uint8_t>(r[3] & 0xFFu),
        .serial_number = (static_cast<std::uint32_t>(r[4]) << 16) | r[5]};
  }

  // The reply to encode_read_values().
  [[nodiscard]] static constexpr std::expected<SenseairS8Values,
                                               SenseairS8Error>
  decode_values(const SenseairS8Reply &reply) noexcept {
    const auto regs = expect_registers(reply, kReadInputRegisters, 4);
    if (!regs)
      return std::unexpected(regs.error());
    const auto &r = reply.registers;
    return SenseairS8Values{.raw = {r[0], r[1], r[2], r[3]},
                            .meter_status = r[0],
                            .output_status = r[2],
                            .co2_ppm = r[3]};
  }

  // The reply to encode_read_co2(), with no status check.
  [[nodiscard]] static constexpr std::expected<std::uint16_t, SenseairS8Error>
  decode_co2_ppm(const SenseairS8Reply &reply) noexcept {
    const auto regs = expect_registers(reply, kReadInputRegisters, 1);
    if (!regs)
      return std::unexpected(regs.error());
    return reply.registers[0];
  }

  // The reply to a one-register holding read, the acknowledgement register
  // or the ABC period.
  [[nodiscard]] static constexpr std::expected<std::uint16_t, SenseairS8Error>
  decode_holding_register(const SenseairS8Reply &reply) noexcept {
    const auto regs = expect_registers(reply, kReadHoldingRegisters, 1);
    if (!regs)
      return std::unexpected(regs.error());
    return reply.registers[0];
  }

  // The echo of encode_write_register(address, reg, value).
  [[nodiscard]] static constexpr std::expected<void, SenseairS8Error>
  check_write_echo(const SenseairS8Reply &reply, std::uint16_t reg,
                   std::uint16_t value) noexcept {
    if (reply.kind == SenseairS8ReplyKind::Exception)
      return std::unexpected(SenseairS8Error::Exception);
    if (reply.kind != SenseairS8ReplyKind::WriteEcho ||
        reply.registers[0] != reg || reply.registers[1] != value)
      return std::unexpected(SenseairS8Error::UnexpectedReply);
    return {};
  }

  [[nodiscard]] static constexpr bool
  has_status(std::uint16_t meter_status, SenseairS8Status flag) noexcept {
    return (meter_status & static_cast<std::uint16_t>(flag)) != 0;
  }

private:
  [[nodiscard]] static constexpr bool
  valid_address(std::uint8_t address) noexcept {
    return address == kAnySensorAddress ||
           (address >= kMinAddress && address <= kMaxAddress);
  }

  [[nodiscard]] static constexpr SenseairS8Frame
  seal(SenseairS8Frame frame) noexcept {
    const auto crc =
        modbus_rtu_crc16(std::span<const std::uint8_t>(frame).first(6));
    frame[6] = static_cast<std::uint8_t>(crc & 0xFFu);
    frame[7] = static_cast<std::uint8_t>(crc >> 8);
    return frame;
  }

  [[nodiscard]] static constexpr std::expected<SenseairS8Frame, SenseairS8Error>
  encode_read(std::uint8_t address, std::uint8_t function, std::uint16_t start,
              std::uint8_t count) noexcept {
    // TDE2067 section 6, address above 0x1F or past the map is refused.
    if (!valid_address(address) || start > kMaxRegisterAddress ||
        start + count > kMaxRegisterAddress + 1)
      return std::unexpected(SenseairS8Error::OutOfRange);
    return seal({address, function, static_cast<std::uint8_t>(start >> 8),
                 static_cast<std::uint8_t>(start & 0xFFu), 0, count, 0, 0});
  }

  [[nodiscard]] static constexpr std::expected<void, SenseairS8Error>
  expect_registers(const SenseairS8Reply &reply, std::uint8_t function,
                   std::uint8_t count) noexcept {
    if (reply.kind == SenseairS8ReplyKind::Exception)
      return std::unexpected(SenseairS8Error::Exception);
    if (reply.kind != SenseairS8ReplyKind::Registers ||
        reply.function != function || reply.register_count != count)
      return std::unexpected(SenseairS8Error::UnexpectedReply);
    return {};
  }
};

// Streaming parser for S8 replies. Push every received byte. A frame comes
// back once its CRC checks. Frames are found by content, so a bad CRC or a
// byte from another address drops one byte and scans again from the next.
// Only replies from `address` are returned. With the 0xFE request address
// the sensor answers with 0xFE as well (TDE2067 appendix A).
class SenseairS8Parser {
public:
  // Address, function, byte count, 8 registers, CRC.
  static constexpr std::size_t kMaxFrame = 3 + 2 * 8 + 2;

  explicit constexpr SenseairS8Parser(
      std::uint8_t address = SenseairS8::kAnySensorAddress) noexcept
      : address_(address) {}

  [[nodiscard]] constexpr std::optional<SenseairS8Reply>
  push(std::uint8_t byte) noexcept {
    buffer_[size_++] = byte;
    while (size_ > 0) {
      const std::size_t length = frame_length();
      if (length == kMalformed) {
        ++format_failures_;
        drop(1);
        continue;
      }
      if (length == 0 || size_ < length)
        return std::nullopt;
      const auto body =
          std::span<const std::uint8_t>(buffer_).first(length - 2);
      const auto crc = modbus_rtu_crc16(body);
      if (buffer_[length - 2] != (crc & 0xFFu) ||
          buffer_[length - 1] != (crc >> 8)) {
        ++crc_failures_;
        drop(1);
        continue;
      }
      const SenseairS8Reply reply = decode(length);
      drop(length);
      return reply;
    }
    return std::nullopt;
  }

  // Forget a partial frame, for example after a line gap of
  // SenseairS8::kFrameGapUs or more.
  constexpr void reset() noexcept { size_ = 0; }

  [[nodiscard]] constexpr std::uint32_t crc_failures() const noexcept {
    return crc_failures_;
  }
  // Bytes dropped because the address, function or byte count could not
  // start a reply.
  [[nodiscard]] constexpr std::uint32_t format_failures() const noexcept {
    return format_failures_;
  }

private:
  static constexpr std::size_t kMalformed = static_cast<std::size_t>(-1);

  // 0 while too few bytes are in to tell the length.
  [[nodiscard]] constexpr std::size_t frame_length() const noexcept {
    if (buffer_[0] != address_)
      return kMalformed;
    if (size_ < 2)
      return 0;
    const std::uint8_t function = buffer_[1];
    switch (function) {
    case SenseairS8::kReadHoldingRegisters:
    case SenseairS8::kReadInputRegisters: {
      if (size_ < 3)
        return 0;
      const std::uint8_t count = buffer_[2];
      if (count == 0 || count % 2 != 0 ||
          count > 2 * SenseairS8::kMaxReplyRegisters)
        return kMalformed;
      return 3u + count + 2u;
    }
    case SenseairS8::kWriteSingleRegister:
      return 8;
    case SenseairS8::kReadHoldingRegisters | SenseairS8::kExceptionBit:
    case SenseairS8::kReadInputRegisters | SenseairS8::kExceptionBit:
    case SenseairS8::kWriteSingleRegister | SenseairS8::kExceptionBit:
      return 5;
    default:
      return kMalformed;
    }
  }

  [[nodiscard]] constexpr SenseairS8Reply
  decode(std::size_t length) const noexcept {
    SenseairS8Reply reply{};
    reply.address = buffer_[0];
    reply.function =
        static_cast<std::uint8_t>(buffer_[1] & ~SenseairS8::kExceptionBit);
    if ((buffer_[1] & SenseairS8::kExceptionBit) != 0) {
      reply.kind = SenseairS8ReplyKind::Exception;
      reply.exception_code = buffer_[2];
      return reply;
    }
    if (buffer_[1] == SenseairS8::kWriteSingleRegister) {
      reply.kind = SenseairS8ReplyKind::WriteEcho;
      reply.register_count = 1;
      reply.registers[0] =
          static_cast<std::uint16_t>((buffer_[2] << 8) | buffer_[3]);
      reply.registers[1] =
          static_cast<std::uint16_t>((buffer_[4] << 8) | buffer_[5]);
      return reply;
    }
    reply.kind = SenseairS8ReplyKind::Registers;
    reply.register_count = static_cast<std::uint8_t>((length - 5) / 2);
    for (std::size_t i = 0; i < reply.register_count; ++i)
      reply.registers[i] = static_cast<std::uint16_t>(
          (buffer_[3 + 2 * i] << 8) | buffer_[4 + 2 * i]);
    return reply;
  }

  constexpr void drop(std::size_t count) noexcept {
    for (std::size_t i = count; i < size_; ++i)
      buffer_[i - count] = buffer_[i];
    size_ -= count;
  }

  std::array<std::uint8_t, kMaxFrame> buffer_{};
  std::size_t size_ = 0;
  std::uint8_t address_;
  std::uint32_t crc_failures_ = 0;
  std::uint32_t format_failures_ = 0;
};

[[nodiscard]] constexpr std::string_view
senseair_s8_variant_name(SenseairS8Variant variant) noexcept {
  for (const auto &info : SenseairS8::kVariants)
    if (info.variant == variant)
      return info.name;
  return "unknown";
}

[[nodiscard]] constexpr SenseairS8Capabilities
senseair_s8_capabilities(SenseairS8Variant variant) noexcept {
  for (const auto &info : SenseairS8::kVariants)
    if (info.variant == variant)
      return info.capabilities;
  return {};
}

} // namespace embedded_sensor_codecs
