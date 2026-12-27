#ifndef HEXAPOD_HARDWARE_STS3215_PROTOCOL_HPP_
#define HEXAPOD_HARDWARE_STS3215_PROTOCOL_HPP_

#include <cstddef>
#include <cstdint>
#include <span>

namespace hexapod::hardware {

// Feetech ST3215 Protocol 0 binary constants, frame codecs, and unit conversions.
class Sts3215Protocol {
public:
    static constexpr uint8_t kHeader0 = 0xFF;
    static constexpr uint8_t kHeader1 = 0xFF;
    static constexpr uint8_t kBroadcastId = 0xFE;

    // Protocol 0 instructions
    static constexpr uint8_t kInstPing = 0x01;
    static constexpr uint8_t kInstRead = 0x02;
    static constexpr uint8_t kInstWrite = 0x03;
    static constexpr uint8_t kInstSyncRead = 0x82;
    static constexpr uint8_t kInstSyncWrite = 0x83;

    // Validated ST3215 SRAM/EEPROM registers
    static constexpr uint8_t kRegTorqueEnable = 40;    // 0x28 (1 byte)
    static constexpr uint8_t kRegAcceleration = 41;    // 0x29 (1 byte)
    static constexpr uint8_t kRegGoalPosition = 42;    // 0x2A (2 bytes, LE)
    static constexpr uint8_t kRegGoalTime = 44;        // 0x2C (2 bytes, LE)
    static constexpr uint8_t kRegGoalSpeed = 46;       // 0x2E (2 bytes, LE)
    static constexpr uint8_t kRegPresentPosition = 56; // 0x38 (2 bytes, LE)
    static constexpr uint8_t kRegPresentSpeed = 58;    // 0x3A (2 bytes, LE, bit 15 = sign)
    static constexpr uint8_t kRegPresentLoad = 60;     // 0x3C (2 bytes, LE, bit 10 = sign)
    static constexpr uint8_t kRegPresentVoltage = 62;     // 0x3E (1 byte, 0.1 V)
    static constexpr uint8_t kRegPresentTemperature = 63; // 0x3F (1 byte, 1 deg C)
    static constexpr uint8_t kRegHardwareError = 65;      // 0x41 (1 byte, bitmask)

    static constexpr uint8_t kFeedbackBlockLength = 6; // Contiguous bytes 56..61
    static constexpr uint8_t kHealthBlockLength = 4;   // Contiguous bytes 62..65

    static constexpr int32_t kZeroTicks = 2048;
    static constexpr int32_t kMaxTicks = 4095;
    static constexpr int32_t kTicksPerRevolution = 4096;
    static constexpr double kDefaultMaxTorqueNm = 3.0;

    // Computes Protocol 0 checksum over [ID, LENGTH, INSTRUCTION, PARAMS...].
    [[nodiscard]] static uint8_t computeChecksum(std::span<const uint8_t> body) noexcept;

    // Encodes an arbitrary packet into outBuffer; returns total packet byte count (0 on overflow).
    [[nodiscard]] static size_t encodePacket(uint8_t id, uint8_t instruction,
                                             std::span<const uint8_t> params,
                                             std::span<uint8_t> outBuffer) noexcept;

    [[nodiscard]] static size_t encodePing(uint8_t id, std::span<uint8_t> outBuffer) noexcept;
    [[nodiscard]] static size_t encodeRead(uint8_t id, uint8_t regAddr, uint8_t readLength,
                                           std::span<uint8_t> outBuffer) noexcept;
    [[nodiscard]] static size_t encodeWriteByte(uint8_t id, uint8_t regAddr, uint8_t value,
                                                std::span<uint8_t> outBuffer) noexcept;
    [[nodiscard]] static size_t encodeWriteWord(uint8_t id, uint8_t regAddr, uint16_t value,
                                                std::span<uint8_t> outBuffer) noexcept;

    // Encodes SyncWrite (0x83) using caller-provided pre-allocated outBuffer (zero dynamic alloc).
    [[nodiscard]] static size_t encodeSyncWrite(uint8_t regAddr, uint8_t dataLengthPerServo,
                                                std::span<const uint8_t> servoIds,
                                                std::span<const uint8_t> payload,
                                                std::span<uint8_t> outBuffer) noexcept;

    // Encodes SyncRead (0x82) using caller-provided pre-allocated outBuffer.
    [[nodiscard]] static size_t encodeSyncRead(uint8_t regAddr, uint8_t readLengthPerServo,
                                               std::span<const uint8_t> servoIds,
                                               std::span<uint8_t> outBuffer) noexcept;

    // Parses one status packet from rxBuffer starting at the first valid 0xFF 0xFF header.
    // Returns total bytes consumed from rxBuffer (0 if no valid packet found).
    [[nodiscard]] static size_t decodeStatusPacket(std::span<const uint8_t> rxBuffer,
                                                   uint8_t expectedId,
                                                   uint8_t& outId,
                                                   uint8_t& outError,
                                                   std::span<uint8_t> outParams,
                                                   size_t& outParamLen) noexcept;

    // Little-Endian 16-bit helpers
    [[nodiscard]] static constexpr uint16_t unpackU16LE(uint8_t lo, uint8_t hi) noexcept {
        return static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8U);
    }

    static constexpr void packU16LE(uint16_t value, uint8_t& lo, uint8_t& hi) noexcept {
        lo = static_cast<uint8_t>(value & 0xFFU);
        hi = static_cast<uint8_t>((value >> 8U) & 0xFFU);
    }

    // Physical unit conversions
    [[nodiscard]] static double ticksToRad(uint16_t ticks) noexcept;
    [[nodiscard]] static uint16_t radToTicks(double rad) noexcept;
    [[nodiscard]] static double decodeSpeedRadPerSec(uint16_t rawSpeed) noexcept;
    [[nodiscard]] static double decodeLoadNm(uint16_t rawLoad, double maxTorqueNm = kDefaultMaxTorqueNm) noexcept;
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_STS3215_PROTOCOL_HPP_
