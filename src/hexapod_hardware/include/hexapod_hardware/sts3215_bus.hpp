#ifndef HEXAPOD_HARDWARE_STS3215_BUS_HPP_
#define HEXAPOD_HARDWARE_STS3215_BUS_HPP_

#include <array>
#include <cstdint>
#include <span>

#include "hexapod_hardware/posix_serial_port.hpp"
#include "hexapod_hardware/sts3215_protocol.hpp"

namespace hexapod::hardware {

struct ServoJointConfig {
    uint8_t servoId{0};
    double zeroOffsetRad{0.0};
    int8_t direction{1};  // +1 or -1
    double maxTorqueNm{Sts3215Protocol::kDefaultMaxTorqueNm};
};

struct ServoFeedback {
    uint16_t rawPositionTicks{2048};
    uint16_t rawSpeed{0};
    uint16_t rawLoad{0};
    uint8_t errorFlags{0};
    bool valid{false};
};

struct JointFeedback {
    double positionRad{0.0};
    double velocityRadPerSec{0.0};
    double effortNm{0.0};
    uint8_t errorFlags{0};
    bool valid{false};
};

struct ServoHealth {
    double voltageVolts{0.0};
    uint8_t temperatureCelsius{0};
    uint8_t hardwareErrorFlags{0};
    bool valid{false};
};

// High-level Feetech ST3215 bus driver with pre-allocated TX/RX buffers (zero dynamic allocation on hot path).
class Sts3215Bus {
public:
    static constexpr size_t kMaxServos = 18;
    static constexpr size_t kMaxSequentialFallbackPerCycle = 1;
    static constexpr uint32_t kMaxSingleReadTimeoutMs = 3;
    static constexpr size_t kTxBufferSize = 256;
    static constexpr size_t kRxBufferSize = 512;
    static constexpr uint32_t kDefaultTimeoutMs = 6;

    explicit Sts3215Bus(PosixSerialPort& serialPort,
                        uint32_t timeoutMs = kDefaultTimeoutMs) noexcept;

    // Public utility helper kept for external tests/CLI (not called inside hexapod_hardware).
    [[nodiscard]] bool ping(uint8_t id);
    [[nodiscard]] bool setTorqueEnable(uint8_t id, bool enable, uint32_t timeoutOverrideMs = 0);
    [[nodiscard]] bool configureMotionProfile(uint8_t id, uint8_t accel = 0,
                                              uint16_t goalTime = 0, uint16_t goalSpeed = 0);

    [[nodiscard]] bool writeByte(uint8_t id, uint8_t regAddr, uint8_t value,
                                 uint32_t timeoutOverrideMs = 0);
    [[nodiscard]] bool writeWord(uint8_t id, uint8_t regAddr, uint16_t value,
                                 uint32_t timeoutOverrideMs = 0);
    // Public utility helper kept for external tests/CLI.
    [[nodiscard]] bool readBytes(uint8_t id, uint8_t regAddr, uint8_t length,
                                 std::span<uint8_t> outData);

    // Writes goal positions (register 42, 2 bytes) for up to 18 servos in a single SyncWrite (0x83) frame.
    [[nodiscard]] bool syncWriteGoalPositions(std::span<const uint8_t> servoIds,
                                              std::span<const uint16_t> goalTicks);

    // Converts joint angles (rad) using per-joint offset/direction and sends SyncWrite (0x83).
    // Public utility helper kept for external tests/CLI.
    [[nodiscard]] bool syncWriteJointPositions(std::span<const ServoJointConfig> joints,
                                               std::span<const double> jointPositionsRad);

    // Reads contiguous 6-byte feedback block (registers 56..61) via SyncRead (0x82) with sequential fallback.
    [[nodiscard]] bool syncReadFeedback(std::span<const uint8_t> servoIds,
                                        std::span<ServoFeedback> outFeedback);

    // Reads and converts joint positions (rad), velocities (rad/s), and efforts (Nm).
    [[nodiscard]] bool syncReadJointStates(std::span<const ServoJointConfig> joints,
                                           std::span<JointFeedback> outJointStates);

    // Reads contiguous 4-byte health block (registers 62..65) with half-duplex echo handling.
    [[nodiscard]] bool readServoHealth(uint8_t id, ServoHealth& outHealth);

    // Joint-level conversion helpers
    [[nodiscard]] static uint16_t jointRadToTicks(double jointRad, const ServoJointConfig& cfg) noexcept;
    [[nodiscard]] static double ticksToJointRad(uint16_t ticks, const ServoJointConfig& cfg) noexcept;
    [[nodiscard]] static double rawSpeedToJointRadPerSec(uint16_t rawSpeed, const ServoJointConfig& cfg) noexcept;
    [[nodiscard]] static double rawLoadToJointTorqueNm(uint16_t rawLoad, const ServoJointConfig& cfg) noexcept;

    void setHalfDuplexEcho(bool enabled) noexcept { halfDuplexEcho_ = enabled; }
    [[nodiscard]] bool hasHalfDuplexEcho() const noexcept { return halfDuplexEcho_; }

    // Last status packet error metadata (updated by ping, sendAndReceiveStatus, and syncReadFeedback).
    [[nodiscard]] uint8_t getLastErrorId() const noexcept { return lastErrorId_; }
    [[nodiscard]] uint8_t getLastErrorFlags() const noexcept { return lastErrorFlags_; }

private:
    [[nodiscard]] bool drainEcho(size_t txLength);
    [[nodiscard]] bool sendBroadcastWrite(size_t txLength);
    [[nodiscard]] bool sendAndReceiveStatus(uint8_t id, size_t txLength, size_t expectedParamLen,
                                            std::span<uint8_t> outParams,
                                            bool allowErrorStatus = false,
                                            uint8_t* outError = nullptr,
                                            uint32_t timeoutOverrideMs = 0);

    PosixSerialPort& serialPort_;
    uint32_t timeoutMs_{kDefaultTimeoutMs};
    bool halfDuplexEcho_{false};
    size_t fallbackStartIndex_{0};
    uint8_t lastErrorId_{0};
    uint8_t lastErrorFlags_{0};

    // Pre-allocated buffers for zero-allocation real-time SyncWrite / SyncRead
    std::array<uint8_t, kTxBufferSize> txBuffer_{};
    std::array<uint8_t, kRxBufferSize> rxBuffer_{};
    std::array<uint8_t, kMaxServos * 2> syncWritePayload_{};
    std::array<uint8_t, kMaxServos> syncIdScratch_{};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_STS3215_BUS_HPP_
