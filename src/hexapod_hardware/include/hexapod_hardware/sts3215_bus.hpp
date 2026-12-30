#pragma once
#include <array>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>
#include <string>

#include "hexapod_hardware/posix_serial_port.hpp"

namespace hexapod::hardware {

namespace sts {  // Feetech STS3215, protocol 0
constexpr uint8_t kBroadcastId = 0xFE;
constexpr uint8_t kRegTorqueEnable = 40;
constexpr uint8_t kRegAcceleration = 41;
constexpr uint8_t kRegGoalPosition = 42;
constexpr uint8_t kRegGoalTime = 44;
constexpr uint8_t kRegGoalSpeed = 46;
constexpr uint8_t kRegPresentPosition = 56;
constexpr uint8_t kRegPresentVoltage = 62;
}  // namespace sts

struct RawFeedback {
    uint16_t position{2048};  ///< Ticks, 4096 per turn
    uint16_t speed{0};        ///< Ticks/s, bit 15 = sign
    uint16_t load{0};         ///< 0.1 %, bit 10 = sign
    uint8_t errorFlags{0};
    bool valid{false};
};

struct ServoHealth {
    double voltageVolts{0.0};
    uint8_t temperatureCelsius{0};
    uint8_t hardwareErrorFlags{0};
    bool valid{false};
};

/// Half duplex servo bus.
class Sts3215Bus {
public:
    static constexpr size_t kMaxServos = 18;
    static constexpr uint32_t kShortTimeoutMs = 3;

    bool open(const std::string& device, uint32_t baudrate, uint32_t timeoutMs, std::optional<bool> echo);
    void close() { port_.close(); }
    bool isOpen() const { return port_.isOpen(); }

    /// Writes consecutive registers. Broadcast writes are not acknowledged. timeoutMs 0 = default.
    bool write(uint8_t id, uint8_t reg, std::initializer_list<uint8_t> data, uint32_t timeoutMs = 0);
    bool setTorque(uint8_t id, bool enable, uint32_t timeoutMs = 0) {
        return write(id, sts::kRegTorqueEnable, {static_cast<uint8_t>(enable)}, timeoutMs);
    }
    bool writeGoalPosition(uint8_t id, uint16_t ticks, uint32_t timeoutMs = 0) {
        return write(id, sts::kRegGoalPosition,
                     {static_cast<uint8_t>(ticks & 0xFF), static_cast<uint8_t>(ticks >> 8)}, timeoutMs);
    }
    bool syncWriteGoalPositions(std::span<const uint8_t> ids, std::span<const uint16_t> ticks);
    /// Sync read of all servos, then at most one individual retry per call for a missing one.
    bool syncRead(std::span<const uint8_t> ids, std::span<RawFeedback> out);
    bool readHealth(uint8_t id, ServoHealth& out);

    uint8_t lastErrorId() const { return lastErrorId_; }
    uint8_t lastErrorFlags() const { return lastErrorFlags_; }

private:
    size_t encode(uint8_t id, uint8_t instruction, std::span<const uint8_t> params);
    bool send(size_t length);
    bool drainEcho(size_t length);
    bool request(uint8_t id, size_t length, std::span<uint8_t> reply, uint32_t timeoutMs);

    PosixSerialPort port_;
    uint32_t timeoutMs_{6};
    bool echo_{false};
    size_t fallbackStart_{0};
    uint8_t lastErrorId_{0};
    uint8_t lastErrorFlags_{0};
    std::array<uint8_t, 256> tx_{};
    std::array<uint8_t, 512> rx_{};
};

}  // namespace hexapod::hardware
