#ifndef HEXAPOD_HARDWARE_BNO055_DRIVER_HPP_
#define HEXAPOD_HARDWARE_BNO055_DRIVER_HPP_

#include <cstdint>
#include <memory>
#include <span>

#include "hexapod_hardware/i_i2c_bus.hpp"

namespace hexapod::hardware {

struct Bno055Calibration {
    uint8_t sys{0};
    uint8_t gyr{0};
    uint8_t acc{0};
    uint8_t mag{0};
};

struct Bno055Sample {
    // Quaternion (w, x, y, z) normalized
    double qw{1.0};
    double qx{0.0};
    double qy{0.0};
    double qz{0.0};

    // Angular velocity (rad/s)
    double gx{0.0};
    double gy{0.0};
    double gz{0.0};

    // Linear acceleration without gravity (m/s^2)
    double ax{0.0};
    double ay{0.0};
    double az{0.0};

    Bno055Calibration calib{};
};

// Bosch BNO055 9-DOF IMU driver over II2cBus (NDOF fusion mode).
class Bno055Driver {
public:
    static constexpr uint8_t kDefaultAddress = 0x28;
    static constexpr uint8_t kAltAddress = 0x29;
    static constexpr uint8_t kChipIdValue = 0xA0;

    // BNO055 register map (Page 0)
    static constexpr uint8_t kRegChipId = 0x00;
    static constexpr uint8_t kRegGyrDataXLsb = 0x14;  // 6 bytes (X, Y, Z)
    static constexpr uint8_t kRegQuaDataWLsb = 0x20;  // 8 bytes (W, X, Y, Z)
    static constexpr uint8_t kRegLiaDataXLsb = 0x28;  // 6 bytes (X, Y, Z)
    static constexpr uint8_t kRegCalibStat = 0x35;    // 1 byte
    static constexpr uint8_t kRegUnitSel = 0x3B;      // 1 byte
    static constexpr uint8_t kRegOprMode = 0x3D;      // 1 byte
    static constexpr uint8_t kRegPwrMode = 0x3E;      // 1 byte

    static constexpr uint8_t kRegAxisMapConfig = 0x41;  // 1 byte (axis assignment)
    static constexpr uint8_t kRegAxisMapSign = 0x42;    // 1 byte (axis signs)

    static constexpr uint8_t kModeConfig = 0x00;
    static constexpr uint8_t kModeNdof = 0x0C;
    static constexpr uint8_t kPwrNormal = 0x00;
    static constexpr uint8_t kUnitSelDefault = 0x00;
    static constexpr uint8_t kAxisMapConfigDefault = 0x24;  // X->X, Y->Y, Z->Z
    static constexpr uint8_t kAxisMapSignFlipXZ = 0x03;     // -X, +Y, -Z (180 deg around Y)

    explicit Bno055Driver(std::shared_ptr<II2cBus> i2cBus, uint32_t modeSwitchDelayMs = 25) noexcept;

    // Verifies CHIP_ID == 0xA0, switches CONFIGMODE -> PWR_NORMAL -> UNIT_SEL -> NDOF.
    [[nodiscard]] bool initialize();

    // Burst-reads gyro, quaternion, linear acceleration, and calibration status.
    [[nodiscard]] bool readSample(Bno055Sample& outSample);

    // Low-level decoding helpers
    [[nodiscard]] static int16_t unpackI16LE(uint8_t lo, uint8_t hi) noexcept;
    [[nodiscard]] static Bno055Calibration decodeCalibStat(uint8_t calibByte) noexcept;

private:
    std::shared_ptr<II2cBus> i2cBus_{};
    uint32_t modeSwitchDelayMs_{25};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_BNO055_DRIVER_HPP_
