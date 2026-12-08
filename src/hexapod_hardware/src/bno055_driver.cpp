#include "hexapod_hardware/bno055_driver.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <thread>

namespace hexapod::hardware {

Bno055Driver::Bno055Driver(std::shared_ptr<II2cBus> i2cBus, uint32_t modeSwitchDelayMs) noexcept
    : i2cBus_(std::move(i2cBus)),
      modeSwitchDelayMs_(modeSwitchDelayMs) {}

int16_t Bno055Driver::unpackI16LE(uint8_t lo, uint8_t hi) noexcept {
    const uint16_t raw = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8U);
    return static_cast<int16_t>(raw);
}

Bno055Calibration Bno055Driver::decodeCalibStat(uint8_t calibByte) noexcept {
    return Bno055Calibration{
        .sys = static_cast<uint8_t>((calibByte >> 6U) & 0x03U),
        .gyr = static_cast<uint8_t>((calibByte >> 4U) & 0x03U),
        .acc = static_cast<uint8_t>((calibByte >> 2U) & 0x03U),
        .mag = static_cast<uint8_t>(calibByte & 0x03U)
    };
}

bool Bno055Driver::initialize() {
    if (!i2cBus_ || !i2cBus_->isOpen()) {
        return false;
    }

    std::array<uint8_t, 1> chipId{0};
    if (!i2cBus_->readRegisters(kRegChipId, chipId) || chipId[0] != kChipIdValue) {
        return false;
    }

    const auto sleepMs = [this](uint32_t ms) {
        if (modeSwitchDelayMs_ > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        }
    };

    // 1. Switch to CONFIGMODE before changing power or unit settings
    if (!i2cBus_->writeRegister(kRegOprMode, kModeConfig)) {
        return false;
    }
    sleepMs(modeSwitchDelayMs_);

    // 2. Normal power mode
    if (!i2cBus_->writeRegister(kRegPwrMode, kPwrNormal)) {
        return false;
    }
    sleepMs(10);

    // 3. Units: m/s^2 (100 LSB), deg/s (16 LSB), Android/ROS quaternion (16384 LSB)
    if (!i2cBus_->writeRegister(kRegUnitSel, kUnitSelDefault)) {
        return false;
    }

    // 3b. Axis remap: flip X and Z, keep Y (180 deg rotation around Y)
    if (!i2cBus_->writeRegister(kRegAxisMapConfig, kAxisMapConfigDefault) ||
        !i2cBus_->writeRegister(kRegAxisMapSign, kAxisMapSignFlipXZ)) {
        return false;
    }

    // 4. Switch to 9-DOF NDOF fusion mode
    if (!i2cBus_->writeRegister(kRegOprMode, kModeNdof)) {
        return false;
    }
    sleepMs(modeSwitchDelayMs_);

    return true;
}

bool Bno055Driver::readSample(Bno055Sample& outSample) {
    if (!i2cBus_ || !i2cBus_->isOpen()) {
        return false;
    }

    // 1. Gyroscope (0x14..0x19): 16 LSB / (deg/s) -> rad/s
    std::array<uint8_t, 6> gyrRaw{};
    if (!i2cBus_->readRegisters(kRegGyrDataXLsb, gyrRaw)) {
        return false;
    }
    constexpr double kDegPerLsbToRad = (std::numbers::pi / 180.0) / 16.0;
    outSample.gx = static_cast<double>(unpackI16LE(gyrRaw[0], gyrRaw[1])) * kDegPerLsbToRad;
    outSample.gy = static_cast<double>(unpackI16LE(gyrRaw[2], gyrRaw[3])) * kDegPerLsbToRad;
    outSample.gz = static_cast<double>(unpackI16LE(gyrRaw[4], gyrRaw[5])) * kDegPerLsbToRad;

    // 2. Quaternion (0x20..0x27): 2^14 = 16384 LSB -> normalized unit quaternion
    std::array<uint8_t, 8> quaRaw{};
    if (!i2cBus_->readRegisters(kRegQuaDataWLsb, quaRaw)) {
        return false;
    }
    constexpr double kQuatScale = 1.0 / 16384.0;
    double qw = static_cast<double>(unpackI16LE(quaRaw[0], quaRaw[1])) * kQuatScale;
    double qx = static_cast<double>(unpackI16LE(quaRaw[2], quaRaw[3])) * kQuatScale;
    double qy = static_cast<double>(unpackI16LE(quaRaw[4], quaRaw[5])) * kQuatScale;
    double qz = static_cast<double>(unpackI16LE(quaRaw[6], quaRaw[7])) * kQuatScale;

    const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (norm > 1e-6) {
        qw /= norm;
        qx /= norm;
        qy /= norm;
        qz /= norm;
    } else {
        qw = 1.0;
        qx = 0.0;
        qy = 0.0;
        qz = 0.0;
    }
    outSample.qw = qw;
    outSample.qx = qx;
    outSample.qy = qy;
    outSample.qz = qz;

    // 3. Linear acceleration (0x28..0x2D): 100 LSB / (m/s^2)
    std::array<uint8_t, 6> liaRaw{};
    if (!i2cBus_->readRegisters(kRegLiaDataXLsb, liaRaw)) {
        return false;
    }
    constexpr double kAccelScale = 1.0 / 100.0;
    outSample.ax = static_cast<double>(unpackI16LE(liaRaw[0], liaRaw[1])) * kAccelScale;
    outSample.ay = static_cast<double>(unpackI16LE(liaRaw[2], liaRaw[3])) * kAccelScale;
    outSample.az = static_cast<double>(unpackI16LE(liaRaw[4], liaRaw[5])) * kAccelScale;

    // 4. Calibration status (0x35)
    std::array<uint8_t, 1> calibRaw{0};
    if (!i2cBus_->readRegisters(kRegCalibStat, calibRaw)) {
        return false;
    }
    outSample.calib = decodeCalibStat(calibRaw[0]);

    return true;
}

}  // namespace hexapod::hardware
