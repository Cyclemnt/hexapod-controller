#include "hexapod_hardware/bno055_driver.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <thread>

namespace hexapod::hardware {

Bno055Driver::Bno055Driver(PosixI2cBus& i2cBus, uint32_t modeSwitchDelayMs) noexcept
    : i2cBus_(i2cBus),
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
    if (!i2cBus_.isOpen()) {
        return false;
    }

    std::array<uint8_t, 1> chipId{0};
    if (!i2cBus_.readRegisters(kRegChipId, chipId) || chipId[0] != kChipIdValue) {
        return false;
    }

    const auto sleepMs = [this](uint32_t ms) {
        if (modeSwitchDelayMs_ > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        }
    };

    // 1. Switch to CONFIGMODE before changing power or unit settings
    if (!i2cBus_.writeRegister(kRegOprMode, kModeConfig)) {
        return false;
    }
    sleepMs(modeSwitchDelayMs_);

    // 2. Normal power mode
    if (!i2cBus_.writeRegister(kRegPwrMode, kPwrNormal)) {
        return false;
    }
    sleepMs(10);

    // 3. Units: m/s^2 (100 LSB), deg/s (16 LSB), quaternion (16384 LSB), Windows orientation (bit 7 = 0).
    // Keep kUnitSelDefault = 0x00 unchanged so sign conventions stay aligned with mount_rpy_deg in Bno055ImuNode.
    if (!i2cBus_.writeRegister(kRegUnitSel, kUnitSelDefault)) {
        return false;
    }

    // 4. Switch to 9-DOF NDOF fusion mode
    if (!i2cBus_.writeRegister(kRegOprMode, kModeNdof)) {
        return false;
    }
    sleepMs(modeSwitchDelayMs_);

    return true;
}

bool Bno055Driver::readSample(Bno055Sample& outSample) {
    if (!i2cBus_.isOpen()) {
        return false;
    }

    // Single contiguous burst read from ACC_DATA_X_LSB (0x08) through CALIB_STAT (0x35)
    // so accel, gyro, quaternion, and calibration status share one sample window.
    // Confirm 0x08 against the BNO055 datasheet page 0 register map (and optionally move to bno055_driver.hpp).
    constexpr uint8_t kAccDataXLsbReg = 0x08;
    constexpr size_t kSampleBlockLength = static_cast<size_t>(kRegCalibStat - kAccDataXLsbReg) + 1U;
    static_assert(kSampleBlockLength == 46U, "Expected 46 contiguous bytes from 0x08 to 0x35.");

    constexpr size_t kAccOffset = 0U;                                                      // 0x08..0x0D (6 bytes)
    constexpr size_t kGyrOffset = static_cast<size_t>(kRegGyrDataXLsb - kAccDataXLsbReg);  // 0x14..0x19 (6 bytes)
    constexpr size_t kQuaOffset = static_cast<size_t>(kRegQuaDataWLsb - kAccDataXLsbReg);  // 0x20..0x27 (8 bytes)
    constexpr size_t kCalibOffset = static_cast<size_t>(kRegCalibStat - kAccDataXLsbReg);  // 0x35 (1 byte)
    static_assert(kGyrOffset == 12U, "Unexpected GYR_DATA offset.");
    static_assert(kQuaOffset == 24U, "Unexpected QUA_DATA offset.");
    static_assert(kCalibOffset == 45U, "Unexpected CALIB_STAT offset.");

    std::array<uint8_t, kSampleBlockLength> raw{};
    if (!i2cBus_.readRegisters(kAccDataXLsbReg, raw)) {
        return false;
    }

    // 1. Accelerometer with gravity (0x08..0x0D): 100 LSB / (m/s^2)
    constexpr double kAccelScale = 1.0 / 100.0;
    outSample.ax = static_cast<double>(unpackI16LE(raw[kAccOffset + 0], raw[kAccOffset + 1])) * kAccelScale;
    outSample.ay = static_cast<double>(unpackI16LE(raw[kAccOffset + 2], raw[kAccOffset + 3])) * kAccelScale;
    outSample.az = static_cast<double>(unpackI16LE(raw[kAccOffset + 4], raw[kAccOffset + 5])) * kAccelScale;

    // 2. Gyroscope (0x14..0x19): 16 LSB / (deg/s) -> rad/s
    constexpr double kDegPerLsbToRad = (std::numbers::pi / 180.0) / 16.0;
    outSample.gx = static_cast<double>(unpackI16LE(raw[kGyrOffset + 0], raw[kGyrOffset + 1])) * kDegPerLsbToRad;
    outSample.gy = static_cast<double>(unpackI16LE(raw[kGyrOffset + 2], raw[kGyrOffset + 3])) * kDegPerLsbToRad;
    outSample.gz = static_cast<double>(unpackI16LE(raw[kGyrOffset + 4], raw[kGyrOffset + 5])) * kDegPerLsbToRad;

    // 3. Quaternion (0x20..0x27): 2^14 = 16384 LSB -> normalized unit quaternion
    constexpr double kQuatScale = 1.0 / 16384.0;
    double qw = static_cast<double>(unpackI16LE(raw[kQuaOffset + 0], raw[kQuaOffset + 1])) * kQuatScale;
    double qx = static_cast<double>(unpackI16LE(raw[kQuaOffset + 2], raw[kQuaOffset + 3])) * kQuatScale;
    double qy = static_cast<double>(unpackI16LE(raw[kQuaOffset + 4], raw[kQuaOffset + 5])) * kQuatScale;
    double qz = static_cast<double>(unpackI16LE(raw[kQuaOffset + 6], raw[kQuaOffset + 7])) * kQuatScale;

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

    // 4. Calibration status (0x35)
    outSample.calib = decodeCalibStat(raw[kCalibOffset]);

    return true;
}

}  // namespace hexapod::hardware
