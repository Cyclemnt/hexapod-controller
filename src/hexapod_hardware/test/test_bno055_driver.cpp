#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

#include "hexapod_hardware/bno055_driver.hpp"
#include "hexapod_hardware/i_i2c_bus.hpp"

namespace hexapod::hardware {
namespace {

class MockI2cBus final : public II2cBus {
public:
    bool open(const std::string& /*device*/, uint8_t slaveAddr) override {
        slaveAddr_ = slaveAddr;
        open_ = true;
        return true;
    }

    void close() noexcept override {
        open_ = false;
    }

    bool isOpen() const noexcept override {
        return open_;
    }

    bool writeRegister(uint8_t reg, uint8_t value) override {
        if (!open_ || failWrites_) {
            return false;
        }
        registers_[reg] = value;
        writeSequence_.emplace_back(reg, value);
        return true;
    }

    bool readRegisters(uint8_t startReg, std::span<uint8_t> outData) override {
        if (!open_ || failReads_) {
            return false;
        }
        for (size_t i = 0; i < outData.size(); ++i) {
            const uint8_t reg = static_cast<uint8_t>(startReg + i);
            const auto it = registers_.find(reg);
            outData[i] = (it != registers_.end()) ? it->second : 0U;
        }
        return true;
    }

    void setRegI16LE(uint8_t startReg, int16_t value) {
        const uint16_t raw = static_cast<uint16_t>(value);
        registers_[startReg] = static_cast<uint8_t>(raw & 0xFFU);
        registers_[static_cast<uint8_t>(startReg + 1)] = static_cast<uint8_t>((raw >> 8U) & 0xFFU);
    }

    bool open_{true};
    bool failWrites_{false};
    bool failReads_{false};
    uint8_t slaveAddr_{0};
    std::map<uint8_t, uint8_t> registers_{};
    std::vector<std::pair<uint8_t, uint8_t>> writeSequence_{};
};

TEST(Bno055DriverTest, InitializeVerifiesChipIdAndConfigSequence) {
    auto bus = std::make_shared<MockI2cBus>();
    Bno055Driver driver(bus, 0);

    // 1. Wrong CHIP_ID must fail initialization
    bus->registers_[Bno055Driver::kRegChipId] = 0x55;
    EXPECT_FALSE(driver.initialize());

    // 2. Valid CHIP_ID (0xA0) must execute CONFIGMODE -> PWR_NORMAL -> UNIT_SEL -> NDOF
    bus->registers_[Bno055Driver::kRegChipId] = Bno055Driver::kChipIdValue;
    bus->writeSequence_.clear();
    EXPECT_TRUE(driver.initialize());

    ASSERT_EQ(bus->writeSequence_.size(), 4U);
    EXPECT_EQ(bus->writeSequence_[0], std::make_pair(Bno055Driver::kRegOprMode, Bno055Driver::kModeConfig));
    EXPECT_EQ(bus->writeSequence_[1], std::make_pair(Bno055Driver::kRegPwrMode, Bno055Driver::kPwrNormal));
    EXPECT_EQ(bus->writeSequence_[2], std::make_pair(Bno055Driver::kRegUnitSel, Bno055Driver::kUnitSelDefault));
    EXPECT_EQ(bus->writeSequence_[3], std::make_pair(Bno055Driver::kRegOprMode, Bno055Driver::kModeNdof));
}

TEST(Bno055DriverTest, DecodesSignedSensorsQuaternionsAndCalibStat) {
    auto bus = std::make_shared<MockI2cBus>();
    bus->registers_[Bno055Driver::kRegChipId] = Bno055Driver::kChipIdValue;
    Bno055Driver driver(bus, 0);
    ASSERT_TRUE(driver.initialize());

    // Gyro: +160 raw (+10 deg/s), -320 raw (-20 deg/s), +480 raw (+30 deg/s)
    bus->setRegI16LE(0x14, 160);
    bus->setRegI16LE(0x16, -320);
    bus->setRegI16LE(0x18, 480);

    // Quaternion: 90 deg rotation around X -> w = cos(45) * 16384 = 11585, x = 11585, y = 0, z = -11585 (test negative)
    // Use unnormalized (11585, -11585, 0, 0) -> normalized (1/sqrt(2), -1/sqrt(2), 0, 0)
    bus->setRegI16LE(0x20, 11585);
    bus->setRegI16LE(0x22, -11585);
    bus->setRegI16LE(0x24, 0);
    bus->setRegI16LE(0x26, 0);

    // Linear accel: +1.50 m/s^2 (150), -2.75 m/s^2 (-275), +9.81 m/s^2 (981)
    bus->setRegI16LE(0x28, 150);
    bus->setRegI16LE(0x2A, -275);
    bus->setRegI16LE(0x2C, 981);

    // CALIB_STAT: sys=3 (11), gyr=2 (10), acc=1 (01), mag=3 (11) -> 0b11100111 = 0xE7
    bus->registers_[Bno055Driver::kRegCalibStat] = 0xE7;

    Bno055Sample sample{};
    ASSERT_TRUE(driver.readSample(sample));

    constexpr double kDegToRad = std::numbers::pi / 180.0;
    EXPECT_NEAR(sample.gx, 10.0 * kDegToRad, 1e-6);
    EXPECT_NEAR(sample.gy, -20.0 * kDegToRad, 1e-6);
    EXPECT_NEAR(sample.gz, 30.0 * kDegToRad, 1e-6);

    const double invSqrt2 = 1.0 / std::sqrt(2.0);
    EXPECT_NEAR(sample.qw, invSqrt2, 1e-4);
    EXPECT_NEAR(sample.qx, -invSqrt2, 1e-4);
    EXPECT_NEAR(sample.qy, 0.0, 1e-6);
    EXPECT_NEAR(sample.qz, 0.0, 1e-6);

    EXPECT_NEAR(sample.ax, 1.50, 1e-6);
    EXPECT_NEAR(sample.ay, -2.75, 1e-6);
    EXPECT_NEAR(sample.az, 9.81, 1e-6);

    EXPECT_EQ(sample.calib.sys, 3U);
    EXPECT_EQ(sample.calib.gyr, 2U);
    EXPECT_EQ(sample.calib.acc, 1U);
    EXPECT_EQ(sample.calib.mag, 3U);
}

TEST(Bno055DriverTest, HandlesI2cReadWriteErrorsCleanly) {
    auto bus = std::make_shared<MockI2cBus>();
    bus->registers_[Bno055Driver::kRegChipId] = Bno055Driver::kChipIdValue;
    Bno055Driver driver(bus, 0);
    ASSERT_TRUE(driver.initialize());

    bus->failReads_ = true;
    Bno055Sample sample{};
    EXPECT_FALSE(driver.readSample(sample));

    bus->failReads_ = false;
    EXPECT_TRUE(driver.readSample(sample));

    bus->failWrites_ = true;
    EXPECT_FALSE(driver.initialize());
}

}  // namespace
}  // namespace hexapod::hardware
