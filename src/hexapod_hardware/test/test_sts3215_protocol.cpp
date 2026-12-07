#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <numbers>
#include <span>
#include <vector>

#include "hexapod_hardware/i_serial_port.hpp"
#include "hexapod_hardware/sts3215_bus.hpp"
#include "hexapod_hardware/sts3215_protocol.hpp"

namespace hexapod::hardware {
namespace {

class MockSerialPort final : public ISerialPort {
public:
    bool open(const std::string& /*device*/, uint32_t /*baudrate*/) override {
        open_ = true;
        return true;
    }

    void close() noexcept override {
        open_ = false;
    }

    bool isOpen() const noexcept override {
        return open_;
    }

    bool writeBytes(std::span<const uint8_t> data) override {
        if (!open_) {
            return false;
        }
        txLog_.emplace_back(data.begin(), data.end());
        if (echoTx_) {
            // In half-duplex UART, TX echo arrives before the servo's response
            rxQueue_.insert(rxQueue_.end(), data.begin(), data.end());
            rxQueue_.insert(rxQueue_.end(), pendingRxQueue_.begin(), pendingRxQueue_.end());
            pendingRxQueue_.clear();
        }
        if (autoRespondReadId1_ && data.size() >= 6 &&
            data[2] == 1 && data[4] == Sts3215Protocol::kInstRead) {
            queueStatusPacket(1, 0, autoRespondPayloadId1_);
        }
        return true;
    }

    size_t readBytes(std::span<uint8_t> buffer, uint32_t /*timeoutMs*/) override {
        if (!open_ || rxQueue_.empty()) {
            return 0;
        }
        const size_t n = std::min(buffer.size(), rxQueue_.size());
        for (size_t i = 0; i < n; ++i) {
            buffer[i] = rxQueue_.front();
            rxQueue_.pop_front();
        }
        return n;
    }

    void flush() noexcept override {
        flushCount_++;
    }

    void queueRxBytes(std::span<const uint8_t> bytes) {
        if (echoTx_) {
            pendingRxQueue_.insert(pendingRxQueue_.end(), bytes.begin(), bytes.end());
        } else {
            rxQueue_.insert(rxQueue_.end(), bytes.begin(), bytes.end());
        }
    }

    void queueStatusPacket(uint8_t id, uint8_t error, std::span<const uint8_t> params) {
        std::array<uint8_t, 64> buf{};
        const size_t len = Sts3215Protocol::encodePacket(id, error, params, buf);
        queueRxBytes(std::span<const uint8_t>(buf.data(), len));
    }

    bool open_{true};
    bool echoTx_{false};
    std::vector<std::vector<uint8_t>> txLog_{};
    std::deque<uint8_t> rxQueue_{};
    std::deque<uint8_t> pendingRxQueue_{};
    int flushCount_{0};
    bool autoRespondReadId1_{false};
    std::array<uint8_t, 6> autoRespondPayloadId1_{};
};

TEST(Sts3215ProtocolTest, ChecksumCalculation) {
    // Ping ID 1: [0x01, 0x02, 0x01] -> sum = 4 -> ~4 & 0xFF = 0xFB
    const std::array<uint8_t, 3> body{0x01, 0x02, 0x01};
    EXPECT_EQ(Sts3215Protocol::computeChecksum(body), 0xFB);

    std::array<uint8_t, 16> pkt{};
    const size_t len = Sts3215Protocol::encodePing(1, pkt);
    ASSERT_EQ(len, 6U);
    EXPECT_EQ(pkt[0], 0xFF);
    EXPECT_EQ(pkt[1], 0xFF);
    EXPECT_EQ(pkt[2], 0x01);
    EXPECT_EQ(pkt[3], 0x02);
    EXPECT_EQ(pkt[4], 0x01);
    EXPECT_EQ(pkt[5], 0xFB);
}

TEST(Sts3215ProtocolTest, RadTicksConversions) {
    EXPECT_EQ(Sts3215Protocol::radToTicks(0.0), 2048U);
    EXPECT_NEAR(Sts3215Protocol::ticksToRad(2048U), 0.0, 1e-6);

    const double halfPi = std::numbers::pi / 2.0;
    EXPECT_EQ(Sts3215Protocol::radToTicks(halfPi), 3072U);
    EXPECT_NEAR(Sts3215Protocol::ticksToRad(3072U), halfPi, 1e-4);

    EXPECT_EQ(Sts3215Protocol::radToTicks(-halfPi), 1024U);
    EXPECT_NEAR(Sts3215Protocol::ticksToRad(1024U), -halfPi, 1e-4);

    // Clamping bounds [0, 4095]
    EXPECT_EQ(Sts3215Protocol::radToTicks(10.0), 4095U);
    EXPECT_EQ(Sts3215Protocol::radToTicks(-10.0), 0U);
}

TEST(Sts3215ProtocolTest, SignedSpeedAndLoadConversions) {
    // Positive speed: 2048 steps/s = pi rad/s
    EXPECT_NEAR(Sts3215Protocol::decodeSpeedRadPerSec(2048U), std::numbers::pi, 1e-5);
    // Negative speed: bit 15 set (0x8000 | 2048)
    EXPECT_NEAR(Sts3215Protocol::decodeSpeedRadPerSec(0x8000U | 2048U), -std::numbers::pi, 1e-5);

    // Positive load: 500/1000 * 3.0 Nm = +1.5 Nm
    EXPECT_NEAR(Sts3215Protocol::decodeLoadNm(500U, 3.0), 1.5, 1e-6);
    // Negative load: bit 10 set (0x0400 | 1000) -> -3.0 Nm
    EXPECT_NEAR(Sts3215Protocol::decodeLoadNm(0x0400U | 1000U, 3.0), -3.0, 1e-6);
    // Clamping > 1000
    EXPECT_NEAR(Sts3215Protocol::decodeLoadNm(0x0400U | 1023U, 3.0), -3.0, 1e-6);
}

TEST(Sts3215BusTest, PingTorqueAndMotionProfile) {
    auto mock = std::make_shared<MockSerialPort>();
    Sts3215Bus bus(mock, 3.0, 5);

    // Ping ID 0 and ID 17
    mock->queueStatusPacket(0, 0, {});
    EXPECT_TRUE(bus.ping(0));
    mock->queueStatusPacket(17, 0, {});
    EXPECT_TRUE(bus.ping(17));

    // Torque enable on ID 5
    mock->queueStatusPacket(5, 0, {});
    EXPECT_TRUE(bus.setTorqueEnable(5, true));
    ASSERT_EQ(mock->txLog_.back().size(), 8U);
    EXPECT_EQ(mock->txLog_.back()[2], 5);
    EXPECT_EQ(mock->txLog_.back()[4], Sts3215Protocol::kInstWrite);
    EXPECT_EQ(mock->txLog_.back()[5], Sts3215Protocol::kRegTorqueEnable);
    EXPECT_EQ(mock->txLog_.back()[6], 1);

    // Configure motion profile (accel=0, goalTime=0, goalSpeed=0) -> 3 writes
    mock->queueStatusPacket(5, 0, {});
    mock->queueStatusPacket(5, 0, {});
    mock->queueStatusPacket(5, 0, {});
    EXPECT_TRUE(bus.configureMotionProfile(5, 0, 0, 0));
}

TEST(Sts3215BusTest, SyncWriteAll18MotorsSingleFrame) {
    auto mock = std::make_shared<MockSerialPort>();
    Sts3215Bus bus(mock, 3.0, 5);

    std::array<uint8_t, 18> ids{};
    std::array<uint16_t, 18> ticks{};
    for (size_t i = 0; i < 18; ++i) {
        ids[i] = static_cast<uint8_t>(i);
        ticks[i] = static_cast<uint16_t>(2000 + i * 10);
    }

    EXPECT_TRUE(bus.syncWriteGoalPositions(ids, ticks));
    ASSERT_EQ(mock->txLog_.size(), 1U);

    const auto& frame = mock->txLog_[0];
    // Total size: 6 (hdr+id+len+inst+crc) + 2 (reg+dlen) + 18 * 3 = 62 bytes
    ASSERT_EQ(frame.size(), 62U);
    EXPECT_EQ(frame[2], Sts3215Protocol::kBroadcastId);
    EXPECT_EQ(frame[4], Sts3215Protocol::kInstSyncWrite);
    EXPECT_EQ(frame[5], Sts3215Protocol::kRegGoalPosition);
    EXPECT_EQ(frame[6], 2);

    // Verify first and last servo entries (Little-Endian)
    EXPECT_EQ(frame[7], 0);
    EXPECT_EQ(Sts3215Protocol::unpackU16LE(frame[8], frame[9]), 2000U);
    EXPECT_EQ(frame[7 + 17 * 3], 17);
    EXPECT_EQ(Sts3215Protocol::unpackU16LE(frame[8 + 17 * 3], frame[9 + 17 * 3]), 2170U);

    // Verify checksum
    const uint8_t expectedCrc = Sts3215Protocol::computeChecksum(
        std::span<const uint8_t>(frame.data() + 2, frame.size() - 3));
    EXPECT_EQ(frame.back(), expectedCrc);
}

TEST(Sts3215BusTest, SyncReadAndSequentialFallback18Motors) {
    auto mock = std::make_shared<MockSerialPort>();
    Sts3215Bus bus(mock, 3.0, 5);

    std::array<ServoJointConfig, 18> joints{};
    for (size_t i = 0; i < 18; ++i) {
        joints[i] = ServoJointConfig{
            .servoId = static_cast<uint8_t>(i),
            .zeroOffsetRad = 0.0,
            .direction = (i % 2 == 0) ? int8_t{1} : int8_t{-1},
            .maxTorqueNm = 3.0
        };
    }

    // 1. Hardware SyncRead succeeds for all 18 servos
    std::array<uint8_t, 18> ids{};
    for (size_t i = 0; i < 18; ++i) {
        ids[i] = static_cast<uint8_t>(i);
        std::array<uint8_t, 6> payload{};
        Sts3215Protocol::packU16LE(3072U, payload[0], payload[1]);            // +pi/2 rad
        Sts3215Protocol::packU16LE(2048U, payload[2], payload[3]);            // +pi rad/s
        Sts3215Protocol::packU16LE(0x0400U | 500U, payload[4], payload[5]);   // -1.5 Nm raw
        mock->queueStatusPacket(static_cast<uint8_t>(i), 0, payload);
    }

    std::array<JointFeedback, 18> states{};
    EXPECT_TRUE(bus.syncReadJointStates(joints, states));
    ASSERT_EQ(mock->txLog_.size(), 1U);
    EXPECT_EQ(mock->txLog_[0][4], Sts3215Protocol::kInstSyncRead);

    for (size_t i = 0; i < 18; ++i) {
        EXPECT_TRUE(states[i].valid);
        const double dir = (i % 2 == 0) ? 1.0 : -1.0;
        EXPECT_NEAR(states[i].positionRad, dir * (std::numbers::pi / 2.0), 1e-4);
        EXPECT_NEAR(states[i].velocityRadPerSec, dir * std::numbers::pi, 1e-4);
        EXPECT_NEAR(states[i].effortNm, dir * (-1.5), 1e-5);
    }

    // 2. Fallback to sequential Read when SyncRead receives no response for ID 1
    mock->txLog_.clear();
    std::array<uint8_t, 6> p0{};
    Sts3215Protocol::packU16LE(2048U, p0[0], p0[1]);
    std::array<uint8_t, 6> p1{};
    Sts3215Protocol::packU16LE(1024U, p1[0], p1[1]);

    mock->queueStatusPacket(0, 0, p0);  // SyncRead response only for ID 0
    mock->autoRespondReadId1_ = true;
    mock->autoRespondPayloadId1_ = p1;  // Responds only when sequential kInstRead is sent to ID 1

    std::array<uint8_t, 2> subIds{0, 1};
    std::array<ServoFeedback, 2> subFeedback{};
    EXPECT_TRUE(bus.syncReadFeedback(subIds, subFeedback));
    EXPECT_TRUE(subFeedback[0].valid);
    EXPECT_TRUE(subFeedback[1].valid);
    EXPECT_EQ(subFeedback[0].rawPositionTicks, 2048U);
    EXPECT_EQ(subFeedback[1].rawPositionTicks, 1024U);
    EXPECT_EQ(mock->txLog_.size(), 2U);  // 1 SyncRead + 1 sequential Read for ID 1
}

TEST(Sts3215BusTest, HalfDuplexEchoAutoDetectionAndStripping) {
    auto mock = std::make_shared<MockSerialPort>();
    mock->echoTx_ = true;  // Simulate single-wire half-duplex TX->RX echo
    Sts3215Bus bus(mock, 3.0, 5);

    EXPECT_FALSE(bus.hasHalfDuplexEcho());

    // 1. Ping auto-detects echo (6-byte echo + 6-byte status)
    mock->queueStatusPacket(0, 0, {});
    EXPECT_TRUE(bus.ping(0));
    EXPECT_TRUE(bus.hasHalfDuplexEcho());

    // 2. WriteByte drains echo so subsequent SyncRead receives clean status packets
    mock->queueStatusPacket(0, 0, {});
    EXPECT_TRUE(bus.setTorqueEnable(0, true));
    EXPECT_TRUE(mock->rxQueue_.empty());

    // 3. SyncWrite drains echo cleanly
    const std::array<uint8_t, 2> ids{0, 1};
    const std::array<uint16_t, 2> ticks{2048, 2100};
    EXPECT_TRUE(bus.syncWriteGoalPositions(ids, ticks));
    EXPECT_TRUE(mock->rxQueue_.empty());

    // 4. SyncRead reads feedback after stripping SyncRead TX echo
    std::array<ServoJointConfig, 2> joints{};
    joints[0] = ServoJointConfig{.servoId = 0, .zeroOffsetRad = 0.0, .direction = 1, .maxTorqueNm = 3.0};
    joints[1] = ServoJointConfig{.servoId = 1, .zeroOffsetRad = 0.0, .direction = 1, .maxTorqueNm = 3.0};

    std::array<uint8_t, 6> p0{};
    Sts3215Protocol::packU16LE(2048U, p0[0], p0[1]);
    std::array<uint8_t, 6> p1{};
    Sts3215Protocol::packU16LE(3072U, p1[0], p1[1]);
    mock->queueStatusPacket(0, 0, p0);
    mock->queueStatusPacket(1, 0, p1);

    std::array<JointFeedback, 2> states{};
    EXPECT_TRUE(bus.syncReadJointStates(joints, states));
    EXPECT_TRUE(states[0].valid);
    EXPECT_TRUE(states[1].valid);
    EXPECT_NEAR(states[0].positionRad, 0.0, 1e-6);
    EXPECT_NEAR(states[1].positionRad, std::numbers::pi / 2.0, 1e-4);
    EXPECT_TRUE(mock->rxQueue_.empty());
}

TEST(Sts3215BusTest, ReadServoHealthWithAndWithoutEcho) {
    auto mock = std::make_shared<MockSerialPort>();
    Sts3215Bus bus(mock, 3.0, 5);

    // 1. Without half-duplex echo: 7.4V (74), 42C, reserved=0, hardwareError=0x04
    const std::array<uint8_t, 4> healthPayload{74, 42, 0, 0x04};
    mock->queueStatusPacket(3, 0, healthPayload);

    ServoHealth health{};
    ASSERT_TRUE(bus.readServoHealth(3, health));
    EXPECT_TRUE(health.valid);
    EXPECT_NEAR(health.voltageVolts, 7.4, 1e-6);
    EXPECT_EQ(health.temperatureCelsius, 42U);
    EXPECT_EQ(health.hardwareErrorFlags, 0x04U);

    // 2. With half-duplex TX->RX echo: 11.8V (118), 68C, hardwareError=0x00
    mock->echoTx_ = true;
    bus.setHalfDuplexEcho(true);
    const std::array<uint8_t, 4> healthPayload2{118, 68, 0, 0x00};
    mock->queueStatusPacket(7, 0, healthPayload2);

    ServoHealth health2{};
    ASSERT_TRUE(bus.readServoHealth(7, health2));
    EXPECT_TRUE(health2.valid);
    EXPECT_NEAR(health2.voltageVolts, 11.8, 1e-6);
    EXPECT_EQ(health2.temperatureCelsius, 68U);
    EXPECT_EQ(health2.hardwareErrorFlags, 0x00U);
    EXPECT_TRUE(mock->rxQueue_.empty());
}

}  // namespace
}  // namespace hexapod::hardware
