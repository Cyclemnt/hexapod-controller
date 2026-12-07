#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hexapod_hardware/hexapod_system_hardware.hpp"
#include "hexapod_hardware/i_serial_port.hpp"
#include "hexapod_hardware/sts3215_protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace hexapod::hardware {
namespace {

class MockHardwareSerialPort final : public ISerialPort {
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

        // Auto-respond to SyncRead (0x82) for all 18 servos
        if (data.size() >= 8 && data[4] == Sts3215Protocol::kInstSyncRead) {
            for (size_t i = 7; i + 1 < data.size(); ++i) {
                const uint8_t id = data[i];
                std::array<uint8_t, 6> payload{};
                Sts3215Protocol::packU16LE(initialTicks_[id], payload[0], payload[1]);
                Sts3215Protocol::packU16LE(0U, payload[2], payload[3]);
                Sts3215Protocol::packU16LE(0U, payload[4], payload[5]);
                queueStatusPacket(id, 0, payload);
            }
        } else if (data.size() >= 6 && data[4] == Sts3215Protocol::kInstWrite) {
            const uint8_t id = data[2];
            if (data.size() >= 8 && data[5] == Sts3215Protocol::kRegTorqueEnable) {
                lastTorqueWritten_[id] = data[6];
            }
            queueStatusPacket(id, 0, {});
        } else if (data.size() >= 8 && data[4] == Sts3215Protocol::kInstRead &&
                   data[5] == Sts3215Protocol::kRegPresentVoltage) {
            const uint8_t id = data[2];
            const std::array<uint8_t, 4> healthPayload{
                voltageRaw_[id], tempRaw_[id], 0U, errorRaw_[id]};
            queueStatusPacket(id, 0, healthPayload);
        } else if (data.size() >= 6 && data[4] == Sts3215Protocol::kInstSyncWrite) {
            lastSyncWriteFrame_.assign(data.begin(), data.end());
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

    void flush() noexcept override {}

    void queueStatusPacket(uint8_t id, uint8_t error, std::span<const uint8_t> params) {
        std::array<uint8_t, 64> buf{};
        const size_t len = Sts3215Protocol::encodePacket(id, error, params, buf);
        rxQueue_.insert(rxQueue_.end(), buf.begin(), buf.begin() + len);
    }

    bool open_{false};
    std::array<uint16_t, 18> initialTicks_{};
    std::array<uint8_t, 18> voltageRaw_{
        74, 74, 74, 74, 74, 74, 74, 74, 74,
        74, 74, 74, 74, 74, 74, 74, 74, 74};
    std::array<uint8_t, 18> tempRaw_{
        35, 35, 35, 35, 35, 35, 35, 35, 35,
        35, 35, 35, 35, 35, 35, 35, 35, 35};
    std::array<uint8_t, 18> errorRaw_{};
    std::array<uint8_t, 18> lastTorqueWritten_{};
    std::vector<std::vector<uint8_t>> txLog_{};
    std::vector<uint8_t> lastSyncWriteFrame_{};
    std::deque<uint8_t> rxQueue_{};
};

hardware_interface::HardwareInfo makeTestHardwareInfo() {
    hardware_interface::HardwareInfo info;
    info.name = "hexapod_hardware";
    info.type = "system";
    info.hardware_parameters["serial_port"] = "/dev/ttyAMA0";
    info.hardware_parameters["baud_rate"] = "1000000";
    info.hardware_parameters["max_torque_nm"] = "3.0";

    const std::array<std::string, 3> suffixes{"coxa_joint", "femur_joint", "tibia_joint"};
    for (size_t leg = 0; leg < 6; ++leg) {
        for (size_t j = 0; j < 3; ++j) {
            hardware_interface::ComponentInfo joint;
            joint.name = "leg_" + std::to_string(leg) + "_" + suffixes[j];
            joint.type = "joint";

            hardware_interface::InterfaceInfo cmd;
            cmd.name = hardware_interface::HW_IF_POSITION;
            joint.command_interfaces.push_back(cmd);

            for (const auto* stateName : {
                     hardware_interface::HW_IF_POSITION,
                     hardware_interface::HW_IF_VELOCITY,
                     hardware_interface::HW_IF_EFFORT}) {
                hardware_interface::InterfaceInfo st;
                st.name = stateName;
                joint.state_interfaces.push_back(st);
            }

            joint.parameters["id"] = std::to_string(leg * 3 + j);
            joint.parameters["zero_offset"] = "0.0";
            info.joints.push_back(joint);
        }
    }
    return info;
}

TEST(HexapodHardwareInterfaceTest, FullLifecycleZeroJumpClampingAndTorqueOff) {
    auto mockPort = std::make_shared<MockHardwareSerialPort>();
    for (size_t i = 0; i < 18; ++i) {
        // Non-zero initial positions (~0.15 rad away from center 2048)
        mockPort->initialTicks_[i] = static_cast<uint16_t>(2150 + i);
        mockPort->lastTorqueWritten_[i] = 0;
    }

    HexapodSystemHardware hw(mockPort);
    const auto info = makeTestHardwareInfo();

    // 1. on_init
    hardware_interface::HardwareComponentInterfaceParams initParams;
    initParams.hardware_info = info;
    ASSERT_EQ(hw.on_init(initParams), hardware_interface::CallbackReturn::SUCCESS);

    auto stateIfaces = hw.export_state_interfaces();
    auto cmdIfaces = hw.export_command_interfaces();
    EXPECT_EQ(stateIfaces.size(), 54U);
    EXPECT_EQ(cmdIfaces.size(), 18U);

    // 2. on_configure
    rclcpp_lifecycle::State unconfigured;
    ASSERT_EQ(hw.on_configure(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_TRUE(mockPort->isOpen());

    // 3. on_activate -> reads real positions and sets hw_commands_ = hw_states_pos_ (zero jump)
    rclcpp_lifecycle::State inactive;
    ASSERT_EQ(hw.on_activate(inactive), hardware_interface::CallbackReturn::SUCCESS);
    for (size_t i = 0; i < 18; ++i) {
        const double expectedRad = Sts3215Protocol::ticksToRad(mockPort->initialTicks_[i]);
        EXPECT_NEAR(hw.getPositions()[i], expectedRad, 1e-6);
        EXPECT_NEAR(hw.getCommands()[i], expectedRad, 1e-6);
        EXPECT_EQ(mockPort->lastTorqueWritten_[i], 1U);
    }

    // 4. read() and write() with extreme commands -> must clamp to URDF limits & [1024, 3072] ticks
    const rclcpp::Time now(0, 0, RCL_STEADY_TIME);
    const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);
    ASSERT_EQ(hw.read(now, period), hardware_interface::return_type::OK);

    // Command leg_0_coxa_joint (+5.0 rad -> clamped to +1.10 rad) and leg_0_femur_joint (-5.0 rad -> -1.57 rad -> clamped to 1024 ticks)
    ASSERT_TRUE(cmdIfaces[0].set_value(5.0));
    ASSERT_TRUE(cmdIfaces[1].set_value(-5.0));
    ASSERT_EQ(hw.write(now, period), hardware_interface::return_type::OK);

    ASSERT_EQ(mockPort->lastSyncWriteFrame_.size(), 62U);
    const uint16_t coxaTicks = Sts3215Protocol::unpackU16LE(
        mockPort->lastSyncWriteFrame_[8], mockPort->lastSyncWriteFrame_[9]);
    const uint16_t femurTicks = Sts3215Protocol::unpackU16LE(
        mockPort->lastSyncWriteFrame_[11], mockPort->lastSyncWriteFrame_[12]);

    EXPECT_EQ(coxaTicks, Sts3215Protocol::radToTicks(1.10));
    EXPECT_EQ(femurTicks, Sts3215Protocol::radToTicks(-1.57));
    EXPECT_GE(femurTicks, HexapodSystemHardware::kMinSafeTicks);

    // 5. on_deactivate -> disables torque on all 18 servos
    rclcpp_lifecycle::State active;
    ASSERT_EQ(hw.on_deactivate(active), hardware_interface::CallbackReturn::SUCCESS);
    for (size_t i = 0; i < 18; ++i) {
        EXPECT_EQ(mockPort->lastTorqueWritten_[i], 0U);
    }

    // 6. on_cleanup -> closes serial port
    ASSERT_EQ(hw.on_cleanup(inactive), hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_FALSE(mockPort->isOpen());
}

TEST(HexapodHardwareInterfaceTest, RoundRobinHealthAndDebounceSafetyTrip) {
    auto mockPort = std::make_shared<MockHardwareSerialPort>();
    for (size_t i = 0; i < 18; ++i) {
        mockPort->initialTicks_[i] = 2048U;
        mockPort->voltageRaw_[i] = 74U;  // 7.4V healthy
        mockPort->tempRaw_[i] = 35U;     // 35C healthy
        mockPort->errorRaw_[i] = 0U;
    }

    HexapodSystemHardware hw(mockPort);
    auto info = makeTestHardwareInfo();
    info.hardware_parameters["min_voltage_v"] = "6.5";
    info.hardware_parameters["max_temperature_c"] = "70";
    info.hardware_parameters["fault_debounce_count"] = "3";
    info.hardware_parameters["shutdown_on_fault"] = "true";

    hardware_interface::HardwareComponentInterfaceParams initParams;
    initParams.hardware_info = info;
    ASSERT_EQ(hw.on_init(initParams), hardware_interface::CallbackReturn::SUCCESS);

    rclcpp_lifecycle::State unconfigured;
    ASSERT_EQ(hw.on_configure(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
    rclcpp_lifecycle::State inactive;
    ASSERT_EQ(hw.on_activate(inactive), hardware_interface::CallbackReturn::SUCCESS);

    const rclcpp::Time now(0, 0, RCL_STEADY_TIME);
    const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);

    // 1. Full 18-cycle round-robin scan updates all 18 servo health records
    for (size_t step = 0; step < 18; ++step) {
        EXPECT_EQ(hw.getTelemetryIndex(), step);
        ASSERT_EQ(hw.read(now, period), hardware_interface::return_type::OK);
        EXPECT_TRUE(hw.getServoHealth(step).valid);
        EXPECT_NEAR(hw.getServoHealth(step).voltageVolts, 7.4, 1e-6);
    }
    EXPECT_EQ(hw.getTelemetryIndex(), 0U);
    EXPECT_FALSE(hw.isSafetyTripped());

    // 2. Debounce filtering: 1 and 2 consecutive under-voltage reads must NOT trip safety
    mockPort->voltageRaw_[0] = 60U;  // 6.0V < 6.5V
    mockPort->voltageRaw_[1] = 60U;
    mockPort->voltageRaw_[2] = 60U;

    ASSERT_EQ(hw.read(now, period), hardware_interface::return_type::OK);  // fault 1 (servo 0)
    EXPECT_FALSE(hw.isSafetyTripped());
    ASSERT_EQ(hw.read(now, period), hardware_interface::return_type::OK);  // fault 2 (servo 1)
    EXPECT_FALSE(hw.isSafetyTripped());

    // Write still works before 3rd fault
    ASSERT_EQ(hw.write(now, period), hardware_interface::return_type::OK);
    for (size_t i = 0; i < 18; ++i) {
        EXPECT_EQ(mockPort->lastTorqueWritten_[i], 1U);
    }

    // 3rd consecutive fault trips safety and write() cuts torque on all 18 servos
    ASSERT_EQ(hw.read(now, period), hardware_interface::return_type::OK);  // fault 3 (servo 2)
    EXPECT_TRUE(hw.isSafetyTripped());
    ASSERT_EQ(hw.write(now, period), hardware_interface::return_type::OK);
    for (size_t i = 0; i < 18; ++i) {
        EXPECT_EQ(mockPort->lastTorqueWritten_[i], 0U);
    }
}

}  // namespace
}  // namespace hexapod::hardware
