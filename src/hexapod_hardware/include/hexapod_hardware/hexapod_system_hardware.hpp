#ifndef HEXAPOD_HARDWARE_HEXAPOD_SYSTEM_HARDWARE_HPP_
#define HEXAPOD_HARDWARE_HEXAPOD_SYSTEM_HARDWARE_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hexapod_hardware/i_serial_port.hpp"
#include "hexapod_hardware/sts3215_bus.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace hexapod::hardware {

// ROS 2 Control SystemInterface for the 18-DOF Feetech ST3215 hexapod.
class HexapodSystemHardware final : public hardware_interface::SystemInterface {
public:
    static constexpr size_t kNumJoints = 18;
    static constexpr uint16_t kMinSafeTicks = 1024;
    static constexpr uint16_t kMaxSafeTicks = 3072;

    HexapodSystemHardware() noexcept = default;
    explicit HexapodSystemHardware(std::shared_ptr<ISerialPort> serialPort) noexcept;
    ~HexapodSystemHardware() override = default;

    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareComponentInterfaceParams& params) override;

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::return_type read(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

    hardware_interface::return_type write(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

    void setSerialPort(std::shared_ptr<ISerialPort> serialPort) noexcept;
    [[nodiscard]] const std::array<double, kNumJoints>& getCommands() const noexcept { return hwCommands_; }
    [[nodiscard]] const std::array<double, kNumJoints>& getPositions() const noexcept { return hwStatesPos_; }

private:
    static void getJointLimits(const std::string& jointName, double& lower, double& upper) noexcept;

    std::shared_ptr<ISerialPort> serialPort_{};
    std::unique_ptr<Sts3215Bus> bus_{};

    std::string serialPortName_{"/dev/ttyAMA0"};
    uint32_t baudRate_{1000000};
    double maxTorqueNm_{Sts3215Protocol::kDefaultMaxTorqueNm};
    uint32_t readTimeoutMs_{12};
    std::string halfDuplexEchoMode_{"auto"};

    std::array<ServoJointConfig, kNumJoints> jointConfigs_{};
    std::array<double, kNumJoints> lowerLimits_{};
    std::array<double, kNumJoints> upperLimits_{};

    // Pre-allocated state and command buffers (zero dynamic allocation in read/write)
    std::array<double, kNumJoints> hwCommands_{};
    std::array<double, kNumJoints> hwStatesPos_{};
    std::array<double, kNumJoints> hwStatesVel_{};
    std::array<double, kNumJoints> hwStatesEff_{};

    std::array<JointFeedback, kNumJoints> feedbackScratch_{};
    std::array<uint8_t, kNumJoints> servoIdsScratch_{};
    std::array<uint16_t, kNumJoints> goalTicksScratch_{};

    rclcpp::Logger logger_{rclcpp::get_logger("HexapodSystemHardware")};
    rclcpp::Clock::SharedPtr steadyClock_{std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_HEXAPOD_SYSTEM_HARDWARE_HPP_
