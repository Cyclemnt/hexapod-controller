#pragma once
#include <array>
#include <optional>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>

#include "hexapod_hardware/operator_console.hpp"
#include "hexapod_hardware/sts3215_bus.hpp"
#include "hexapod_hardware/torque_cut.hpp"

namespace hexapod::hardware {

/// ros2_control plugin for the 18 STS3215 servos, with safety monitoring and E-stop.
class HexapodSystemHardware final : public hardware_interface::SystemInterface {
    using CallbackReturn = hardware_interface::CallbackReturn;
    using State = rclcpp_lifecycle::State;

public:
    ~HexapodSystemHardware() override;

    CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override;
    CallbackReturn on_configure(const State&) override;
    CallbackReturn on_cleanup(const State&) override;
    CallbackReturn on_shutdown(const State&) override;
    CallbackReturn on_activate(const State&) override;
    CallbackReturn on_deactivate(const State&) override;
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration& period) override;
    hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override;

private:
    static constexpr size_t kNumJoints = 18;

    struct Joint {
        // Configuration
        double zeroOffset{0.0}, direction{1.0}, lower{0.0}, upper{0.0};
        // ros2_control interfaces
        double command{0.0}, position{0.0}, velocity{0.0}, effort{0.0};
        double lastCommand{0.0};  ///< Last valid command, within limits
        double resumeFrom{0.0};   ///< Position held when torque was (re)enabled
        // Monitoring (consecutive occurrences)
        uint32_t readFailures{0}, statusErrors{0}, faults{0}, lowVoltage{0};
        ServoHealth health{};
    };
    struct Fault {
        uint8_t id{0};
        double voltage{0.0};
        uint8_t temperature{0}, errorFlags{0};
    };

    uint16_t toTicks(size_t i, double rad) const;
    void logBadServos() const;
    void updatePositions();  ///< feedback_ -> joints_ (valid servos only)
    void holdMeasuredPositions();
    bool enableTorqueAtMeasuredPositions(uint32_t timeoutMs, bool rollback);
    bool disableAllTorque(size_t confirmCount = kNumJoints);
    void performReset();
    void tripFault(uint8_t id, double voltage, uint8_t temperature, uint8_t errorFlags);
    void monitorOneServo(const rclcpp::Time& readStart, double periodMs);
    void publishDiagnostics();
    void releaseResources();

    // Parameters
    std::string serialPort_{"/dev/ttyAMA0"};
    uint32_t baudRate_{1000000};
    uint32_t readTimeoutMs_{6};
    std::optional<bool> echo_{};
    double maxTorqueNm_{3.0};
    double minVoltageV_{6.5};
    uint8_t maxTemperatureC_{70};
    uint32_t debounce_{3};
    bool shutdownOnFault_{true};

    Sts3215Bus bus_;
    std::array<Joint, kNumJoints> joints_{};
    std::array<uint8_t, kNumJoints> ids_{};
    std::array<RawFeedback, kNumJoints> feedback_{};
    size_t telemetryIndex_{0};
    uint32_t busLowVoltage_{0};

    // Safety state (control thread only)
    bool safetyTripped_{false};
    bool estop_{false};
    TorqueCut torqueCut_{};
    double resume_{1.0};  ///< 0 -> 1: blend from resumeFrom to the commands
    int64_t lastDiagNs_{0};
    Fault fault_{};

    rclcpp::Logger logger_{rclcpp::get_logger("HexapodSystemHardware")};
    rclcpp::Clock::SharedPtr clock_{std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)};
    OperatorConsole console_;
};

}  // namespace hexapod::hardware
