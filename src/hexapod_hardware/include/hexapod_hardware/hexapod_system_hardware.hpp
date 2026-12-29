#ifndef HEXAPOD_HARDWARE_HEXAPOD_SYSTEM_HARDWARE_HPP_
#define HEXAPOD_HARDWARE_HEXAPOD_SYSTEM_HARDWARE_HPP_

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hexapod_hardware/posix_serial_port.hpp"
#include "hexapod_hardware/sts3215_bus.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace hexapod::hardware {

// ROS 2 Control SystemInterface for the 18-DOF Feetech ST3215 hexapod.
class HexapodSystemHardware final : public hardware_interface::SystemInterface {
public:
    static constexpr size_t kNumJoints = 18;
    static constexpr uint16_t kMinSafeTicks = 1024;
    static constexpr uint16_t kMaxSafeTicks = 3072;
    static constexpr uint8_t kMaxTorqueDisableVerifyAttempts = 3;
    static constexpr uint32_t kFeedbackFailureDebounceCount = 3;
    static constexpr double kTorqueDisableRetryIntervalSec = 0.25;
    static constexpr double kTorqueDisableRebroadcastIntervalSec = 0.50;
    static constexpr double kFailedBroadcastRetryIntervalSec = 0.05;

    HexapodSystemHardware() noexcept = default;
    ~HexapodSystemHardware() override;

    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareComponentInterfaceParams& params) override;

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_shutdown(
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

    [[nodiscard]] const std::array<double, kNumJoints>& getCommands() const noexcept { return hwCommands_; }
    [[nodiscard]] const std::array<double, kNumJoints>& getPositions() const noexcept { return hwStatesPos_; }
    [[nodiscard]] bool isSafetyTripped() const noexcept {
        return safetyTripped_.load(std::memory_order_acquire);
    }
    [[nodiscard]] const ServoHealth& getServoHealth(size_t idx) const {
        return healthStates_.at(idx);
    }
    [[nodiscard]] size_t getTelemetryIndex() const noexcept { return telemetryIndex_; }

private:
    enum class EchoMode : uint8_t {
        kAuto = 0,
        kEnabled = 1,
        kDisabled = 2
    };

    enum class ResetSlotState : uint8_t {
        kIdle = 0,
        kPending = 1,
        kExecuting = 2,
        kDone = 3
    };

    enum class SafetyResetResult : uint8_t {
        kNone = 0,
        kSuccess = 1,
        kFailedRead = 2,
        kFailedTorqueEnable = 3,
        kPreemptedByEstop = 4
    };

    void publishDiagnosticsIfDue();
    void stopDiagThread() noexcept;
    void resetTorqueCutState() noexcept;
    void serviceTorqueDisableRt();
    void tripSafetyFault(uint8_t servoId, double voltageV, uint8_t tempC, uint8_t errMask);
    [[nodiscard]] bool disableAllTorque(size_t confirmCount = kNumJoints);
    [[nodiscard]] bool preloadAndEnableAllTorque(uint32_t timeoutOverrideMs,
                                                 bool rollbackOnFailure,
                                                 bool warnOutsideSafeTicks);
    void releaseResources();

    PosixSerialPort serialPort_{};
    std::unique_ptr<Sts3215Bus> bus_{};

    std::string serialPortName_{"/dev/ttyAMA0"};
    uint32_t baudRate_{1000000};
    double maxTorqueNm_{Sts3215Protocol::kDefaultMaxTorqueNm};
    uint32_t readTimeoutMs_{Sts3215Bus::kDefaultTimeoutMs};
    EchoMode halfDuplexEchoMode_{EchoMode::kAuto};

    // Safety thresholds & debounce
    double minVoltageV_{6.5};
    uint8_t maxTemperatureC_{70};
    uint32_t faultDebounceCount_{3};
    bool shutdownOnFault_{true};

    // Optional hardware-level command watchdog
    std::string commandWatchdogTopic_{};
    double commandWatchdogTimeoutSec_{0.0};
    std::atomic<bool> hasReceivedCommand_{false};
    std::atomic<int64_t> lastCommandNs_{0};
    bool watchdogHoldActive_{false};
    std::array<double, kNumJoints> watchdogHoldPositions_{};
    std::array<double, kNumJoints> lastValidCommands_{};

    std::array<ServoJointConfig, kNumJoints> jointConfigs_{};
    std::array<double, kNumJoints> lowerLimits_{};
    std::array<double, kNumJoints> upperLimits_{};

    // Pre-allocated state and command buffers (zero dynamic allocation in read/write)
    std::array<double, kNumJoints> hwCommands_{};
    std::array<double, kNumJoints> hwStatesPos_{};
    std::array<double, kNumJoints> hwStatesVel_{};
    std::array<double, kNumJoints> hwStatesEff_{};

    std::array<JointFeedback, kNumJoints> feedbackScratch_{};
    std::array<uint32_t, kNumJoints> feedbackFailureCounters_{};
    std::array<uint8_t, kNumJoints> servoIdsScratch_{};
    std::array<uint16_t, kNumJoints> goalTicksScratch_{};

    // Round-robin health telemetry & safety trip state
    std::array<ServoHealth, kNumJoints> healthStates_{};
    std::array<uint32_t, kNumJoints> servoStatusErrorCounters_{};
    std::array<uint32_t, kNumJoints> servoFaultCounters_{};
    std::array<uint32_t, kNumJoints> servoVoltageCounters_{};
    size_t telemetryIndex_{0};
    uint32_t voltageDebounceCounter_{0};
    std::atomic<bool> safetyTripped_{false};
    std::atomic<bool> estopActive_{false};
    std::atomic<uint64_t> estopReqSeq_{0};
    std::atomic<uint64_t> estopDoneSeq_{0};
    uint64_t lastProcessedEstopSeq_{0};
    bool estopAwaitingBroadcast_{false};

    std::atomic<ResetSlotState> resetSafetyState_{ResetSlotState::kIdle};
    std::atomic<SafetyResetResult> resetSafetyResult_{SafetyResetResult::kNone};

    // Broadcast-first, bounded RT torque disable state
    bool broadcastTorqueCutSent_{false};
    bool torqueCutApplied_{false};
    bool torqueVerifyExhausted_{false};
    size_t torqueVerifyIndex_{0};
    std::array<bool, kNumJoints> torqueDisableConfirmed_{};
    std::array<uint8_t, kNumJoints> torqueDisableAttempts_{};
    rclcpp::Time lastTorqueBroadcastTime_{0, 0, RCL_STEADY_TIME};
    rclcpp::Time lastTorqueVerifyAttemptTime_{0, 0, RCL_STEADY_TIME};

    uint8_t lastFaultServoId_{0};
    double lastFaultVoltageV_{0.0};
    uint8_t lastFaultTempC_{0};
    uint8_t lastFaultErrMask_{0};

    rclcpp::Logger logger_{rclcpp::get_logger("HexapodSystemHardware")};
    rclcpp::Clock::SharedPtr steadyClock_{std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)};

    rclcpp::Node::SharedPtr diagNode_{};
    rclcpp::CallbackGroup::SharedPtr estopCallbackGroup_{};
    rclcpp::CallbackGroup::SharedPtr resetSafetyCallbackGroup_{};
    rclcpp::CallbackGroup::SharedPtr watchdogCallbackGroup_{};
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estopService_{};
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetSafetyService_{};
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr commandWatchdogSub_{};
    std::shared_ptr<realtime_tools::RealtimePublisher<diagnostic_msgs::msg::DiagnosticArray>> diagPublisher_{};
    std::mutex diagExecutorMutex_{};
    std::condition_variable diagExitCv_{};
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> diagExecutor_{};
    std::atomic<bool> diagStopRequested_{false};
    bool diagThreadExited_{true};
    std::jthread diagThread_{};
    rclcpp::Time lastDiagPublishTime_{0, 0, RCL_STEADY_TIME};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_HEXAPOD_SYSTEM_HARDWARE_HPP_
