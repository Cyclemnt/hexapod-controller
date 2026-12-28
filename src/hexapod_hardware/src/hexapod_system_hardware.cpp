#include "hexapod_hardware/hexapod_system_hardware.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace hexapod::hardware {

namespace {

std::string trimAscii(const std::string& input) {
    size_t start = 0;
    while (start < input.size() && std::isspace(static_cast<unsigned char>(input[start]))) {
        ++start;
    }
    size_t end = input.size();
    while (end > start && std::isspace(static_cast<unsigned char>(input[end - 1]))) {
        --end;
    }
    return input.substr(start, end - start);
}

bool parseUnsignedParam(const std::string& raw, uint64_t minVal, uint64_t maxVal, uint64_t& out) {
    const std::string trimmed = trimAscii(raw);
    if (trimmed.empty()) {
        return false;
    }
    size_t digitStart = 0;
    if (trimmed[0] == '+') {
        digitStart = 1;
        if (digitStart == trimmed.size()) {
            return false;
        }
    }
    for (size_t i = digitStart; i < trimmed.size(); ++i) {
        if (!std::isdigit(static_cast<unsigned char>(trimmed[i]))) {
            return false;
        }
    }
    try {
        size_t pos = 0;
        const unsigned long long val = std::stoull(trimmed, &pos, 10);
        if (pos != trimmed.size() || val < minVal || val > maxVal) {
            return false;
        }
        out = static_cast<uint64_t>(val);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool parseSignedParam(const std::string& raw, int64_t minVal, int64_t maxVal, int64_t& out) {
    const std::string trimmed = trimAscii(raw);
    if (trimmed.empty()) {
        return false;
    }
    size_t digitStart = 0;
    if (trimmed[0] == '+' || trimmed[0] == '-') {
        digitStart = 1;
        if (digitStart == trimmed.size()) {
            return false;
        }
    }
    for (size_t i = digitStart; i < trimmed.size(); ++i) {
        if (!std::isdigit(static_cast<unsigned char>(trimmed[i]))) {
            return false;
        }
    }
    try {
        size_t pos = 0;
        const long long val = std::stoll(trimmed, &pos, 10);
        if (pos != trimmed.size() || val < minVal || val > maxVal) {
            return false;
        }
        out = static_cast<int64_t>(val);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool parseDoubleParam(const std::string& raw, double& out) {
    const std::string trimmed = trimAscii(raw);
    if (trimmed.empty()) {
        return false;
    }
    try {
        size_t pos = 0;
        const double val = std::stod(trimmed, &pos);
        if (pos != trimmed.size() || !std::isfinite(val)) {
            return false;
        }
        out = val;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool parseBoolParam(const std::string& raw, bool& out) {
    const std::string trimmed = trimAscii(raw);
    if (trimmed == "true" || trimmed == "True" || trimmed == "1") {
        out = true;
        return true;
    }
    if (trimmed == "false" || trimmed == "False" || trimmed == "0") {
        out = false;
        return true;
    }
    return false;
}

}  // namespace

HexapodSystemHardware::~HexapodSystemHardware() {
    try {
        releaseResources();
    } catch (...) {
        stopDiagThread();
        bus_.reset();
        serialPort_.close();
    }
}

void HexapodSystemHardware::stopDiagThread() noexcept {
    if (diagThread_.joinable()) {
        diagThread_.request_stop();
        diagThread_.join();
    }
}

bool HexapodSystemHardware::disableAllTorque() {
    if (!bus_) {
        return true;
    }
    bool allDisabled = true;
    for (size_t i = 0; i < kNumJoints; ++i) {
        if (!bus_->setTorqueEnable(jointConfigs_[i].servoId, false)) {
            RCLCPP_WARN_THROTTLE(
                logger_, *steadyClock_, 2000,
                "Failed to disable torque for servo ID %u (err=0x%02X).",
                jointConfigs_[i].servoId, bus_->getLastErrorFlags());
            allDisabled = false;
        }
    }
    return allDisabled;
}

void HexapodSystemHardware::releaseResources() {
    stopDiagThread();
    if (bus_) {
        if (!disableAllTorque()) {
            RCLCPP_WARN(
                logger_,
                "Failed to confirm torque disable on one or more servos while releasing hardware resources.");
        }
        bus_.reset();
    }
    if (serialPort_.isOpen()) {
        serialPort_.close();
    }
    commandWatchdogSub_.reset();
    resetSafetyService_.reset();
    estopService_.reset();
    diagPublisher_.reset();
    diagNode_.reset();
}

void HexapodSystemHardware::getJointLimits(const std::string& jointName, double& lower, double& upper) noexcept {
    if (jointName.find("coxa") != std::string::npos) {
        lower = -1.10;
        upper = 1.10;
    } else {
        lower = -1.57;
        upper = 1.57;
    }
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (info_.joints.size() != kNumJoints) {
        RCLCPP_ERROR(logger_, "Expected %zu joints, got %zu.", kNumJoints, info_.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (const auto it = info_.hardware_parameters.find("serial_port");
        it != info_.hardware_parameters.end()) {
        if (trimAscii(it->second).empty()) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'serial_port': value must not be empty.");
            return hardware_interface::CallbackReturn::ERROR;
        }
        serialPortName_ = it->second;
    }
    if (const auto it = info_.hardware_parameters.find("baud_rate");
        it != info_.hardware_parameters.end()) {
        uint64_t val = 0;
        if (!parseUnsignedParam(it->second, 1, std::numeric_limits<uint32_t>::max(), val)) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'baud_rate'='%s': expected integer in [1, %u].",
                         it->second.c_str(), std::numeric_limits<uint32_t>::max());
            return hardware_interface::CallbackReturn::ERROR;
        }
        baudRate_ = static_cast<uint32_t>(val);
    }
    if (const auto it = info_.hardware_parameters.find("max_torque_nm");
        it != info_.hardware_parameters.end()) {
        double val = 0.0;
        if (!parseDoubleParam(it->second, val) || val <= 0.0) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'max_torque_nm'='%s': expected finite value > 0.",
                         it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        maxTorqueNm_ = val;
    }
    if (const auto it = info_.hardware_parameters.find("read_timeout_ms");
        it != info_.hardware_parameters.end()) {
        uint64_t val = 0;
        if (!parseUnsignedParam(it->second, 1, std::numeric_limits<uint32_t>::max(), val)) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'read_timeout_ms'='%s': expected integer in [1, %u].",
                         it->second.c_str(), std::numeric_limits<uint32_t>::max());
            return hardware_interface::CallbackReturn::ERROR;
        }
        readTimeoutMs_ = static_cast<uint32_t>(val);
    }
    if (const auto it = info_.hardware_parameters.find("half_duplex_echo");
        it != info_.hardware_parameters.end()) {
        const std::string mode = trimAscii(it->second);
        if (mode != "auto" && mode != "true" && mode != "True" && mode != "1" &&
            mode != "false" && mode != "False" && mode != "0") {
            RCLCPP_ERROR(
                logger_,
                "Invalid parameter 'half_duplex_echo'='%s': expected 'auto', 'true'/'True'/'1', or 'false'/'False'/'0'.",
                it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        halfDuplexEchoMode_ = mode;
    }
    if (const auto it = info_.hardware_parameters.find("min_voltage_v");
        it != info_.hardware_parameters.end()) {
        double val = 0.0;
        if (!parseDoubleParam(it->second, val) || val < 0.0) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'min_voltage_v'='%s': expected finite value >= 0.",
                         it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        minVoltageV_ = val;
    }
    if (const auto it = info_.hardware_parameters.find("max_temperature_c");
        it != info_.hardware_parameters.end()) {
        uint64_t val = 0;
        if (!parseUnsignedParam(it->second, 1, 255, val)) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'max_temperature_c'='%s': expected integer in [1, 255].",
                         it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        maxTemperatureC_ = static_cast<uint8_t>(val);
    }
    if (const auto it = info_.hardware_parameters.find("fault_debounce_count");
        it != info_.hardware_parameters.end()) {
        uint64_t val = 0;
        if (!parseUnsignedParam(it->second, 1, std::numeric_limits<uint32_t>::max(), val)) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'fault_debounce_count'='%s': expected integer in [1, %u].",
                         it->second.c_str(), std::numeric_limits<uint32_t>::max());
            return hardware_interface::CallbackReturn::ERROR;
        }
        faultDebounceCount_ = static_cast<uint32_t>(val);
    }
    if (const auto it = info_.hardware_parameters.find("shutdown_on_fault");
        it != info_.hardware_parameters.end()) {
        bool val = false;
        if (!parseBoolParam(it->second, val)) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'shutdown_on_fault'='%s': expected boolean ('true'/'false'/'1'/'0').",
                         it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        shutdownOnFault_ = val;
    }
    if (const auto it = info_.hardware_parameters.find("command_watchdog_topic");
        it != info_.hardware_parameters.end()) {
        commandWatchdogTopic_ = it->second;
    }
    if (const auto it = info_.hardware_parameters.find("command_watchdog_timeout_sec");
        it != info_.hardware_parameters.end()) {
        double val = 0.0;
        if (!parseDoubleParam(it->second, val) || val < 0.0) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'command_watchdog_timeout_sec'='%s': expected finite value >= 0.",
                         it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        commandWatchdogTimeoutSec_ = val;
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        const auto& joint = info_.joints[i];
        if (joint.command_interfaces.size() != 1 ||
            joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
            RCLCPP_ERROR(logger_, "Joint '%s' must have exactly 1 position command interface.",
                         joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (joint.state_interfaces.size() != 3) {
            RCLCPP_ERROR(logger_, "Joint '%s' must have 3 state interfaces (pos, vel, eff).",
                         joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        uint8_t servoId = static_cast<uint8_t>(i);
        if (const auto it = joint.parameters.find("id"); it != joint.parameters.end()) {
            uint64_t val = 0;
            if (!parseUnsignedParam(it->second, 0, 253, val)) {
                RCLCPP_ERROR(logger_, "Joint '%s': invalid parameter 'id'='%s' (expected integer in [0, 253]).",
                             joint.name.c_str(), it->second.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
            servoId = static_cast<uint8_t>(val);
        }

        double zeroOffset = 0.0;
        if (const auto it = joint.parameters.find("zero_offset"); it != joint.parameters.end()) {
            if (!parseDoubleParam(it->second, zeroOffset)) {
                RCLCPP_ERROR(logger_, "Joint '%s': invalid parameter 'zero_offset'='%s' (expected finite double).",
                             joint.name.c_str(), it->second.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
        }

        int8_t direction = 1;
        if (const auto it = joint.parameters.find("direction"); it != joint.parameters.end()) {
            int64_t val = 0;
            if (!parseSignedParam(it->second, -1, 1, val) || (val != -1 && val != 1)) {
                RCLCPP_ERROR(logger_, "Joint '%s': invalid parameter 'direction'='%s' (expected -1 or 1).",
                             joint.name.c_str(), it->second.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
            direction = static_cast<int8_t>(val);
        }

        jointConfigs_[i] = ServoJointConfig{
            .servoId = servoId,
            .zeroOffsetRad = zeroOffset,
            .direction = direction,
            .maxTorqueNm = maxTorqueNm_
        };
        servoIdsScratch_[i] = servoId;

        getJointLimits(joint.name, lowerLimits_[i], upperLimits_[i]);
        hwCommands_[i] = 0.0;
        hwStatesPos_[i] = 0.0;
        hwStatesVel_[i] = 0.0;
        hwStatesEff_[i] = 0.0;
        healthStates_[i] = ServoHealth{};
    }

    RCLCPP_INFO(logger_,
                "HexapodSystemHardware initialized (port: %s, baud: %u, minV: %.1fV, maxT: %uC, debounce: %u).",
                serialPortName_.c_str(), baudRate_, minVoltageV_, maxTemperatureC_, faultDebounceCount_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!serialPort_.isOpen() && !serialPort_.open(serialPortName_, baudRate_)) {
        RCLCPP_ERROR(logger_, "Failed to open serial port '%s' at %u baud.",
                     serialPortName_.c_str(), baudRate_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    bus_ = std::make_unique<Sts3215Bus>(serialPort_, maxTorqueNm_, readTimeoutMs_);
    if (halfDuplexEchoMode_ == "true" || halfDuplexEchoMode_ == "True" || halfDuplexEchoMode_ == "1") {
        bus_->setHalfDuplexEcho(true);
    } else if (halfDuplexEchoMode_ == "false" || halfDuplexEchoMode_ == "False" || halfDuplexEchoMode_ == "0") {
        bus_->setHalfDuplexEcho(false);
    }

    if (rclcpp::ok() && !diagNode_) {
        diagNode_ = std::make_shared<rclcpp::Node>("hexapod_hardware_diagnostics");
        auto pub = diagNode_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            "/hexapod/hardware_status", 10);
        diagPublisher_ = std::make_shared<realtime_tools::RealtimePublisher<diagnostic_msgs::msg::DiagnosticArray>>(pub);

        // Pre-allocate diagnostic structure so read() performs zero dynamic allocations
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name = "hexapod_servos";
        status.hardware_id = serialPortName_;
        status.values.resize(6);
        status.values[0].key = "min_voltage_v";
        status.values[1].key = "avg_voltage_v";
        status.values[2].key = "max_temperature_c";
        status.values[3].key = "max_temp_servo_id";
        status.values[4].key = "hardware_error_mask";
        status.values[5].key = "safety_tripped";
        for (auto& kv : status.values) {
            kv.value.reserve(32);
        }
        diagPublisher_->msg_.status.push_back(std::move(status));

        estopService_ = diagNode_->create_service<std_srvs::srv::Trigger>(
            "/hexapod/estop",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                estopRequested_.store(true, std::memory_order_release);
                res->success = true;
                res->message = "Emergency stop requested: servo torque will be disabled.";
            });

        resetSafetyService_ = diagNode_->create_service<std_srvs::srv::Trigger>(
            "/hexapod/reset_safety",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                resetSafetyRequested_.store(true, std::memory_order_release);
                res->success = true;
                res->message = "Safety reset requested: torque will be re-enabled at current position.";
            });

        if (!commandWatchdogTopic_.empty() && commandWatchdogTimeoutSec_ > 0.0) {
            commandWatchdogSub_ = diagNode_->create_subscription<std_msgs::msg::Float64MultiArray>(
                commandWatchdogTopic_, 10,
                [this](const std_msgs::msg::Float64MultiArray::SharedPtr /*msg*/) {
                    lastCommandNs_.store(steadyClock_->now().nanoseconds(), std::memory_order_release);
                    hasReceivedCommand_.store(true, std::memory_order_release);
                });
        }

        diagThread_ = std::jthread([this](std::stop_token stoken) {
            rclcpp::executors::SingleThreadedExecutor executor;
            executor.add_node(diagNode_);
            while (!stoken.stop_requested() && rclcpp::ok()) {
                executor.spin_some(std::chrono::milliseconds(50));
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            executor.remove_node(diagNode_);
        });
    }

    RCLCPP_INFO(logger_, "Serial port '%s' opened and Sts3215Bus configured.", serialPortName_.c_str());
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    releaseResources();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_shutdown(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    releaseResources();
    RCLCPP_INFO(logger_, "HexapodSystemHardware shut down (torque disabled and resources released).");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!bus_) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    safetyTripped_.store(false, std::memory_order_release);
    estopActive_.store(false, std::memory_order_release);
    estopRequested_.store(false, std::memory_order_release);
    resetSafetyRequested_.store(false, std::memory_order_release);
    hasReceivedCommand_.store(false, std::memory_order_release);
    torqueCutApplied_ = false;
    voltageDebounceCounter_ = 0;
    servoFaultCounters_.fill(0);
    servoVoltageCounters_.fill(0);
    telemetryIndex_ = 0;
    lastFaultServoId_ = 0;
    lastFaultVoltageV_ = 0.0;
    lastFaultTempC_ = 0;
    lastFaultErrMask_ = 0;
    lastDiagPublishTime_ = steadyClock_->now();

    // 1. Read real servo positions before enabling torque (zero jump)
    if (!bus_->syncReadJointStates(jointConfigs_, feedbackScratch_)) {
        RCLCPP_ERROR(logger_, "Failed to read initial positions from all 18 servos on activation.");
        for (size_t i = 0; i < kNumJoints; ++i) {
            if (!feedbackScratch_[i].valid || feedbackScratch_[i].errorFlags != 0U) {
                RCLCPP_ERROR(logger_, "  servo ID %u: valid=%s, err=0x%02X.",
                             servoIdsScratch_[i],
                             feedbackScratch_[i].valid ? "true" : "false",
                             feedbackScratch_[i].errorFlags);
            }
        }
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        hwStatesPos_[i] = feedbackScratch_[i].positionRad;
        hwStatesVel_[i] = feedbackScratch_[i].velocityRadPerSec;
        hwStatesEff_[i] = feedbackScratch_[i].effortNm;
        hwCommands_[i] = hwStatesPos_[i];
        healthStates_[i] = ServoHealth{};
        if (feedbackScratch_[i].errorFlags != 0U) {
            RCLCPP_WARN(logger_,
                        "Servo ID %u reported hardware error status during activation read: err=0x%02X.",
                        servoIdsScratch_[i], feedbackScratch_[i].errorFlags);
        }
    }

    // 2. Configure motion profile (Accel=0, GoalTime=0, GoalSpeed=0) and enable torque
    for (size_t i = 0; i < kNumJoints; ++i) {
        const uint8_t id = jointConfigs_[i].servoId;
        if (!bus_->configureMotionProfile(id, 0, 0, 0)) {
            RCLCPP_WARN(logger_, "Failed to configure motion profile for servo ID %u (err=0x%02X).",
                        id, bus_->getLastErrorFlags());
        }
        if (!bus_->setTorqueEnable(id, true)) {
            RCLCPP_ERROR(logger_, "Failed to enable torque for servo ID %u (err=0x%02X).",
                         id, bus_->getLastErrorFlags());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    RCLCPP_INFO(logger_, "HexapodSystemHardware activated with 18 servos.");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (bus_ && !disableAllTorque()) {
        RCLCPP_WARN(logger_, "Failed to confirm torque disable on one or more servos during deactivation.");
    }
    RCLCPP_INFO(logger_, "HexapodSystemHardware deactivated (torque disabled).");
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> HexapodSystemHardware::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> stateInterfaces;
    stateInterfaces.reserve(kNumJoints * 3);
    for (size_t i = 0; i < kNumJoints; ++i) {
        const std::string& name = info_.joints[i].name;
        stateInterfaces.emplace_back(name, hardware_interface::HW_IF_POSITION, &hwStatesPos_[i]);
        stateInterfaces.emplace_back(name, hardware_interface::HW_IF_VELOCITY, &hwStatesVel_[i]);
        stateInterfaces.emplace_back(name, hardware_interface::HW_IF_EFFORT, &hwStatesEff_[i]);
    }
    return stateInterfaces;
}

std::vector<hardware_interface::CommandInterface> HexapodSystemHardware::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> commandInterfaces;
    commandInterfaces.reserve(kNumJoints);
    for (size_t i = 0; i < kNumJoints; ++i) {
        commandInterfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hwCommands_[i]);
    }
    return commandInterfaces;
}

void HexapodSystemHardware::publishDiagnosticsIfDue() {
    if (!diagPublisher_) {
        return;
    }

    const rclcpp::Time now = steadyClock_->now();
    if ((now - lastDiagPublishTime_).seconds() < 0.5) {
        return;
    }
    lastDiagPublishTime_ = now;

    double minV = 99.0;
    double sumV = 0.0;
    size_t validCount = 0;
    uint8_t maxT = 0;
    uint8_t maxTId = 0;
    uint8_t errMask = 0;

    for (size_t i = 0; i < kNumJoints; ++i) {
        const auto& h = healthStates_[i];
        if (!h.valid) {
            continue;
        }
        ++validCount;
        minV = std::min(minV, h.voltageVolts);
        sumV += h.voltageVolts;
        if (h.temperatureCelsius >= maxT) {
            maxT = h.temperatureCelsius;
            maxTId = servoIdsScratch_[i];
        }
        errMask |= h.hardwareErrorFlags;
    }

    const double avgV = (validCount > 0) ? (sumV / static_cast<double>(validCount)) : 0.0;
    if (validCount == 0) {
        minV = 0.0;
    }

    if (diagPublisher_->trylock()) {
        auto& msg = diagPublisher_->msg_;
        msg.header.stamp = now;
        auto& st = msg.status[0];
        const bool tripped = safetyTripped_.load(std::memory_order_acquire);
        st.level = tripped ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
                           : diagnostic_msgs::msg::DiagnosticStatus::OK;
        st.message = tripped ? "Safety tripped" : "OK";

        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.2f", minV);
        st.values[0].value.assign(buf);
        std::snprintf(buf, sizeof(buf), "%.2f", avgV);
        st.values[1].value.assign(buf);
        std::snprintf(buf, sizeof(buf), "%u", maxT);
        st.values[2].value.assign(buf);
        std::snprintf(buf, sizeof(buf), "%u", maxTId);
        st.values[3].value.assign(buf);
        std::snprintf(buf, sizeof(buf), "0x%02X", errMask);
        st.values[4].value.assign(buf);
        st.values[5].value.assign(tripped ? "true" : "false");

        diagPublisher_->unlockAndPublish();
    }
}

hardware_interface::return_type HexapodSystemHardware::read(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
    if (!bus_) {
        return hardware_interface::return_type::ERROR;
    }

    const rclcpp::Time readStart = steadyClock_->now();

    const bool allOk = bus_->syncReadJointStates(jointConfigs_, feedbackScratch_);
    bool hasServoError = false;
    std::array<char, 256> errSummary{};
    size_t errOffset = 0;

    for (size_t i = 0; i < kNumJoints; ++i) {
        if (feedbackScratch_[i].valid) {
            hwStatesPos_[i] = feedbackScratch_[i].positionRad;
            hwStatesVel_[i] = feedbackScratch_[i].velocityRadPerSec;
            hwStatesEff_[i] = feedbackScratch_[i].effortNm;
        }
        if (feedbackScratch_[i].errorFlags != 0U) {
            hasServoError = true;
            if (errOffset + 1 < errSummary.size()) {
                const int written = std::snprintf(
                    errSummary.data() + errOffset,
                    errSummary.size() - errOffset,
                    "%sID %u: 0x%02X",
                    (errOffset > 0) ? ", " : "",
                    static_cast<unsigned int>(servoIdsScratch_[i]),
                    static_cast<unsigned int>(feedbackScratch_[i].errorFlags));
                if (written > 0) {
                    const size_t step = static_cast<size_t>(written);
                    if (step < errSummary.size() - errOffset) {
                        errOffset += step;
                    } else {
                        errOffset = errSummary.size() - 1;
                    }
                }
            }
        }
    }

    if (hasServoError) {
        RCLCPP_WARN_THROTTLE(
            logger_, *steadyClock_, 2000,
            "Servo hardware error status reported during syncReadJointStates (%s).",
            errSummary.data());
    }

    if (!allOk) {
        RCLCPP_WARN_THROTTLE(
            logger_, *steadyClock_, 2000,
            "Transient serial read error during syncReadJointStates (partial feedback kept).");
    }

    // Round-robin health telemetry: 1 servo per RT cycle (~100 us at 1 Mbps).
    // Only poll health when syncReadJointStates() succeeded to protect the RT cycle budget on bus errors.
    if (allOk) {
        const uint8_t targetId = servoIdsScratch_[telemetryIndex_];
        ServoHealth& health = healthStates_[telemetryIndex_];
        if (bus_->readServoHealth(targetId, health) && health.valid) {
            if (health.hardwareErrorFlags != 0U) {
                RCLCPP_WARN_THROTTLE(
                    logger_, *steadyClock_, 2000,
                    "Servo ID %u reported hardware error status in health read: err=0x%02X (V=%.1fV, T=%uC).",
                    targetId, health.hardwareErrorFlags, health.voltageVolts, health.temperatureCelsius);
            }

            const bool underVoltage = (health.voltageVolts < minVoltageV_);
            const bool servoFault = (health.temperatureCelsius > maxTemperatureC_) ||
                                    (health.hardwareErrorFlags != 0U);

            voltageDebounceCounter_ = underVoltage ? (voltageDebounceCounter_ + 1U) : 0U;
            servoVoltageCounters_[telemetryIndex_] =
                underVoltage ? (servoVoltageCounters_[telemetryIndex_] + 1U) : 0U;
            servoFaultCounters_[telemetryIndex_] =
                servoFault ? (servoFaultCounters_[telemetryIndex_] + 1U) : 0U;

            if (voltageDebounceCounter_ >= faultDebounceCount_ ||
                servoVoltageCounters_[telemetryIndex_] >= faultDebounceCount_ ||
                servoFaultCounters_[telemetryIndex_] >= faultDebounceCount_) {
                lastFaultServoId_ = targetId;
                lastFaultVoltageV_ = health.voltageVolts;
                lastFaultTempC_ = health.temperatureCelsius;
                lastFaultErrMask_ = health.hardwareErrorFlags;

                const bool estop = estopActive_.load(std::memory_order_acquire);
                const bool alreadyTripped = safetyTripped_.exchange(true, std::memory_order_acq_rel);
                if (!alreadyTripped) {
                    RCLCPP_ERROR(
                        logger_,
                        "SAFETY FAULT TRIPPED (%s): servo ID %u "
                        "(V=%.2fV [min %.2fV], T=%uC [max %uC], err=0x%02X).",
                        shutdownOnFault_ ? "shutdown_on_fault=true, torque will be disabled"
                                         : "shutdown_on_fault=false, torque kept enabled",
                        static_cast<unsigned int>(lastFaultServoId_),
                        lastFaultVoltageV_,
                        minVoltageV_,
                        static_cast<unsigned int>(lastFaultTempC_),
                        static_cast<unsigned int>(maxTemperatureC_),
                        static_cast<unsigned int>(lastFaultErrMask_));
                } else if (estop) {
                    RCLCPP_ERROR_THROTTLE(
                        logger_, *steadyClock_, 5000,
                        "Hardware fault detected while E-Stop is active (torque disabled): "
                        "servo ID %u (V=%.2fV [min %.2fV], T=%uC [max %uC], err=0x%02X).",
                        static_cast<unsigned int>(lastFaultServoId_),
                        lastFaultVoltageV_,
                        minVoltageV_,
                        static_cast<unsigned int>(lastFaultTempC_),
                        static_cast<unsigned int>(maxTemperatureC_),
                        static_cast<unsigned int>(lastFaultErrMask_));
                } else if (!shutdownOnFault_) {
                    RCLCPP_ERROR_THROTTLE(
                        logger_, *steadyClock_, 5000,
                        "SAFETY FAULT still active (shutdown_on_fault=false, torque kept enabled): "
                        "servo ID %u (V=%.2fV [min %.2fV], T=%uC [max %uC], err=0x%02X). "
                        "Call /hexapod/reset_safety to clear.",
                        static_cast<unsigned int>(lastFaultServoId_),
                        lastFaultVoltageV_,
                        minVoltageV_,
                        static_cast<unsigned int>(lastFaultTempC_),
                        static_cast<unsigned int>(maxTemperatureC_),
                        static_cast<unsigned int>(lastFaultErrMask_));
                }
            }
        } else if (bus_->getLastErrorFlags() != 0U) {
            RCLCPP_WARN_THROTTLE(
                logger_, *steadyClock_, 2000,
                "Servo ID %u reported hardware error status during readServoHealth: err=0x%02X.",
                bus_->getLastErrorId(), bus_->getLastErrorFlags());
        }
        telemetryIndex_ = (telemetryIndex_ + 1U) % kNumJoints;
    }

    publishDiagnosticsIfDue();

    const double readDurationMs = (steadyClock_->now() - readStart).seconds() * 1000.0;
    const double periodMs = period.seconds() * 1000.0;
    if (periodMs > 0.0 && readDurationMs > periodMs) {
        RCLCPP_WARN_THROTTLE(
            logger_, *steadyClock_, 2000,
            "Hardware read() overran control period (%.2f ms > %.2f ms).",
            readDurationMs, periodMs);
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type HexapodSystemHardware::write(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    if (!bus_) {
        return hardware_interface::return_type::ERROR;
    }

    const bool estopReq = estopRequested_.exchange(false, std::memory_order_acq_rel);
    const bool resetReq = resetSafetyRequested_.exchange(false, std::memory_order_acq_rel);

    if (estopReq) {
        estopActive_.store(true, std::memory_order_release);
        safetyTripped_.store(true, std::memory_order_release);
        torqueCutApplied_ = false;
        if (resetReq) {
            RCLCPP_WARN(
                logger_,
                "Simultaneous E-Stop and safety reset requested: E-Stop takes priority (reset ignored).");
        }
    } else if (resetReq) {
        if (!bus_->syncReadJointStates(jointConfigs_, feedbackScratch_)) {
            RCLCPP_ERROR(
                logger_,
                "Safety reset aborted: failed to read fresh positions from all 18 servos.");
            for (size_t i = 0; i < kNumJoints; ++i) {
                if (!feedbackScratch_[i].valid || feedbackScratch_[i].errorFlags != 0U) {
                    RCLCPP_ERROR(
                        logger_,
                        "  servo ID %u: valid=%s, err=0x%02X.",
                        servoIdsScratch_[i],
                        feedbackScratch_[i].valid ? "true" : "false",
                        feedbackScratch_[i].errorFlags);
                }
            }
            safetyTripped_.store(true, std::memory_order_release);
        } else {
            for (size_t i = 0; i < kNumJoints; ++i) {
                hwStatesPos_[i] = feedbackScratch_[i].positionRad;
                hwStatesVel_[i] = feedbackScratch_[i].velocityRadPerSec;
                hwStatesEff_[i] = feedbackScratch_[i].effortNm;
                hwCommands_[i] = hwStatesPos_[i];
                if (feedbackScratch_[i].errorFlags != 0U) {
                    RCLCPP_WARN(
                        logger_,
                        "Servo ID %u reported hardware error status during safety reset read: err=0x%02X.",
                        servoIdsScratch_[i], feedbackScratch_[i].errorFlags);
                }
            }

            bool allTorqueEnabled = true;
            for (size_t i = 0; i < kNumJoints; ++i) {
                if (!bus_->setTorqueEnable(servoIdsScratch_[i], true)) {
                    RCLCPP_ERROR(
                        logger_,
                        "Safety reset failed: could not re-enable torque for servo ID %u (err=0x%02X).",
                        servoIdsScratch_[i], bus_->getLastErrorFlags());
                    allTorqueEnabled = false;
                }
            }

            if (allTorqueEnabled) {
                safetyTripped_.store(false, std::memory_order_release);
                estopActive_.store(false, std::memory_order_release);
                voltageDebounceCounter_ = 0;
                servoFaultCounters_.fill(0);
                servoVoltageCounters_.fill(0);
                torqueCutApplied_ = false;
                lastFaultServoId_ = 0;
                lastFaultVoltageV_ = 0.0;
                lastFaultTempC_ = 0;
                lastFaultErrMask_ = 0;
                RCLCPP_INFO(logger_, "Safety reset applied: torque re-enabled at fresh measured positions.");
            } else {
                // Keep robot in a safe tripped state if any servo failed to re-enable torque
                estopActive_.store(true, std::memory_order_release);
                safetyTripped_.store(true, std::memory_order_release);
                torqueCutApplied_ = false;
            }
        }
    }

    const bool estop = estopActive_.load(std::memory_order_acquire);
    if (estop || (safetyTripped_.load(std::memory_order_acquire) && shutdownOnFault_)) {
        if (!torqueCutApplied_) {
            torqueCutApplied_ = disableAllTorque();
        }
        if (estop) {
            RCLCPP_ERROR_THROTTLE(
                logger_, *steadyClock_, 2000,
                "E-STOP / TORQUE LOCKOUT ACTIVE: %s",
                torqueCutApplied_ ? "torque disabled!" : "torque disable pending (retrying)!");
        } else {
            RCLCPP_ERROR_THROTTLE(
                logger_, *steadyClock_, 2000,
                "SAFETY TRIPPED (servo ID %u, voltage=%.2fV, temp=%uC, err=0x%02X): %s",
                static_cast<unsigned int>(lastFaultServoId_),
                lastFaultVoltageV_,
                static_cast<unsigned int>(lastFaultTempC_),
                static_cast<unsigned int>(lastFaultErrMask_),
                torqueCutApplied_ ? "torque disabled!" : "torque disable pending (retrying)!");
        }
        return hardware_interface::return_type::OK;
    }

    // If a reset failed while shutdownOnFault_ is false, avoid issuing motion commands on this cycle
    if (resetReq && safetyTripped_.load(std::memory_order_acquire)) {
        return hardware_interface::return_type::OK;
    }

    bool watchdogTimedOut = false;
    if (commandWatchdogTimeoutSec_ > 0.0 && hasReceivedCommand_.load(std::memory_order_acquire)) {
        const int64_t ageNs = steadyClock_->now().nanoseconds() - lastCommandNs_.load(std::memory_order_acquire);
        const int64_t timeoutNs = static_cast<int64_t>(commandWatchdogTimeoutSec_ * 1e9);
        if (ageNs > timeoutNs) {
            watchdogTimedOut = true;
            RCLCPP_ERROR_THROTTLE(
                logger_, *steadyClock_, 2000,
                "Hardware command watchdog timed out (>%.2fs): holding measured positions.",
                commandWatchdogTimeoutSec_);
        }
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        const double rawCmd = (watchdogTimedOut || !std::isfinite(hwCommands_[i]))
                                  ? hwStatesPos_[i]
                                  : hwCommands_[i];
        const double cmdRad = std::clamp(rawCmd, lowerLimits_[i], upperLimits_[i]);
        const uint16_t rawTicks = Sts3215Bus::jointRadToTicks(cmdRad, jointConfigs_[i]);
        goalTicksScratch_[i] = std::clamp(rawTicks, kMinSafeTicks, kMaxSafeTicks);
    }

    if (!bus_->syncWriteGoalPositions(servoIdsScratch_, goalTicksScratch_)) {
        RCLCPP_WARN_THROTTLE(
            logger_, *steadyClock_, 2000,
            "Transient serial write error during syncWriteGoalPositions.");
    }

    return hardware_interface::return_type::OK;
}

}  // namespace hexapod::hardware

PLUGINLIB_EXPORT_CLASS(hexapod::hardware::HexapodSystemHardware, hardware_interface::SystemInterface)
