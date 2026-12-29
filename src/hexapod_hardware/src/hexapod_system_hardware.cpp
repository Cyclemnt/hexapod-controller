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
    if (trimmed.find('x') != std::string::npos || trimmed.find('X') != std::string::npos) {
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
        diagStopRequested_.store(true, std::memory_order_release);
        diagThread_.request_stop();
        try {
            std::unique_lock<std::mutex> lock(diagExecutorMutex_);
            if (diagExecutor_) {
                diagExecutor_->cancel();
            }
            diagExitCv_.wait(lock, [this]() { return diagThreadExited_; });
        } catch (...) {
        }
        diagThread_.join();
    }
}

void HexapodSystemHardware::resetTorqueCutState() noexcept {
    broadcastTorqueCutSent_ = false;
    torqueCutApplied_ = false;
    torqueVerifyExhausted_ = false;
    torqueVerifyIndex_ = 0;
    torqueDisableConfirmed_.fill(false);
    torqueDisableAttempts_.fill(0);
    lastTorqueBroadcastTime_ = rclcpp::Time(0, 0, RCL_STEADY_TIME);
    lastTorqueVerifyAttemptTime_ = rclcpp::Time(0, 0, RCL_STEADY_TIME);
}

bool HexapodSystemHardware::disableAllTorque(size_t confirmCount) {
    if (!bus_) {
        return true;
    }

    // Broadcast first so all reachable servos drop torque immediately (~0.08 ms) even if one is dead.
    const bool broadcastOk = bus_->setTorqueEnable(Sts3215Protocol::kBroadcastId, false);
    if (!broadcastOk) {
        RCLCPP_ERROR(
            logger_,
            "Failed to send broadcast torque disable frame (0x%02X).",
            static_cast<unsigned int>(Sts3215Protocol::kBroadcastId));
    }

    const size_t limit = std::min(confirmCount, kNumJoints);
    bool allConfirmed = true;
    for (size_t i = 0; i < limit; ++i) {
        if (!bus_->setTorqueEnable(jointConfigs_[i].servoId, false, Sts3215Bus::kMaxSingleReadTimeoutMs)) {
            RCLCPP_WARN_THROTTLE(
                logger_, *steadyClock_, 2000,
                "Failed to confirm torque disable for servo ID %u (err=0x%02X).",
                static_cast<unsigned int>(jointConfigs_[i].servoId),
                static_cast<unsigned int>(bus_->getLastErrorFlags()));
            allConfirmed = false;
        }
    }
    return broadcastOk && allConfirmed;
}

void HexapodSystemHardware::serviceTorqueDisableRt() {
    if (!bus_) {
        return;
    }

    const rclcpp::Time now = steadyClock_->now();

    // 1. Immediate broadcast torque disable (no RX ACK wait), periodically refreshed until all 18 ACK.
    const bool broadcastDue =
        !broadcastTorqueCutSent_
            ? (lastTorqueBroadcastTime_.nanoseconds() == 0 ||
               (now - lastTorqueBroadcastTime_).seconds() >= kFailedBroadcastRetryIntervalSec)
            : (!torqueCutApplied_ &&
               (now - lastTorqueBroadcastTime_).seconds() >= kTorqueDisableRebroadcastIntervalSec);
    if (broadcastDue) {
        lastTorqueBroadcastTime_ = now;
        if (bus_->setTorqueEnable(Sts3215Protocol::kBroadcastId, false)) {
            broadcastTorqueCutSent_ = true;
        } else {
            RCLCPP_ERROR_THROTTLE(
                logger_, *steadyClock_, 2000,
                "Failed to send broadcast torque disable frame (0x%02X).",
                static_cast<unsigned int>(Sts3215Protocol::kBroadcastId));
        }
        return;
    }

    if (!broadcastTorqueCutSent_ || torqueCutApplied_ || torqueVerifyExhausted_) {
        return;
    }

    // 2. Bounded, throttled individual confirmation (at most 1 servo per RT cycle, <= 3 ms timeout).
    if (lastTorqueVerifyAttemptTime_.nanoseconds() > 0 &&
        (now - lastTorqueVerifyAttemptTime_).seconds() < kTorqueDisableRetryIntervalSec) {
        return;
    }

    size_t targetIdx = kNumJoints;
    bool anyUnconfirmed = false;
    for (size_t offset = 0; offset < kNumJoints; ++offset) {
        const size_t idx = (torqueVerifyIndex_ + offset) % kNumJoints;
        if (!torqueDisableConfirmed_[idx]) {
            anyUnconfirmed = true;
            if (torqueDisableAttempts_[idx] < kMaxTorqueDisableVerifyAttempts) {
                targetIdx = idx;
                break;
            }
        }
    }

    if (!anyUnconfirmed) {
        torqueCutApplied_ = true;
        return;
    }
    if (targetIdx == kNumJoints) {
        torqueVerifyExhausted_ = true;
        return;
    }

    ++torqueDisableAttempts_[targetIdx];
    const uint8_t targetId = servoIdsScratch_[targetIdx];
    if (bus_->setTorqueEnable(targetId, false, Sts3215Bus::kMaxSingleReadTimeoutMs)) {
        torqueDisableConfirmed_[targetIdx] = true;
    } else {
        lastTorqueVerifyAttemptTime_ = now;
        RCLCPP_WARN_THROTTLE(
            logger_, *steadyClock_, 2000,
            "Failed to confirm torque disable for servo ID %u (attempt %u/%u, err=0x%02X).",
            static_cast<unsigned int>(targetId),
            static_cast<unsigned int>(torqueDisableAttempts_[targetIdx]),
            static_cast<unsigned int>(kMaxTorqueDisableVerifyAttempts),
            static_cast<unsigned int>(bus_->getLastErrorFlags()));
    }
    torqueVerifyIndex_ = (targetIdx + 1U) % kNumJoints;

    bool allConfirmed = true;
    bool anyRetryLeft = false;
    for (size_t i = 0; i < kNumJoints; ++i) {
        if (!torqueDisableConfirmed_[i]) {
            allConfirmed = false;
            if (torqueDisableAttempts_[i] < kMaxTorqueDisableVerifyAttempts) {
                anyRetryLeft = true;
            }
        }
    }
    if (allConfirmed) {
        torqueCutApplied_ = true;
    } else if (!anyRetryLeft) {
        torqueVerifyExhausted_ = true;
    }
}

bool HexapodSystemHardware::preloadAndEnableAllTorque(uint32_t timeoutOverrideMs,
                                                      bool rollbackOnFailure,
                                                      bool warnOutsideSafeTicks) {
    if (!bus_) {
        return false;
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        const uint8_t id = servoIdsScratch_[i];
        const uint16_t initTicks = Sts3215Bus::jointRadToTicks(hwStatesPos_[i], jointConfigs_[i]);
        if (warnOutsideSafeTicks && (initTicks < kMinSafeTicks || initTicks > kMaxSafeTicks)) {
            RCLCPP_WARN(logger_,
                        "Servo ID %u initial position (%u ticks) is outside safe range [%u, %u].",
                        static_cast<unsigned int>(id),
                        static_cast<unsigned int>(initTicks),
                        static_cast<unsigned int>(kMinSafeTicks),
                        static_cast<unsigned int>(kMaxSafeTicks));
        }
        if (!bus_->writeWord(id, Sts3215Protocol::kRegGoalPosition, initTicks, timeoutOverrideMs)) {
            RCLCPP_ERROR(logger_,
                         "Failed to preload goal position for servo ID %u (err=0x%02X).",
                         static_cast<unsigned int>(id),
                         static_cast<unsigned int>(bus_->getLastErrorFlags()));
            if (rollbackOnFailure && !disableAllTorque(i)) {
                RCLCPP_WARN(logger_, "Rollback: failed to confirm torque disable on one or more servos.");
            }
            return false;
        }
        if (!bus_->setTorqueEnable(id, true, timeoutOverrideMs)) {
            RCLCPP_ERROR(logger_,
                         "Failed to enable torque for servo ID %u (err=0x%02X).",
                         static_cast<unsigned int>(id),
                         static_cast<unsigned int>(bus_->getLastErrorFlags()));
            // Confirm 0..i (including i in case the enable frame succeeded and only its ACK was lost).
            if (rollbackOnFailure && !disableAllTorque(i + 1U)) {
                RCLCPP_WARN(logger_, "Rollback: failed to confirm torque disable on one or more servos.");
            }
            return false;
        }
    }
    return true;
}

void HexapodSystemHardware::tripSafetyFault(uint8_t servoId, double voltageV,
                                            uint8_t tempC, uint8_t errMask) {
    const bool estop = estopActive_.load(std::memory_order_acquire);
    const bool alreadyTripped = safetyTripped_.exchange(true, std::memory_order_acq_rel);
    if (!alreadyTripped) {
        lastFaultServoId_ = servoId;
        lastFaultVoltageV_ = voltageV;
        lastFaultTempC_ = tempC;
        lastFaultErrMask_ = errMask;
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
            static_cast<unsigned int>(servoId),
            voltageV,
            minVoltageV_,
            static_cast<unsigned int>(tempC),
            static_cast<unsigned int>(maxTemperatureC_),
            static_cast<unsigned int>(errMask));
    } else if (!shutdownOnFault_) {
        RCLCPP_ERROR_THROTTLE(
            logger_, *steadyClock_, 5000,
            "SAFETY FAULT still active (shutdown_on_fault=false, torque kept enabled): "
            "root cause servo ID %u (V=%.2fV, T=%uC, err=0x%02X). "
            "Call /hexapod/reset_safety to clear.",
            static_cast<unsigned int>(lastFaultServoId_),
            lastFaultVoltageV_,
            static_cast<unsigned int>(lastFaultTempC_),
            static_cast<unsigned int>(lastFaultErrMask_));
    }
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
    watchdogCallbackGroup_.reset();
    resetSafetyCallbackGroup_.reset();
    estopCallbackGroup_.reset();
    diagPublisher_.reset();
    diagNode_.reset();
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
        const std::string trimmed = trimAscii(it->second);
        if (trimmed.empty()) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'serial_port': value must not be empty.");
            return hardware_interface::CallbackReturn::ERROR;
        }
        serialPortName_ = trimmed;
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
        if (!PosixSerialPort::isSupportedBaudrate(baudRate_)) {
            RCLCPP_ERROR(logger_, "Invalid parameter 'baud_rate'=%u: unsupported POSIX baud rate.",
                         baudRate_);
            return hardware_interface::CallbackReturn::ERROR;
        }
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
        if (mode == "auto") {
            halfDuplexEchoMode_ = EchoMode::kAuto;
        } else if (mode == "true" || mode == "True" || mode == "1") {
            halfDuplexEchoMode_ = EchoMode::kEnabled;
        } else if (mode == "false" || mode == "False" || mode == "0") {
            halfDuplexEchoMode_ = EchoMode::kDisabled;
        } else {
            RCLCPP_ERROR(
                logger_,
                "Invalid parameter 'half_duplex_echo'='%s': expected 'auto', 'true'/'True'/'1', or 'false'/'False'/'0'.",
                it->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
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
        commandWatchdogTopic_ = trimAscii(it->second);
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

    std::array<bool, 254> seenServoIds{};
    for (size_t i = 0; i < kNumJoints; ++i) {
        const auto& joint = info_.joints[i];
        if (joint.command_interfaces.size() != 1 ||
            joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
            RCLCPP_ERROR(logger_, "Joint '%s' must have exactly 1 position command interface.",
                         joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        bool hasPosState = false;
        bool hasVelState = false;
        bool hasEffState = false;
        for (const auto& iface : joint.state_interfaces) {
            if (iface.name == hardware_interface::HW_IF_POSITION) {
                hasPosState = true;
            } else if (iface.name == hardware_interface::HW_IF_VELOCITY) {
                hasVelState = true;
            } else if (iface.name == hardware_interface::HW_IF_EFFORT) {
                hasEffState = true;
            }
        }
        if (joint.state_interfaces.size() != 3 || !hasPosState || !hasVelState || !hasEffState) {
            RCLCPP_ERROR(
                logger_,
                "Joint '%s' must have exactly 3 state interfaces (position, velocity, effort).",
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
        if (seenServoIds[servoId]) {
            RCLCPP_ERROR(logger_, "Joint '%s': duplicate servo ID %u.",
                         joint.name.c_str(), static_cast<unsigned int>(servoId));
            return hardware_interface::CallbackReturn::ERROR;
        }
        seenServoIds[servoId] = true;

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

        const auto minIt = joint.parameters.find("min_position");
        const auto maxIt = joint.parameters.find("max_position");
        if (minIt == joint.parameters.end() || maxIt == joint.parameters.end()) {
            RCLCPP_ERROR(logger_,
                         "Joint '%s': missing required parameter(s) 'min_position'/'max_position'.",
                         joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        double lower = 0.0;
        double upper = 0.0;
        if (!parseDoubleParam(minIt->second, lower) || !parseDoubleParam(maxIt->second, upper) ||
            lower >= upper) {
            RCLCPP_ERROR(logger_,
                         "Joint '%s': invalid limits 'min_position'='%s', 'max_position'='%s' (expected finite min < max).",
                         joint.name.c_str(), minIt->second.c_str(), maxIt->second.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        lowerLimits_[i] = lower;
        upperLimits_[i] = upper;
        hwCommands_[i] = 0.0;
        hwStatesPos_[i] = 0.0;
        hwStatesVel_[i] = 0.0;
        hwStatesEff_[i] = 0.0;
        lastValidCommands_[i] = 0.0;
        watchdogHoldPositions_[i] = 0.0;
        healthStates_[i] = ServoHealth{};
    }

    watchdogHoldActive_ = false;
    feedbackFailureCounters_.fill(0U);
    servoStatusErrorCounters_.fill(0U);
    resetTorqueCutState();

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

    bus_ = std::make_unique<Sts3215Bus>(serialPort_, readTimeoutMs_);
    if (halfDuplexEchoMode_ == EchoMode::kEnabled) {
        bus_->setHalfDuplexEcho(true);
    } else if (halfDuplexEchoMode_ == EchoMode::kDisabled) {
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

        estopCallbackGroup_ = diagNode_->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        resetSafetyCallbackGroup_ = diagNode_->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        watchdogCallbackGroup_ = diagNode_->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);

        static constexpr auto kServiceWaitTimeout = std::chrono::milliseconds(1000);
        static constexpr auto kServicePollInterval = std::chrono::milliseconds(5);

        estopService_ = diagNode_->create_service<std_srvs::srv::Trigger>(
            "/hexapod/estop",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                const uint64_t seq = estopReqSeq_.fetch_add(1U, std::memory_order_acq_rel) + 1U;
                const auto deadline = std::chrono::steady_clock::now() + kServiceWaitTimeout;
                while (estopDoneSeq_.load(std::memory_order_acquire) < seq) {
                    if (diagStopRequested_.load(std::memory_order_acquire) || !rclcpp::ok() ||
                        std::chrono::steady_clock::now() >= deadline) {
                        res->success = false;
                        res->message =
                            "Emergency stop latched, but write() did not confirm broadcast torque disable before timeout.";
                        return;
                    }
                    std::this_thread::sleep_for(kServicePollInterval);
                }
                res->success = true;
                res->message =
                    "Emergency stop executed: broadcast torque disable frame sent (servo ACKs continue in background).";
            },
            rclcpp::ServicesQoS(),
            estopCallbackGroup_);

        resetSafetyService_ = diagNode_->create_service<std_srvs::srv::Trigger>(
            "/hexapod/reset_safety",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
                ResetSlotState expectedIdle = ResetSlotState::kIdle;
                if (!resetSafetyState_.compare_exchange_strong(
                        expectedIdle, ResetSlotState::kPending,
                        std::memory_order_acq_rel, std::memory_order_acquire)) {
                    res->success = false;
                    res->message = "Safety reset already in progress.";
                    return;
                }

                const auto deadline = std::chrono::steady_clock::now() + kServiceWaitTimeout;
                while (resetSafetyState_.load(std::memory_order_acquire) != ResetSlotState::kDone) {
                    if (diagStopRequested_.load(std::memory_order_acquire) || !rclcpp::ok() ||
                        std::chrono::steady_clock::now() >= deadline) {
                        ResetSlotState expectedPending = ResetSlotState::kPending;
                        if (resetSafetyState_.compare_exchange_strong(
                                expectedPending, ResetSlotState::kIdle,
                                std::memory_order_acq_rel, std::memory_order_acquire)) {
                            res->success = false;
                            res->message =
                                "Safety reset timed out or was cancelled before write() started it.";
                            return;
                        }
                        // write() already claimed the slot (kExecuting) or finished (kDone);
                        // wait for completion so the reply always matches the actual hardware action.
                        if (expectedPending == ResetSlotState::kExecuting) {
                            while (resetSafetyState_.load(std::memory_order_acquire) != ResetSlotState::kDone) {
                                std::this_thread::sleep_for(kServicePollInterval);
                            }
                        }
                        break;
                    }
                    std::this_thread::sleep_for(kServicePollInterval);
                }

                const SafetyResetResult result = resetSafetyResult_.load(std::memory_order_acquire);
                resetSafetyResult_.store(SafetyResetResult::kNone, std::memory_order_release);
                resetSafetyState_.store(ResetSlotState::kIdle, std::memory_order_release);

                switch (result) {
                    case SafetyResetResult::kSuccess:
                        res->success = true;
                        res->message = "Safety reset applied: torque re-enabled at fresh measured positions.";
                        break;
                    case SafetyResetResult::kFailedRead:
                        res->success = false;
                        res->message = "Safety reset aborted: failed to read fresh positions from all servos.";
                        break;
                    case SafetyResetResult::kFailedTorqueEnable:
                        res->success = false;
                        res->message =
                            "Safety reset failed: could not preload goal position or re-enable torque (E-Stop latched).";
                        break;
                    case SafetyResetResult::kPreemptedByEstop:
                        res->success = false;
                        res->message = "Safety reset ignored: simultaneous E-Stop took priority.";
                        break;
                    case SafetyResetResult::kNone:
                    default:
                        res->success = false;
                        res->message = "Safety reset was cancelled before execution.";
                        break;
                }
            },
            rclcpp::ServicesQoS(),
            resetSafetyCallbackGroup_);

        if (!commandWatchdogTopic_.empty() && commandWatchdogTimeoutSec_ > 0.0) {
            rclcpp::SubscriptionOptions subOptions;
            subOptions.callback_group = watchdogCallbackGroup_;
            commandWatchdogSub_ = diagNode_->create_subscription<std_msgs::msg::Float64MultiArray>(
                commandWatchdogTopic_, 10,
                [this](const std_msgs::msg::Float64MultiArray::SharedPtr /*msg*/) {
                    lastCommandNs_.store(steadyClock_->now().nanoseconds(), std::memory_order_release);
                    hasReceivedCommand_.store(true, std::memory_order_release);
                },
                subOptions);
        }

        diagStopRequested_.store(false, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(diagExecutorMutex_);
            diagThreadExited_ = false;
        }
        diagThread_ = std::jthread([this](std::stop_token stoken) {
            struct ExitFlag {
                std::mutex& mutex;
                std::condition_variable& cv;
                bool& exited;
                ~ExitFlag() noexcept {
                    try {
                        std::lock_guard<std::mutex> lock(mutex);
                        exited = true;
                    } catch (...) {
                    }
                    cv.notify_all();
                }
            } exitGuard{diagExecutorMutex_, diagExitCv_, diagThreadExited_};

            auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
                rclcpp::ExecutorOptions{}, 3);
            executor->add_node(diagNode_);
            {
                std::lock_guard<std::mutex> lock(diagExecutorMutex_);
                diagExecutor_ = executor;
                if (stoken.stop_requested() || diagStopRequested_.load(std::memory_order_acquire)) {
                    executor->cancel();
                }
            }
            if (!stoken.stop_requested() && !diagStopRequested_.load(std::memory_order_acquire) && rclcpp::ok()) {
                executor->spin();
            }
            {
                std::lock_guard<std::mutex> lock(diagExecutorMutex_);
                diagExecutor_.reset();
            }
            executor->remove_node(diagNode_);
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
    const uint64_t currentEstopSeq = estopReqSeq_.load(std::memory_order_acquire);
    lastProcessedEstopSeq_ = currentEstopSeq;
    estopDoneSeq_.store(currentEstopSeq, std::memory_order_release);
    resetSafetyState_.store(ResetSlotState::kIdle, std::memory_order_release);
    resetSafetyResult_.store(SafetyResetResult::kNone, std::memory_order_release);
    estopAwaitingBroadcast_ = false;
    hasReceivedCommand_.store(false, std::memory_order_release);
    watchdogHoldActive_ = false;
    resetTorqueCutState();
    voltageDebounceCounter_ = 0;
    feedbackFailureCounters_.fill(0U);
    servoStatusErrorCounters_.fill(0U);
    servoFaultCounters_.fill(0U);
    servoVoltageCounters_.fill(0);
    telemetryIndex_ = 0;
    lastFaultServoId_ = 0;
    lastFaultVoltageV_ = 0.0;
    lastFaultTempC_ = 0;
    lastFaultErrMask_ = 0;
    lastDiagPublishTime_ = steadyClock_->now();

    // 1. Read real servo positions before enabling torque (zero jump)
    if (!bus_->syncReadJointStates(jointConfigs_, feedbackScratch_)) {
        RCLCPP_ERROR(logger_, "Failed to read initial positions from all %zu servos on activation.", kNumJoints);
        for (size_t i = 0; i < kNumJoints; ++i) {
            if (!feedbackScratch_[i].valid || feedbackScratch_[i].errorFlags != 0U) {
                RCLCPP_ERROR(logger_, "  servo ID %u: valid=%s, err=0x%02X.",
                             static_cast<unsigned int>(servoIdsScratch_[i]),
                             feedbackScratch_[i].valid ? "true" : "false",
                             static_cast<unsigned int>(feedbackScratch_[i].errorFlags));
            }
        }
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        hwStatesPos_[i] = feedbackScratch_[i].positionRad;
        hwStatesVel_[i] = feedbackScratch_[i].velocityRadPerSec;
        hwStatesEff_[i] = feedbackScratch_[i].effortNm;
        hwCommands_[i] = hwStatesPos_[i];
        lastValidCommands_[i] = std::clamp(hwStatesPos_[i], lowerLimits_[i], upperLimits_[i]);
        watchdogHoldPositions_[i] = lastValidCommands_[i];
        healthStates_[i] = ServoHealth{};
        if (feedbackScratch_[i].errorFlags != 0U) {
            RCLCPP_WARN(logger_,
                        "Servo ID %u reported hardware error status during activation read: err=0x%02X.",
                        static_cast<unsigned int>(servoIdsScratch_[i]),
                        static_cast<unsigned int>(feedbackScratch_[i].errorFlags));
        }
    }

    // 2. Configure motion profile, preload current position into goal_position (prevents stale target jump),
    //    and enable torque with full rollback on any failure.
    for (size_t i = 0; i < kNumJoints; ++i) {
        const uint8_t id = jointConfigs_[i].servoId;
        if (!bus_->configureMotionProfile(id, 0, 0, 0)) {
            RCLCPP_WARN(logger_, "Failed to configure motion profile for servo ID %u (err=0x%02X).",
                        static_cast<unsigned int>(id),
                        static_cast<unsigned int>(bus_->getLastErrorFlags()));
        }
    }
    if (!preloadAndEnableAllTorque(0, true, true)) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(logger_, "HexapodSystemHardware activated with %zu servos.", kNumJoints);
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
        errMask |= feedbackScratch_[i].errorFlags;
        const auto& h = healthStates_[i];
        if (!h.valid) {
            continue;
        }
        ++validCount;
        minV = std::min(minV, h.voltageVolts);
        sumV += h.voltageVolts;
        if (h.temperatureCelsius > maxT) {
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
    const double periodMs = period.seconds() * 1000.0;

    const bool allOk = bus_->syncReadJointStates(jointConfigs_, feedbackScratch_);
    bool hasServoError = false;
    std::array<char, 256> errSummary{};
    size_t errOffset = 0;

    for (size_t i = 0; i < kNumJoints; ++i) {
        if (feedbackScratch_[i].valid) {
            feedbackFailureCounters_[i] = 0U;
            hwStatesPos_[i] = feedbackScratch_[i].positionRad;
            hwStatesVel_[i] = feedbackScratch_[i].velocityRadPerSec;
            hwStatesEff_[i] = feedbackScratch_[i].effortNm;
        } else {
            if (feedbackFailureCounters_[i] < kFeedbackFailureDebounceCount) {
                ++feedbackFailureCounters_[i];
            }
            if (feedbackFailureCounters_[i] >= kFeedbackFailureDebounceCount) {
                // Keep the last known position for TF, but mark dynamic feedback unavailable.
                // LocomotionEngineNode treats non-finite velocity/effort as an invalid joint sample.
                const double invalid = std::numeric_limits<double>::quiet_NaN();
                hwStatesVel_[i] = invalid;
                hwStatesEff_[i] = invalid;
            }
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

            // Track status-packet error flags independently from round-robin temperature/voltage counters
            // so a 0x00 status byte never clears a thermal threshold fault detected in readServoHealth().
            if (servoStatusErrorCounters_[i] < faultDebounceCount_) {
                ++servoStatusErrorCounters_[i];
            }
            if (servoStatusErrorCounters_[i] >= faultDebounceCount_) {
                const auto& cachedHealth = healthStates_[i];
                tripSafetyFault(
                    servoIdsScratch_[i],
                    cachedHealth.valid ? cachedHealth.voltageVolts : 0.0,
                    cachedHealth.valid ? cachedHealth.temperatureCelsius : 0U,
                    feedbackScratch_[i].errorFlags);
            }
        } else if (feedbackScratch_[i].valid) {
            servoStatusErrorCounters_[i] = 0U;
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

    // Round-robin health telemetry: 1 servo per RT cycle (~0.4 ms typical, capped at 3 ms).
    // Skip only the servo that failed syncReadJointStates() (and advance index so the other 17 stay monitored),
    // or defer when insufficient period budget remains.
    const uint8_t targetId = servoIdsScratch_[telemetryIndex_];
    if (!feedbackScratch_[telemetryIndex_].valid) {
        telemetryIndex_ = (telemetryIndex_ + 1U) % kNumJoints;
    } else {
        const double elapsedBeforeHealthMs = (steadyClock_->now() - readStart).seconds() * 1000.0;
        const double healthTimeoutMs = static_cast<double>(
            std::min(readTimeoutMs_, Sts3215Bus::kMaxSingleReadTimeoutMs));
        const double maxHealthDeadlineMs = (periodMs > 4.0) ? (periodMs - 2.0) : periodMs;
        const bool hasHealthBudget =
            (periodMs <= 0.0) || ((elapsedBeforeHealthMs + healthTimeoutMs) <= maxHealthDeadlineMs);

        if (hasHealthBudget) {
            ServoHealth& health = healthStates_[telemetryIndex_];
            if (bus_->readServoHealth(targetId, health) && health.valid) {
                if (health.hardwareErrorFlags != 0U) {
                    RCLCPP_WARN_THROTTLE(
                        logger_, *steadyClock_, 2000,
                        "Servo ID %u reported hardware error status in health read: err=0x%02X (V=%.1fV, T=%uC).",
                        static_cast<unsigned int>(targetId),
                        static_cast<unsigned int>(health.hardwareErrorFlags),
                        health.voltageVolts,
                        static_cast<unsigned int>(health.temperatureCelsius));
                }

                const bool underVoltage = (health.voltageVolts < minVoltageV_);
                const bool servoFault = (health.temperatureCelsius > maxTemperatureC_) ||
                                        (health.hardwareErrorFlags != 0U);

                voltageDebounceCounter_ = underVoltage
                    ? std::min(voltageDebounceCounter_ + 1U, faultDebounceCount_)
                    : 0U;
                servoVoltageCounters_[telemetryIndex_] = underVoltage
                    ? std::min(servoVoltageCounters_[telemetryIndex_] + 1U, faultDebounceCount_)
                    : 0U;
                servoFaultCounters_[telemetryIndex_] = servoFault
                    ? std::min(servoFaultCounters_[telemetryIndex_] + 1U, faultDebounceCount_)
                    : 0U;

                if (voltageDebounceCounter_ >= faultDebounceCount_ ||
                    servoVoltageCounters_[telemetryIndex_] >= faultDebounceCount_ ||
                    servoFaultCounters_[telemetryIndex_] >= faultDebounceCount_) {
                    tripSafetyFault(targetId, health.voltageVolts,
                                    health.temperatureCelsius, health.hardwareErrorFlags);
                }
            } else if (bus_->getLastErrorFlags() != 0U) {
                RCLCPP_WARN_THROTTLE(
                    logger_, *steadyClock_, 2000,
                    "Servo ID %u reported hardware error status during readServoHealth: err=0x%02X.",
                    static_cast<unsigned int>(bus_->getLastErrorId()),
                    static_cast<unsigned int>(bus_->getLastErrorFlags()));
            }
            telemetryIndex_ = (telemetryIndex_ + 1U) % kNumJoints;
        }
    }

    publishDiagnosticsIfDue();

    const double readDurationMs = (steadyClock_->now() - readStart).seconds() * 1000.0;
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

    const uint64_t reqEstopSeq = estopReqSeq_.load(std::memory_order_acquire);
    const bool estopReq = (reqEstopSeq != lastProcessedEstopSeq_);
    if (estopReq) {
        lastProcessedEstopSeq_ = reqEstopSeq;
        estopAwaitingBroadcast_ = true;
    }

    ResetSlotState expectedPending = ResetSlotState::kPending;
    const bool resetReq = resetSafetyState_.compare_exchange_strong(
        expectedPending, ResetSlotState::kExecuting,
        std::memory_order_acq_rel, std::memory_order_acquire);

    if (estopReq) {
        estopActive_.store(true, std::memory_order_release);
        safetyTripped_.store(true, std::memory_order_release);
        resetTorqueCutState();
        if (resetReq) {
            resetSafetyResult_.store(SafetyResetResult::kPreemptedByEstop, std::memory_order_release);
            resetSafetyState_.store(ResetSlotState::kDone, std::memory_order_release);
            RCLCPP_WARN(
                logger_,
                "Simultaneous E-Stop and safety reset requested: E-Stop takes priority (reset ignored).");
        }
    } else if (resetReq) {
        if (!bus_->syncReadJointStates(jointConfigs_, feedbackScratch_)) {
            RCLCPP_ERROR(
                logger_,
                "Safety reset aborted: failed to read fresh positions from all %zu servos.",
                kNumJoints);
            for (size_t i = 0; i < kNumJoints; ++i) {
                if (!feedbackScratch_[i].valid || feedbackScratch_[i].errorFlags != 0U) {
                    RCLCPP_ERROR(
                        logger_,
                        "  servo ID %u: valid=%s, err=0x%02X.",
                        static_cast<unsigned int>(servoIdsScratch_[i]),
                        feedbackScratch_[i].valid ? "true" : "false",
                        static_cast<unsigned int>(feedbackScratch_[i].errorFlags));
                }
            }
            safetyTripped_.store(true, std::memory_order_release);
            resetSafetyResult_.store(SafetyResetResult::kFailedRead, std::memory_order_release);
            resetSafetyState_.store(ResetSlotState::kDone, std::memory_order_release);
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
                        static_cast<unsigned int>(servoIdsScratch_[i]),
                        static_cast<unsigned int>(feedbackScratch_[i].errorFlags));
                }
            }

            if (preloadAndEnableAllTorque(Sts3215Bus::kMaxSingleReadTimeoutMs, false, false)) {
                safetyTripped_.store(false, std::memory_order_release);
                estopActive_.store(false, std::memory_order_release);
                hasReceivedCommand_.store(false, std::memory_order_release);
                voltageDebounceCounter_ = 0;
                servoStatusErrorCounters_.fill(0);
                servoFaultCounters_.fill(0);
                servoVoltageCounters_.fill(0);
                watchdogHoldActive_ = false;
                for (size_t i = 0; i < kNumJoints; ++i) {
                    lastValidCommands_[i] = std::clamp(hwStatesPos_[i], lowerLimits_[i], upperLimits_[i]);
                    watchdogHoldPositions_[i] = lastValidCommands_[i];
                }
                resetTorqueCutState();
                lastFaultServoId_ = 0;
                lastFaultVoltageV_ = 0.0;
                lastFaultTempC_ = 0;
                lastFaultErrMask_ = 0;
                RCLCPP_INFO(logger_, "Safety reset applied: torque re-enabled at fresh measured positions.");
                resetSafetyResult_.store(SafetyResetResult::kSuccess, std::memory_order_release);
                resetSafetyState_.store(ResetSlotState::kDone, std::memory_order_release);
            } else {
                // Keep robot in a safe tripped state; serviceTorqueDisableRt() broadcasts torque-off below.
                estopActive_.store(true, std::memory_order_release);
                safetyTripped_.store(true, std::memory_order_release);
                resetTorqueCutState();
                resetSafetyResult_.store(SafetyResetResult::kFailedTorqueEnable, std::memory_order_release);
                resetSafetyState_.store(ResetSlotState::kDone, std::memory_order_release);
            }
        }
    }

    const bool estop = estopActive_.load(std::memory_order_acquire);
    if (estop || (safetyTripped_.load(std::memory_order_acquire) && shutdownOnFault_)) {
        serviceTorqueDisableRt();
        if (estopAwaitingBroadcast_ && broadcastTorqueCutSent_) {
            estopAwaitingBroadcast_ = false;
            estopDoneSeq_.store(lastProcessedEstopSeq_, std::memory_order_release);
        }
        const char* cutStatus = torqueCutApplied_
            ? "torque disabled (all 18 confirmed)!"
            : (torqueVerifyExhausted_
                   ? "broadcast torque disable sent (some servos did not ACK)!"
                   : (broadcastTorqueCutSent_
                          ? "broadcast torque disable sent (confirming servos)!"
                          : "torque disable pending (retrying broadcast)!"));
        if (estop) {
            RCLCPP_ERROR_THROTTLE(
                logger_, *steadyClock_, 2000,
                "E-STOP / TORQUE LOCKOUT ACTIVE: %s",
                cutStatus);
        } else {
            RCLCPP_ERROR_THROTTLE(
                logger_, *steadyClock_, 2000,
                "SAFETY TRIPPED (servo ID %u, voltage=%.2fV, temp=%uC, err=0x%02X): %s",
                static_cast<unsigned int>(lastFaultServoId_),
                lastFaultVoltageV_,
                static_cast<unsigned int>(lastFaultTempC_),
                static_cast<unsigned int>(lastFaultErrMask_),
                cutStatus);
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
        }
    }

    if (watchdogTimedOut) {
        if (!watchdogHoldActive_) {
            watchdogHoldPositions_ = lastValidCommands_;
            watchdogHoldActive_ = true;
            RCLCPP_ERROR(
                logger_,
                "Hardware command watchdog timed out (>%.2fs): latching last valid positions.",
                commandWatchdogTimeoutSec_);
        } else {
            RCLCPP_ERROR_THROTTLE(
                logger_, *steadyClock_, 2000,
                "Hardware command watchdog timed out (>%.2fs): holding latched positions.",
                commandWatchdogTimeoutSec_);
        }
    } else if (watchdogHoldActive_) {
        watchdogHoldActive_ = false;
        RCLCPP_INFO(
            logger_,
            "Hardware command watchdog recovered: resuming command execution.");
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        double cmdRad = 0.0;
        if (watchdogHoldActive_) {
            cmdRad = watchdogHoldPositions_[i];
        } else if (std::isfinite(hwCommands_[i])) {
            cmdRad = std::clamp(hwCommands_[i], lowerLimits_[i], upperLimits_[i]);
            lastValidCommands_[i] = cmdRad;
        } else {
            cmdRad = lastValidCommands_[i];
            RCLCPP_WARN_THROTTLE(
                logger_, *steadyClock_, 2000,
                "Non-finite command on joint '%s' (ID %u): holding last valid position.",
                info_.joints[i].name.c_str(),
                static_cast<unsigned int>(servoIdsScratch_[i]));
        }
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
