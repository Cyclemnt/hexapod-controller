#include "hexapod_hardware/hexapod_system_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "hexapod_hardware/params.hpp"

namespace hexapod::hardware {
namespace {
constexpr uint16_t kMinSafeTicks = 1024;
constexpr uint16_t kMaxSafeTicks = 3072;
constexpr double kRadPerTick = 2.0 * std::numbers::pi / 4096.0;
constexpr uint32_t kReadFailureDebounce = 3;
constexpr double kResumeSec = 2.5;  // ramp back to the commands after torque is re-enabled
constexpr uint32_t kShortMs = Sts3215Bus::kShortTimeoutMs;

/// Sign-magnitude servo values.
double signMagnitude(uint16_t raw, uint16_t signBit, uint16_t max) {
    const double magnitude = std::min<uint16_t>(raw & (signBit - 1), max);
    return (raw & signBit) != 0 ? -magnitude : magnitude;
}
}  // namespace

HexapodSystemHardware::~HexapodSystemHardware() {
    try {
        releaseResources();
    } catch (...) {
    }
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
    if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
        return CallbackReturn::ERROR;
    }
    const auto fail = [this](const std::string& what) {
        RCLCPP_ERROR(logger_, "%s", what.c_str());
        return CallbackReturn::ERROR;
    };
    if (info_.joints.size() != kNumJoints) return fail("Expected 18 joints.");

    const auto& p = info_.hardware_parameters;
    if (!readParam(p, "baud_rate", baudRate_, 1U) || !readParam(p, "read_timeout_ms", readTimeoutMs_, 1U) ||
        !readParam(p, "max_torque_nm", maxTorqueNm_, std::numeric_limits<double>::min()) ||
        !readParam(p, "min_voltage_v", minVoltageV_, 0.0) ||
        !readParam(p, "max_temperature_c", maxTemperatureC_, uint8_t{1}) ||
        !readParam(p, "fault_debounce_count", debounce_, 1U) ||
        !readParam(p, "shutdown_on_fault", shutdownOnFault_)) {
        return CallbackReturn::ERROR;
    }
    if (const auto it = p.find("serial_port"); it != p.end()) serialPort_ = it->second;
    if (const auto it = p.find("half_duplex_echo"); it != p.end() && it->second != "auto") {
        bool echo = false;
        if (!parse(it->second, echo)) return fail("Invalid parameter 'half_duplex_echo'.");
        echo_ = echo;
    }
    if (serialPort_.empty() || !PosixSerialPort::isSupportedBaudrate(baudRate_)) {
        return fail("Empty 'serial_port' or unsupported 'baud_rate'.");
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        const auto& info = info_.joints[i];
        const auto hasState = [&](const char* name) {
            return std::any_of(info.state_interfaces.begin(), info.state_interfaces.end(),
                               [&](const auto& s) { return s.name == name; });
        };
        if (info.command_interfaces.size() != 1 ||
            info.command_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
            info.state_interfaces.size() != 3 || !hasState(hardware_interface::HW_IF_POSITION) ||
            !hasState(hardware_interface::HW_IF_VELOCITY) || !hasState(hardware_interface::HW_IF_EFFORT)) {
            return fail(info.name + ": expected position command and position/velocity/effort states.");
        }
        Joint joint;
        uint8_t id = static_cast<uint8_t>(i);
        const auto& q = info.parameters;
        if (!q.count("min_position") || !q.count("max_position") || !readParam(q, "id", id) ||
            !readParam(q, "zero_offset", joint.zeroOffset) || !readParam(q, "direction", joint.direction) ||
            !readParam(q, "min_position", joint.lower) || !readParam(q, "max_position", joint.upper) ||
            joint.lower >= joint.upper || std::abs(joint.direction) != 1.0 || id > 253 ||
            std::find(ids_.begin(), ids_.begin() + i, id) != ids_.begin() + i) {
            return fail(info.name + ": invalid or duplicate id, direction, offset or limits.");
        }
        joints_[i] = joint;
        ids_[i] = id;
    }
    RCLCPP_INFO(logger_, "Initialized (port %s, %u baud, min %.1f V, max %u C).", serialPort_.c_str(),
                baudRate_, minVoltageV_, maxTemperatureC_);
    return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_configure(const State&) {
    if (!bus_.open(serialPort_, baudRate_, readTimeoutMs_, echo_)) {
        RCLCPP_ERROR(logger_, "Failed to open serial port '%s'.", serialPort_.c_str());
        return CallbackReturn::ERROR;
    }
    console_.start();
    return CallbackReturn::SUCCESS;
}

void HexapodSystemHardware::releaseResources() {
    console_.stop();
    if (bus_.isOpen()) {
        if (!disableAllTorque()) RCLCPP_WARN(logger_, "Torque disable not confirmed on all servos.");
        bus_.close();
    }
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_cleanup(const State&) {
    releaseResources();
    return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_shutdown(const State&) {
    releaseResources();
    return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_activate(const State&) {
    if (!bus_.isOpen()) return CallbackReturn::ERROR;

    safetyTripped_ = false;
    estop_ = false;
    console_.discardRequests();
    torqueCut_.reset();
    busLowVoltage_ = 0;
    telemetryIndex_ = 0;
    fault_ = {};
    lastDiagNs_ = clock_->now().nanoseconds();
    for (auto& j : joints_) {
        j.readFailures = j.statusErrors = j.faults = j.lowVoltage = 0;
        j.health = {};
    }

    if (!bus_.syncRead(ids_, feedback_)) {
        RCLCPP_ERROR(logger_, "Failed to read the initial position of all servos.");
        logBadServos();
        return CallbackReturn::ERROR;
    }
    updatePositions();
    holdMeasuredPositions();
    for (size_t i = 0; i < kNumJoints; ++i) {
        if (feedback_[i].errorFlags != 0) {
            RCLCPP_WARN(logger_, "Servo %u error status 0x%02X.", ids_[i], feedback_[i].errorFlags);
        }
        // Motion profile: no acceleration, time or speed limit.
        if (!bus_.write(ids_[i], sts::kRegAcceleration, {0}) || !bus_.write(ids_[i], sts::kRegGoalTime, {0, 0}) ||
            !bus_.write(ids_[i], sts::kRegGoalSpeed, {0, 0})) {
            RCLCPP_WARN(logger_, "Servo %u: motion profile not configured.", ids_[i]);
        }
    }
    if (!enableTorqueAtMeasuredPositions(0, true)) return CallbackReturn::ERROR;
    RCLCPP_INFO(logger_, "Activated.");
    return CallbackReturn::SUCCESS;
}

HexapodSystemHardware::CallbackReturn HexapodSystemHardware::on_deactivate(const State&) {
    if (bus_.isOpen() && !disableAllTorque()) {
        RCLCPP_WARN(logger_, "Torque disable not confirmed on all servos.");
    }
    return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> HexapodSystemHardware::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> out;
    for (size_t i = 0; i < kNumJoints; ++i) {
        const std::string& name = info_.joints[i].name;
        out.emplace_back(name, hardware_interface::HW_IF_POSITION, &joints_[i].position);
        out.emplace_back(name, hardware_interface::HW_IF_VELOCITY, &joints_[i].velocity);
        out.emplace_back(name, hardware_interface::HW_IF_EFFORT, &joints_[i].effort);
    }
    return out;
}

std::vector<hardware_interface::CommandInterface> HexapodSystemHardware::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> out;
    for (size_t i = 0; i < kNumJoints; ++i) {
        out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].command);
    }
    return out;
}

uint16_t HexapodSystemHardware::toTicks(size_t i, double rad) const {
    const long ticks = std::lround(2048.0 + (joints_[i].zeroOffset + joints_[i].direction * rad) / kRadPerTick);
    return static_cast<uint16_t>(std::clamp<long>(ticks, 0, 4095));
}

void HexapodSystemHardware::logBadServos() const {
    for (size_t i = 0; i < kNumJoints; ++i) {
        if (!feedback_[i].valid || feedback_[i].errorFlags != 0) {
            RCLCPP_ERROR(logger_, "  servo %u: %s, err 0x%02X.", ids_[i],
                         feedback_[i].valid ? "answered" : "no answer", feedback_[i].errorFlags);
        }
    }
}

void HexapodSystemHardware::updatePositions() {
    for (size_t i = 0; i < kNumJoints; ++i) {
        const RawFeedback& f = feedback_[i];
        Joint& j = joints_[i];
        if (!f.valid) continue;
        j.position = j.direction * ((f.position - 2048.0) * kRadPerTick - j.zeroOffset);
        j.velocity = j.direction * signMagnitude(f.speed, 0x8000, 0x7FFF) * kRadPerTick;
        j.effort = j.direction * signMagnitude(f.load, 0x0400, 1000) / 1000.0 * maxTorqueNm_;
    }
}

void HexapodSystemHardware::holdMeasuredPositions() {
    for (auto& j : joints_) {
        j.command = j.position;
        j.lastCommand = j.resumeFrom = std::clamp(j.position, j.lower, j.upper);
    }
    resume_ = 0.0;
}

/// Preloads each goal with the measured position before enabling torque, so that nothing jumps.
bool HexapodSystemHardware::enableTorqueAtMeasuredPositions(uint32_t timeoutMs, bool rollback) {
    for (size_t i = 0; i < kNumJoints; ++i) {
        const uint16_t ticks = toTicks(i, joints_[i].position);
        if (rollback && (ticks < kMinSafeTicks || ticks > kMaxSafeTicks)) {
            RCLCPP_WARN(logger_, "Servo %u starts outside the safe range (%u ticks).", ids_[i], ticks);
        }
        const bool loaded = bus_.writeGoalPosition(ids_[i], ticks, timeoutMs);
        if (!loaded || !bus_.setTorque(ids_[i], true, timeoutMs)) {
            RCLCPP_ERROR(logger_, "Failed to enable servo %u (err 0x%02X).", ids_[i], bus_.lastErrorFlags());
            if (rollback) disableAllTorque(loaded ? i + 1 : i);
            return false;
        }
    }
    return true;
}

bool HexapodSystemHardware::disableAllTorque(size_t confirmCount) {
    bool ok = bus_.setTorque(sts::kBroadcastId, false);
    for (size_t i = 0; i < confirmCount; ++i) ok &= bus_.setTorque(ids_[i], false, kShortMs);
    return ok;
}

void HexapodSystemHardware::tripFault(uint8_t id, double voltage, uint8_t temperature, uint8_t errorFlags) {
    if (!safetyTripped_) fault_ = {id, voltage, temperature, errorFlags};
    safetyTripped_ = true;
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, 5000,
                          "SAFETY FAULT (torque %s): servo %u, %.2f V, %u C, err 0x%02X.",
                          shutdownOnFault_ ? "disabled" : "kept enabled", id, voltage, temperature, errorFlags);
}

/// Voltage / temperature check of one servo per cycle, only if it fits in the control period.
void HexapodSystemHardware::monitorOneServo(const rclcpp::Time& readStart, double periodMs) {
    const size_t i = telemetryIndex_;
    if (!feedback_[i].valid) {
        telemetryIndex_ = (i + 1) % kNumJoints;
        return;
    }
    const double elapsedMs = (clock_->now() - readStart).seconds() * 1000.0;
    const double deadlineMs = periodMs > 4.0 ? periodMs - 2.0 : periodMs;
    if (periodMs > 0.0 && elapsedMs + std::min(readTimeoutMs_, kShortMs) > deadlineMs) return;
    telemetryIndex_ = (i + 1) % kNumJoints;

    Joint& j = joints_[i];
    if (!bus_.readHealth(ids_[i], j.health)) {
        if (bus_.lastErrorFlags() != 0) {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Servo %u error status 0x%02X.", bus_.lastErrorId(),
                                 bus_.lastErrorFlags());
        }
        return;
    }
    const ServoHealth& h = j.health;
    const bool lowVoltage = h.voltageVolts < minVoltageV_;
    const bool fault = h.temperatureCelsius > maxTemperatureC_ || h.hardwareErrorFlags != 0;
    const auto count = [this](bool active, uint32_t value) { return active ? std::min(value + 1, debounce_) : 0U; };
    busLowVoltage_ = count(lowVoltage, busLowVoltage_);  // consecutive reads across servos
    j.lowVoltage = count(lowVoltage, j.lowVoltage);      // consecutive reads of this servo
    j.faults = count(fault, j.faults);
    if (busLowVoltage_ >= debounce_ || j.lowVoltage >= debounce_ || j.faults >= debounce_) {
        tripFault(ids_[i], h.voltageVolts, h.temperatureCelsius, h.hardwareErrorFlags);
    }
}

void HexapodSystemHardware::publishDiagnostics() {
    const auto now = clock_->now();
    if (now.nanoseconds() - lastDiagNs_ < 500'000'000) return;
    lastDiagNs_ = now.nanoseconds();

    double minV = 99.0, sumV = 0.0;
    int count = 0;
    uint8_t maxT = 0, maxTId = 0, errorMask = 0;
    for (size_t i = 0; i < kNumJoints; ++i) {
        errorMask |= feedback_[i].errorFlags;
        const ServoHealth& h = joints_[i].health;
        if (!h.valid) continue;
        ++count;
        minV = std::min(minV, h.voltageVolts);
        sumV += h.voltageVolts;
        errorMask |= h.hardwareErrorFlags;
        if (h.temperatureCelsius > maxT) {
            maxT = h.temperatureCelsius;
            maxTId = ids_[i];
        }
    }
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = now;
    auto& status = msg.status.emplace_back();
    status.name = "hexapod_servos";
    status.hardware_id = serialPort_;
    status.level = safetyTripped_ ? status.ERROR : status.OK;
    status.message = safetyTripped_ ? "Safety tripped" : "OK";
    const auto add = [&status](const char* key, const char* format, auto value) {
        char text[32];
        std::snprintf(text, sizeof(text), format, value);
        auto& kv = status.values.emplace_back();
        kv.key = key;
        kv.value = text;
    };
    add("min_voltage_v", "%.2f", count ? minV : 0.0);
    add("avg_voltage_v", "%.2f", count ? sumV / count : 0.0);
    add("max_temperature_c", "%u", maxT);
    add("max_temp_servo_id", "%u", maxTId);
    add("hardware_error_mask", "0x%02X", errorMask);
    add("safety_tripped", "%s", safetyTripped_ ? "true" : "false");
    console_.publish(msg);
}

hardware_interface::return_type HexapodSystemHardware::read(const rclcpp::Time&, const rclcpp::Duration& period) {
    if (!bus_.isOpen()) return hardware_interface::return_type::ERROR;
    const rclcpp::Time start = clock_->now();
    const double periodMs = period.seconds() * 1000.0;

    if (!bus_.syncRead(ids_, feedback_)) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Serial read error (partial feedback kept).");
    }
    updatePositions();
    for (size_t i = 0; i < kNumJoints; ++i) {
        Joint& j = joints_[i];
        const RawFeedback& f = feedback_[i];
        j.readFailures = f.valid ? 0 : std::min(j.readFailures + 1, kReadFailureDebounce);
        if (j.readFailures >= kReadFailureDebounce) {  // Tells the controller to stop using this joint.
            j.velocity = j.effort = std::numeric_limits<double>::quiet_NaN();
        }
        if (f.errorFlags != 0) {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Servo %u error status 0x%02X.", ids_[i], f.errorFlags);
            j.statusErrors = std::min(j.statusErrors + 1, debounce_);
            if (j.statusErrors >= debounce_) {
                tripFault(ids_[i], j.health.voltageVolts, j.health.temperatureCelsius, f.errorFlags);
            }
        } else if (f.valid) {
            j.statusErrors = 0;
        }
    }
    monitorOneServo(start, periodMs);
    publishDiagnostics();

    const double durationMs = (clock_->now() - start).seconds() * 1000.0;
    if (periodMs > 0.0 && durationMs > periodMs) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "read() overran the period (%.2f ms).", durationMs);
    }
    return hardware_interface::return_type::OK;
}

void HexapodSystemHardware::performReset() {
    if (!bus_.syncRead(ids_, feedback_)) {
        RCLCPP_ERROR(logger_, "Safety reset aborted: cannot read all servos.");
        logBadServos();
        safetyTripped_ = true;
        console_.finishReset(OperatorConsole::ResetResult::kReadFailed);
        return;
    }
    updatePositions();
    for (auto& j : joints_) j.command = j.position;
    if (!enableTorqueAtMeasuredPositions(kShortMs, false)) {
        estop_ = true;
        safetyTripped_ = true;
        torqueCut_.reset();
        console_.finishReset(OperatorConsole::ResetResult::kTorqueFailed);
        return;
    }
    safetyTripped_ = false;
    estop_ = false;
    busLowVoltage_ = 0;
    for (auto& j : joints_) j.statusErrors = j.faults = j.lowVoltage = 0;
    holdMeasuredPositions();
    torqueCut_.reset();
    fault_ = {};
    RCLCPP_INFO(logger_, "Safety reset applied.");
    console_.finishReset(OperatorConsole::ResetResult::kOk);
}

hardware_interface::return_type HexapodSystemHardware::write(const rclcpp::Time&, const rclcpp::Duration& period) {
    if (!bus_.isOpen()) return hardware_interface::return_type::ERROR;

    const bool newEstop = console_.takeEstop();
    const bool resetRequested = console_.takeReset();
    if (newEstop) {
        estop_ = true;
        safetyTripped_ = true;
        torqueCut_.reset();
        if (resetRequested) console_.finishReset(OperatorConsole::ResetResult::kPreempted);
    } else if (resetRequested) {
        performReset();
    }

    if (estop_ || (safetyTripped_ && shutdownOnFault_)) {
        torqueCut_.step(bus_, ids_, *clock_, logger_);
        if (torqueCut_.broadcastSent()) console_.confirmEstop();
        RCLCPP_ERROR_THROTTLE(logger_, *clock_, 2000, "%s: torque disable %s (servo %u).",
                              estop_ ? "E-STOP" : "SAFETY TRIPPED",
                              torqueCut_.broadcastSent() ? "broadcast sent" : "pending", fault_.id);
        return hardware_interface::return_type::OK;
    }
    if (resetRequested && safetyTripped_) return hardware_interface::return_type::OK;

    std::array<uint16_t, kNumJoints> goals{};
    for (size_t i = 0; i < kNumJoints; ++i) {
        Joint& j = joints_[i];
        if (std::isfinite(j.command)) {
            j.lastCommand = std::clamp(j.command, j.lower, j.upper);
        } else {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Non finite command for servo %u ignored.", ids_[i]);
        }
        // The controller kept commanding while torque was off: go back to it progressively.
        const double goal = resume_ < 1.0 ? std::lerp(j.resumeFrom, j.lastCommand, resume_) : j.lastCommand;
        goals[i] = std::clamp(toTicks(i, goal), kMinSafeTicks, kMaxSafeTicks);
    }
    resume_ = std::min(1.0, resume_ + period.seconds() / kResumeSec);
    if (!bus_.syncWriteGoalPositions(ids_, goals)) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Serial write error.");
    }
    return hardware_interface::return_type::OK;
}

}  // namespace hexapod::hardware

PLUGINLIB_EXPORT_CLASS(hexapod::hardware::HexapodSystemHardware, hardware_interface::SystemInterface)
