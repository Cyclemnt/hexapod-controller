#include "hexapod_hardware/hexapod_system_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hexapod_hardware/posix_serial_port.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace hexapod::hardware {

HexapodSystemHardware::HexapodSystemHardware(std::shared_ptr<ISerialPort> serialPort) noexcept
    : serialPort_(std::move(serialPort)) {}

void HexapodSystemHardware::setSerialPort(std::shared_ptr<ISerialPort> serialPort) noexcept {
    serialPort_ = std::move(serialPort);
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
        serialPortName_ = it->second;
    }
    if (const auto it = info_.hardware_parameters.find("baud_rate");
        it != info_.hardware_parameters.end()) {
        baudRate_ = static_cast<uint32_t>(std::stoul(it->second));
    }
    if (const auto it = info_.hardware_parameters.find("max_torque_nm");
        it != info_.hardware_parameters.end()) {
        maxTorqueNm_ = std::stod(it->second);
    }
    if (const auto it = info_.hardware_parameters.find("read_timeout_ms");
        it != info_.hardware_parameters.end()) {
        readTimeoutMs_ = static_cast<uint32_t>(std::stoul(it->second));
    }
    if (const auto it = info_.hardware_parameters.find("half_duplex_echo");
        it != info_.hardware_parameters.end()) {
        halfDuplexEchoMode_ = it->second;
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
            servoId = static_cast<uint8_t>(std::stoul(it->second));
        }

        double zeroOffset = 0.0;
        if (const auto it = joint.parameters.find("zero_offset"); it != joint.parameters.end()) {
            zeroOffset = std::stod(it->second);
        }

        int8_t direction = 1;
        if (const auto it = joint.parameters.find("direction"); it != joint.parameters.end()) {
            direction = (std::stoi(it->second) >= 0) ? int8_t{1} : int8_t{-1};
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
    }

    if (!serialPort_) {
        serialPort_ = std::make_shared<PosixSerialPort>();
    }

    RCLCPP_INFO(logger_, "HexapodSystemHardware initialized (port: %s, baud: %u, max_torque: %.2f Nm).",
                serialPortName_.c_str(), baudRate_, maxTorqueNm_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!serialPort_) {
        serialPort_ = std::make_shared<PosixSerialPort>();
    }

    if (!serialPort_->isOpen() && !serialPort_->open(serialPortName_, baudRate_)) {
        RCLCPP_ERROR(logger_, "Failed to open serial port '%s' at %u baud.",
                     serialPortName_.c_str(), baudRate_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    bus_ = std::make_unique<Sts3215Bus>(serialPort_, maxTorqueNm_, readTimeoutMs_);
    if (halfDuplexEchoMode_ == "true" || halfDuplexEchoMode_ == "1") {
        bus_->setHalfDuplexEcho(true);
    } else if (halfDuplexEchoMode_ == "false" || halfDuplexEchoMode_ == "0") {
        bus_->setHalfDuplexEcho(false);
    }
    
    RCLCPP_INFO(logger_, "Serial port '%s' opened and Sts3215Bus configured.", serialPortName_.c_str());
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (bus_) {
        for (size_t i = 0; i < kNumJoints; ++i) {
            (void)bus_->setTorqueEnable(jointConfigs_[i].servoId, false);
        }
        bus_.reset();
    }
    if (serialPort_ && serialPort_->isOpen()) {
        serialPort_->close();
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!bus_) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // 1. Read real servo positions before enabling torque (zero jump)
    if (!bus_->syncReadJointStates(jointConfigs_, feedbackScratch_)) {
        RCLCPP_ERROR(logger_, "Failed to read initial positions from all 18 servos on activation.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        hwStatesPos_[i] = feedbackScratch_[i].positionRad;
        hwStatesVel_[i] = feedbackScratch_[i].velocityRadPerSec;
        hwStatesEff_[i] = feedbackScratch_[i].effortNm;
        hwCommands_[i] = hwStatesPos_[i];
    }

    // 2. Configure motion profile (Accel=0, GoalTime=0, GoalSpeed=0) and enable torque
    for (size_t i = 0; i < kNumJoints; ++i) {
        const uint8_t id = jointConfigs_[i].servoId;
        if (!bus_->configureMotionProfile(id, 0, 0, 0)) {
            RCLCPP_WARN(logger_, "Failed to configure motion profile for servo ID %u.", id);
        }
        if (!bus_->setTorqueEnable(id, true)) {
            RCLCPP_ERROR(logger_, "Failed to enable torque for servo ID %u.", id);
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    RCLCPP_INFO(logger_, "HexapodSystemHardware activated with 18 servos.");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn HexapodSystemHardware::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (bus_) {
        for (size_t i = 0; i < kNumJoints; ++i) {
            (void)bus_->setTorqueEnable(jointConfigs_[i].servoId, false);
        }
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

hardware_interface::return_type HexapodSystemHardware::read(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    if (!bus_) {
        return hardware_interface::return_type::ERROR;
    }

    const bool allOk = bus_->syncReadJointStates(jointConfigs_, feedbackScratch_);
    for (size_t i = 0; i < kNumJoints; ++i) {
        if (feedbackScratch_[i].valid) {
            hwStatesPos_[i] = feedbackScratch_[i].positionRad;
            hwStatesVel_[i] = feedbackScratch_[i].velocityRadPerSec;
            hwStatesEff_[i] = feedbackScratch_[i].effortNm;
        }
    }

    if (!allOk) {
        RCLCPP_WARN_THROTTLE(
            logger_, *steadyClock_, 2000,
            "Transient serial read error during syncReadJointStates (partial feedback kept).");
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type HexapodSystemHardware::write(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    if (!bus_) {
        return hardware_interface::return_type::ERROR;
    }

    for (size_t i = 0; i < kNumJoints; ++i) {
        const double cmdRad = std::isfinite(hwCommands_[i])
                                  ? std::clamp(hwCommands_[i], lowerLimits_[i], upperLimits_[i])
                                  : hwStatesPos_[i];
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
