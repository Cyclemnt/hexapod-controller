#include "hexapod_controller/joint_mapping.hpp"

#include <cmath>

namespace hexapod::controller {

UrdfJointMapper::UrdfJointMapper() noexcept {
    for (size_t i = 0; i < kNumLegs; ++i) {
        legConfigs_[i] = LegJointConfig{
            .coxa = JointAxisConfig{.multiplier = -1.0, .offsetRad = 0.0},
            .femur = JointAxisConfig{.multiplier = 1.0, .offsetRad = 0.0},
            .tibia = JointAxisConfig{.multiplier = -1.0, .offsetRad = 0.0}
        };
    }
}

const JointAxisConfig* UrdfJointMapper::selectAxis(size_t legIndex, size_t jointInLeg) const noexcept {
    if (legIndex >= kNumLegs) {
        return nullptr;
    }
    const auto& config = legConfigs_[legIndex];
    switch (jointInLeg) {
        case 0:
            return &config.coxa;
        case 1:
            return &config.femur;
        case 2:
            return &config.tibia;
        default:
            return nullptr;
    }
}

std::array<double, UrdfJointMapper::kNumJoints> UrdfJointMapper::mapToUrdf(
    const std::array<core::LegJointAngles, kNumLegs>& kinematicAngles) const noexcept {
    std::array<double, kNumJoints> urdfAngles{};
    for (size_t leg = 0; leg < kNumLegs; ++leg) {
        const auto& angles = kinematicAngles[leg];
        const auto& config = legConfigs_[leg];

        urdfAngles[leg * 3 + 0] = config.coxa.multiplier * angles.coxa + config.coxa.offsetRad;
        urdfAngles[leg * 3 + 1] = config.femur.multiplier * angles.femur + config.femur.offsetRad;
        urdfAngles[leg * 3 + 2] = config.tibia.multiplier * angles.tibia + config.tibia.offsetRad;
    }
    return urdfAngles;
}

int UrdfJointMapper::findJointIndex(std::string_view jointName) noexcept {
    if (!jointName.starts_with("leg_") || jointName.size() < 16 || jointName[5] != '_') {
        return -1;
    }
    const char legChar = jointName[4];
    if (legChar < '0' || legChar > '5') {
        return -1;
    }
    const int legBase = static_cast<int>(legChar - '0') * 3;
    const std::string_view suffix = jointName.substr(6);
    if (suffix == "coxa_joint") {
        return legBase + 0;
    }
    if (suffix == "femur_joint") {
        return legBase + 1;
    }
    if (suffix == "tibia_joint") {
        return legBase + 2;
    }
    return -1;
}

double UrdfJointMapper::mapPositionFromUrdf(size_t legIndex, size_t jointInLeg, double urdfPosition) const noexcept {
    const JointAxisConfig* axis = selectAxis(legIndex, jointInLeg);
    if (axis == nullptr || std::abs(axis->multiplier) < 1e-6) {
        return 0.0;
    }
    return (urdfPosition - axis->offsetRad) / axis->multiplier;
}

double UrdfJointMapper::mapVelocityFromUrdf(size_t legIndex, size_t jointInLeg, double urdfVelocity) const noexcept {
    const JointAxisConfig* axis = selectAxis(legIndex, jointInLeg);
    if (axis == nullptr || std::abs(axis->multiplier) < 1e-6) {
        return 0.0;
    }
    return urdfVelocity / axis->multiplier;
}

double UrdfJointMapper::mapEffortFromUrdf(size_t legIndex, size_t jointInLeg, double urdfEffort) const noexcept {
    const JointAxisConfig* axis = selectAxis(legIndex, jointInLeg);
    if (axis == nullptr || std::abs(axis->multiplier) < 1e-6) {
        return 0.0;
    }
    return urdfEffort * axis->multiplier;
}

void UrdfJointMapper::setLegConfig(size_t legIndex, const LegJointConfig& config) noexcept {
    if (legIndex < kNumLegs) {
        legConfigs_[legIndex] = config;
    }
}

}  // namespace hexapod::controller
