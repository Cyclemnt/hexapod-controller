#include <cmath>

#include "hexapod_controller/joint_mapping.hpp"

namespace hexapod::controller {

namespace {

const std::array<std::string, 18> kJointNames = {
    "leg_0_coxa_joint", "leg_0_femur_joint", "leg_0_tibia_joint",
    "leg_1_coxa_joint", "leg_1_femur_joint", "leg_1_tibia_joint",
    "leg_2_coxa_joint", "leg_2_femur_joint", "leg_2_tibia_joint",
    "leg_3_coxa_joint", "leg_3_femur_joint", "leg_3_tibia_joint",
    "leg_4_coxa_joint", "leg_4_femur_joint", "leg_4_tibia_joint",
    "leg_5_coxa_joint", "leg_5_femur_joint", "leg_5_tibia_joint"
};

}  // namespace

UrdfJointMapper::UrdfJointMapper() noexcept {
    for (size_t i = 0; i < 6; ++i) {
        legConfigs_[i] = LegJointConfig{
            .coxa = JointAxisConfig{.multiplier = -1.0, .offsetRad = 0.0},
            .femur = JointAxisConfig{.multiplier = 1.0, .offsetRad = 0.0},
            .tibia = JointAxisConfig{.multiplier = -1.0, .offsetRad = 0.0}
        };
    }
}

UrdfJointMapper::UrdfJointMapper(const std::array<LegJointConfig, kNumLegs>& legConfigs) noexcept : legConfigs_(legConfigs) {}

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

const std::array<std::string, UrdfJointMapper::kNumJoints>& UrdfJointMapper::getJointNames() noexcept {
    return kJointNames;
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
    if (legIndex >= 6) {
        return urdfPosition;
    }
    const auto& config = legConfigs_[legIndex];
    const JointAxisConfig& axis = (jointInLeg == 0) ? config.coxa : (jointInLeg == 1 ? config.femur : config.tibia);
    if (std::abs(axis.multiplier) < 1e-6) {
        return urdfPosition;
    }
    return (urdfPosition - axis.offsetRad) / axis.multiplier;
}

double UrdfJointMapper::mapVelocityFromUrdf(size_t legIndex, size_t jointInLeg, double urdfVelocity) const noexcept {
    if (legIndex >= 6) {
        return urdfVelocity;
    }
    const auto& config = legConfigs_[legIndex];
    const JointAxisConfig& axis = (jointInLeg == 0) ? config.coxa : (jointInLeg == 1 ? config.femur : config.tibia);
    if (std::abs(axis.multiplier) < 1e-6) {
        return urdfVelocity;
    }
    return urdfVelocity / axis.multiplier;
}

double UrdfJointMapper::mapEffortFromUrdf(size_t legIndex, size_t jointInLeg, double urdfEffort) const noexcept {
    if (legIndex >= 6) {
        return urdfEffort;
    }
    const auto& config = legConfigs_[legIndex];
    const JointAxisConfig& axis = (jointInLeg == 0) ? config.coxa : (jointInLeg == 1 ? config.femur : config.tibia);
    return urdfEffort * axis.multiplier;
}

void UrdfJointMapper::setLegConfig(size_t legIndex, const LegJointConfig& config) noexcept {
    if (legIndex < kNumLegs) {
        legConfigs_[legIndex] = config;
    }
}

const LegJointConfig& UrdfJointMapper::getLegConfig(size_t legIndex) const {
    return legConfigs_.at(legIndex);
}

}  // namespace hexapod::controller
