#ifndef HEXAPOD_CORE_KINEMATICS_JOINT_TYPES_HPP_
#define HEXAPOD_CORE_KINEMATICS_JOINT_TYPES_HPP_

#include <numbers>

namespace hexapod::core {

struct JointLimits {
    double minAngleRad{-1.40};
    double maxAngleRad{1.40};
    double maxVelocityRadPerSec{5.0};
    double maxEffortNm{3.0};
};

struct LegJointAngles {
    double coxa{0.0};   // q1 (yaw, rotation around +Z)
    double femur{0.0};  // q2 (pitch, rotation around horizontal axis)
    double tibia{0.0};  // q3 (pitch, rotation collinear with femur)

    constexpr bool operator==(const LegJointAngles& other) const noexcept = default;
};

struct LegDimensions {
    double coxaLength{0.0};   // Coxa link length along +X (meters)
    double femurLength{0.0};  // Femur link length along +X (meters)
    double tibiaFootZ{0.0};   // Knee-to-foot downward drop along -Z at q3=0 (meters)
    double tibiaFootX{0.0};   // Knee-to-foot radial offset along +X at q3=0 (meters)

    constexpr bool operator==(const LegDimensions& other) const noexcept = default;
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_KINEMATICS_JOINT_TYPES_HPP_
