#include "hexapod_core/robot/leg.hpp"

#include <cmath>

namespace hexapod::core {

Leg::Leg(uint8_t id, const LegMounting& mounting, const AnalyticalLegKinematics& kinematics,
         const Joint& coxaJoint, const Joint& femurJoint, const Joint& tibiaJoint) noexcept
    : id_(id),
      mounting_(mounting),
      mountingTransform_(mounting.getTransform()),
      kinematics_(kinematics),
      coxaJoint_(coxaJoint),
      femurJoint_(femurJoint),
      tibiaJoint_(tibiaJoint) {}

bool Leg::setTargetInLegFrame(const Point3D& targetInLegFrame) noexcept {
    const auto angles = kinematics_.inverseKinematics(targetInLegFrame);
    if (!angles.has_value()) {
        return false;
    }

    coxaJoint_.setTargetAngle(angles->coxa);
    femurJoint_.setTargetAngle(angles->femur);
    tibiaJoint_.setTargetAngle(angles->tibia);

    constexpr double kClampEpsRad = 1e-9;
    const bool saturated =
        (std::abs(coxaJoint_.getTargetAngle() - angles->coxa) > kClampEpsRad) ||
        (std::abs(femurJoint_.getTargetAngle() - angles->femur) > kClampEpsRad) ||
        (std::abs(tibiaJoint_.getTargetAngle() - angles->tibia) > kClampEpsRad);

    targetFootInLegFrame_ = saturated
                                ? kinematics_.forwardKinematics(getTargetJointAngles())
                                : targetInLegFrame;
    targetFootInBodyFrame_ = mountingTransform_.transformPoint(targetFootInLegFrame_);

    return !saturated;
}

bool Leg::setTargetInBodyFrame(const Point3D& targetInBodyFrame) noexcept {
    return setTargetInLegFrame(mountingTransform_.inverseTransformPoint(targetInBodyFrame));
}

Point3D Leg::getCurrentFootInLegFrame() const noexcept {
    return kinematics_.forwardKinematics(getPresentJointAngles());
}

Point3D Leg::getCurrentFootInBodyFrame() const noexcept {
    return mountingTransform_.transformPoint(getCurrentFootInLegFrame());
}

LegJointAngles Leg::getTargetJointAngles() const noexcept {
    return LegJointAngles{
        .coxa = coxaJoint_.getTargetAngle(),
        .femur = femurJoint_.getTargetAngle(),
        .tibia = tibiaJoint_.getTargetAngle()
    };
}

LegJointAngles Leg::getPresentJointAngles() const noexcept {
    return LegJointAngles{
        .coxa = coxaJoint_.getPresentAngle(),
        .femur = femurJoint_.getPresentAngle(),
        .tibia = tibiaJoint_.getPresentAngle()
    };
}

}  // namespace hexapod::core
