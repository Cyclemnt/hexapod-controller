#include "hexapod_core/actuator/joint.hpp"

#include <algorithm>

namespace hexapod::core {

Joint::Joint(uint8_t id, const JointLimits& limits) noexcept
    : id_(id), limits_(limits) {}

void Joint::setTargetAngle(double angleRad) noexcept {
    targetAngleRad_ = std::clamp(angleRad, limits_.minAngleRad, limits_.maxAngleRad);
}

void Joint::setPresentState(double angleRad, double velocityRadPerSec, double effortLoad) noexcept {
    presentAngleRad_ = angleRad;
    presentVelocityRadPerSec_ = velocityRadPerSec;
    presentEffortLoad_ = effortLoad;
}

}  // namespace hexapod::core
