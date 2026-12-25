#ifndef HEXAPOD_CORE_ACTUATOR_JOINT_HPP_
#define HEXAPOD_CORE_ACTUATOR_JOINT_HPP_

#include <cstdint>

#include "hexapod_core/kinematics/joint_types.hpp"

namespace hexapod::core {

class Joint {
public:
    Joint() noexcept = default;
    Joint(uint8_t id, const JointLimits& limits, const JointCalibration& calibration) noexcept;

    [[nodiscard]] uint8_t getId() const noexcept { return id_; }

    void setTargetAngle(double angleRad) noexcept;
    [[nodiscard]] double getTargetAngle() const noexcept { return targetAngleRad_; }

    void setPresentState(double angleRad, double velocityRadPerSec, double effortLoad) noexcept;
    [[nodiscard]] double getPresentAngle() const noexcept { return presentAngleRad_; }
    [[nodiscard]] double getPresentVelocity() const noexcept { return presentVelocityRadPerSec_; }
    [[nodiscard]] double getPresentEffort() const noexcept { return presentEffortLoad_; }

    [[nodiscard]] uint16_t radiansToTicks(double angleRad) const noexcept;
    [[nodiscard]] double ticksToRadians(uint16_t ticks) const noexcept;

    [[nodiscard]] const JointLimits& getLimits() const noexcept { return limits_; }
    [[nodiscard]] const JointCalibration& getCalibration() const noexcept { return calibration_; }

private:
    uint8_t id_{0};
    JointLimits limits_{};
    JointCalibration calibration_{};

    double targetAngleRad_{0.0};
    double presentAngleRad_{0.0};
    double presentVelocityRadPerSec_{0.0};
    double presentEffortLoad_{0.0};
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_ACTUATOR_JOINT_HPP_
