#ifndef HEXAPOD_CONTROLLER_JOINT_MAPPING_HPP_
#define HEXAPOD_CONTROLLER_JOINT_MAPPING_HPP_

#include <array>
#include <cstddef>
#include <string_view>

#include "hexapod_core/kinematics/joint_types.hpp"

namespace hexapod::controller {

struct JointAxisConfig {
    double multiplier{1.0};
    double offsetRad{0.0};
};

struct LegJointConfig {
    JointAxisConfig coxa{-1.0, 0.0};
    JointAxisConfig femur{1.0, 0.0};
    JointAxisConfig tibia{-1.0, 0.0};
};

class UrdfJointMapper {
public:
    static constexpr size_t kNumLegs = 6;
    static constexpr size_t kNumJoints = 18;

    UrdfJointMapper() noexcept;

    [[nodiscard]] std::array<double, kNumJoints> mapToUrdf(
        const std::array<core::LegJointAngles, kNumLegs>& kinematicAngles) const noexcept;
    [[nodiscard]] static int findJointIndex(std::string_view jointName) noexcept;

    [[nodiscard]] double mapPositionFromUrdf(size_t legIndex, size_t jointInLeg, double urdfPosition) const noexcept;
    [[nodiscard]] double mapVelocityFromUrdf(size_t legIndex, size_t jointInLeg, double urdfVelocity) const noexcept;
    [[nodiscard]] double mapEffortFromUrdf(size_t legIndex, size_t jointInLeg, double urdfEffort) const noexcept;

    void setLegConfig(size_t legIndex, const LegJointConfig& config) noexcept;

private:
    [[nodiscard]] const JointAxisConfig* selectAxis(size_t legIndex, size_t jointInLeg) const noexcept;

    std::array<LegJointConfig, kNumLegs> legConfigs_{};
};

}  // namespace hexapod::controller

#endif  // HEXAPOD_CONTROLLER_JOINT_MAPPING_HPP_
