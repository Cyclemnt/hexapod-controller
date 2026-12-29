#ifndef HEXAPOD_CORE_KINEMATICS_ANALYTICAL_LEG_KINEMATICS_HPP_
#define HEXAPOD_CORE_KINEMATICS_ANALYTICAL_LEG_KINEMATICS_HPP_

#include <optional>

#include "hexapod_core/kinematics/joint_types.hpp"
#include "hexapod_core/math/point_3d.hpp"

namespace hexapod::core {

class AnalyticalLegKinematics {
public:
    AnalyticalLegKinematics() noexcept = default;
    explicit AnalyticalLegKinematics(const LegDimensions& dimensions) noexcept;

    [[nodiscard]] Point3D forwardKinematics(const LegJointAngles& jointAngles) const noexcept;
    [[nodiscard]] std::optional<LegJointAngles> inverseKinematics(const Point3D& targetInLegFrame) const noexcept;
    [[nodiscard]] bool isReachable(const Point3D& targetInLegFrame) const noexcept;
    [[nodiscard]] const LegDimensions& getDimensions() const noexcept { return dimensions_; }
    [[nodiscard]] double getEffectiveTibiaLength() const noexcept { return effectiveTibiaLength_; }
    [[nodiscard]] double getMinReach() const noexcept {
        return std::abs(dimensions_.femurLength - effectiveTibiaLength_);
    }
    [[nodiscard]] double getMaxReach() const noexcept {
        return dimensions_.femurLength + effectiveTibiaLength_;
    }

private:
    LegDimensions dimensions_{};
    double effectiveTibiaLength_{0.0};
    double tibiaAngleOffset_{0.0};
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_KINEMATICS_ANALYTICAL_LEG_KINEMATICS_HPP_
