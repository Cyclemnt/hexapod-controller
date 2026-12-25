#ifndef HEXAPOD_CORE_ROBOT_LEG_HPP_
#define HEXAPOD_CORE_ROBOT_LEG_HPP_

#include <cstdint>

#include "hexapod_core/actuator/joint.hpp"
#include "hexapod_core/kinematics/analytical_leg_kinematics.hpp"
#include "hexapod_core/kinematics/joint_types.hpp"
#include "hexapod_core/math/point_3d.hpp"
#include "hexapod_core/math/transform_3d.hpp"
#include "hexapod_core/robot/leg_mounting.hpp"

namespace hexapod::core {

class Leg {
public:
    Leg() noexcept = default;
    Leg(uint8_t id, const LegMounting& mounting, const AnalyticalLegKinematics& kinematics,
        const Joint& coxaJoint, const Joint& femurJoint, const Joint& tibiaJoint) noexcept;

    [[nodiscard]] uint8_t getId() const noexcept { return id_; }
    [[nodiscard]] const LegMounting& getMounting() const noexcept { return mounting_; }
    [[nodiscard]] const AnalyticalLegKinematics& getKinematics() const noexcept { return kinematics_; }

    bool setTargetInLegFrame(const Point3D& targetInLegFrame) noexcept;
    bool setTargetInBodyFrame(const Point3D& targetInBodyFrame) noexcept;

    [[nodiscard]] Point3D getCurrentFootInLegFrame() const noexcept;
    [[nodiscard]] Point3D getCurrentFootInBodyFrame() const noexcept;

    [[nodiscard]] Point3D getTargetFootInLegFrame() const noexcept { return targetFootInLegFrame_; }
    [[nodiscard]] Point3D getTargetFootInBodyFrame() const noexcept { return targetFootInBodyFrame_; }

    [[nodiscard]] Joint& getCoxaJoint() noexcept { return coxaJoint_; }
    [[nodiscard]] const Joint& getCoxaJoint() const noexcept { return coxaJoint_; }
    [[nodiscard]] Joint& getFemurJoint() noexcept { return femurJoint_; }
    [[nodiscard]] const Joint& getFemurJoint() const noexcept { return femurJoint_; }
    [[nodiscard]] Joint& getTibiaJoint() noexcept { return tibiaJoint_; }
    [[nodiscard]] const Joint& getTibiaJoint() const noexcept { return tibiaJoint_; }

    [[nodiscard]] LegJointAngles getTargetJointAngles() const noexcept;
    [[nodiscard]] LegJointAngles getPresentJointAngles() const noexcept;

private:
    uint8_t id_{0};
    LegMounting mounting_{};
    Transform3D mountingTransform_{};
    AnalyticalLegKinematics kinematics_{};

    Joint coxaJoint_{};
    Joint femurJoint_{};
    Joint tibiaJoint_{};

    Point3D targetFootInLegFrame_{};
    Point3D targetFootInBodyFrame_{};
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_ROBOT_LEG_HPP_
