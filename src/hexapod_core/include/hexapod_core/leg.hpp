#pragma once
#include <array>
#include <optional>
#include "hexapod_core/point_3d.hpp"

namespace hexapod::core {

/// Joint order everywhere: coxa, femur, tibia.
using JointArray = std::array<double, 3>;

/// Analytical kinematics in the leg frame (+X radially outward, +Z up).
Point3D forwardKinematics(const JointArray& angles);
std::optional<JointArray> inverseKinematics(const Point3D& footLeg);

/// One leg: mounting on the chassis, joint targets and feedback. Legs 0..5 = FL, ML, RL, RR, MR, FR.
class Leg {
public:
    Leg() = default;
    explicit Leg(int index);

    JointArray target{};    ///< Commanded angles (always within limits)
    JointArray position{};  ///< Measured angles
    JointArray effort{};    ///< Measured torque (Nm)

    double mountZ() const { return mount_.z; }
    Point3D legToBody(const Point3D& p) const;
    Point3D targetFoot() const { return targetFootBody_; }
    Point3D currentFoot() const { return legToBody(forwardKinematics(position)); }

    /// Returns false if unreachable (target unchanged) or clamped by a joint limit.
    bool setFoot(const Point3D& footBody);
    /// Like setFoot, but pulls an unreachable foot back into the workspace. Returns true if saturated.
    bool commandFoot(const Point3D& footBody);

private:
    bool setFootInLegFrame(const Point3D& p);
    Point3D bodyToLeg(const Point3D& p) const;

    Point3D mount_{};
    double cosYaw_{1.0};
    double sinYaw_{0.0};
    Point3D targetFootBody_{};
};

}  // namespace hexapod::core
