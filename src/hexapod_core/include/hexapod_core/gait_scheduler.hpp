#pragma once
#include <array>
#include "hexapod_core/config.hpp"
#include "hexapod_core/point_3d.hpp"

namespace hexapod::core {

/// Phase clock of the gait: stance while phase < duty factor, swing otherwise.
class GaitScheduler {
public:
    explicit GaitScheduler(const Config& config);

    void reset();
    void update(double dt);

    bool isSwing(int leg) const { return phases_[leg] >= duty_; }
    bool liftoff(int leg) const { return liftoff_[leg]; }      ///< During the last update()
    bool touchdown(int leg) const { return touchdown_[leg]; }  ///< During the last update()
    double swingDuration() const { return (1.0 - duty_) * period_; }

    /// Scales both velocities so that no foot exceeds the maximum step radius.
    void clampVelocity(Point3D& linear, Point3D& angular, const std::array<Point3D, 6>& feet) const;
    static Point3D stanceVelocity(const Point3D& linear, const Point3D& angular, const Point3D& foot) {
        return -(linear + angular.cross(foot));
    }
    Point3D touchdownTarget(const Point3D& nominalFoot, const Point3D& linear, const Point3D& angular) const;

private:
    double halfStance() const { return 0.5 * duty_ * period_; }

    std::array<double, 6> offsets_;
    double duty_;
    double period_;
    double maxStepRadius_;
    double masterPhase_{0.0};
    std::array<double, 6> phases_{};
    std::array<bool, 6> liftoff_{};
    std::array<bool, 6> touchdown_{};
};

}  // namespace hexapod::core
