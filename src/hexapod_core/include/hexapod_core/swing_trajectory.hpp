#pragma once
#include "hexapod_core/config.hpp"
#include "hexapod_core/point_3d.hpp"

namespace hexapod::core {

struct TrajectoryPoint {
    Point3D position{}, velocity{}, acceleration{};
};

/// Fifth order polynomial defined by position, velocity and acceleration at both ends.
class Quintic {
public:
    void set(double p0, double v0, double a0, double p1, double v1, double a1, double duration);
    void evaluate(double t, double& pos, double& vel, double& acc) const;

private:
    double c_[6]{};
    double duration_{1.0};
};

/// Swing foot path: horizontal X/Y quintic, Z quintic up to the apex then down, optional probing.
class SwingTrajectory {
public:
    explicit SwingTrajectory(const Config& config = Config{});

    void reset(const Point3D& liftoff, const Point3D& target, double durationSec,
               const Point3D& liftoffVelocity, const Point3D& touchdownVelocity);
    /// Restarts from the current state with a raised apex (obstacle reflex).
    void replan(const TrajectoryPoint& current, const Point3D& target, double remainingSec);
    TrajectoryPoint evaluate(double t) const;

    const Point3D& target() const { return target_; }
    double duration() const { return duration_; }
    double apexTime() const { return 0.5 * duration_; }

private:
    void plan(const TrajectoryPoint& start, double apexZ, double startMargin);

    double stepHeight_, endMargin_, probeVelocity_, maxProbingDistance_, stepHeightBoost_;
    TrajectoryPoint start_{};
    Point3D target_{};
    Point3D touchdownVelocity_{};
    double duration_{0.5};
    double horizontalStart_{0.0};
    double horizontalEnd_{0.5};
    Quintic x_, y_, zUp_, zDown_;
};

}  // namespace hexapod::core
