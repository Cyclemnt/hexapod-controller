#include "hexapod_core/swing_trajectory.hpp"

#include <algorithm>

namespace hexapod::core {
namespace {
// Highest apex allowed after a reflex (keeps the joints away from their limits).
constexpr double kMaxApexZ = 0.017546 - 0.035;
}

void Quintic::set(double p0, double v0, double a0, double p1, double v1, double a1, double duration) {
    duration_ = std::max(duration, 1e-6);
    // Coefficients for u = t / duration in [0, 1].
    v0 *= duration_;
    v1 *= duration_;
    a0 *= duration_ * duration_;
    a1 *= duration_ * duration_;
    const double d = p1 - p0;
    c_[0] = p0;
    c_[1] = v0;
    c_[2] = 0.5 * a0;
    c_[3] = 10.0 * d - 6.0 * v0 - 4.0 * v1 - 1.5 * a0 + 0.5 * a1;
    c_[4] = -15.0 * d + 8.0 * v0 + 7.0 * v1 + 1.5 * a0 - a1;
    c_[5] = 6.0 * d - 3.0 * v0 - 3.0 * v1 - 0.5 * a0 + 0.5 * a1;
}

void Quintic::evaluate(double t, double& pos, double& vel, double& acc) const {
    const double u = std::clamp(t / duration_, 0.0, 1.0);
    pos = c_[0] + u * (c_[1] + u * (c_[2] + u * (c_[3] + u * (c_[4] + u * c_[5]))));
    vel = (c_[1] + u * (2 * c_[2] + u * (3 * c_[3] + u * (4 * c_[4] + u * 5 * c_[5])))) / duration_;
    acc = (2 * c_[2] + u * (6 * c_[3] + u * (12 * c_[4] + u * 20 * c_[5]))) / (duration_ * duration_);
}

SwingTrajectory::SwingTrajectory(const Config& config)
    : stepHeight_(config.stepHeight),
      endMargin_(std::clamp(config.swingVerticalMarginRatio, 0.0, 0.45)),
      probeVelocity_(config.probeVelocity),
      maxProbingDistance_(config.maxProbingDistance),
      stepHeightBoost_(std::max(0.0, config.stepHeightBoost)) {}

void SwingTrajectory::reset(const Point3D& liftoff, const Point3D& target, double durationSec,
                            const Point3D& liftoffVelocity, const Point3D& touchdownVelocity) {
    target_ = target;
    touchdownVelocity_ = {touchdownVelocity.x, touchdownVelocity.y, 0.0};
    duration_ = std::max(durationSec, 1e-4);
    plan({liftoff, {liftoffVelocity.x, liftoffVelocity.y, 0.0}, {}},
         std::max(liftoff.z, target.z) + stepHeight_, endMargin_);
}

void SwingTrajectory::replan(const TrajectoryPoint& current, const Point3D& target, double remainingSec) {
    target_ = target;
    duration_ = std::max(remainingSec, 1e-4);
    const double wanted = std::max(current.position.z, target.z + stepHeight_) + stepHeightBoost_;
    plan(current, std::min(wanted, std::max(target.z, kMaxApexZ)), 0.0);
}

// startMargin is non zero only at liftoff, where the start acceleration is zero.
void SwingTrajectory::plan(const TrajectoryPoint& start, double apexZ, double startMargin) {
    start_ = start;
    horizontalStart_ = startMargin * duration_;
    horizontalEnd_ = (1.0 - endMargin_) * duration_;
    const double span = std::max(1e-4, horizontalEnd_ - horizontalStart_);
    const Point3D from = start.position + start.velocity * horizontalStart_;
    const Point3D to = target_ - touchdownVelocity_ * (duration_ - horizontalEnd_);
    x_.set(from.x, start.velocity.x, start.acceleration.x, to.x, touchdownVelocity_.x, 0.0, span);
    y_.set(from.y, start.velocity.y, start.acceleration.y, to.y, touchdownVelocity_.y, 0.0, span);
    zUp_.set(start.position.z, start.velocity.z, start.acceleration.z, apexZ, 0.0, 0.0, apexTime());
    zDown_.set(apexZ, 0.0, 0.0, target_.z, -probeVelocity_, 0.0, duration_ - apexTime());
}

TrajectoryPoint SwingTrajectory::evaluate(double t) const {
    TrajectoryPoint p;
    auto& [pos, vel, acc] = p;

    if (t >= duration_) {  // Past the nominal touchdown: keep going down to find the ground.
        const bool canProbe = probeVelocity_ > 1e-6;
        const double drop = canProbe ? std::min((t - duration_) * probeVelocity_, maxProbingDistance_) : 0.0;
        const bool descending = canProbe && drop < maxProbingDistance_;
        const double drift = descending ? t - duration_ : (canProbe ? maxProbingDistance_ / probeVelocity_ : 0.0);
        pos = {target_.x + touchdownVelocity_.x * drift, target_.y + touchdownVelocity_.y * drift,
               target_.z - drop};
        if (descending) vel = {touchdownVelocity_.x, touchdownVelocity_.y, -probeVelocity_};
        return p;
    }

    t = std::max(0.0, t);
    if (t < horizontalStart_) {
        pos = start_.position + start_.velocity * t;
        vel = start_.velocity;
    } else if (t >= horizontalEnd_) {
        pos = target_ - touchdownVelocity_ * (duration_ - t);
        vel = touchdownVelocity_;
    } else {
        x_.evaluate(t - horizontalStart_, pos.x, vel.x, acc.x);
        y_.evaluate(t - horizontalStart_, pos.y, vel.y, acc.y);
    }
    if (t <= apexTime()) {
        zUp_.evaluate(t, pos.z, vel.z, acc.z);
    } else {
        zDown_.evaluate(t - apexTime(), pos.z, vel.z, acc.z);
    }
    return p;
}

}  // namespace hexapod::core
