#include "hexapod_core/gait_scheduler.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod::core {
namespace {
double wrap(double phase) {
    phase = std::fmod(phase, 1.0);
    return phase < 0.0 ? phase + 1.0 : phase;
}
}  // namespace

GaitScheduler::GaitScheduler(const Config& config)
    : offsets_(config.phaseOffsets),
      duty_(std::clamp(config.dutyFactor, 0.05, 0.95)),
      period_(std::max(config.cyclePeriodSec, 1e-4)),
      maxStepRadius_(config.maxStepRadius) {
    reset();
}

void GaitScheduler::reset() {
    masterPhase_ = 0.0;
    for (int i = 0; i < 6; ++i) phases_[i] = wrap(offsets_[i]);
    liftoff_.fill(false);
    touchdown_.fill(false);
}

void GaitScheduler::update(double dt) {
    masterPhase_ = wrap(masterPhase_ + dt / period_);
    for (int i = 0; i < 6; ++i) {
        const double previous = phases_[i];
        phases_[i] = wrap(masterPhase_ + offsets_[i]);
        liftoff_[i] = previous < duty_ && phases_[i] >= duty_;
        touchdown_[i] = previous >= duty_ && phases_[i] < duty_;
    }
}

void GaitScheduler::clampVelocity(Point3D& linear, Point3D& angular,
                                  const std::array<Point3D, 6>& feet) const {
    if (halfStance() <= 1e-6 || maxStepRadius_ <= 1e-6) return;
    double maxStep = 0.0;
    for (const auto& foot : feet) {
        const Point3D v = linear + angular.cross(foot);
        maxStep = std::max(maxStep, std::hypot(v.x, v.y) * halfStance());
    }
    if (maxStep > maxStepRadius_) {
        linear = linear * (maxStepRadius_ / maxStep);
        angular = angular * (maxStepRadius_ / maxStep);
    }
}

Point3D GaitScheduler::touchdownTarget(const Point3D& nominalFoot, const Point3D& linear,
                                       const Point3D& angular) const {
    Point3D offset = (linear + angular.cross(nominalFoot)) * halfStance();
    const double norm = std::hypot(offset.x, offset.y);
    if (maxStepRadius_ > 1e-6 && norm > maxStepRadius_) {
        offset.x *= maxStepRadius_ / norm;
        offset.y *= maxStepRadius_ / norm;
    }
    return nominalFoot + offset;
}

}  // namespace hexapod::core
