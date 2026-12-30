#include "hexapod_core/leg_controller.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod::core {
namespace {
constexpr double kMinSwingSec = 0.08;       // ignore contacts right after liftoff
constexpr double kSideBlockDebounceSec = 0.15;
enum { kCoxa, kFemur, kTibia };

double trackingError(const Leg& leg, int joint) { return std::abs(leg.target[joint] - leg.position[joint]); }
}  // namespace

bool LegController::detectTouchdown(const Leg& leg) const {
    if (!config_.enableContactDetection || swingTime_ < kMinSwingSec) return false;
    const double effort = std::max(std::abs(leg.effort[kFemur]), std::abs(leg.effort[kTibia]));
    if (effort >= config_.criticalEffortThreshold) return true;
    const double error = std::max(trackingError(leg, kFemur), trackingError(leg, kTibia));
    return effort >= config_.effortThreshold && error >= config_.trackingErrorThresholdRad;
}

bool LegController::detectObstacle(const Leg& leg) const {
    if (!config_.enableContactDetection || swingTime_ < kMinSwingSec || swingTime_ >= trajectory_.apexTime()) {
        return false;
    }
    const double coxa = std::abs(leg.effort[kCoxa]);
    if (coxa >= config_.obstacleEffortThreshold ||
        std::abs(leg.effort[kFemur]) >= config_.obstacleEffortThreshold) {
        return true;
    }
    return coxa >= config_.effortThreshold && trackingError(leg, kCoxa) >= config_.trackingErrorThresholdRad;
}

void LegController::updateSideBlock(double dt, const Leg& leg) {
    if (!config_.enableContactDetection) {
        coxaJamTimer_ = 0.0;
        sideBlocked_ = false;
        return;
    }
    const bool jammed = std::abs(leg.effort[kCoxa]) >= config_.obstacleEffortThreshold &&
                        trackingError(leg, kCoxa) >= config_.trackingErrorThresholdRad;
    dt = std::max(0.0, dt);
    coxaJamTimer_ = jammed ? coxaJamTimer_ + dt : std::max(0.0, coxaJamTimer_ - 2.0 * dt);
    sideBlocked_ = coxaJamTimer_ >= kSideBlockDebounceSec;
}

void LegController::forceStance(const Point3D& position) {
    state_ = State::kStance;
    swingTime_ = coxaJamTimer_ = 0.0;
    sideBlocked_ = false;
    stance_ = target_ = position;
}

void LegController::adjustStanceHeight(double dz) {
    if (!isStance()) return;
    stance_.z += dz;
    target_.z += dz;
}

void LegController::initiateSwing(const Point3D& start, const Point3D& target, double durationSec,
                                  const Point3D& liftoffVelocity, const Point3D& touchdownVelocity) {
    state_ = State::kSwing;
    swingTime_ = coxaJamTimer_ = 0.0;
    sideBlocked_ = false;
    trajectory_.reset(start, target, durationSec, liftoffVelocity, touchdownVelocity);
    target_ = start;
}

void LegController::finishOrProbe(const Point3D& landing) {
    if (config_.probingEnabled()) {
        state_ = State::kProbing;
    } else {
        state_ = State::kStance;
        stance_ = target_ = landing;
    }
}

void LegController::update(double dt, const Leg& leg, const Point3D& measuredFoot,
                           const Point3D& stanceVelocity, const Point3D& touchdownTarget,
                           double swingDuration) {
    updateSideBlock(dt, leg);
    if (isStance()) {
        if (!sideBlocked_) stance_ += stanceVelocity * dt;
        target_ = stance_;
        return;
    }
    swingTime_ += dt;
    const auto land = [this](const Point3D& p) {
        state_ = State::kStance;
        stance_ = target_ = p;
    };

    if (state_ == State::kProbing) {
        if (detectTouchdown(leg)) return land(measuredFoot);
        const double probeTime = config_.maxProbingDistance / config_.probeVelocity;
        if (swingTime_ >= trajectory_.duration() + probeTime) return land(measuredFoot);
        target_ = trajectory_.evaluate(swingTime_).position;
        return;
    }
    if (state_ == State::kSwing && detectObstacle(leg)) {
        state_ = State::kReflex;
        trajectory_.replan(trajectory_.evaluate(swingTime_), touchdownTarget,
                           std::max(0.10, swingDuration - swingTime_));
        swingTime_ = 0.0;
        target_ = trajectory_.evaluate(0.0).position;
        return;
    }
    if (state_ == State::kReflex && sideBlocked_) {  // Hold X/Y where the foot is.
        target_.x = measuredFoot.x;
        target_.y = measuredFoot.y;
        if (swingTime_ >= trajectory_.duration()) return finishOrProbe(measuredFoot);
        target_.z = trajectory_.evaluate(swingTime_).position.z;
        return;
    }
    if (swingTime_ >= trajectory_.apexTime() && detectTouchdown(leg)) return land(measuredFoot);
    if (swingTime_ >= trajectory_.duration()) {
        finishOrProbe(trajectory_.target());
        if (isStance()) return;
    }
    target_ = trajectory_.evaluate(swingTime_).position;
}

}  // namespace hexapod::core
