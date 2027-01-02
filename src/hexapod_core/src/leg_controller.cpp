#include "hexapod_core/leg_controller.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod::core {
namespace {
constexpr double kSettleSpeed = 0.04;  // m/s, to ease off a foot that went slightly past the contact
}
void LegController::resetDetection() {
    femurRun_ = coxaRun_ = 0;
    touchdown_ = obstacle_ = false;
}

void LegController::addContactSample(const ContactSample& sample) {
    if (!config_.enableContactDetection || isStance()) return;
    const double delay = config_.trackingDelaySec + sample.age;
    const double phase = (elapsed_ - delay) / swingDuration_;  // of the moment the sample was taken
    const auto inside = [phase](const std::array<double, 2>& w) { return phase >= w[0] && phase <= w[1]; };

    const bool descending = state_ != State::kReflex || swingTime_ - delay >= trajectory_.apexTime();
    const bool loaded = descending && inside(config_.touchdownWindow) &&
                        sample.femur > config_.femurContactThreshold;
    femurRun_ = loaded ? femurRun_ + 1 : 0;
    if (femurRun_ == 1) contactTime_ = std::max(0.0, swingTime_ - delay);

    const bool blocked = state_ == State::kSwing && inside(config_.obstacleWindow) &&
                         std::abs(sample.coxa) > config_.coxaObstacleThreshold &&
                         sample.femur < config_.femurFreeThreshold;
    coxaRun_ = blocked ? coxaRun_ + 1 : 0;

    touchdown_ |= femurRun_ >= config_.contactDebounceSamples;
    obstacle_ |= coxaRun_ >= config_.contactDebounceSamples;
}

void LegController::forceStance(const Point3D& position) {
    state_ = State::kStance;
    swingTime_ = elapsed_ = 0.0;
    resetDetection();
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
    swingTime_ = elapsed_ = 0.0;
    swingDuration_ = std::max(durationSec, 1e-4);
    resetDetection();
    trajectory_.reset(start, target, durationSec, liftoffVelocity, touchdownVelocity);
    target_ = start;
}

void LegController::finishOrProbe(const Point3D& landing) {
    if (config_.waitsForContact()) {
        state_ = State::kProbing;
    } else {
        state_ = State::kStance;
        stance_ = target_ = landing;
    }
}

void LegController::update(double dt, const Point3D& measuredFoot, const Point3D& stanceVelocity,
                           const Point3D& touchdownTarget) {
    if (isStance()) {
        stance_ += stanceVelocity * dt;
        const double z = target_.z + std::clamp(stance_.z - target_.z, -kSettleSpeed * dt, kSettleSpeed * dt);
        target_ = {stance_.x, stance_.y, z};
        return;
    }
    swingTime_ += dt;
    elapsed_ += dt;
    const auto land = [this](const Point3D& p) {
        state_ = State::kStance;
        stance_ = target_ = p;
    };

    if (touchdown_) {
        // Keep the commanded height at the time of contact: measured heights carry servo offsets.
        state_ = State::kStance;
        stance_ = {target_.x, target_.y, std::max(target_.z, trajectory_.evaluate(contactTime_).position.z)};
        return;  // target_ eases up to it
    }
    if (state_ == State::kSwing && obstacle_) {
        const double remaining = std::max(0.10, swingDuration_ - swingTime_);
        trajectory_.replan(trajectory_.evaluate(swingTime_), touchdownTarget, remaining);
        state_ = State::kReflex;
        swingTime_ = 0.0;
        resetDetection();
        target_ = trajectory_.evaluate(0.0).position;
        return;
    }
    if (state_ == State::kProbing) {
        if (config_.enableContactDetection) {
            // No contact by the end of the window: stay where the leg is.
            if (elapsed_ - config_.trackingDelaySec > config_.touchdownWindow[1] * swingDuration_) {
                return land(target_);
            }
        } else if (swingTime_ >= trajectory_.duration() + config_.maxProbingDistance / config_.probeVelocity) {
            return land(measuredFoot);
        }
        target_ = trajectory_.evaluate(swingTime_).position;
        return;
    }
    if (swingTime_ >= trajectory_.duration()) {
        finishOrProbe(trajectory_.target());
        if (isStance()) return;
    }
    target_ = trajectory_.evaluate(swingTime_).position;
}

}  // namespace hexapod::core
