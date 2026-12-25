#include "hexapod_core/locomotion/leg_locomotion_controller.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod::core {

LegLocomotionController::LegLocomotionController(uint8_t legId,
                                                 const LegLocomotionConfig& config) noexcept
    : legId_(legId),
      config_(config),
      trajectoryGen_(config.swingConfig),
      contactDetector_(config.contactConfig) {}

void LegLocomotionController::setConfig(const LegLocomotionConfig& config) noexcept {
    config_ = config;
    trajectoryGen_.setConfig(config.swingConfig);
    contactDetector_.setConfig(config.contactConfig);
}

void LegLocomotionController::enterStance(const Point3D& position, bool earlyTouchdown) noexcept {
    state_ = LegState::kStance;
    earlyTouchdownTriggered_ = earlyTouchdown;
    stancePositionBodyFrame_ = position;
    targetFootBodyFrame_ = position;
}

void LegLocomotionController::finishOrProbe(const Point3D& fallbackPos, bool probingEnabled) noexcept {
    if (probingEnabled) {
        state_ = LegState::kProbing;
    } else {
        enterStance(fallbackPos, false);
    }
}

void LegLocomotionController::forceStance(const Point3D& stancePositionBodyFrame) noexcept {
    swingElapsedTime_ = 0.0;
    obstacleReflexTriggered_ = false;
    sideBlocked_ = false;
    coxaJamTimer_ = 0.0;
    enterStance(stancePositionBodyFrame, false);
}

void LegLocomotionController::adjustStanceHeight(double dz) noexcept {
    if (state_ != LegState::kStance) {
        return;
    }
    stancePositionBodyFrame_.z += dz;
    targetFootBodyFrame_.z += dz;
}

void LegLocomotionController::initiateSwing(const Point3D& startPositionNominal,
                                            const Point3D& plannedTouchdownTarget,
                                            double swingDurationSec,
                                            const Point3D& liftoffStanceVelocity,
                                            const Point3D& touchdownStanceVelocity) noexcept {
    state_ = LegState::kSwing;
    swingElapsedTime_ = 0.0;
    earlyTouchdownTriggered_ = false;
    obstacleReflexTriggered_ = false;
    sideBlocked_ = false;
    coxaJamTimer_ = 0.0;

    trajectoryGen_.reset(startPositionNominal, plannedTouchdownTarget, swingDurationSec,
                         liftoffStanceVelocity, touchdownStanceVelocity);
    targetFootBodyFrame_ = startPositionNominal;
}

void LegLocomotionController::update(double dt, const Leg& leg, const Point3D& measuredFootNominal,
                                     const Point3D& stanceVelocity,
                                     const Point3D& plannedTouchdownTarget,
                                     double swingDurationSec) noexcept {
    earlyTouchdownTriggered_ = false;
    obstacleReflexTriggered_ = false;

    // Lateral / flank obstacle jam detection via sustained coxa overload + tracking error
    if (config_.contactConfig.enabled) {
        const Joint& coxa = leg.getCoxaJoint();
        const double coxaEffort = std::abs(coxa.getPresentEffort());
        const double coxaErr = std::abs(coxa.getTargetAngle() - coxa.getPresentAngle());
        const double clampedDt = std::max(0.0, dt);
        if (coxaEffort >= config_.contactConfig.obstacleEffortThreshold &&
            coxaErr >= config_.contactConfig.trackingErrorThresholdRad) {
            coxaJamTimer_ += clampedDt;
        } else {
            coxaJamTimer_ = std::max(0.0, coxaJamTimer_ - 2.0 * clampedDt);
        }
        constexpr double kSideBlockDebounceSec = 0.15;
        sideBlocked_ = (coxaJamTimer_ >= kSideBlockDebounceSec);
    } else {
        coxaJamTimer_ = 0.0;
        sideBlocked_ = false;
    }

    const bool probingEnabled =
        (config_.swingConfig.maxProbingDistance > 1e-6 &&
         config_.swingConfig.probeVelocity > 1e-6);

    if (state_ == LegState::kStance) {
        if (!sideBlocked_) {
            stancePositionBodyFrame_ += stanceVelocity * dt;
        }
        targetFootBodyFrame_ = stancePositionBodyFrame_;
        return;
    }

    swingElapsedTime_ += dt;

    if (state_ == LegState::kProbing) {
        if (contactDetector_.detectTouchdown(leg, swingElapsedTime_)) {
            enterStance(measuredFootNominal, true);
            return;
        }

        const double extraProbeTime = (config_.swingConfig.probeVelocity > 1e-6)
            ? (config_.swingConfig.maxProbingDistance / config_.swingConfig.probeVelocity)
            : 0.0;
        const double maxProbeTime = trajectoryGen_.getSwingDuration() + extraProbeTime;
        if (swingElapsedTime_ >= maxProbeTime) {
            enterStance((extraProbeTime > 0.0) ? measuredFootNominal : trajectoryGen_.getTargetPosition(), false);
            return;
        }

        targetFootBodyFrame_ = trajectoryGen_.evaluate(swingElapsedTime_).position;
        return;
    }

    // Shared kSwing / kReflex handling
    if (state_ == LegState::kSwing &&
        contactDetector_.detectObstacle(leg, swingElapsedTime_, trajectoryGen_.getApexTime())) {
        state_ = LegState::kReflex;
        obstacleReflexTriggered_ = true;

        const TrajectoryPoint curState = trajectoryGen_.evaluate(swingElapsedTime_);
        const double remaining = std::max(0.10, swingDurationSec - swingElapsedTime_);
        trajectoryGen_.replan(curState, plannedTouchdownTarget, remaining, config_.stepHeightBoost);
        swingElapsedTime_ = 0.0;

        targetFootBodyFrame_ = trajectoryGen_.evaluate(0.0).position;
        return;
    }

    // If flank obstacle persists during reflex, halt horizontal advance to protect servo
    if (state_ == LegState::kReflex && sideBlocked_) {
        targetFootBodyFrame_.x = measuredFootNominal.x;
        targetFootBodyFrame_.y = measuredFootNominal.y;
        if (swingElapsedTime_ >= trajectoryGen_.getSwingDuration()) {
            finishOrProbe(measuredFootNominal, probingEnabled);
        } else {
            targetFootBodyFrame_.z = trajectoryGen_.evaluate(swingElapsedTime_).position.z;
        }
        return;
    }

    // Ground contact during descending phase
    if (swingElapsedTime_ >= trajectoryGen_.getApexTime() &&
        contactDetector_.detectTouchdown(leg, swingElapsedTime_)) {
        enterStance(measuredFootNominal, true);
        return;
    }

    // Nominal swing completion
    if (swingElapsedTime_ >= trajectoryGen_.getSwingDuration()) {
        finishOrProbe(trajectoryGen_.getTargetPosition(), probingEnabled);
        if (state_ == LegState::kStance) {
            return;
        }
    }

    targetFootBodyFrame_ = trajectoryGen_.evaluate(swingElapsedTime_).position;
}

}  // namespace hexapod::core
