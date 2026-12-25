#include "hexapod_core/locomotion/leg_locomotion_controller.hpp"

#include <algorithm>

namespace hexapod::core {

LegLocomotionController::LegLocomotionController(uint8_t legId, std::shared_ptr<ILeg> leg,
                                                 const LegLocomotionConfig& config) noexcept
    : legId_(legId),
      leg_(std::move(leg)),
      config_(config),
      trajectoryGen_(config.swingConfig),
      contactDetector_(config.contactConfig) {
    if (leg_) {
        stancePositionBodyFrame_ = leg_->getCurrentFootInBodyFrame();
        targetFootBodyFrame_ = stancePositionBodyFrame_;
    }
}

void LegLocomotionController::setConfig(const LegLocomotionConfig& config) noexcept {
    config_ = config;
    trajectoryGen_.setConfig(config.swingConfig);
    contactDetector_.setConfig(config.contactConfig);
}

Point3D LegLocomotionController::getCurrentFootBodyFrame() const noexcept {
    if (!leg_) {
        return stancePositionBodyFrame_;
    }
    return leg_->getCurrentFootInBodyFrame();
}

void LegLocomotionController::forceStance(const Point3D& stancePositionBodyFrame) noexcept {
    state_ = LegState::kStance;
    swingElapsedTime_ = 0.0;
    stancePositionBodyFrame_ = stancePositionBodyFrame;
    targetFootBodyFrame_ = stancePositionBodyFrame;
    earlyTouchdownTriggered_ = false;
    obstacleReflexTriggered_ = false;
    sideBlocked_ = false;
    coxaJamTimer_ = 0.0;
    if (leg_) {
        leg_->setTargetInBodyFrame(stancePositionBodyFrame_);
    }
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

void LegLocomotionController::update(double dt, const Point3D& measuredFootNominal,
                                     const Point3D& stanceVelocity,
                                     const Point3D& plannedTouchdownTarget,
                                     double swingDurationSec) noexcept {
    earlyTouchdownTriggered_ = false;
    obstacleReflexTriggered_ = false;

    if (!leg_) {
        return;
    }

    // Lateral / flank obstacle jam detection via sustained coxa overload + tracking error
    const auto coxa = leg_->getCoxaJoint();
    if (coxa) {
        const double coxaEffort = std::abs(coxa->getPresentEffort());
        const double coxaErr = std::abs(coxa->getTargetAngle() - coxa->getPresentAngle());
        if (coxaEffort >= config_.contactConfig.obstacleEffortThreshold &&
            coxaErr >= config_.contactConfig.trackingErrorThresholdRad) {
            coxaJamTimer_ += std::max(0.0, dt);
        } else {
            coxaJamTimer_ = std::max(0.0, coxaJamTimer_ - 2.0 * std::max(0.0, dt));
        }
    }
    constexpr double kSideBlockDebounceSec = 0.15;
    sideBlocked_ = (coxaJamTimer_ >= kSideBlockDebounceSec);

    const bool probingEnabled =
        (config_.swingConfig.maxProbingDistance > 1e-6 &&
         config_.swingConfig.probeVelocity > 1e-6);

    switch (state_) {
        case LegState::kStance: {
            if (!sideBlocked_) {
                stancePositionBodyFrame_ += stanceVelocity * dt;
            }
            targetFootBodyFrame_ = stancePositionBodyFrame_;
            break;
        }

        case LegState::kSwing: {
            swingElapsedTime_ += dt;

            // 1. Check for obstacle collision during ascending / advancing phase
            if (contactDetector_.detectObstacle(*leg_, swingElapsedTime_, trajectoryGen_.getApexTime())) {
                state_ = LegState::kReflex;
                obstacleReflexTriggered_ = true;

                const TrajectoryPoint curState = trajectoryGen_.evaluate(swingElapsedTime_);
                const double remaining = std::max(0.10, swingDurationSec - swingElapsedTime_);
                trajectoryGen_.replan(curState, plannedTouchdownTarget, remaining, config_.stepHeightBoost);
                swingElapsedTime_ = 0.0;

                const TrajectoryPoint replannedPoint = trajectoryGen_.evaluate(0.0);
                targetFootBodyFrame_ = replannedPoint.position;
                break;
            }

            // 2. Check for ground contact only during descending phase
            if (swingElapsedTime_ >= trajectoryGen_.getApexTime() &&
                contactDetector_.detectTouchdown(*leg_, swingElapsedTime_)) {
                state_ = LegState::kStance;
                earlyTouchdownTriggered_ = true;
                stancePositionBodyFrame_ = measuredFootNominal;
                targetFootBodyFrame_ = stancePositionBodyFrame_;
                break;
            }

            // 3. Check for completion of nominal swing without ground contact
            if (swingElapsedTime_ >= trajectoryGen_.getSwingDuration()) {
                if (!probingEnabled) {
                    state_ = LegState::kStance;
                    stancePositionBodyFrame_ = trajectoryGen_.getTargetPosition();
                    targetFootBodyFrame_ = stancePositionBodyFrame_;
                    break;
                }
                state_ = LegState::kProbing;
            }

            const TrajectoryPoint pt = trajectoryGen_.evaluate(swingElapsedTime_);
            targetFootBodyFrame_ = pt.position;
            break;
        }

        case LegState::kReflex: {
            swingElapsedTime_ += dt;

            // If flank obstacle persists even after reflex lift, halt horizontal advance to protect servo
            if (sideBlocked_) {
                targetFootBodyFrame_.x = measuredFootNominal.x;
                targetFootBodyFrame_.y = measuredFootNominal.y;
                if (swingElapsedTime_ >= trajectoryGen_.getSwingDuration()) {
                    if (!probingEnabled) {
                        state_ = LegState::kStance;
                        stancePositionBodyFrame_ = measuredFootNominal;
                        targetFootBodyFrame_ = stancePositionBodyFrame_;
                    } else {
                        state_ = LegState::kProbing;
                    }
                } else {
                    targetFootBodyFrame_.z = trajectoryGen_.evaluate(swingElapsedTime_).position.z;
                }
                break;
            }

            // Check for ground contact during reflex descent
            if (swingElapsedTime_ >= trajectoryGen_.getApexTime() &&
                contactDetector_.detectTouchdown(*leg_, swingElapsedTime_)) {
                state_ = LegState::kStance;
                earlyTouchdownTriggered_ = true;
                stancePositionBodyFrame_ = measuredFootNominal;
                targetFootBodyFrame_ = stancePositionBodyFrame_;
                break;
            }

            if (swingElapsedTime_ >= trajectoryGen_.getSwingDuration()) {
                if (!probingEnabled) {
                    state_ = LegState::kStance;
                    stancePositionBodyFrame_ = trajectoryGen_.getTargetPosition();
                    targetFootBodyFrame_ = stancePositionBodyFrame_;
                    break;
                }
                state_ = LegState::kProbing;
            }

            const TrajectoryPoint pt = trajectoryGen_.evaluate(swingElapsedTime_);
            targetFootBodyFrame_ = pt.position;
            break;
        }

        case LegState::kProbing: {
            swingElapsedTime_ += dt;

            // Touchdown detected at bottom of hole
            if (contactDetector_.detectTouchdown(*leg_, swingElapsedTime_)) {
                state_ = LegState::kStance;
                earlyTouchdownTriggered_ = true;
                stancePositionBodyFrame_ = measuredFootNominal;
                targetFootBodyFrame_ = stancePositionBodyFrame_;
                break;
            }

            // Safety limit on probing depth (guarded against zero probeVelocity)
            const double extraProbeTime = (config_.swingConfig.probeVelocity > 1e-6)
                ? (config_.swingConfig.maxProbingDistance / config_.swingConfig.probeVelocity)
                : 0.0;
            const double maxProbeTime = trajectoryGen_.getSwingDuration() + extraProbeTime;
            if (swingElapsedTime_ >= maxProbeTime) {
                state_ = LegState::kStance;
                stancePositionBodyFrame_ = (extraProbeTime > 0.0) ? measuredFootNominal : trajectoryGen_.getTargetPosition();
                targetFootBodyFrame_ = stancePositionBodyFrame_;
                break;
            }

            const TrajectoryPoint pt = trajectoryGen_.evaluate(swingElapsedTime_);
            targetFootBodyFrame_ = pt.position;
            break;
        }
    }
}

}  // namespace hexapod::core
