#include "hexapod_core/locomotion/contact_detector.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod::core {

ContactDetector::ContactDetector(const ContactDetectorConfig& config) noexcept
    : config_(config) {}

bool ContactDetector::detectTouchdown(const Leg& leg, double swingElapsedTime) const noexcept {
    if (!config_.enabled) {
        return false;
    }

    // Blanking window: avoid false positives during early liftoff acceleration
    if (swingElapsedTime < config_.minSwingDurationSec) {
        return false;
    }

    const Joint& femur = leg.getFemurJoint();
    const Joint& tibia = leg.getTibiaJoint();

    const double maxEffort = std::max(std::abs(femur.getPresentEffort()),
                                      std::abs(tibia.getPresentEffort()));

    // Critical impact effort alone is sufficient
    if (maxEffort >= config_.criticalEffortThreshold) {
        return true;
    }

    const double femurErr = std::abs(femur.getTargetAngle() - femur.getPresentAngle());
    const double tibiaErr = std::abs(tibia.getTargetAngle() - tibia.getPresentAngle());
    const double maxErr = std::max(femurErr, tibiaErr);

    // Require both moderate effort and significant tracking error to reject pure inertial deceleration
    return (maxEffort >= config_.effortThreshold && maxErr >= config_.trackingErrorThresholdRad);
}

bool ContactDetector::detectObstacle(const Leg& leg, double swingElapsedTime, double apexTimeSec) const noexcept {
    if (!config_.enabled) {
        return false;
    }

    // Blanking window: avoid false positives during early liftoff acceleration
    if (swingElapsedTime < config_.minSwingDurationSec || swingElapsedTime >= apexTimeSec) {
        return false;
    }

    const Joint& coxa = leg.getCoxaJoint();
    const Joint& femur = leg.getFemurJoint();

    const double coxaEffort = std::abs(coxa.getPresentEffort());
    const double femurEffort = std::abs(femur.getPresentEffort());
    if (coxaEffort >= config_.obstacleEffortThreshold || femurEffort >= config_.obstacleEffortThreshold) {
        return true;
    }

    const double coxaErr = std::abs(coxa.getTargetAngle() - coxa.getPresentAngle());
    return (coxaEffort >= config_.effortThreshold && coxaErr >= config_.trackingErrorThresholdRad);
}

}  // namespace hexapod::core
