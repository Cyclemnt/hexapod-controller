#include "hexapod_core/locomotion/swing_trajectory_generator.hpp"

#include <algorithm>

namespace hexapod::core {

SwingTrajectoryGenerator::SwingTrajectoryGenerator(const SwingConfig& config) noexcept
    : config_(config) {}

void SwingTrajectoryGenerator::reset(const Point3D& liftoffPosition, const Point3D& targetPosition,
                                     double swingDurationSec,
                                     const Point3D& liftoffStanceVelocity,
                                     const Point3D& touchdownStanceVelocity) noexcept {
    liftoffPosition_ = liftoffPosition;
    targetPosition_ = targetPosition;
    liftoffStanceVel_ = Point3D{liftoffStanceVelocity.x, liftoffStanceVelocity.y, 0.0};
    touchdownStanceVel_ = Point3D{touchdownStanceVelocity.x, touchdownStanceVelocity.y, 0.0};
    swingDurationSec_ = (swingDurationSec > 1e-4) ? swingDurationSec : 1e-4;
    apexZ_ = std::max(liftoffPosition.z, targetPosition.z) + config_.stepHeight;

    const TrajectoryPoint startState{liftoffPosition, liftoffStanceVel_, Point3D{0.0, 0.0, 0.0}};
    const double startMargin = std::clamp(config_.verticalMarginRatio, 0.0, 0.45);
    planTrajectory(startState, targetPosition, swingDurationSec_, apexZ_, startMargin);
}

void SwingTrajectoryGenerator::replan(const TrajectoryPoint& currentState, const Point3D& newTarget,
                                      double remainingDurationSec, double stepHeightBoost) noexcept {
    liftoffPosition_ = currentState.position;
    targetPosition_ = newTarget;
    liftoffStanceVel_ = Point3D{0.0, 0.0, 0.0};
    // Keep touchdownStanceVel_ from reset() so the landing margin keeps compensating chassis motion
    swingDurationSec_ = (remainingDurationSec > 1e-4) ? remainingDurationSec : 1e-4;
    
    const double clampedBoost = std::max(0.0, stepHeightBoost);
    const double desiredApex = std::max(currentState.position.z + clampedBoost,
                                        newTarget.z + config_.stepHeight + clampedBoost);
    const double maxApex = std::max(newTarget.z, config_.maxApexZ);
    apexZ_ = std::min(desiredApex, maxApex);

    // Start horizontal motion immediately to preserve C^2 continuity with currentState
    planTrajectory(currentState, newTarget, swingDurationSec_, apexZ_, 0.0);
}

void SwingTrajectoryGenerator::planTrajectory(const TrajectoryPoint& startState, const Point3D& targetPos,
                                              double durationSec, double apexHeight, double startMarginRatio) noexcept {
    const double clampedStartMargin = std::clamp(startMarginRatio, 0.0, 0.45);
    const double endMarginRatio = std::clamp(config_.verticalMarginRatio, 0.0, 0.45);
    horizontalStartTimeSec_ = clampedStartMargin * durationSec;
    horizontalEndTimeSec_ = (1.0 - endMarginRatio) * durationSec;
    const double horizontalDuration = std::max(1e-4, horizontalEndTimeSec_ - horizontalStartTimeSec_);

    const bool hasStartMargin = (clampedStartMargin > 0.0);
    const Point3D hStartPos = hasStartMargin
        ? (startState.position + liftoffStanceVel_ * horizontalStartTimeSec_)
        : startState.position;
    const Point3D hStartVel = hasStartMargin ? liftoffStanceVel_ : startState.velocity;
    const Point3D hStartAcc = hasStartMargin ? Point3D{0.0, 0.0, 0.0} : startState.acceleration;

    const double endMarginSec = durationSec - horizontalEndTimeSec_;
    const Point3D hEndPos = targetPos - touchdownStanceVel_ * endMarginSec;

    // Horizontal quintic trajectories: C^2 continuity with world-vertical stance-tracking margins
    splineX_.setBoundary(hStartPos.x, hStartVel.x, hStartAcc.x,
                         hEndPos.x, touchdownStanceVel_.x, 0.0, horizontalDuration);
    splineY_.setBoundary(hStartPos.y, hStartVel.y, hStartAcc.y,
                         hEndPos.y, touchdownStanceVel_.y, 0.0, horizontalDuration);

    // Vertical trajectory split at apex for smooth clearance and descent
    const double ratio = std::clamp(config_.apexRatio, 0.1, 0.9);
    apexTimeSec_ = ratio * durationSec;
    const double descentDuration = durationSec - apexTimeSec_;

    // Ascent: preserves C^2 continuity with startState (zero vel/acc on reset, instantaneous state on replan)
    splineZAscent_.setBoundary(startState.position.z, startState.velocity.z, startState.acceleration.z,
                               apexHeight, 0.0, 0.0, apexTimeSec_);

    // Descent: reaches nominal ground with downward probing velocity and zero acceleration
    splineZDescent_.setBoundary(apexHeight, 0.0, 0.0,
                                targetPos.z, -config_.probeVelocity, 0.0, descentDuration);
}

TrajectoryPoint SwingTrajectoryGenerator::evaluate(double elapsedTimeSec) const noexcept {
    if (elapsedTimeSec < swingDurationSec_) {
        const double t = std::max(0.0, elapsedTimeSec);
        double xPos = 0.0;
        double xVel = 0.0;
        double xAcc = 0.0;
        double yPos = 0.0;
        double yVel = 0.0;
        double yAcc = 0.0;

        if (t < horizontalStartTimeSec_) {
            xPos = liftoffPosition_.x + liftoffStanceVel_.x * t;
            xVel = liftoffStanceVel_.x;
            yPos = liftoffPosition_.y + liftoffStanceVel_.y * t;
            yVel = liftoffStanceVel_.y;
        } else if (t >= horizontalEndTimeSec_) {
            const double dtToEnd = swingDurationSec_ - t;
            xPos = targetPosition_.x - touchdownStanceVel_.x * dtToEnd;
            xVel = touchdownStanceVel_.x;
            yPos = targetPosition_.y - touchdownStanceVel_.y * dtToEnd;
            yVel = touchdownStanceVel_.y;
        } else {
            const double th = t - horizontalStartTimeSec_;
            xPos = splineX_.evaluatePosition(th);
            xVel = splineX_.evaluateVelocity(th);
            xAcc = splineX_.evaluateAcceleration(th);

            yPos = splineY_.evaluatePosition(th);
            yVel = splineY_.evaluateVelocity(th);
            yAcc = splineY_.evaluateAcceleration(th);
        }

        double zPos = 0.0;
        double zVel = 0.0;
        double zAcc = 0.0;

        if (t <= apexTimeSec_) {
            zPos = splineZAscent_.evaluatePosition(t);
            zVel = splineZAscent_.evaluateVelocity(t);
            zAcc = splineZAscent_.evaluateAcceleration(t);
        } else {
            const double descentTime = t - apexTimeSec_;
            zPos = splineZDescent_.evaluatePosition(descentTime);
            zVel = splineZDescent_.evaluateVelocity(descentTime);
            zAcc = splineZDescent_.evaluateAcceleration(descentTime);
        }

        return TrajectoryPoint{
            Point3D{xPos, yPos, zPos},
            Point3D{xVel, yVel, zVel},
            Point3D{xAcc, yAcc, zAcc}
        };
    }

    // elapsedTimeSec >= swingDurationSec_: Probing continuation mode below nominal target
    const double dtProbe = elapsedTimeSec - swingDurationSec_;
    const double maxDrop = config_.maxProbingDistance;
    const bool hasProbeVel = (config_.probeVelocity > 1e-6);
    const double desiredDrop = hasProbeVel ? (dtProbe * config_.probeVelocity) : 0.0;
    const double actualDrop = std::min(desiredDrop, maxDrop);
    const bool stillDescending = hasProbeVel && (actualDrop < maxDrop);
    const double maxProbeDuration = hasProbeVel ? (maxDrop / config_.probeVelocity) : 0.0;
    const double dtHoriz = stillDescending ? dtProbe : maxProbeDuration;

    const double xPos = targetPosition_.x + touchdownStanceVel_.x * dtHoriz;
    const double yPos = targetPosition_.y + touchdownStanceVel_.y * dtHoriz;
    const double xVel = stillDescending ? touchdownStanceVel_.x : 0.0;
    const double yVel = stillDescending ? touchdownStanceVel_.y : 0.0;

    const double zPos = targetPosition_.z - actualDrop;
    const double zVel = stillDescending ? -config_.probeVelocity : 0.0;
    const double zAcc = 0.0;

    return TrajectoryPoint{
        Point3D{xPos, yPos, zPos},
        Point3D{xVel, yVel, zVel},
        Point3D{0.0, 0.0, zAcc}
    };
}

}  // namespace hexapod::core
