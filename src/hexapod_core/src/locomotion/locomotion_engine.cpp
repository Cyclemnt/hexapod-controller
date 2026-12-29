#include "hexapod_core/locomotion/locomotion_engine.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <span>

#include "hexapod_core/actuator/joint.hpp"
#include "hexapod_core/kinematics/analytical_leg_kinematics.hpp"
#include "hexapod_core/robot/hexapod_geometry.hpp"

namespace hexapod::core {

LocomotionEngine::LocomotionEngine(const LocomotionEngineConfig& config) noexcept
    : config_(config),
      gaitScheduler_(config.gaitConfig),
      terrainEstimator_(config.terrainConfig) {
    const AnalyticalLegKinematics kinematics(HexapodGeometry::getDefaultLegDimensions());
    const JointLimits coxaLimits{
        .minAngleRad = -HexapodGeometry::kCoxaLimitRad,
        .maxAngleRad = HexapodGeometry::kCoxaLimitRad,
    };
    const JointLimits femurLimits{
        .minAngleRad = -HexapodGeometry::kFemurLimitRad,
        .maxAngleRad = HexapodGeometry::kFemurLimitRad,
    };
    const JointLimits tibiaLimits{
        .minAngleRad = -HexapodGeometry::kTibiaLimitRad,
        .maxAngleRad = HexapodGeometry::kTibiaLimitRad,
    };

    if (!std::isfinite(config_.legConfig.swingConfig.maxApexZ)) {
        config_.legConfig.swingConfig.maxApexZ = computeDefaultMaxApexZ();
    }

    for (size_t i = 0; i < kNumLegs; ++i) {
        const auto mounting = HexapodGeometry::getLegMountingByIndex(static_cast<uint8_t>(i));
        legs_[i] = Leg(
            static_cast<uint8_t>(i),
            mounting,
            kinematics,
            Joint(static_cast<uint8_t>(i * 3 + 1), coxaLimits),
            Joint(static_cast<uint8_t>(i * 3 + 2), femurLimits),
            Joint(static_cast<uint8_t>(i * 3 + 3), tibiaLimits));
        legControllers_[i] = LegLocomotionController(static_cast<uint8_t>(i), config_.legConfig);
    }

    state_ = LocomotionState::kSitting;
    isTransitioning_ = false;
    transitionToStanding_ = false;
    transitionProgress_ = 0.0;
    hasJointFeedback_ = false;
    computeNominalFeet();
    resetFeetToNominal();
}

void LocomotionEngine::computeNominalFeet() noexcept {
    for (size_t i = 0; i < kNumLegs; ++i) {
        const double mountZ = legs_[i].getMounting().originBodyFrame.z;
        const Point3D nominalLegFrame{config_.stanceRadius, 0.0, config_.targetStandingHeight - mountZ};
        nominalFeetInBody_[i] = legs_[i].getMounting().getTransform().transformPoint(nominalLegFrame);
    }
}

Point3D LocomotionEngine::getSittingFootInBody(size_t legIndex) const noexcept {
    if (legIndex >= kNumLegs) {
        return Point3D{};
    }
    Point3D foot = nominalFeetInBody_[legIndex];
    foot.z += (config_.sittingHeight - config_.targetStandingHeight);
    return foot;
}

std::array<Point3D, LocomotionEngine::kNumLegs> LocomotionEngine::captureCurrentFeetInBody() const noexcept {
    std::array<Point3D, kNumLegs> feet{};
    for (size_t i = 0; i < kNumLegs; ++i) {
        feet[i] = hasJointFeedback_
                      ? legs_[i].getCurrentFootInBodyFrame()
                      : legs_[i].getTargetFootInBodyFrame();
    }
    return feet;
}

bool LocomotionEngine::areFeetClose(const std::array<Point3D, kNumLegs>& a,
                                    const std::array<Point3D, kNumLegs>& b,
                                    double toleranceM) const noexcept {
    const double tol = std::max(0.0, toleranceM);
    const double tolSq = tol * tol;
    for (size_t i = 0; i < kNumLegs; ++i) {
        const double dx = a[i].x - b[i].x;
        const double dy = a[i].y - b[i].y;
        const double dz = a[i].z - b[i].z;
        if ((dx * dx + dy * dy + dz * dz) > tolSq) {
            return false;
        }
    }
    return true;
}

double LocomotionEngine::computeDefaultMaxApexZ() const noexcept {
    const auto dims = HexapodGeometry::getDefaultLegDimensions();
    const double effTibia = std::hypot(dims.tibiaFootX, dims.tibiaFootZ);
    const double maxReach = (dims.femurLength + effTibia) * 0.98;
    const double radial = std::max(0.0, config_.stanceRadius - dims.coxaLength);
    const double maxReachZ = std::sqrt(std::max(0.0, maxReach * maxReach - radial * radial));
    const double geometricMaxBodyZ = HexapodGeometry::kCoxaMountZ + maxReachZ;
    // Stay safely inside kFemurLimitRad (1.40 rad) across the stroke (at radial=0.055..0.125 m, femur <= ~1.18 rad)
    const double jointSafeMaxBodyZ = HexapodGeometry::kCoxaMountZ - 0.035;
    return std::min(geometricMaxBodyZ, jointSafeMaxBodyZ);
}

void LocomotionEngine::resetFeetToNominal() noexcept {
    isTransitioning_ = false;
    transitionToStanding_ = false;
    transitionProgress_ = 0.0;
    for (size_t i = 0; i < kNumLegs; ++i) {
        const Point3D initialPos = (state_ == LocomotionState::kSitting)
                                       ? getSittingFootInBody(i)
                                       : nominalFeetInBody_[i];
        transitionStartFeet_[i] = initialPos;
        transitionTargetFeet_[i] = initialPos;
        lastGroundFeetNominal_[i] = initialPos;
        legControllers_[i].forceStance(initialPos);
        legs_[i].setTargetInBodyFrame(initialPos);
    }
}

void LocomotionEngine::beginPostureTransition(bool toStanding, bool skipIfClose) noexcept {
    const auto startFeet = captureCurrentFeetInBody();
    std::array<Point3D, kNumLegs> targetFeet{};
    for (size_t i = 0; i < kNumLegs; ++i) {
        targetFeet[i] = toStanding ? nominalFeetInBody_[i] : getSittingFootInBody(i);
    }

    userBodyPose_ = BodyPoseCommand{};
    smoothedUserBodyPose_ = BodyPoseCommand{};
    previousEffPose_ = BodyPoseCommand{};
    resetTerrainFilter();
    stopCenteringSteps_.fill(0);
    idleTimer_ = 0.0;

    state_ = toStanding ? LocomotionState::kStanding : LocomotionState::kSitting;
    transitionStartFeet_ = startFeet;
    transitionTargetFeet_ = targetFeet;

    if (skipIfClose && areFeetClose(startFeet, targetFeet, kPostureMatchToleranceM)) {
        transitionProgress_ = 1.0;
        isTransitioning_ = false;
        transitionToStanding_ = false;
        for (size_t i = 0; i < kNumLegs; ++i) {
            lastGroundFeetNominal_[i] = targetFeet[i];
            legControllers_[i].forceStance(targetFeet[i]);
        }
        applyLegTargets(targetFeet);
        return;
    }

    transitionProgress_ = 0.0;
    isTransitioning_ = true;
    transitionToStanding_ = toStanding;

    // Immediately align leg targets with the captured start posture to prevent any jump before update(dt).
    for (size_t i = 0; i < kNumLegs; ++i) {
        lastGroundFeetNominal_[i] = startFeet[i];
        legControllers_[i].forceStance(startFeet[i]);
    }
    auto initialTargets = startFeet;
    applyLegTargets(initialTargets);
}

void LocomotionEngine::updateTransition(double dt) noexcept {
    const double clampedDt = std::max(0.0, dt);
    transitionProgress_ += clampedDt / std::max(1e-4, config_.standingTransitionTimeSec);
    if (transitionProgress_ >= 1.0) {
        transitionProgress_ = 1.0;
        isTransitioning_ = false;
        transitionToStanding_ = false;
    }

    const double s = 0.5 * (1.0 - std::cos(std::numbers::pi * transitionProgress_));
    std::array<Point3D, kNumLegs> targets{};
    for (size_t i = 0; i < kNumLegs; ++i) {
        const Point3D& start = transitionStartFeet_[i];
        const Point3D& target = transitionTargetFeet_[i];
        const Point3D footPos{
            start.x + s * (target.x - start.x),
            start.y + s * (target.y - start.y),
            start.z + s * (target.z - start.z)
        };
        targets[i] = footPos;
        lastGroundFeetNominal_[i] = footPos;
        legControllers_[i].forceStance(footPos);
    }

    applyLegTargets(targets);
}

bool LocomotionEngine::isVelocityCommandZero() const noexcept {
    return cmdLinearVel_.norm() <= config_.idleVelocityThreshold &&
           std::abs(cmdAngularVel_.z) <= config_.idleVelocityThreshold;
}

void LocomotionEngine::resetTerrainFilter() noexcept {
    latestTerrainEstimate_ = TerrainEstimate{};
    filteredTerrainRoll_ = 0.0;
    filteredTerrainPitch_ = 0.0;
    filteredComShiftX_ = 0.0;
    filteredComShiftY_ = 0.0;
    lastTargetsSaturated_ = false;
}

BodyPoseCommand LocomotionEngine::updateTerrainAndPose(double dt) noexcept {
    // Smooth user body pose command to avoid step jerks on all 18 servos
    const double clampedDt = std::max(0.0, dt);
    if (config_.bodyPoseFilterTauSec > 1e-4) {
        const double poseAlpha = 1.0 - std::exp(-clampedDt / config_.bodyPoseFilterTauSec);
        smoothedUserBodyPose_.x += poseAlpha * (userBodyPose_.x - smoothedUserBodyPose_.x);
        smoothedUserBodyPose_.y += poseAlpha * (userBodyPose_.y - smoothedUserBodyPose_.y);
        smoothedUserBodyPose_.z += poseAlpha * (userBodyPose_.z - smoothedUserBodyPose_.z);
        smoothedUserBodyPose_.roll += poseAlpha * (userBodyPose_.roll - smoothedUserBodyPose_.roll);
        smoothedUserBodyPose_.pitch += poseAlpha * (userBodyPose_.pitch - smoothedUserBodyPose_.pitch);
        smoothedUserBodyPose_.yaw += poseAlpha * (userBodyPose_.yaw - smoothedUserBodyPose_.yaw);
    } else {
        smoothedUserBodyPose_ = userBodyPose_;
    }

    if (!config_.enableTerrainAdaptation) {
        resetTerrainFilter();
        previousEffPose_ = smoothedUserBodyPose_;
        return smoothedUserBodyPose_;
    }

    const double decayTau = config_.terrainAttitudeDecayTauSec;
    const double decayAlpha = (decayTau > 1e-4)
                                  ? (1.0 - std::exp(-clampedDt / decayTau))
                                  : 0.0;

    auto applyAntiWindup = [this](double& filtered, double prev) noexcept {
        if (lastTargetsSaturated_) {
            if (prev * filtered < 0.0) {
                filtered = 0.0;
            } else if (std::abs(filtered) > std::abs(prev)) {
                filtered = prev;
            }
        }
    };

    if (!hasJointFeedback_) {
        latestTerrainEstimate_ = TerrainEstimate{};
        auto decayOnly = [&](double& filtered) noexcept {
            const double prev = filtered;
            filtered *= (1.0 - decayAlpha);
            applyAntiWindup(filtered, prev);
        };
        decayOnly(filteredTerrainRoll_);
        decayOnly(filteredTerrainPitch_);
        decayOnly(filteredComShiftX_);
        decayOnly(filteredComShiftY_);

        BodyPoseCommand effPose = smoothedUserBodyPose_;
        effPose.roll += filteredTerrainRoll_;
        effPose.pitch += filteredTerrainPitch_;
        effPose.x += filteredComShiftX_;
        effPose.y += filteredComShiftY_;
        previousEffPose_ = effPose;
        return effPose;
    }

    // Estimate actual chassis attitude relative to the support plane from measured stance feet
    std::array<Point3D, kNumLegs> measuredStanceFeet{};
    size_t stanceCount = 0;
    for (size_t i = 0; i < kNumLegs; ++i) {
        if (legControllers_[i].isStance()) {
            measuredStanceFeet[stanceCount++] = legs_[i].getCurrentFootInBodyFrame();
        }
    }
    const TerrainEstimate measuredPlane = terrainEstimator_.estimate(
        std::span<const Point3D>(measuredStanceFeet.data(), stanceCount));

    // Closed-loop world slope estimate matching BodyPoseCommand::applyBodyIk (R_x(-roll) * R_y(-pitch))
    double worldImuRoll = imuRoll_;
    double worldImuPitch = imuPitch_;
    if (measuredPlane.valid) {
        const double measuredRoll = -std::atan(measuredPlane.b);
        const double measuredPitch = std::atan(measuredPlane.a * std::cos(measuredRoll));
        worldImuRoll -= measuredRoll;
        worldImuPitch -= measuredPitch;
    }

    latestTerrainEstimate_ = terrainEstimator_.estimate(
        std::span<const Point3D>(lastGroundFeetNominal_.data(), kNumLegs),
        worldImuRoll, worldImuPitch, imuYaw_);

    // Smooth attitude and CoM shift with planarity-confidence weighting, decay, and anti-windup
    constexpr double kAttitudeTauSec = 0.15;
    const double alpha = 1.0 - std::exp(-clampedDt / kAttitudeTauSec);
    const bool valid = measuredPlane.valid && latestTerrainEstimate_.valid;
    const double confidence = valid
                                  ? std::clamp(std::min(measuredPlane.planarityConfidence,
                                                        latestTerrainEstimate_.planarityConfidence),
                                               0.0, 1.0)
                                  : 0.0;

    auto updateAxis = [&](double& filtered, double target) noexcept {
        const double prev = filtered;
        if (valid) {
            filtered += (alpha * confidence) * (target - filtered);
            filtered *= (1.0 - decayAlpha * (1.0 - confidence));
        } else {
            filtered *= (1.0 - decayAlpha);
        }
        applyAntiWindup(filtered, prev);
    };

    updateAxis(filteredTerrainRoll_, latestTerrainEstimate_.attitudeCompensation.roll);
    updateAxis(filteredTerrainPitch_, latestTerrainEstimate_.attitudeCompensation.pitch);
    updateAxis(filteredComShiftX_, latestTerrainEstimate_.comShift.x);
    updateAxis(filteredComShiftY_, latestTerrainEstimate_.comShift.y);

    BodyPoseCommand effPose = smoothedUserBodyPose_;
    effPose.roll += filteredTerrainRoll_;
    effPose.pitch += filteredTerrainPitch_;
    effPose.x += filteredComShiftX_;
    effPose.y += filteredComShiftY_;

    previousEffPose_ = effPose;
    return effPose;
}

void LocomotionEngine::enforceFootSeparation(std::array<Point3D, kNumLegs>& targetsBody) const noexcept {
    const double minSep = config_.minFootSeparation;
    if (minSep <= 1e-4) {
        return;
    }
    const double minSepSq = minSep * minSep;

    // Push adjacent foot pairs symmetrically apart in XY if closer than minFootSeparation
    for (size_t i = 0; i < kNumLegs; ++i) {
        const size_t j = (i + 1) % kNumLegs;
        const double dx = targetsBody[j].x - targetsBody[i].x;
        const double dy = targetsBody[j].y - targetsBody[i].y;
        const double distSq = dx * dx + dy * dy;
        if (distSq < minSepSq) {
            const double dist = std::sqrt(distSq);
            const double push = 0.5 * (minSep - dist);
            const double nx = (dist > 1e-6) ? (dx / dist) : 1.0;
            const double ny = (dist > 1e-6) ? (dy / dist) : 0.0;
            targetsBody[i].x -= nx * push;
            targetsBody[i].y -= ny * push;
            targetsBody[j].x += nx * push;
            targetsBody[j].y += ny * push;
        }
    }
}

void LocomotionEngine::applyLegTargets(std::array<Point3D, kNumLegs>& targetsBody) noexcept {
    enforceFootSeparation(targetsBody);

    auto isJointAtLimit = [](const Joint& joint) noexcept {
        constexpr double kLimitEpsRad = 1e-4;
        const auto& limits = joint.getLimits();
        const double angle = joint.getTargetAngle();
        return angle <= (limits.minAngleRad + kLimitEpsRad) ||
               angle >= (limits.maxAngleRad - kLimitEpsRad);
    };

    bool anySaturated = false;
    for (size_t i = 0; i < kNumLegs; ++i) {
        Leg& leg = legs_[i];
        if (leg.setTargetInBodyFrame(targetsBody[i])) {
            if (isJointAtLimit(leg.getCoxaJoint()) ||
                isJointAtLimit(leg.getFemurJoint()) ||
                isJointAtLimit(leg.getTibiaJoint())) {
                anySaturated = true;
            }
            continue;
        }

        anySaturated = true;

        // Clamp into reachable workspace so a leg never freezes mid-step on extreme poses
        Point3D legPt = leg.getMounting().getTransform().inverseTransformPoint(targetsBody[i]);
        const auto& dims = leg.getKinematics().getDimensions();
        const double rXY = std::hypot(legPt.x, legPt.y);
        const double radial = rXY - dims.coxaLength;
        const double dist = std::hypot(radial, legPt.z);
        const double effTibia = std::hypot(dims.tibiaFootX, dims.tibiaFootZ);
        const double minReach = std::abs(dims.femurLength - effTibia) * 1.02;
        const double maxReach = (dims.femurLength + effTibia) * 0.98;
        if (dist > maxReach && dist > 1e-6) {
            const double scale = maxReach / dist;
            const double newRXY = dims.coxaLength + radial * scale;
            if (rXY > 1e-6) {
                legPt.x *= newRXY / rXY;
                legPt.y *= newRXY / rXY;
            } else {
                legPt.x = newRXY;
                legPt.y = 0.0;
            }
            legPt.z *= scale;
            leg.setTargetInLegFrame(legPt);
        } else if (dist < minReach) {
            double newRadial = minReach;
            double newZ = 0.0;
            if (dist > 1e-6) {
                const double scale = minReach / dist;
                newRadial = radial * scale;
                newZ = legPt.z * scale;
            }
            double newRXY = dims.coxaLength + newRadial;
            if (newRXY < 0.0) {
                newRXY = 0.0;
                const double zMag = std::sqrt(std::max(0.0, minReach * minReach - dims.coxaLength * dims.coxaLength));
                newZ = (legPt.z <= 0.0) ? -zMag : zMag;
            }
            if (rXY > 1e-6) {
                legPt.x *= newRXY / rXY;
                legPt.y *= newRXY / rXY;
            } else {
                legPt.x = newRXY;
                legPt.y = 0.0;
            }
            legPt.z = newZ;
            leg.setTargetInLegFrame(legPt);
        }
    }
    lastTargetsSaturated_ = anySaturated;
}

Point3D LocomotionEngine::getNominalFootInBody(size_t legIndex) const noexcept {
    if (legIndex >= kNumLegs) {
        return Point3D{};
    }
    return nominalFeetInBody_[legIndex];
}

const LegLocomotionController& LocomotionEngine::getLegController(size_t legIndex) const noexcept {
    return legControllers_.at(legIndex);
}

LegLocomotionController& LocomotionEngine::getLegController(size_t legIndex) noexcept {
    return legControllers_.at(legIndex);
}

void LocomotionEngine::setConfig(const LocomotionEngineConfig& config) noexcept {
    config_ = config;
    if (!std::isfinite(config_.legConfig.swingConfig.maxApexZ)) {
        config_.legConfig.swingConfig.maxApexZ = computeDefaultMaxApexZ();
    }
    gaitScheduler_.setConfig(config_.gaitConfig);
    terrainEstimator_.setConfig(config_.terrainConfig);
    for (auto& lc : legControllers_) {
        lc.setConfig(config_.legConfig);
    }
    computeNominalFeet();
    if (state_ != LocomotionState::kLocomotion) {
        resetFeetToNominal();
        resetTerrainFilter();
    }
}

void LocomotionEngine::initializePostureFromFeedback(bool autoStand) noexcept {
    beginPostureTransition(autoStand, true);
}

void LocomotionEngine::requestStanding() noexcept {
    // Ignore request if a transition is active, already standing, or locomoting
    if (isTransitioning_ || state_ == LocomotionState::kStanding ||
        state_ == LocomotionState::kLocomotion) {
        return;
    }
    beginPostureTransition(true, true);
}

void LocomotionEngine::requestSitting() noexcept {
    // Ignore request if a transition is active, already sitting, or locomoting
    if (isTransitioning_ || state_ == LocomotionState::kSitting ||
        state_ == LocomotionState::kLocomotion) {
        return;
    }
    beginPostureTransition(false, true);
}

void LocomotionEngine::setVelocityCommand(const Point3D& linearVel, const Point3D& angularVel) noexcept {
    cmdLinearVel_ = linearVel;
    cmdAngularVel_ = angularVel;
}

void LocomotionEngine::setBodyPoseCommand(const BodyPoseCommand& pose) noexcept {
    if (state_ == LocomotionState::kSitting || isTransitioning_) {
        return;
    }
    userBodyPose_ = pose;
}

void LocomotionEngine::setImuOrientation(double rollRad, double pitchRad, double yawRad) noexcept {
    imuRoll_ = rollRad;
    imuPitch_ = pitchRad;
    imuYaw_ = yawRad;
}

void LocomotionEngine::setJointFeedbackValid(bool valid) noexcept {
    hasJointFeedback_ = valid;
}

void LocomotionEngine::update(double dt) noexcept {
    switch (state_) {
        case LocomotionState::kSitting:
            updateSitting(dt);
            break;
        case LocomotionState::kStanding:
            updateStanding(dt);
            break;
        case LocomotionState::kLocomotion:
            updateLocomotion(dt);
            break;
    }
}

void LocomotionEngine::updateSitting(double dt) noexcept {
    if (isTransitioning_ && !transitionToStanding_) {
        updateTransition(dt);
        return;
    }

    std::array<Point3D, kNumLegs> targets{};
    for (size_t i = 0; i < kNumLegs; ++i) {
        targets[i] = getSittingFootInBody(i);
        legControllers_[i].forceStance(targets[i]);
    }
    applyLegTargets(targets);
}

void LocomotionEngine::updateStanding(double dt) noexcept {
    if (isTransitioning_ && transitionToStanding_) {
        updateTransition(dt);
        return;
    }

    if (!isVelocityCommandZero()) {
        state_ = LocomotionState::kLocomotion;
        idleTimer_ = 0.0;
        stopCenteringSteps_.fill(0);
        gaitScheduler_.reset();
        Point3D clampedLin = cmdLinearVel_;
        Point3D clampedAng = cmdAngularVel_;
        gaitScheduler_.clampVelocityForStepRadius(clampedLin, clampedAng, nominalFeetInBody_);
        for (size_t i = 0; i < kNumLegs; ++i) {
            if (gaitScheduler_.isSwing(i)) {
                const Point3D footBody = hasJointFeedback_
                                             ? legs_[i].getCurrentFootInBodyFrame()
                                             : legs_[i].getTargetFootInBodyFrame();
                const Point3D measuredNominal = previousEffPose_.applyBodyFk(footBody);
                const Point3D target = gaitScheduler_.calculateTouchdownTarget(nominalFeetInBody_[i], clampedLin, clampedAng);
                const Point3D liftStanceVel = gaitScheduler_.calculateStanceVelocity(clampedLin, clampedAng, measuredNominal);
                const Point3D touchStanceVel = gaitScheduler_.calculateStanceVelocity(clampedLin, clampedAng, target);
                legControllers_[i].initiateSwing(measuredNominal, target, gaitScheduler_.getSwingDuration(),
                                                 liftStanceVel, touchStanceVel);
            }
        }
        updateLocomotion(dt);
        return;
    }

    // Update ground memory from stance legs
    for (size_t i = 0; i < kNumLegs; ++i) {
        if (legControllers_[i].isStance()) {
            lastGroundFeetNominal_[i] = legControllers_[i].getStancePositionBodyFrame();
        }
    }

    const BodyPoseCommand effPose = updateTerrainAndPose(dt);
    std::array<Point3D, kNumLegs> targetsBody{};
    for (size_t i = 0; i < kNumLegs; ++i) {
        targetsBody[i] = effPose.applyBodyIk(legControllers_[i].getStancePositionBodyFrame());
    }
    applyLegTargets(targetsBody);
}

void LocomotionEngine::updateLocomotion(double dt) noexcept {
    const bool isCmdZero = isVelocityCommandZero();
    if (!isCmdZero) {
        stopCenteringSteps_.fill(0);
    }

    // Clean stop without leg pumping:
    // Allow at most 1 centering step per leg if horizontal offset > 2 mm
    constexpr double kMaxCenteringDist = 0.002;
    constexpr double kMaxCenteringDistSq = kMaxCenteringDist * kMaxCenteringDist;
    std::array<bool, kNumLegs> legNeedsCentering{};
    bool allLegsInStance = true;
    bool anyLegNeedsCentering = false;

    if (isCmdZero) {
        for (size_t i = 0; i < kNumLegs; ++i) {
            if (legControllers_[i].isStance()) {
                const Point3D curStance = legControllers_[i].getStancePositionBodyFrame();
                const double dx = curStance.x - nominalFeetInBody_[i].x;
                const double dy = curStance.y - nominalFeetInBody_[i].y;
                if ((dx * dx + dy * dy) > kMaxCenteringDistSq && stopCenteringSteps_[i] < 1) {
                    legNeedsCentering[i] = true;
                    anyLegNeedsCentering = true;
                }
            } else {
                allLegsInStance = false;
            }
        }
    }

    if (isCmdZero && allLegsInStance && !anyLegNeedsCentering) {
        idleTimer_ += dt;
        if (idleTimer_ >= config_.idleSettlingTimeSec) {
            idleTimer_ = 0.0;
            state_ = LocomotionState::kStanding;
            updateStanding(dt);
            return;
        }
    } else {
        idleTimer_ = 0.0;
    }

    // Effective velocities: zero if stopping to center legs, or paused if a leg is laterally blocked
    bool anySideBlocked = false;
    for (size_t i = 0; i < kNumLegs; ++i) {
        if (legControllers_[i].isSideBlocked()) {
            anySideBlocked = true;
            break;
        }
    }
    const bool pauseMotion = isCmdZero || anySideBlocked;
    Point3D activeLinVel = pauseMotion ? Point3D{} : cmdLinearVel_;
    Point3D activeAngVel = pauseMotion ? Point3D{} : cmdAngularVel_;
    if (!pauseMotion) {
        std::array<Point3D, kNumLegs> currentFeet{};
        for (size_t i = 0; i < kNumLegs; ++i) {
            currentFeet[i] = legControllers_[i].getStancePositionBodyFrame();
        }
        gaitScheduler_.clampVelocityForStepRadius(activeLinVel, activeAngVel, currentFeet);
    }

    // 1. Advance continuous gait scheduler
    gaitScheduler_.update(dt);

    // 2. Update each leg controller in nominal frame
    auto computeTerrainAwareTarget = [this, &activeLinVel, &activeAngVel](size_t legIdx) -> Point3D {
        Point3D target = gaitScheduler_.calculateTouchdownTarget(
            nominalFeetInBody_[legIdx], activeLinVel, activeAngVel);
        if (latestTerrainEstimate_.valid) {
            const double planeZ = latestTerrainEstimate_.a * target.x +
                                  latestTerrainEstimate_.b * target.y +
                                  latestTerrainEstimate_.c;
            const double nomZ = nominalFeetInBody_[legIdx].z;
            const double blendedZ = nomZ + latestTerrainEstimate_.planarityConfidence * (planeZ - nomZ);
            target.z = std::clamp(blendedZ, nomZ - 0.05, nomZ + 0.05);
        }
        return target;
    };

    const bool probingEnabled =
        (config_.legConfig.swingConfig.maxProbingDistance > 1e-6 &&
         config_.legConfig.swingConfig.probeVelocity > 1e-6);

    for (size_t i = 0; i < kNumLegs; ++i) {
        const Point3D footBody = hasJointFeedback_
                                     ? legs_[i].getCurrentFootInBodyFrame()
                                     : legs_[i].getTargetFootInBodyFrame();
        const Point3D measuredNominal = previousEffPose_.applyBodyFk(footBody);
        const Point3D plannedTouchdown = computeTerrainAwareTarget(i);

        if (!probingEnabled && gaitScheduler_.hasTouchdownOccurred(i) &&
            !legControllers_[i].isStance() && !legControllers_[i].isReflex()) {
            const Point3D landingPos = legControllers_[i].getTrajectoryGenerator().getTargetPosition();
            legControllers_[i].forceStance(landingPos);
            legs_[i].setTargetInBodyFrame(previousEffPose_.applyBodyIk(landingPos));
        }

        const bool allowLegLiftoff = !isCmdZero || legNeedsCentering[i];
        if (allowLegLiftoff && gaitScheduler_.hasLiftoffOccurred(i)) {
            const Point3D startNominal = legControllers_[i].isStance()
                ? legControllers_[i].getStancePositionBodyFrame()
                : (hasJointFeedback_ ? measuredNominal : legControllers_[i].getTargetFootBodyFrame());
            const Point3D liftStanceVel = gaitScheduler_.calculateStanceVelocity(activeLinVel, activeAngVel, startNominal);
            const Point3D touchStanceVel = gaitScheduler_.calculateStanceVelocity(activeLinVel, activeAngVel, plannedTouchdown);
            legControllers_[i].initiateSwing(startNominal, plannedTouchdown, gaitScheduler_.getSwingDuration(),
                                             liftStanceVel, touchStanceVel);
            if (isCmdZero && legNeedsCentering[i]) {
                stopCenteringSteps_[i] = 1;
            }
        }

        const Point3D vStance = gaitScheduler_.calculateStanceVelocity(
            activeLinVel, activeAngVel, legControllers_[i].getStancePositionBodyFrame());
        legControllers_[i].update(dt, legs_[i], measuredNominal, vStance,
                                  plannedTouchdown, gaitScheduler_.getSwingDuration());

        if (legControllers_[i].isStance()) {
            lastGroundFeetNominal_[i] = legControllers_[i].getStancePositionBodyFrame();
        }
    }

    // 3. Regulate mean chassis height smoothly using full 6-foot support memory
    double sumGroundZ = 0.0;
    double sumNominalZ = 0.0;
    for (size_t i = 0; i < kNumLegs; ++i) {
        sumGroundZ += lastGroundFeetNominal_[i].z;
        sumNominalZ += nominalFeetInBody_[i].z;
    }
    const double rawZError = (sumNominalZ - sumGroundZ) / static_cast<double>(kNumLegs);
    constexpr double kHeightDeadband = 0.001;
    const double zError = (std::abs(rawZError) > kHeightDeadband)
                              ? std::clamp(rawZError, -0.025, 0.025)
                              : 0.0;
    constexpr double kHeightRecoveryRate = 2.0;
    const double zStep = zError * std::min(1.0, kHeightRecoveryRate * std::max(0.0, dt));
    if (std::abs(zStep) > 1e-7) {
        for (size_t i = 0; i < kNumLegs; ++i) {
            if (!legControllers_[i].isStance()) {
                continue;
            }
            // Avoid pushing downward into an already heavily loaded foot on a rigid step
            if (zStep < 0.0 && config_.legConfig.contactConfig.enabled) {
                const double maxEff = std::max(
                    std::abs(legs_[i].getFemurJoint().getPresentEffort()),
                    std::abs(legs_[i].getTibiaJoint().getPresentEffort()));
                if (maxEff >= config_.legConfig.contactConfig.criticalEffortThreshold) {
                    continue;
                }
            }
            legControllers_[i].adjustStanceHeight(zStep);
            lastGroundFeetNominal_[i] = legControllers_[i].getStancePositionBodyFrame();
        }
    }

    // 4. Terrain estimation, attitude filtering, and posture superposition
    const BodyPoseCommand effPose = updateTerrainAndPose(dt);

    // 5. Apply combined body posture transform with self-collision & workspace clamping
    std::array<Point3D, kNumLegs> targetsBody{};
    for (size_t i = 0; i < kNumLegs; ++i) {
        targetsBody[i] = effPose.applyBodyIk(legControllers_[i].getTargetFootBodyFrame());
    }
    applyLegTargets(targetsBody);
}

}  // namespace hexapod::core
