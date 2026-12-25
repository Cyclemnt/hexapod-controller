#include "hexapod_core/locomotion/locomotion_engine.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "hexapod_core/actuator/joint.hpp"
#include "hexapod_core/kinematics/analytical_leg_kinematics.hpp"
#include "hexapod_core/robot/hexapod_geometry.hpp"
#include "hexapod_core/robot/leg.hpp"

namespace hexapod::core {

LocomotionEngine::LocomotionEngine(std::array<std::shared_ptr<ILeg>, 6> legs,
                                   const LocomotionEngineConfig& config) noexcept
    : config_(config),
      legs_(std::move(legs)),
      gaitScheduler_(config.gaitConfig),
      terrainEstimator_(config.terrainConfig) {
    legControllers_.reserve(6);
    for (size_t i = 0; i < 6; ++i) {
        legControllers_.emplace_back(static_cast<uint8_t>(i), legs_[i], config.legConfig);
    }
    state_ = LocomotionState::kSitting;
    isTransitioning_ = false;
    transitionToStanding_ = false;
    transitionProgress_ = 0.0;
    initNominalFeet();
}

std::unique_ptr<LocomotionEngine> LocomotionEngine::createDefault(const LocomotionEngineConfig& config) {
    const auto dims = HexapodGeometry::getDefaultLegDimensions();
    const JointLimits limits{};
    const JointCalibration calib{};

    std::array<std::shared_ptr<ILeg>, 6> legs{};
    for (size_t i = 0; i < 6; ++i) {
        const auto mounting = HexapodGeometry::getLegMountingByIndex(static_cast<uint8_t>(i));
        auto kinematics = std::make_unique<AnalyticalLegKinematics>(dims);

        auto coxaJoint = std::make_shared<Joint>(static_cast<uint8_t>(i * 3 + 1), limits, calib);
        auto femurJoint = std::make_shared<Joint>(static_cast<uint8_t>(i * 3 + 2), limits, calib);
        auto tibiaJoint = std::make_shared<Joint>(static_cast<uint8_t>(i * 3 + 3), limits, calib);

        legs[i] = std::make_shared<Leg>(static_cast<uint8_t>(i), mounting, std::move(kinematics),
                                        coxaJoint, femurJoint, tibiaJoint);
    }

    return std::make_unique<LocomotionEngine>(std::move(legs), config);
}

void LocomotionEngine::initNominalFeet() noexcept {
    for (size_t i = 0; i < 6; ++i) {
        if (!legs_[i]) {
            continue;
        }
        const double mountZ = legs_[i]->getMounting().originBodyFrame.z;
        const Point3D nominalLegFrame{config_.stanceRadius, 0.0, config_.targetStandingHeight - mountZ};
        nominalFeetInBody_[i] = legs_[i]->getMounting().getTransform().transformPoint(nominalLegFrame);

        Point3D initialPos = nominalFeetInBody_[i];
        if (state_ == LocomotionState::kSitting) {
            initialPos.z += (config_.sittingHeight - config_.targetStandingHeight);
        }

        lastGroundFeetNominal_[i] = initialPos;
        legControllers_[i].forceStance(initialPos);
    }
}

Point3D LocomotionEngine::getNominalFootInBody(size_t legIndex) const noexcept {
    if (legIndex >= 6) {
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
    gaitScheduler_.setConfig(config.gaitConfig);
    terrainEstimator_.setConfig(config.terrainConfig);
    for (auto& lc : legControllers_) {
        lc.setConfig(config.legConfig);
    }
    initNominalFeet();
}

void LocomotionEngine::requestStanding() noexcept {
    if (state_ == LocomotionState::kStanding) {
        return;
    }
    state_ = LocomotionState::kStanding;
    transitionProgress_ = 0.0;
    isTransitioning_ = true;
    transitionToStanding_ = true;
}

void LocomotionEngine::requestSitting() noexcept {
    // Ignore request if currently locomoting; the robot must first return to standing
    if (state_ == LocomotionState::kSitting || state_ == LocomotionState::kLocomotion) {
        return;
    }
    state_ = LocomotionState::kSitting;
    transitionProgress_ = 0.0;
    isTransitioning_ = true;
    transitionToStanding_ = false;
    previousEffPose_ = BodyPoseCommand{};
}

void LocomotionEngine::setVelocityCommand(const Point3D& linearVel, const Point3D& angularVel) noexcept {
    cmdLinearVel_ = linearVel;
    cmdAngularVel_ = angularVel;
}

void LocomotionEngine::setBodyPoseCommand(const BodyPoseCommand& pose) noexcept {
    userBodyPose_ = pose;
}

void LocomotionEngine::setImuOrientation(double rollRad, double pitchRad, double yawRad) noexcept {
    imuRoll_ = rollRad;
    imuPitch_ = pitchRad;
    imuYaw_ = yawRad;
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
        // Smoothly lower down from standing to sitting
        transitionProgress_ += dt / std::max(1e-4, config_.standingTransitionTimeSec);
        if (transitionProgress_ >= 1.0) {
            transitionProgress_ = 1.0;
            isTransitioning_ = false;
        }

        const double s = 0.5 * (1.0 - std::cos(std::numbers::pi * transitionProgress_));

        for (size_t i = 0; i < 6; ++i) {
            Point3D footPos = nominalFeetInBody_[i];
            const double nominalZ = nominalFeetInBody_[i].z;
            const double sitZ = nominalZ + (config_.sittingHeight - config_.targetStandingHeight);
            footPos.z = nominalZ + s * (sitZ - nominalZ);
            legControllers_[i].forceStance(footPos);
        }
        return;
    }

    // Hold sitting posture
    for (size_t i = 0; i < 6; ++i) {
        Point3D footPos = nominalFeetInBody_[i];
        const double nominalZ = nominalFeetInBody_[i].z;
        footPos.z = nominalZ + (config_.sittingHeight - config_.targetStandingHeight);
        legControllers_[i].forceStance(footPos);
    }
}

void LocomotionEngine::updateStanding(double dt) noexcept {
    if (isTransitioning_ && transitionToStanding_) {
        transitionProgress_ += dt / std::max(1e-4, config_.standingTransitionTimeSec);
        if (transitionProgress_ >= 1.0) {
            transitionProgress_ = 1.0;
            isTransitioning_ = false;
        }

        const double s = 0.5 * (1.0 - std::cos(std::numbers::pi * transitionProgress_));

        for (size_t i = 0; i < 6; ++i) {
            Point3D footPos = nominalFeetInBody_[i];
            const double nominalZ = nominalFeetInBody_[i].z;
            const double sitZ = nominalZ + (config_.sittingHeight - config_.targetStandingHeight);
            footPos.z = sitZ + s * (nominalZ - sitZ);
            lastGroundFeetNominal_[i] = footPos;
            legControllers_[i].forceStance(footPos);
        }
        return;
    }

    // Check if motion command is active
    const double linSpeed = cmdLinearVel_.norm();
    const double angSpeed = std::abs(cmdAngularVel_.z);
    if (linSpeed > config_.idleVelocityThreshold || angSpeed > config_.idleVelocityThreshold) {
        state_ = LocomotionState::kLocomotion;
        idleTimer_ = 0.0;
        stopCenteringSteps_.fill(0);
        gaitScheduler_.reset();
        for (size_t i = 0; i < 6; ++i) {
            if (gaitScheduler_.isSwing(i)) {
                const Point3D measuredNominal = legs_[i]
                    ? previousEffPose_.applyBodyFk(legs_[i]->getCurrentFootInBodyFrame())
                    : legControllers_[i].getStancePositionBodyFrame();
                const Point3D target = gaitScheduler_.calculateTouchdownTarget(nominalFeetInBody_[i], cmdLinearVel_, cmdAngularVel_);
                const Point3D liftStanceVel = gaitScheduler_.calculateStanceVelocity(cmdLinearVel_, cmdAngularVel_, measuredNominal);
                const Point3D touchStanceVel = gaitScheduler_.calculateStanceVelocity(cmdLinearVel_, cmdAngularVel_, target);
                legControllers_[i].initiateSwing(measuredNominal, target, gaitScheduler_.getSwingDuration(),
                                                 liftStanceVel, touchStanceVel);
            }
        }
        return;
    }

    // Update ground memory from stance legs
    for (size_t i = 0; i < 6; ++i) {
        if (legControllers_[i].isStance()) {
            lastGroundFeetNominal_[i] = legControllers_[i].getStancePositionBodyFrame();
        }
    }

    const double worldImuRoll = imuRoll_ - (filteredTerrainRoll_ + userBodyPose_.roll);
    const double worldImuPitch = imuPitch_ - (filteredTerrainPitch_ + userBodyPose_.pitch);

    latestTerrainEstimate_ = terrainEstimator_.estimate(
        std::span<const Point3D>(lastGroundFeetNominal_.data(), 6), worldImuRoll, worldImuPitch, imuYaw_);

    // Smooth attitude compensation with 150 ms first-order low-pass filter
    constexpr double kAttitudeTauSec = 0.15;
    const double alpha = 1.0 - std::exp(-std::max(0.0, dt) / kAttitudeTauSec);
    if (latestTerrainEstimate_.valid) {
        filteredTerrainRoll_ += alpha * (latestTerrainEstimate_.attitudeCompensation.roll - filteredTerrainRoll_);
        filteredTerrainPitch_ += alpha * (latestTerrainEstimate_.attitudeCompensation.pitch - filteredTerrainPitch_);
    }

    BodyPoseCommand effPose = userBodyPose_;
    if (latestTerrainEstimate_.valid) {
        effPose.roll += filteredTerrainRoll_;
        effPose.pitch += filteredTerrainPitch_;
        effPose.x += latestTerrainEstimate_.comShift.x;
        effPose.y += latestTerrainEstimate_.comShift.y;
    }

    previousEffPose_ = effPose;

    for (size_t i = 0; i < 6; ++i) {
        if (legs_[i]) {
            const Point3D targetBody = effPose.applyBodyIk(legControllers_[i].getStancePositionBodyFrame());
            legs_[i]->setTargetInBodyFrame(targetBody);
        }
    }
}

void LocomotionEngine::updateLocomotion(double dt) noexcept {
    // Check if velocity command is zero for automatic stop return
    const double linSpeed = cmdLinearVel_.norm();
    const double angSpeed = std::abs(cmdAngularVel_.z);
    const bool isCmdZero = (linSpeed <= config_.idleVelocityThreshold && angSpeed <= config_.idleVelocityThreshold);

    if (!isCmdZero) {
        stopCenteringSteps_.fill(0);
    }

    // Clean stop without leg pumping:
    // Allow at most 1 centering step per leg if horizontal offset > 2 mm
    constexpr double kMaxCenteringDist = 0.002;  // 2 mm
    constexpr double kMaxCenteringDistSq = kMaxCenteringDist * kMaxCenteringDist;
    std::array<bool, 6> legNeedsCentering{false, false, false, false, false, false};
    bool allLegsInStance = true;
    bool anyLegNeedsCentering = false;

    if (isCmdZero) {
        for (size_t i = 0; i < 6; ++i) {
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
            state_ = LocomotionState::kStanding;
            return;
        }
    } else {
        idleTimer_ = 0.0;
    }

    // Effective velocities: zero if stopping to center legs, or paused if a leg is laterally blocked
    bool anySideBlocked = false;
    for (size_t i = 0; i < 6; ++i) {
        if (legControllers_[i].isSideBlocked()) {
            anySideBlocked = true;
            break;
        }
    }
    const bool pauseMotion = isCmdZero || anySideBlocked;
    const Point3D activeLinVel = pauseMotion ? Point3D{0.0, 0.0, 0.0} : cmdLinearVel_;
    const Point3D activeAngVel = pauseMotion ? Point3D{0.0, 0.0, 0.0} : cmdAngularVel_;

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

    for (size_t i = 0; i < 6; ++i) {
        const Point3D measuredNominal = legs_[i]
            ? previousEffPose_.applyBodyFk(legs_[i]->getCurrentFootInBodyFrame())
            : legControllers_[i].getStancePositionBodyFrame();

        const Point3D plannedTouchdown = computeTerrainAwareTarget(i);

        if (!probingEnabled && gaitScheduler_.hasTouchdownOccurred(i) && !legControllers_[i].isStance()) {
            const Point3D landingPos = legControllers_[i].getTrajectoryGenerator().getTargetPosition();
            legControllers_[i].forceStance(landingPos);
        }

        const bool allowLegLiftoff = !isCmdZero || legNeedsCentering[i];
        if (allowLegLiftoff && gaitScheduler_.hasLiftoffOccurred(i)) {
            const Point3D startNominal = legControllers_[i].getStancePositionBodyFrame();
            const Point3D liftStanceVel = gaitScheduler_.calculateStanceVelocity(activeLinVel, activeAngVel, startNominal);
            const Point3D touchStanceVel = gaitScheduler_.calculateStanceVelocity(activeLinVel, activeAngVel, plannedTouchdown);
            legControllers_[i].initiateSwing(startNominal, plannedTouchdown, gaitScheduler_.getSwingDuration(),
                                             liftStanceVel, touchStanceVel);
            if (isCmdZero && legNeedsCentering[i]) {
                stopCenteringSteps_[i] = 1;
            }
        }

        const Point3D vStance = gaitScheduler_.calculateStanceVelocity(activeLinVel, activeAngVel,
                                                                      legControllers_[i].getStancePositionBodyFrame());
        legControllers_[i].update(dt, measuredNominal, vStance, plannedTouchdown, gaitScheduler_.getSwingDuration());

        if (legControllers_[i].isStance()) {
            lastGroundFeetNominal_[i] = legControllers_[i].getStancePositionBodyFrame();
        }
    }

    // 3. Regulate mean chassis height smoothly using full 6-foot support memory
    // Using all 6 feet prevents tripod-to-tripod yo-yo lifting and violent drops on elevated plates
    double sumGroundZ = 0.0;
    double sumNominalZ = 0.0;
    for (size_t i = 0; i < 6; ++i) {
        sumGroundZ += lastGroundFeetNominal_[i].z;
        sumNominalZ += nominalFeetInBody_[i].z;
    }
    const double meanGroundZ = sumGroundZ / 6.0;
    const double meanNominalZ = sumNominalZ / 6.0;
    const double rawZError = meanNominalZ - meanGroundZ;
    constexpr double kHeightDeadband = 0.001;  // 1 mm deadband
    const double zError = (std::abs(rawZError) > kHeightDeadband)
                              ? std::clamp(rawZError, -0.025, 0.025)
                              : 0.0;
    constexpr double kHeightRecoveryRate = 2.0;  // Smooth 1/s recovery
    const double zStep = zError * std::min(1.0, kHeightRecoveryRate * std::max(0.0, dt));
    if (std::abs(zStep) > 1e-7) {
        for (size_t i = 0; i < 6; ++i) {
            if (legControllers_[i].isStance()) {
                // Avoid pushing downward into an already heavily loaded foot on a rigid step
                if (zStep < 0.0 && legs_[i]) {
                    const auto femur = legs_[i]->getFemurJoint();
                    const auto tibia = legs_[i]->getTibiaJoint();
                    const double maxEff = std::max(
                        femur ? std::abs(femur->getPresentEffort()) : 0.0,
                        tibia ? std::abs(tibia->getPresentEffort()) : 0.0);
                    if (maxEff >= config_.legConfig.contactConfig.criticalEffortThreshold) {
                        continue;
                    }
                }
                legControllers_[i].adjustStanceHeight(zStep);
                lastGroundFeetNominal_[i] = legControllers_[i].getStancePositionBodyFrame();
            }
        }
    }

    // 4. Terrain estimation from full 6-foot support memory in nominal frame
    const double worldImuRoll = imuRoll_ - (filteredTerrainRoll_ + userBodyPose_.roll);
    const double worldImuPitch = imuPitch_ - (filteredTerrainPitch_ + userBodyPose_.pitch);

    latestTerrainEstimate_ = terrainEstimator_.estimate(
        std::span<const Point3D>(lastGroundFeetNominal_.data(), 6), worldImuRoll, worldImuPitch, imuYaw_);

    // Smooth attitude compensation with 150 ms first-order low-pass filter
    constexpr double kAttitudeTauSec = 0.15;
    const double alpha = 1.0 - std::exp(-std::max(0.0, dt) / kAttitudeTauSec);
    if (latestTerrainEstimate_.valid) {
        filteredTerrainRoll_ += alpha * (latestTerrainEstimate_.attitudeCompensation.roll - filteredTerrainRoll_);
        filteredTerrainPitch_ += alpha * (latestTerrainEstimate_.attitudeCompensation.pitch - filteredTerrainPitch_);
    }

    // 5. Posture superposition: user command + filtered terrain tilt compensation + CoM slope shift
    BodyPoseCommand effPose = userBodyPose_;
    if (latestTerrainEstimate_.valid) {
        effPose.roll += filteredTerrainRoll_;
        effPose.pitch += filteredTerrainPitch_;
        effPose.x += latestTerrainEstimate_.comShift.x;
        effPose.y += latestTerrainEstimate_.comShift.y;
    }

    previousEffPose_ = effPose;

    // 6. Apply combined body posture transform to commanded leg targets
    // Clamp into reachable workspace if IK rejects extreme poses so a leg never freezes mid-step
    for (size_t i = 0; i < 6; ++i) {
        if (legs_[i]) {
            const Point3D targetBody = effPose.applyBodyIk(legControllers_[i].getTargetFootBodyFrame());
            if (!legs_[i]->setTargetInBodyFrame(targetBody)) {
                const auto& mount = legs_[i]->getMounting().getTransform();
                Point3D legPt = mount.inverseTransformPoint(targetBody);
                const auto dims = HexapodGeometry::getDefaultLegDimensions();
                const double rXY = std::hypot(legPt.x, legPt.y);
                const double radial = rXY - dims.coxaLength;
                const double dist = std::hypot(radial, legPt.z);
                const double effTibia = std::hypot(dims.tibiaFootX, dims.tibiaFootZ);
                const double maxReach = (dims.femurLength + effTibia) * 0.98;
                if (dist > maxReach && dist > 1e-6) {
                    const double scale = maxReach / dist;
                    const double newRadial = radial * scale;
                    const double newRXY = dims.coxaLength + newRadial;
                    if (rXY > 1e-6) {
                        legPt.x *= newRXY / rXY;
                        legPt.y *= newRXY / rXY;
                    }
                    legPt.z *= scale;
                    legs_[i]->setTargetInLegFrame(legPt);
                }
            }
        }
    }
}

}  // namespace hexapod::core
