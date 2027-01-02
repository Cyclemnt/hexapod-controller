#include "hexapod_core/locomotion_engine.hpp"

#include <algorithm>
#include <numbers>

namespace hexapod::core {
namespace {
constexpr double kPostureToleranceM = 0.005;
constexpr double kIdleVelocity = 0.005;
constexpr double kIdleSettlingSec = 0.25;
constexpr double kCenteringDistM = 0.002;

double lowPassGain(double dt, double tau) { return 1.0 - std::exp(-dt / tau); }
}  // namespace

LocomotionEngine::LocomotionEngine(const Config& config) : config_(config), gait_(config) {
    for (int i = 0; i < 6; ++i) {
        legs_[i] = Leg(i);
        controllers_[i] = LegController(config_);
        nominalFeet_[i] = legs_[i].legToBody(
            {config_.stanceRadius, 0.0, config_.standingHeight - legs_[i].mountZ()});
        const Point3D foot = sittingFoot(i);
        startFeet_[i] = endFeet_[i] = groundFeet_[i] = foot;
        controllers_[i].forceStance(foot);
        legs_[i].setFoot(foot);
    }
}

Point3D LocomotionEngine::sittingFoot(int leg) const {
    Point3D foot = nominalFeet_[leg];
    foot.z += config_.sittingHeight - config_.standingHeight;
    return foot;
}

/// Measured foot (or target without feedback), with the applied body pose removed.
Point3D LocomotionEngine::measuredFoot(int leg) const {
    return appliedPose_.applyBodyFk(hasFeedback_ ? legs_[leg].currentFoot() : legs_[leg].targetFoot());
}

bool LocomotionEngine::commandIsZero() const {
    return cmdLinear_.norm() <= kIdleVelocity && std::abs(cmdAngular_.z) <= kIdleVelocity;
}

void LocomotionEngine::forceAllStance(const Feet& feet) {
    for (int i = 0; i < 6; ++i) controllers_[i].forceStance(feet[i]);
}

void LocomotionEngine::applyTargets(Feet targets) {
    // Keep neighbouring feet apart.
    const double minSep = config_.minFootSeparation;
    for (int i = 0; minSep > 1e-4 && i < 6; ++i) {
        const int j = (i + 1) % 6;
        const double dx = targets[j].x - targets[i].x;
        const double dy = targets[j].y - targets[i].y;
        const double dist = std::sqrt(dx * dx + dy * dy);
        if (dist >= minSep) continue;
        const double push = 0.5 * (minSep - dist);
        const Point3D n = dist > 1e-6 ? Point3D{dx / dist, dy / dist, 0.0} : Point3D{1.0, 0.0, 0.0};
        targets[i] += n * -push;
        targets[j] += n * push;
    }
    saturated_ = false;
    for (int i = 0; i < 6; ++i) saturated_ |= legs_[i].commandFoot(targets[i]);
}

void LocomotionEngine::startPosture(bool stand) {
    Feet start, end;
    bool alreadyThere = true;
    for (int i = 0; i < 6; ++i) {
        start[i] = hasFeedback_ ? legs_[i].currentFoot() : legs_[i].targetFoot();
        end[i] = stand ? nominalFeet_[i] : sittingFoot(i);
        alreadyThere &= (start[i] - end[i]).norm() <= kPostureToleranceM;
    }
    userPose_ = smoothedPose_ = appliedPose_ = BodyPose{};
    ground_.reset();
    terrainOffset_.fill(0.0);
    saturated_ = false;
    recentered_.fill(false);
    idleTimer_ = 0.0;

    state_ = stand ? State::kStanding : State::kSitting;
    startFeet_ = start;
    endFeet_ = end;
    transitioning_ = !alreadyThere;
    transitionProgress_ = alreadyThere ? 1.0 : 0.0;
    groundFeet_ = alreadyThere ? end : start;
    forceAllStance(groundFeet_);
    applyTargets(groundFeet_);
}

void LocomotionEngine::requestPosture(bool stand) {
    if (transitioning_ || isLocomoting() || (stand ? isStanding() : isSitting())) return;
    startPosture(stand);
}

void LocomotionEngine::setVelocityCommand(const Point3D& linear, const Point3D& angular) {
    cmdLinear_ = linear;
    cmdAngular_ = angular;
}

void LocomotionEngine::setBodyPoseCommand(const BodyPose& pose) {
    if (!isSitting() && !transitioning_) userPose_ = pose;
}

void LocomotionEngine::setImuOrientation(double roll, double pitch, bool valid) {
    imuValid_ = valid;
    imuRoll_ = valid ? roll : 0.0;
    imuPitch_ = valid ? pitch : 0.0;
}

void LocomotionEngine::addJointSample(double stamp) {
    std::array<ContactSample, 6> samples{};
    if (!contact_.push(config_, stamp, legs_, samples)) return;
    for (int i = 0; i < 6; ++i) controllers_[i].addContactSample(samples[i]);
}

void LocomotionEngine::update(double dt) {
    if (transitioning_) return updateTransition(dt);
    switch (state_) {
        case State::kSitting: {
            Feet feet;
            for (int i = 0; i < 6; ++i) feet[i] = sittingFoot(i);
            forceAllStance(feet);
            applyTargets(feet);
            break;
        }
        case State::kStanding:
            updateStanding(dt);
            break;
        case State::kLocomotion:
            updateLocomotion(dt);
            break;
    }
}

void LocomotionEngine::updateTransition(double dt) {
    transitionProgress_ = std::min(
        1.0, transitionProgress_ + std::max(0.0, dt) / std::max(1e-4, config_.standingTransitionTimeSec));
    transitioning_ = transitionProgress_ < 1.0;
    const double s = 0.5 * (1.0 - std::cos(std::numbers::pi * transitionProgress_));
    for (int i = 0; i < 6; ++i) groundFeet_[i] = startFeet_[i] + (endFeet_[i] - startFeet_[i]) * s;
    forceAllStance(groundFeet_);
    applyTargets(groundFeet_);
}

void LocomotionEngine::updateStanding(double dt) {
    if (!commandIsZero()) {  // Start walking: legs beginning in swing phase lift off right away.
        state_ = State::kLocomotion;
        idleTimer_ = 0.0;
        recentered_.fill(false);
        gait_.reset();
        Point3D linear = cmdLinear_, angular = cmdAngular_;
        gait_.clampVelocity(linear, angular, nominalFeet_);
        for (int i = 0; i < 6; ++i) {
            if (!gait_.isSwing(i)) continue;
            const Point3D start = measuredFoot(i);
            const Point3D target = gait_.touchdownTarget(nominalFeet_[i], linear, angular);
            controllers_[i].initiateSwing(start, target, gait_.swingDuration(),
                                          gait_.stanceVelocity(linear, angular, start),
                                          gait_.stanceVelocity(linear, angular, target));
        }
        return updateLocomotion(dt);
    }

    for (int i = 0; i < 6; ++i) {
        if (controllers_[i].isStance()) groundFeet_[i] = controllers_[i].stancePosition();
    }
    const BodyPose pose = updateBodyPose(dt);
    Feet targets;
    for (int i = 0; i < 6; ++i) targets[i] = pose.applyBodyIk(controllers_[i].stancePosition());
    applyTargets(targets);
}

void LocomotionEngine::updateLocomotion(double dt) {
    const bool stopping = commandIsZero();
    if (!stopping) recentered_.fill(false);

    // When stopping, each foot that is off its nominal position takes one more step.
    std::array<bool, 6> needsCentering{};
    bool allStance = true, anyNeedsCentering = false;
    for (int i = 0; stopping && i < 6; ++i) {
        if (!controllers_[i].isStance()) {
            allStance = false;
            continue;
        }
        const Point3D d = controllers_[i].stancePosition() - nominalFeet_[i];
        needsCentering[i] = d.x * d.x + d.y * d.y > kCenteringDistM * kCenteringDistM && !recentered_[i];
        anyNeedsCentering |= needsCentering[i];
    }
    if (stopping && allStance && !anyNeedsCentering) {
        idleTimer_ += dt;
        if (idleTimer_ >= kIdleSettlingSec) {
            idleTimer_ = 0.0;
            state_ = State::kStanding;
            return updateStanding(dt);
        }
    } else {
        idleTimer_ = 0.0;
    }

    Point3D linear = stopping ? Point3D{} : cmdLinear_;
    Point3D angular = stopping ? Point3D{} : cmdAngular_;
    if (!stopping) {
        Feet feet;
        for (int i = 0; i < 6; ++i) feet[i] = controllers_[i].stancePosition();
        gait_.clampVelocity(linear, angular, feet);
    }
    if (!stopping || !allStance || anyNeedsCentering) gait_.update(dt);

    for (int i = 0; i < 6; ++i) {
        LegController& c = controllers_[i];
        const Point3D measured = measuredFoot(i);
        Point3D touchdown = gait_.touchdownTarget(nominalFeet_[i], linear, angular);
        if (ground_) {  // Aim at the estimated ground height.
            const double z = nominalFeet_[i].z;
            const double planeZ = ground_->a * touchdown.x + ground_->b * touchdown.y + ground_->c;
            touchdown.z = std::clamp(z + ground_->confidence * (planeZ - z), z - 0.05, z + 0.05);
        }
        if (!config_.waitsForContact() && gait_.touchdown(i) && !c.isStance() && !c.isReflex()) {
            c.forceStance(c.plannedTouchdown());
        }
        if ((!stopping || needsCentering[i]) && gait_.liftoff(i)) {
            const Point3D start = c.isStance() ? c.stancePosition() : (hasFeedback_ ? measured : c.targetFoot());
            c.initiateSwing(start, touchdown, gait_.swingDuration(),
                            gait_.stanceVelocity(linear, angular, start),
                            gait_.stanceVelocity(linear, angular, touchdown));
            if (needsCentering[i]) recentered_[i] = true;
        }
        c.update(dt, measured, gait_.stanceVelocity(linear, angular, c.stancePosition()), touchdown);
        if (c.isStance()) groundFeet_[i] = c.stancePosition();
    }

    // Slowly bring the mean foot height (hence the body height) back to nominal.
    double error = 0.0;
    for (int i = 0; i < 6; ++i) error += nominalFeet_[i].z - groundFeet_[i].z;
    error /= 6.0;
    error = std::abs(error) > 0.001 ? std::clamp(error, -0.025, 0.025) : 0.0;
    const double zStep = error * std::min(1.0, 2.0 * std::max(0.0, dt));
    for (int i = 0; std::abs(zStep) > 1e-7 && i < 6; ++i) {
        if (!controllers_[i].isStance()) continue;
        controllers_[i].adjustStanceHeight(zStep);
        groundFeet_[i] = controllers_[i].stancePosition();
    }

    const BodyPose pose = updateBodyPose(dt);
    Feet targets;
    for (int i = 0; i < 6; ++i) targets[i] = pose.applyBodyIk(controllers_[i].targetFoot());
    applyTargets(targets);
}

/// Smoothed user pose, plus terrain attitude and centre of mass corrections when enabled.
BodyPose LocomotionEngine::updateBodyPose(double dt) {
    dt = std::max(0.0, dt);
    if (config_.bodyPoseFilterTauSec > 1e-4) {
        const double k = lowPassGain(dt, config_.bodyPoseFilterTauSec);
        for (auto m : {&BodyPose::x, &BodyPose::y, &BodyPose::z, &BodyPose::roll, &BodyPose::pitch, &BodyPose::yaw}) {
            smoothedPose_.*m += k * (userPose_.*m - smoothedPose_.*m);
        }
    } else {
        smoothedPose_ = userPose_;
    }
    if (!config_.enableTerrainAdaptation) {
        ground_.reset();
        terrainOffset_.fill(0.0);
        return appliedPose_ = smoothedPose_;
    }

    // Plane under the measured stance feet: removes the body tilt from the IMU reading.
    std::optional<Plane> measured;
    ground_.reset();
    if (hasFeedback_) {
        Feet stanceFeet;
        size_t count = 0;
        for (int i = 0; i < 6; ++i) {
            if (controllers_[i].isStance()) stanceFeet[count++] = legs_[i].currentFoot();
        }
        measured = fitPlane({stanceFeet.data(), count});
        ground_ = fitPlane(groundFeet_);
    }

    std::array<double, 4> wanted{};
    double confidence = 0.0;
    const bool valid = measured && ground_;
    if (valid) {
        double roll = imuRoll_, pitch = imuPitch_;
        const double bodyRoll = -std::atan(measured->b);
        roll -= bodyRoll;
        pitch -= std::atan(measured->a * std::cos(bodyRoll));

        const double groundPitch = -std::atan(ground_->a);
        const double groundRoll = std::atan(ground_->b * std::cos(groundPitch));

        const double weight = imuValid_ ? std::clamp(config_.imuWeight, 0.0, 1.0) : 0.0;
        const double planeWeight = (1.0 - weight) * ground_->confidence;
        double fusedRoll = 0.0, fusedPitch = 0.0;
        double wantedRoll = 0.0, wantedPitch = 0.0;
        if (weight > 0.0) {
            const double legRoll = groundRoll - terrainOffset_[0];
            const double legPitch = groundPitch - terrainOffset_[1];
            const double totalWeight = weight + planeWeight;
            fusedRoll = (planeWeight * legRoll + weight * roll) / totalWeight;
            fusedPitch = (planeWeight * legPitch + weight * pitch) / totalWeight;
            wantedRoll = groundRoll - fusedRoll;
            wantedPitch = groundPitch - fusedPitch;
        } else {
            fusedRoll = ground_->confidence * groundRoll;
            fusedPitch = ground_->confidence * groundPitch;
        }
        
        const double h = std::abs(config_.standingHeight);
        const double shift = config_.maxComShiftM, tilt = config_.maxTiltAngleRad;
        wanted = {std::clamp(wantedRoll, -tilt, tilt), std::clamp(wantedPitch, -tilt, tilt),
                  std::clamp(-h * std::tan(fusedPitch), -shift, shift),
                  std::clamp(h * std::tan(fusedRoll), -shift, shift)};
        confidence = std::clamp(std::min(measured->confidence, ground_->confidence), 0.0, 1.0);
    }

    const double decay = config_.terrainAttitudeDecayTauSec > 1e-4
                             ? lowPassGain(dt, config_.terrainAttitudeDecayTauSec) : 0.0;
    const double gain = lowPassGain(dt, 0.15) * confidence;
    for (int k = 0; k < 4; ++k) {
        double& value = terrainOffset_[k];
        const double previous = value;
        if (valid) value += gain * (wanted[k] - value);
        value *= 1.0 - decay * (1.0 - confidence);
        if (saturated_) {  // Anti-windup: never grow while a leg is at its limit.
            if (previous * value < 0.0) value = 0.0;
            else if (std::abs(value) > std::abs(previous)) value = previous;
        }
    }

    appliedPose_ = smoothedPose_;
    appliedPose_.roll += terrainOffset_[0];
    appliedPose_.pitch += terrainOffset_[1];
    appliedPose_.x += terrainOffset_[2];
    appliedPose_.y += terrainOffset_[3];
    return appliedPose_;
}

}  // namespace hexapod::core
