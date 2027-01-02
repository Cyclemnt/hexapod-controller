#pragma once
#include <array>
#include <optional>
#include "hexapod_core/body_pose.hpp"
#include "hexapod_core/config.hpp"
#include "hexapod_core/contact_estimator.hpp"
#include "hexapod_core/gait_scheduler.hpp"
#include "hexapod_core/leg.hpp"
#include "hexapod_core/leg_controller.hpp"
#include "hexapod_core/terrain.hpp"

namespace hexapod::core {

/// Sit / stand / walk state machine: turns velocity and pose commands into 18 joint targets.
class LocomotionEngine {
public:
    explicit LocomotionEngine(const Config& config = Config{});

    void update(double dt);
    /// To be called once per joint feedback message, after legs' position and effort are set.
    void addJointSample(double stamp);

    /// Smoothly moves from the current feet positions to the standing or sitting posture.
    void startPosture(bool stand);
    /// startPosture(), ignored while walking, transitioning or already there.
    void requestPosture(bool stand);
    void setVelocityCommand(const Point3D& linear, const Point3D& angular);
    void setBodyPoseCommand(const BodyPose& pose);
    void setImuOrientation(double roll, double pitch, bool valid);
    void setJointFeedbackValid(bool valid) { hasFeedback_ = valid; }

    bool isSitting() const { return state_ == State::kSitting; }
    bool isStanding() const { return state_ == State::kStanding; }
    bool isLocomoting() const { return state_ == State::kLocomotion; }
    bool isTransitioning() const { return transitioning_; }
    bool isLegInStance(int leg) const { return controllers_[leg].isStance(); }
    Leg& leg(int i) { return legs_[i]; }

private:
    enum class State { kSitting, kStanding, kLocomotion };
    using Feet = std::array<Point3D, 6>;

    Point3D sittingFoot(int leg) const;
    Point3D measuredFoot(int leg) const;
    bool commandIsZero() const;
    void forceAllStance(const Feet& feet);
    void applyTargets(Feet targets);
    void updateTransition(double dt);
    void updateStanding(double dt);
    void updateLocomotion(double dt);
    BodyPose updateBodyPose(double dt);

    Config config_;
    std::array<Leg, 6> legs_{};
    std::array<LegController, 6> controllers_{};
    GaitScheduler gait_;
    ContactEstimator contact_{};

    State state_{State::kSitting};
    bool transitioning_{false};
    double transitionProgress_{0.0};
    Feet startFeet_{}, endFeet_{};

    Point3D cmdLinear_{}, cmdAngular_{};
    BodyPose userPose_{}, smoothedPose_{}, appliedPose_{};
    double imuRoll_{0.0}, imuPitch_{0.0};
    bool imuValid_{false};
    bool hasFeedback_{false};

    Feet nominalFeet_{};
    Feet groundFeet_{};  ///< Last stance position of each foot
    std::array<bool, 6> recentered_{};
    double idleTimer_{0.0};
    std::optional<Plane> ground_{};
    std::array<double, 4> terrainOffset_{};  ///< Filtered roll, pitch, x, y corrections
    bool saturated_{false};
};

}  // namespace hexapod::core
