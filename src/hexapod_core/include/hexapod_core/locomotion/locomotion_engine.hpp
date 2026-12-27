#ifndef HEXAPOD_CORE_LOCOMOTION_LOCOMOTION_ENGINE_HPP_
#define HEXAPOD_CORE_LOCOMOTION_LOCOMOTION_ENGINE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include "hexapod_core/locomotion/body_pose_command.hpp"
#include "hexapod_core/locomotion/gait_scheduler.hpp"
#include "hexapod_core/locomotion/leg_locomotion_controller.hpp"
#include "hexapod_core/locomotion/terrain_estimator.hpp"
#include "hexapod_core/math/point_3d.hpp"
#include "hexapod_core/robot/leg.hpp"

namespace hexapod::core {

enum class LocomotionState : uint8_t {
    kSitting = 0,
    kStanding = 1,
    kLocomotion = 2
};

struct LocomotionEngineConfig {
    double sittingHeight{-0.060};             // -60 mm in body frame
    double targetStandingHeight{-0.120};      // -120 mm in body frame
    double stanceRadius{0.135};               // Nominal foot reach in leg frame (meters)
    double standingTransitionTimeSec{2.0};    // Time to stand up from sitting
    double idleVelocityThreshold{0.005};      // Velocity norm threshold below which robot is idle
    double idleSettlingTimeSec{0.25};         // Settling duration with zero velocity before returning to standing
    double bodyPoseFilterTauSec{0.12};        // Low-pass filter time constant for smooth body_pose_cmd tracking
    double minFootSeparation{0.080};          // Minimum horizontal clearance between adjacent feet (meters)
    bool enableTerrainAdaptation{false};      // Master enable for terrain tilt compensation & CoM slope shift
    double terrainAttitudeDecayTauSec{2.0};   // Decay time constant toward level pose on low-confidence/invalid terrain (<= 0 disables)
    GaitConfig gaitConfig{};
    LegLocomotionConfig legConfig{};
    TerrainEstimatorConfig terrainConfig{};
};

// Global locomotion orchestrator managing the 6 legs, gait scheduler,
// terrain estimator, state machine (Sitting -> Standing -> Locomotion),
// posture superposition, and automatic idle return.
class LocomotionEngine {
public:
    static constexpr size_t kNumLegs = 6;

    explicit LocomotionEngine(const LocomotionEngineConfig& config = LocomotionEngineConfig{}) noexcept;

    // Control cycle update step (dt in seconds)
    void update(double dt) noexcept;

    // State machine commands
    void requestStanding() noexcept;
    void requestSitting() noexcept;

    // Control inputs
    void setVelocityCommand(const Point3D& linearVel, const Point3D& angularVel) noexcept;
    void setBodyPoseCommand(const BodyPoseCommand& pose) noexcept;
    void setImuOrientation(double rollRad, double pitchRad, double yawRad) noexcept;
    void setJointFeedbackValid(bool valid) noexcept;

    // Queries
    [[nodiscard]] LocomotionState getState() const noexcept { return state_; }
    [[nodiscard]] bool isSitting() const noexcept { return state_ == LocomotionState::kSitting; }
    [[nodiscard]] bool isStanding() const noexcept { return state_ == LocomotionState::kStanding; }
    [[nodiscard]] bool isLocomoting() const noexcept { return state_ == LocomotionState::kLocomotion; }

    [[nodiscard]] const LegLocomotionController& getLegController(size_t legIndex) const noexcept;
    [[nodiscard]] LegLocomotionController& getLegController(size_t legIndex) noexcept;
    [[nodiscard]] const Leg& getLeg(size_t legIndex) const noexcept { return legs_.at(legIndex); }
    [[nodiscard]] Leg& getLeg(size_t legIndex) noexcept { return legs_.at(legIndex); }

    [[nodiscard]] const GaitScheduler& getGaitScheduler() const noexcept { return gaitScheduler_; }
    [[nodiscard]] GaitScheduler& getGaitScheduler() noexcept { return gaitScheduler_; }

    [[nodiscard]] const TerrainEstimator& getTerrainEstimator() const noexcept { return terrainEstimator_; }
    [[nodiscard]] const TerrainEstimate& getLatestTerrainEstimate() const noexcept { return latestTerrainEstimate_; }

    [[nodiscard]] const LocomotionEngineConfig& getConfig() const noexcept { return config_; }
    void setConfig(const LocomotionEngineConfig& config) noexcept;

    [[nodiscard]] Point3D getNominalFootInBody(size_t legIndex) const noexcept;

private:
    void computeNominalFeet() noexcept;
    void resetFeetToNominal() noexcept;
    [[nodiscard]] double computeDefaultMaxApexZ() const noexcept;
    [[nodiscard]] bool isVelocityCommandZero() const noexcept;
    void resetTerrainFilter() noexcept;
    [[nodiscard]] BodyPoseCommand updateTerrainAndPose(double dt) noexcept;
    void applyLegTargets(std::array<Point3D, kNumLegs>& targetsBody) noexcept;
    void enforceFootSeparation(std::array<Point3D, kNumLegs>& targetsBody) const noexcept;

    void updateSitting(double dt) noexcept;
    void updateStanding(double dt) noexcept;
    void updateLocomotion(double dt) noexcept;

    LocomotionEngineConfig config_{};
    std::array<Leg, kNumLegs> legs_{};
    std::array<LegLocomotionController, kNumLegs> legControllers_{};

    GaitScheduler gaitScheduler_{};
    TerrainEstimator terrainEstimator_{};
    TerrainEstimate latestTerrainEstimate_{};

    LocomotionState state_{LocomotionState::kSitting};
    double transitionProgress_{0.0};
    bool isTransitioning_{false};
    bool transitionToStanding_{true};

    Point3D cmdLinearVel_{0.0, 0.0, 0.0};
    Point3D cmdAngularVel_{0.0, 0.0, 0.0};
    BodyPoseCommand userBodyPose_{};
    BodyPoseCommand smoothedUserBodyPose_{};
    double imuRoll_{0.0};
    double imuPitch_{0.0};
    double imuYaw_{0.0};

    double idleTimer_{0.0};
    BodyPoseCommand previousEffPose_{};
    std::array<Point3D, kNumLegs> nominalFeetInBody_{};
    std::array<Point3D, kNumLegs> lastGroundFeetNominal_{};
    std::array<uint8_t, kNumLegs> stopCenteringSteps_{};
    double filteredTerrainRoll_{0.0};
    double filteredTerrainPitch_{0.0};
    double filteredComShiftX_{0.0};
    double filteredComShiftY_{0.0};
    bool hasJointFeedback_{true};
    bool lastTargetsSaturated_{false};
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_LOCOMOTION_LOCOMOTION_ENGINE_HPP_
