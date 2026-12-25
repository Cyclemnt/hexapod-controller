#ifndef HEXAPOD_CORE_LOCOMOTION_LEG_LOCOMOTION_CONTROLLER_HPP_
#define HEXAPOD_CORE_LOCOMOTION_LEG_LOCOMOTION_CONTROLLER_HPP_

#include <cstdint>

#include "hexapod_core/locomotion/contact_detector.hpp"
#include "hexapod_core/locomotion/swing_trajectory_generator.hpp"
#include "hexapod_core/math/point_3d.hpp"
#include "hexapod_core/robot/leg.hpp"

namespace hexapod::core {

enum class LegState : uint8_t {
    kStance = 0,
    kSwing = 1,
    kProbing = 2,
    kReflex = 3
};

struct LegLocomotionConfig {
    SwingConfig swingConfig{};
    ContactDetectorConfig contactConfig{};
    double stepHeightBoost{0.025};  // 25 mm extra clearance on obstacle reflex
};

// Manages individual leg locomotion state machine: Stance, Swing, Probing, and Reflex
class LegLocomotionController {
public:
    LegLocomotionController() noexcept = default;
    LegLocomotionController(uint8_t legId, const LegLocomotionConfig& config = LegLocomotionConfig{}) noexcept;

    // Updates leg state and target foot position for time step dt
    void update(double dt, const Leg& leg, const Point3D& measuredFootNominal,
                const Point3D& stanceVelocity, const Point3D& plannedTouchdownTarget,
                double swingDurationSec) noexcept;

    // Forces leg into stance state at a specific position
    void forceStance(const Point3D& stancePositionBodyFrame) noexcept;

    // Adjusts vertical stance Z height smoothly without clearing transition flags
    void adjustStanceHeight(double dz) noexcept;

    // Commands liftoff transition into swing from nominal start position
    void initiateSwing(const Point3D& startPositionNominal, const Point3D& plannedTouchdownTarget,
                       double swingDurationSec,
                       const Point3D& liftoffStanceVelocity = Point3D{},
                       const Point3D& touchdownStanceVelocity = Point3D{}) noexcept;

    [[nodiscard]] uint8_t getLegId() const noexcept { return legId_; }
    [[nodiscard]] LegState getState() const noexcept { return state_; }
    [[nodiscard]] bool isStance() const noexcept { return state_ == LegState::kStance; }
    [[nodiscard]] bool isSwing() const noexcept { return state_ == LegState::kSwing; }
    [[nodiscard]] bool isProbing() const noexcept { return state_ == LegState::kProbing; }
    [[nodiscard]] bool isReflex() const noexcept { return state_ == LegState::kReflex; }

    [[nodiscard]] double getSwingElapsedTime() const noexcept { return swingElapsedTime_; }
    [[nodiscard]] Point3D getStancePositionBodyFrame() const noexcept { return stancePositionBodyFrame_; }
    [[nodiscard]] Point3D getTargetFootBodyFrame() const noexcept { return targetFootBodyFrame_; }

    [[nodiscard]] const LegLocomotionConfig& getConfig() const noexcept { return config_; }
    void setConfig(const LegLocomotionConfig& config) noexcept;

    [[nodiscard]] const SwingTrajectoryGenerator& getTrajectoryGenerator() const noexcept { return trajectoryGen_; }
    [[nodiscard]] const ContactDetector& getContactDetector() const noexcept { return contactDetector_; }

    [[nodiscard]] bool hasEarlyTouchdownOccurred() const noexcept { return earlyTouchdownTriggered_; }
    [[nodiscard]] bool hasObstacleReflexOccurred() const noexcept { return obstacleReflexTriggered_; }
    [[nodiscard]] bool isSideBlocked() const noexcept { return sideBlocked_; }

private:
    void enterStance(const Point3D& position, bool earlyTouchdown) noexcept;
    void finishOrProbe(const Point3D& fallbackPos, bool probingEnabled) noexcept;

    uint8_t legId_{0};
    LegLocomotionConfig config_{};

    LegState state_{LegState::kStance};
    SwingTrajectoryGenerator trajectoryGen_{};
    ContactDetector contactDetector_{};

    double swingElapsedTime_{0.0};
    Point3D stancePositionBodyFrame_{};
    Point3D targetFootBodyFrame_{};

    bool earlyTouchdownTriggered_{false};
    bool obstacleReflexTriggered_{false};
    bool sideBlocked_{false};
    double coxaJamTimer_{0.0};
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_LOCOMOTION_LEG_LOCOMOTION_CONTROLLER_HPP_
