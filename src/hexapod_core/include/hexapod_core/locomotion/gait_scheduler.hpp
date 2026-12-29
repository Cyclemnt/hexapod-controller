#ifndef HEXAPOD_CORE_LOCOMOTION_GAIT_SCHEDULER_HPP_
#define HEXAPOD_CORE_LOCOMOTION_GAIT_SCHEDULER_HPP_

#include <array>
#include <cstddef>

#include "hexapod_core/math/point_3d.hpp"

namespace hexapod::core {

struct GaitConfig {
    double dutyFactor{0.50};          // Stance duty factor beta in (0.0, 1.0)
    double cyclePeriodSec{1.0};       // Total cycle period T in seconds
    double maxStepRadius{0.035};      // Maximum horizontal half-stroke from nominal foot (meters)
    std::array<double, 6> phaseOffsets{0.0, 0.5, 0.0, 0.5, 0.0, 0.5};

    static constexpr GaitConfig createTripod(double cyclePeriodSec = 1.0) noexcept {
        return GaitConfig{
            .dutyFactor = 0.50,
            .cyclePeriodSec = cyclePeriodSec,
            .phaseOffsets = {0.0, 0.5, 0.0, 0.5, 0.0, 0.5}
        };
    }

    static constexpr GaitConfig createQuadruped(double cyclePeriodSec = 1.5) noexcept {
        return GaitConfig{
            .dutyFactor = 2.0 / 3.0,
            .cyclePeriodSec = cyclePeriodSec,
            .phaseOffsets = {0.0, 2.0 / 3.0, 1.0 / 3.0, 0.0, 2.0 / 3.0, 1.0 / 3.0}
        };
    }

    static constexpr GaitConfig createWave(double cyclePeriodSec = 3.0) noexcept {
        return GaitConfig{
            .dutyFactor = 5.0 / 6.0,
            .cyclePeriodSec = cyclePeriodSec,
            .phaseOffsets = {2.0 / 6.0, 1.0 / 6.0, 0.0, 3.0 / 6.0, 4.0 / 6.0, 5.0 / 6.0}
        };
    }
};

// Manages the continuous phase progression of all 6 legs,
// coordinates stance/swing transitions, and generates stance velocities
// and touchdown target foot placements for omnidirectional translation and rotation.
class GaitScheduler {
public:
    explicit GaitScheduler(const GaitConfig& config = GaitConfig::createTripod(1.0)) noexcept;

    void reset() noexcept;
    void update(double dt) noexcept;

    [[nodiscard]] bool isStance(size_t legIndex) const noexcept;
    [[nodiscard]] bool isSwing(size_t legIndex) const noexcept;

    // Event flags: true only for the single update step in which the transition occurred
    [[nodiscard]] bool hasLiftoffOccurred(size_t legIndex) const noexcept;
    [[nodiscard]] bool hasTouchdownOccurred(size_t legIndex) const noexcept;

    // Scales (linearVel, angularVel) uniformly so no foot exceeds maxStepRadius
    // during half a stance period, preserving rigid-body motion across all stance legs.
    void clampVelocityForStepRadius(Point3D& linearVel, Point3D& angularVel,
                                    const std::array<Point3D, 6>& feetBodyFrame) const noexcept;

    // Rigid-body stance foot velocity: v_foot = -(v_lin + omega x r)
    [[nodiscard]] Point3D calculateStanceVelocity(const Point3D& linearVel, const Point3D& angularVel,
                                                  const Point3D& footPositionBodyFrame) const noexcept;

    // Nominal touchdown target placement ahead of neutral foot position
    [[nodiscard]] Point3D calculateTouchdownTarget(const Point3D& nominalFootBodyFrame,
                                                  const Point3D& linearVel,
                                                  const Point3D& angularVel) const noexcept;

    [[nodiscard]] double getStanceDuration() const noexcept { return config_.dutyFactor * config_.cyclePeriodSec; }
    [[nodiscard]] double getSwingDuration() const noexcept { return (1.0 - config_.dutyFactor) * config_.cyclePeriodSec; }

private:
    GaitConfig config_{};
    double masterPhase_{0.0};
    std::array<double, 6> legPhases_{};
    std::array<bool, 6> liftoffTriggered_{};
    std::array<bool, 6> touchdownTriggered_{};
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_LOCOMOTION_GAIT_SCHEDULER_HPP_
