#pragma once
#include "hexapod_core/config.hpp"
#include "hexapod_core/leg.hpp"
#include "hexapod_core/swing_trajectory.hpp"

namespace hexapod::core {

/// Stance / swing / probing / reflex state machine of one foot, with proprioceptive contact detection.
class LegController {
public:
    LegController() : LegController(Config{}) {}
    explicit LegController(const Config& config) : config_(config), trajectory_(config) {}

    void update(double dt, const Leg& leg, const Point3D& measuredFoot, const Point3D& stanceVelocity,
                const Point3D& touchdownTarget, double swingDuration);
    void initiateSwing(const Point3D& start, const Point3D& target, double durationSec,
                       const Point3D& liftoffVelocity, const Point3D& touchdownVelocity);
    void forceStance(const Point3D& position);
    void adjustStanceHeight(double dz);

    bool isStance() const { return state_ == State::kStance; }
    bool isReflex() const { return state_ == State::kReflex; }
    bool isSideBlocked() const { return sideBlocked_; }
    Point3D stancePosition() const { return stance_; }
    Point3D targetFoot() const { return target_; }
    Point3D plannedTouchdown() const { return trajectory_.target(); }

private:
    enum class State { kStance, kSwing, kProbing, kReflex };

    bool detectTouchdown(const Leg& leg) const;
    bool detectObstacle(const Leg& leg) const;
    void updateSideBlock(double dt, const Leg& leg);
    void finishOrProbe(const Point3D& landing);

    Config config_;
    SwingTrajectory trajectory_;
    State state_{State::kStance};
    double swingTime_{0.0};
    double coxaJamTimer_{0.0};
    bool sideBlocked_{false};
    Point3D stance_{};
    Point3D target_{};
};

}  // namespace hexapod::core
