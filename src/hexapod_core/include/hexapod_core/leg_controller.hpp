#pragma once
#include "hexapod_core/config.hpp"
#include "hexapod_core/contact_estimator.hpp"
#include "hexapod_core/leg.hpp"
#include "hexapod_core/swing_trajectory.hpp"

namespace hexapod::core {

/// Stance / swing / probing / reflex state machine of one foot.
/// "Probing" is the wait for contact after the planned touchdown.
class LegController {
public:
    LegController() : LegController(Config{}) {}
    explicit LegController(const Config& config) : config_(config), trajectory_(config) {}

    void update(double dt, const Point3D& measuredFoot, const Point3D& stanceVelocity,
                const Point3D& touchdownTarget);
    /// Looks for touchdown or obstacle in one contact residual; acted upon by the next update().
    void addContactSample(const ContactSample& sample);
    void initiateSwing(const Point3D& start, const Point3D& target, double durationSec,
                       const Point3D& liftoffVelocity, const Point3D& touchdownVelocity);
    void forceStance(const Point3D& position);
    void adjustStanceHeight(double dz);

    bool isStance() const { return state_ == State::kStance; }
    bool isReflex() const { return state_ == State::kReflex; }
    Point3D stancePosition() const { return stance_; }
    Point3D targetFoot() const { return target_; }
    Point3D plannedTouchdown() const { return trajectory_.target(); }

private:
    enum class State { kStance, kSwing, kProbing, kReflex };

    void resetDetection();
    void finishOrProbe(const Point3D& landing);

    Config config_;
    SwingTrajectory trajectory_;
    State state_{State::kStance};
    double swingTime_{0.0};
    double elapsed_{0.0};        ///< Since liftoff; unlike swingTime_, not restarted by a reflex
    double swingDuration_{1.0};  ///< Planned at liftoff
    double contactTime_{0.0};    ///< Trajectory time of the first sample of the touchdown run
    int femurRun_{0};            ///< Consecutive samples above threshold
    int coxaRun_{0};
    bool touchdown_{false};
    bool obstacle_{false};
    Point3D stance_{};
    Point3D target_{};
};

}  // namespace hexapod::core
