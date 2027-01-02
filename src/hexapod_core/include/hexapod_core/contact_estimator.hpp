#pragma once
#include <array>
#include "hexapod_core/config.hpp"
#include "hexapod_core/leg.hpp"

namespace hexapod::core {

/// External load seen by one leg (Nm): what the servo effort does not explain by its own motion.
struct ContactSample {
    double coxa{0.0};
    double femur{0.0};
    double age{0.0};  ///< Seconds between this sample and the latest joint feedback
};

/// residual[T] = effort[T] - (a0 + a1*v[T+1] + a2*v[T+2] + a3*v[T+3] + a4*tanh(v[T+2] / width))
/// v is the measured joint velocity, so neither the commands nor the posture are involved.
/// Fitted by hexapod_bringup/scripts/contact_model.py.
class ContactEstimator {
public:
    /// Feed every joint feedback message once. True when `out` has been filled (3 samples late).
    bool push(const Config& config, double stamp, const std::array<Leg, 6>& legs,
              std::array<ContactSample, 6>& out);

private:
    struct Sample {
        double stamp{0.0};
        std::array<JointArray, 6> position{};
        std::array<JointArray, 6> effort{};
    };
    std::array<Sample, 5> history_{};  ///< Oldest first: T-1, T, T+1, T+2, T+3
    size_t count_{0};
};

}  // namespace hexapod::core
