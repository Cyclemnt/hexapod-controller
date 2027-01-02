#include "hexapod_core/contact_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod::core {
namespace {
constexpr double kMaxSampleGapSec = 0.05;
}

bool ContactEstimator::push(const Config& config, double stamp, const std::array<Leg, 6>& legs,
                            std::array<ContactSample, 6>& out) {
    if (count_ > 0) {
        const double dt = stamp - history_.back().stamp;
        if (dt <= 0.0 || dt > kMaxSampleGapSec) count_ = 0;  // lost messages or clock jump
    }
    std::rotate(history_.begin(), history_.begin() + 1, history_.end());
    history_.back().stamp = stamp;
    for (int i = 0; i < 6; ++i) {
        history_.back().position[i] = legs[i].position;
        history_.back().effort[i] = legs[i].effort;
    }
    count_ = std::min(count_ + 1, history_.size());
    if (count_ < history_.size()) return false;

    constexpr size_t kT = 1;
    const auto residual = [&](int leg, int joint, double offset, const std::array<double, 4>& slope) {
        std::array<double, 3> v{};
        for (size_t k = 0; k < 3; ++k) {
            const Sample &now = history_[kT + 1 + k], &before = history_[kT + k];
            v[k] = (now.position[leg][joint] - before.position[leg][joint]) / (now.stamp - before.stamp);
        }
        return history_[kT].effort[leg][joint] -
               (offset + slope[0] * v[0] + slope[1] * v[1] + slope[2] * v[2] +
                slope[3] * std::tanh(v[1] / config.frictionWidth));
    };
    for (int i = 0; i < 6; ++i) {
        out[i] = {residual(i, 0, config.coxaOffsets[i], config.coxaSlopes),
                  residual(i, 1, config.femurOffsets[i], config.femurSlopes),
                  stamp - history_[kT].stamp};
    }
    return true;
}

}  // namespace hexapod::core
