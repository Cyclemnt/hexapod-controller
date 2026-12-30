#include "hexapod_hardware/torque_cut.hpp"

#include <algorithm>

namespace hexapod::hardware {
namespace {
constexpr uint8_t kMaxAttempts = 3;
constexpr int64_t kVerifyRetryNs = 250'000'000;
constexpr int64_t kRebroadcastNs = 500'000'000;
constexpr int64_t kBroadcastRetryNs = 50'000'000;
}  // namespace

void TorqueCut::step(Sts3215Bus& bus, const Ids& ids, rclcpp::Clock& clock, const rclcpp::Logger& logger) {
    const int64_t now = clock.now().nanoseconds();
    const bool confirmed = std::all_of(off_.begin(), off_.end(), [](bool off) { return off; });
    const bool broadcastDue =
        !broadcastSent_ ? (lastBroadcastNs_ == 0 || now - lastBroadcastNs_ >= kBroadcastRetryNs)
                        : (!confirmed && now - lastBroadcastNs_ >= kRebroadcastNs);
    if (broadcastDue) {
        lastBroadcastNs_ = now;
        if (bus.setTorque(sts::kBroadcastId, false)) {
            broadcastSent_ = true;
        } else {
            RCLCPP_ERROR_THROTTLE(logger, clock, 2000, "Torque disable broadcast failed.");
        }
        return;
    }
    if (!broadcastSent_ || (lastFailureNs_ > 0 && now - lastFailureNs_ < kVerifyRetryNs)) return;

    for (size_t offset = 0; offset < ids.size(); ++offset) {
        const size_t i = (verifyIndex_ + offset) % ids.size();
        if (off_[i] || attempts_[i] >= kMaxAttempts) continue;
        ++attempts_[i];
        off_[i] = bus.setTorque(ids[i], false, Sts3215Bus::kShortTimeoutMs);
        if (!off_[i]) {
            lastFailureNs_ = now;
            RCLCPP_WARN_THROTTLE(logger, clock, 2000, "Servo %u did not confirm torque disable.", ids[i]);
        }
        verifyIndex_ = (i + 1) % ids.size();
        return;
    }
}

}  // namespace hexapod::hardware
