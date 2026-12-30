#pragma once
#include <array>
#include <cstdint>

#include <rclcpp/rclcpp.hpp>

#include "hexapod_hardware/sts3215_bus.hpp"

namespace hexapod::hardware {

/// Non blocking torque cut, one bus transaction per call: broadcast, then per servo confirmation.
class TorqueCut {
public:
    using Ids = std::array<uint8_t, Sts3215Bus::kMaxServos>;

    void reset() { *this = TorqueCut{}; }
    void step(Sts3215Bus& bus, const Ids& ids, rclcpp::Clock& clock, const rclcpp::Logger& logger);
    bool broadcastSent() const { return broadcastSent_; }

private:
    bool broadcastSent_{false};
    size_t verifyIndex_{0};
    int64_t lastBroadcastNs_{0}, lastFailureNs_{0};
    std::array<bool, Sts3215Bus::kMaxServos> off_{};
    std::array<uint8_t, Sts3215Bus::kMaxServos> attempts_{};
};

}  // namespace hexapod::hardware
