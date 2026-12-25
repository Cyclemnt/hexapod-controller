#ifndef HEXAPOD_CONTROLLER_SIMPLE_ODOMETRY_HPP_
#define HEXAPOD_CONTROLLER_SIMPLE_ODOMETRY_HPP_

#include <array>
#include <cmath>
#include <cstddef>

#include "hexapod_core/math/point_3d.hpp"

namespace hexapod::controller {

// Minimal unweighted 2D rigid-body odometry (TurtleBot-style encoder integration).
// Integrates body motion only from legs that remain in stance across consecutive ticks.
// No IRLS weighting, no step rejection threshold, no velocity filter, and no gyro deadband.
class SimpleOdometry {
public:
    struct State {
        double x{0.0};
        double y{0.0};
        double yaw{0.0};
        double vx{0.0};
        double vy{0.0};
        double wz{0.0};
    };

    void reset() noexcept {
        state_ = State{};
        prevFeetBody_ = {};
        prevStanceMask_.fill(false);
        initialized_ = false;
    }

    // Keeps foot history synced without integrating motion (used outside locomotion).
    void syncFrozen(const std::array<core::Point3D, 6>& feetBodyFrame,
                    const std::array<bool, 6>& stanceMask) noexcept {
        prevFeetBody_ = feetBodyFrame;
        prevStanceMask_ = stanceMask;
        state_.vx = 0.0;
        state_.vy = 0.0;
        state_.wz = 0.0;
        initialized_ = true;
    }

    // Call BEFORE engine_->update() so stanceMask matches the interval that just elapsed.
    void update(double dt,
                const std::array<core::Point3D, 6>& feetBodyFrame,
                const std::array<bool, 6>& stanceMask) noexcept {
        if (!initialized_) {
            prevFeetBody_ = feetBodyFrame;
            prevStanceMask_ = stanceMask;
            initialized_ = true;
            return;
        }
        if (dt <= 1e-6) {
            return;
        }

        // Compute centroids over legs that stayed in stance across both ticks.
        double pMeanX = 0.0;
        double pMeanY = 0.0;
        double qMeanX = 0.0;
        double qMeanY = 0.0;
        size_t count = 0;

        for (size_t i = 0; i < 6; ++i) {
            if (prevStanceMask_[i] && stanceMask[i]) {
                pMeanX += prevFeetBody_[i].x;
                pMeanY += prevFeetBody_[i].y;
                qMeanX += feetBodyFrame[i].x;
                qMeanY += feetBodyFrame[i].y;
                ++count;
            }
        }

        double dtx = 0.0;
        double dty = 0.0;
        double dYaw = 0.0;

        if (count > 0) {
            const double invCount = 1.0 / static_cast<double>(count);
            pMeanX *= invCount;
            pMeanY *= invCount;
            qMeanX *= invCount;
            qMeanY *= invCount;

            if (count >= 2) {
                double num = 0.0;
                double den = 0.0;
                for (size_t i = 0; i < 6; ++i) {
                    if (prevStanceMask_[i] && stanceMask[i]) {
                        const double ux = prevFeetBody_[i].x - pMeanX;
                        const double uy = prevFeetBody_[i].y - pMeanY;
                        const double vx = feetBodyFrame[i].x - qMeanX;
                        const double vy = feetBodyFrame[i].y - qMeanY;
                        // Least-squares 2D rotation solving p = R(dYaw) * q + dt.
                        num += uy * vx - ux * vy;
                        den += ux * vx + uy * vy;
                    }
                }
                if (std::abs(num) > 1e-12 || std::abs(den) > 1e-12) {
                    dYaw = std::atan2(num, den);
                }
            }

            const double cosY = std::cos(dYaw);
            const double sinY = std::sin(dYaw);
            dtx = pMeanX - (cosY * qMeanX - sinY * qMeanY);
            dty = pMeanY - (sinY * qMeanX + cosY * qMeanY);
        }

        // Integrate pose in the odom frame using midpoint heading.
        const double midYaw = state_.yaw + 0.5 * dYaw;
        const double cosM = std::cos(midYaw);
        const double sinM = std::sin(midYaw);
        state_.x += cosM * dtx - sinM * dty;
        state_.y += sinM * dtx + cosM * dty;
        state_.yaw = std::atan2(std::sin(state_.yaw + dYaw), std::cos(state_.yaw + dYaw));

        // Raw body-frame velocities.
        state_.vx = dtx / dt;
        state_.vy = dty / dt;
        state_.wz = dYaw / dt;

        prevFeetBody_ = feetBodyFrame;
        prevStanceMask_ = stanceMask;
    }

    [[nodiscard]] const State& getState() const noexcept { return state_; }

private:
    State state_{};
    std::array<core::Point3D, 6> prevFeetBody_{};
    std::array<bool, 6> prevStanceMask_{};
    bool initialized_{false};
};

}  // namespace hexapod::controller

#endif  // HEXAPOD_CONTROLLER_SIMPLE_ODOMETRY_HPP_
