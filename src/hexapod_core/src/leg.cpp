#include "hexapod_core/leg.hpp"

#include <algorithm>
#include <numbers>

namespace hexapod::core {
namespace {
constexpr double kMountRadius = 0.133;
constexpr double kMountZ = 0.017546;
constexpr double kCoxa = 0.045;
constexpr double kFemur = 0.090;
constexpr double kTibiaX = 0.0195;    // foot offset in the tibia frame
constexpr double kTibiaZ = 0.118405;
constexpr JointArray kLimits{1.00, 1.40, 1.40};
constexpr double kPi = std::numbers::pi;
constexpr std::array<double, 6> kMountYaw{kPi / 6.0, kPi / 2.0, 5.0 * kPi / 6.0,
                                          -5.0 * kPi / 6.0, -kPi / 2.0, -kPi / 6.0};
const double kTibia = std::hypot(kTibiaX, kTibiaZ);
const double kTibiaOffset = std::atan2(kTibiaX, kTibiaZ);
const double kMinReach = std::abs(kFemur - kTibia);
const double kMaxReach = kFemur + kTibia;
}  // namespace

Point3D forwardKinematics(const JointArray& q) {
    const double cosSum = std::cos(q[1] + q[2]);
    const double sinSum = std::sin(q[1] + q[2]);
    const double r = kCoxa + kFemur * std::cos(q[1]) + kTibiaX * cosSum + kTibiaZ * sinSum;
    return {r * std::cos(q[0]), r * std::sin(q[0]),
            kFemur * std::sin(q[1]) + kTibiaX * sinSum - kTibiaZ * cosSum};
}

std::optional<JointArray> inverseKinematics(const Point3D& p) {
    const double radial = std::hypot(p.x, p.y) - kCoxa;
    const double distSq = radial * radial + p.z * p.z;
    const double dist = std::sqrt(distSq);
    if (dist > kMaxReach || dist < kMinReach) return std::nullopt;

    const double cosGamma = std::clamp(
        (kFemur * kFemur + kTibia * kTibia - distSq) / (2.0 * kFemur * kTibia), -1.0, 1.0);
    const double gamma = std::acos(cosGamma);
    const double femur = std::atan2(p.z, radial) +
                         std::atan2(kTibia * std::sin(gamma), kFemur - kTibia * cosGamma);
    return JointArray{std::atan2(p.y, p.x), femur, gamma - (kPi / 2.0 + kTibiaOffset)};
}

Leg::Leg(int index)
    : mount_{kMountRadius * std::cos(kMountYaw[index]), kMountRadius * std::sin(kMountYaw[index]), kMountZ},
      cosYaw_(std::cos(kMountYaw[index])),
      sinYaw_(std::sin(kMountYaw[index])) {}

Point3D Leg::legToBody(const Point3D& p) const {
    return {mount_.x + p.x * cosYaw_ - p.y * sinYaw_,
            mount_.y + p.x * sinYaw_ + p.y * cosYaw_,
            mount_.z + p.z};
}

Point3D Leg::bodyToLeg(const Point3D& p) const {
    const Point3D d = p - mount_;
    return {d.x * cosYaw_ + d.y * sinYaw_, -d.x * sinYaw_ + d.y * cosYaw_, d.z};
}

bool Leg::setFootInLegFrame(const Point3D& p) {
    const auto angles = inverseKinematics(p);
    if (!angles) return false;
    bool clamped = false;
    for (int j = 0; j < 3; ++j) {
        target[j] = std::clamp((*angles)[j], -kLimits[j], kLimits[j]);
        clamped |= std::abs(target[j] - (*angles)[j]) > 1e-9;
    }
    targetFootBody_ = legToBody(clamped ? forwardKinematics(target) : p);
    return !clamped;
}

bool Leg::setFoot(const Point3D& footBody) {
    return setFootInLegFrame(bodyToLeg(footBody));
}

bool Leg::commandFoot(const Point3D& footBody) {
    if (setFoot(footBody)) {
        for (int j = 0; j < 3; ++j) {
            if (std::abs(target[j]) >= kLimits[j] - 1e-4) return true;
        }
        return false;
    }
    // Project onto the reachable shell (2 % margin) and retry.
    Point3D p = bodyToLeg(footBody);
    const double rXY = std::hypot(p.x, p.y);
    const double radial = rXY - kCoxa;
    const double dist = std::hypot(radial, p.z);
    const double reach = std::clamp(dist, 1.02 * kMinReach, 0.98 * kMaxReach);
    if (reach != dist) {
        const double scale = dist > 1e-6 ? reach / dist : 0.0;
        const double newRXY = kCoxa + (dist > 1e-6 ? radial * scale : reach);
        if (rXY > 1e-6) {
            p.x *= newRXY / rXY;
            p.y *= newRXY / rXY;
        } else {
            p.x = newRXY;
            p.y = 0.0;
        }
        p.z *= scale;
        setFootInLegFrame(p);
    }
    return true;
}

}  // namespace hexapod::core
