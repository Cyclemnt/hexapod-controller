#pragma once
#include "hexapod_core/point_3d.hpp"

namespace hexapod::core {

/// Chassis pose relative to the feet: translation, then yaw * pitch * roll.
struct BodyPose {
    double x{0.0}, y{0.0}, z{0.0};
    double roll{0.0}, pitch{0.0}, yaw{0.0};

    /// World (nominal) foot position -> body frame.
    Point3D applyBodyIk(const Point3D& foot) const {
        Point3D p = foot - Point3D{x, y, z};
        p = rotate(p.x, p.y, -yaw, p.x, p.y, p.z, 2);
        p = rotate(p.z, p.x, -pitch, p.x, p.y, p.z, 1);
        return rotate(p.y, p.z, -roll, p.x, p.y, p.z, 0);
    }

    /// Body frame -> world (nominal); inverse of applyBodyIk.
    Point3D applyBodyFk(const Point3D& foot) const {
        Point3D p = rotate(foot.y, foot.z, roll, foot.x, foot.y, foot.z, 0);
        p = rotate(p.z, p.x, pitch, p.x, p.y, p.z, 1);
        p = rotate(p.x, p.y, yaw, p.x, p.y, p.z, 2);
        return p + Point3D{x, y, z};
    }

private:
    // Rotates the (a, b) plane about `axis` (0 = X, 1 = Y, 2 = Z), keeping the third coordinate.
    static Point3D rotate(double a, double b, double angle, double px, double py, double pz, int axis) {
        const double c = std::cos(angle), s = std::sin(angle);
        const double u = a * c - b * s, v = a * s + b * c;
        if (axis == 0) return {px, u, v};
        if (axis == 1) return {v, py, u};
        return {u, v, pz};
    }
};

}  // namespace hexapod::core
