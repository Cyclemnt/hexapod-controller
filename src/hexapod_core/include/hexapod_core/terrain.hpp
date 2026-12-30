#pragma once
#include <optional>
#include <span>
#include "hexapod_core/point_3d.hpp"

namespace hexapod::core {

/// Least squares plane z = a*x + b*y + c through the feet.
struct Plane {
    double a, b, c;
    double confidence;  ///< 1 = perfectly planar, -> 0 when the feet do not fit a plane
};

inline std::optional<Plane> fitPlane(std::span<const Point3D> feet) {
    if (feet.size() < 3) return std::nullopt;
    const double n = static_cast<double>(feet.size());
    double sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0;
    for (const auto& p : feet) {
        sx += p.x;
        sy += p.y;
        sz += p.z;
        sxx += p.x * p.x;
        syy += p.y * p.y;
        sxy += p.x * p.y;
        sxz += p.x * p.z;
        syz += p.y * p.z;
    }
    const double m00 = syy * n - sy * sy;
    const double m01 = sxy * n - sx * sy;
    const double m02 = sxy * sy - syy * sx;
    const double det = sxx * m00 - sxy * m01 + sx * m02;  // Cramer's rule
    if (std::abs(det) < 1e-9) return std::nullopt;

    Plane plane{};
    plane.a = (sxz * m00 - sxy * (syz * n - sz * sy) + sx * (syz * sy - syy * sz)) / det;
    plane.b = (sxx * (syz * n - sz * sy) - sxz * m01 + sx * (sxy * sz - syz * sx)) / det;
    plane.c = (sxx * (syy * sz - syz * sy) - sxy * (sxy * sz - sx * syz) + sxz * (sxy * sy - syy * sx)) / det;

    double sumSq = 0.0;
    for (const auto& p : feet) {
        const double error = plane.a * p.x + plane.b * p.y + plane.c - p.z;
        sumSq += error * error;
    }
    const double ratio = std::sqrt(sumSq / n) / 0.006;  // residual scale (m)
    plane.confidence = std::exp(-(ratio * ratio));
    return plane;
}

}  // namespace hexapod::core
