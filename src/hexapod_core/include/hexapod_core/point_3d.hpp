#pragma once
#include <cmath>

namespace hexapod::core {

struct Point3D {
    double x{0.0}, y{0.0}, z{0.0};

    Point3D operator+(const Point3D& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Point3D operator-(const Point3D& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Point3D operator-() const { return {-x, -y, -z}; }
    Point3D operator*(double s) const { return {x * s, y * s, z * s}; }
    Point3D& operator+=(const Point3D& o) { return *this = *this + o; }
    Point3D cross(const Point3D& o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
    double norm() const { return std::sqrt(x * x + y * y + z * z); }
};

}  // namespace hexapod::core
