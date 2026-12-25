#ifndef HEXAPOD_CORE_ROBOT_HEXAPOD_GEOMETRY_HPP_
#define HEXAPOD_CORE_ROBOT_HEXAPOD_GEOMETRY_HPP_

#include <array>
#include <cstdint>
#include <numbers>

#include "hexapod_core/kinematics/joint_types.hpp"
#include "hexapod_core/robot/leg_mounting.hpp"

namespace hexapod::core {

enum class LegId : uint8_t {
    kFrontLeft = 0,
    kMiddleLeft = 1,
    kRearLeft = 2,
    kRearRight = 3,
    kMiddleRight = 4,
    kFrontRight = 5
};

class HexapodGeometry {
public:
    // Chassis and link physical dimensions in meters
    static constexpr double kChassisRadius{0.133};   // Distance center to coxa joint (133 mm)
    static constexpr double kCoxaMountZ{0.017546};   // Height of coxa joint above base_link (17.546 mm)
    static constexpr double kCoxaLength{0.045};      // 45 mm
    static constexpr double kFemurLength{0.090};     // 90 mm
    static constexpr double kTibiaFootZ{0.118405};  // 118.405 mm
    static constexpr double kTibiaFootX{0.0195};   // 19.5 mm
    static constexpr double kFootRadius{0.005};      // 5 mm

    // Software joint limits (strictly inside URDF/hardware limits: coxa +-1.10, femur/tibia +-1.57)
    static constexpr double kCoxaLimitRad{1.00};     // ~57.3 deg (hardware: 1.10 rad)
    static constexpr double kFemurLimitRad{1.40};    // ~80.2 deg (hardware: 1.57 rad)
    static constexpr double kTibiaLimitRad{1.40};    // ~80.2 deg (hardware: 1.57 rad)

    // Angles of leg mounting vertices relative to body frame center (radians)
    // Front of the robot (camera) is at 0 degrees, midpoint of the front edge.
    static constexpr double kAngleFrontLeft{std::numbers::pi / 6.0};         // +30 deg
    static constexpr double kAngleMiddleLeft{std::numbers::pi / 2.0};        // +90 deg
    static constexpr double kAngleRearLeft{5.0 * std::numbers::pi / 6.0};    // +150 deg
    static constexpr double kAngleRearRight{-5.0 * std::numbers::pi / 6.0};  // -150 deg
    static constexpr double kAngleMiddleRight{-std::numbers::pi / 2.0};      // -90 deg
    static constexpr double kAngleFrontRight{-std::numbers::pi / 6.0};       // -30 deg

    [[nodiscard]] static constexpr LegDimensions getDefaultLegDimensions() noexcept {
        return LegDimensions{
            .coxaLength = kCoxaLength,
            .femurLength = kFemurLength,
            .tibiaFootZ = kTibiaFootZ,
            .tibiaFootX = kTibiaFootX
        };
    }

    [[nodiscard]] static LegMounting getLegMounting(LegId legId) noexcept;
    [[nodiscard]] static LegMounting getLegMountingByIndex(uint8_t legIndex) noexcept;
    [[nodiscard]] static std::array<LegMounting, 6> getAllLegMountings() noexcept;
};

}  // namespace hexapod::core

#endif  // HEXAPOD_CORE_ROBOT_HEXAPOD_GEOMETRY_HPP_

