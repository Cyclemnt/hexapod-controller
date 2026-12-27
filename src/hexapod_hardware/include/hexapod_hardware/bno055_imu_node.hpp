#ifndef HEXAPOD_HARDWARE_BNO055_IMU_NODE_HPP_
#define HEXAPOD_HARDWARE_BNO055_IMU_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <string>

#include "hexapod_hardware/bno055_driver.hpp"
#include "hexapod_hardware/posix_i2c_bus.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace hexapod::hardware {

// ROS 2 node publishing sensor_msgs/msg/Imu on /imu/data from a Bosch BNO055 I2C IMU.
class Bno055ImuNode final : public rclcpp::Node {
public:
    explicit Bno055ImuNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    static constexpr std::chrono::milliseconds kInitialRetryDelay{500};
    static constexpr std::chrono::milliseconds kMaxRetryDelay{5000};

    struct Quat {
        double w{1.0};
        double x{0.0};
        double y{0.0};
        double z{0.0};
    };

    void timerCallback();
    void tryInitializeSensor();
    void scheduleInitRetry() noexcept;
    static Quat rpyDegToQuat(double rollDeg, double pitchDeg, double yawDeg) noexcept;
    static Quat multiplyQuat(const Quat& a, const Quat& b) noexcept;
    static void rotateVectorByQuat(const Quat& q, double vx, double vy, double vz,
                                   double& ox, double& oy, double& oz) noexcept;
    static double calibToVariance(uint8_t calibLevel, double v3, double v2, double v1, double v0) noexcept;

    PosixI2cBus i2cBus_{};
    Bno055Driver driver_{i2cBus_};

    std::string i2cDevice_{"/dev/i2c-1"};
    uint8_t i2cAddress_{Bno055Driver::kDefaultAddress};
    std::string frameId_{"base_link"};
    double publishRateHz_{100.0};
    Quat mountQuat_{1.0, 0.0, 0.0, 0.0};

    bool sensorReady_{false};
    uint32_t consecutiveErrors_{0};
    std::chrono::steady_clock::time_point nextInitAttempt_{};
    std::chrono::milliseconds retryDelay_{kInitialRetryDelay};

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imuPublisher_{};
    rclcpp::TimerBase::SharedPtr timer_{};
};

}  // namespace hexapod::hardware

#endif  // HEXAPOD_HARDWARE_BNO055_IMU_NODE_HPP_
