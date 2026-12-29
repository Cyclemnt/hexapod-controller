#include "hexapod_hardware/bno055_imu_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <vector>

namespace hexapod::hardware {

Bno055ImuNode::Bno055ImuNode(const rclcpp::NodeOptions& options)
    : Node("bno055_imu_node", options) {
    i2cDevice_ = declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
    const int addrParam = declare_parameter<int>("i2c_address", static_cast<int>(Bno055Driver::kDefaultAddress));
    if (addrParam < 0 || addrParam > 127) {
        const int clampedAddr = std::clamp(addrParam, 0, 127);
        RCLCPP_WARN(
            get_logger(),
            "Parameter 'i2c_address' (%d) out of 7-bit range [0, 127]; clamped to %d (0x%02X).",
            addrParam, clampedAddr, static_cast<unsigned int>(clampedAddr));
        i2cAddress_ = static_cast<uint8_t>(clampedAddr);
    } else {
        i2cAddress_ = static_cast<uint8_t>(addrParam);
    }
    frameId_ = declare_parameter<std::string>("frame_id", "base_link");
    const double rawRate = declare_parameter<double>("publish_rate_hz", 100.0);
    if (!std::isfinite(rawRate) || rawRate <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "Invalid parameter 'publish_rate_hz' (%f); expected finite value > 0, using 100.0 Hz.",
            rawRate);
        publishRateHz_ = 100.0;
    } else if (rawRate < 1.0) {
        RCLCPP_WARN(
            get_logger(),
            "Parameter 'publish_rate_hz' (%.3f) below minimum 1.0 Hz; clamping to 1.0 Hz.",
            rawRate);
        publishRateHz_ = 1.0;
    } else {
        publishRateHz_ = rawRate;
    }

    const auto mountRpy = declare_parameter<std::vector<double>>("mount_rpy_deg", {0.0, 0.0, 0.0});
    if (mountRpy.size() < 3) {
        RCLCPP_WARN(
            get_logger(),
            "Parameter 'mount_rpy_deg' has %zu element(s) (expected 3); ignoring and keeping identity rotation.",
            mountRpy.size());
    } else if (!std::isfinite(mountRpy[0]) || !std::isfinite(mountRpy[1]) || !std::isfinite(mountRpy[2])) {
        RCLCPP_WARN(
            get_logger(),
            "Parameter 'mount_rpy_deg' contains non-finite value(s); ignoring and keeping identity rotation.");
    } else {
        if (mountRpy.size() > 3) {
            RCLCPP_WARN(
                get_logger(),
                "Parameter 'mount_rpy_deg' has %zu elements (expected 3); using the first 3 [roll, pitch, yaw].",
                mountRpy.size());
        }
        mountQuat_ = rpyDegToQuat(mountRpy[0], mountRpy[1], mountRpy[2]);
    }

    imuPublisher_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 20);
    tryInitializeSensor();

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / std::max(1.0, publishRateHz_)));
    timer_ = rclcpp::create_timer(this, get_clock(), period, [this]() { timerCallback(); });
}

void Bno055ImuNode::scheduleInitRetry() noexcept {
    nextInitAttempt_ = std::chrono::steady_clock::now() + retryDelay_;
    retryDelay_ = std::min(retryDelay_ * 2, kMaxRetryDelay);
}

void Bno055ImuNode::tryInitializeSensor() {
    if (!i2cBus_.isOpen() && !i2cBus_.open(i2cDevice_, i2cAddress_)) {
        const double delaySec = static_cast<double>(retryDelay_.count()) / 1000.0;
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Unable to open I2C device '%s' at 0x%02X (retrying in %.1f s).",
            i2cDevice_.c_str(), i2cAddress_, delaySec);
        sensorReady_ = false;
        scheduleInitRetry();
        return;
    }

    if (!driver_.initialize()) {
        const double delaySec = static_cast<double>(retryDelay_.count()) / 1000.0;
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "BNO055 initialization failed on '%s' (0x%02X, retrying in %.1f s).",
            i2cDevice_.c_str(), i2cAddress_, delaySec);
        i2cBus_.close();
        sensorReady_ = false;
        scheduleInitRetry();
        return;
    }

    sensorReady_ = true;
    consecutiveErrors_ = 0;
    retryDelay_ = kInitialRetryDelay;
    RCLCPP_INFO(get_logger(), "BNO055 IMU initialized on '%s' (0x%02X) at %.1f Hz (frame: %s).",
                i2cDevice_.c_str(), i2cAddress_, publishRateHz_, frameId_.c_str());
}

void Bno055ImuNode::timerCallback() {
    if (!sensorReady_) {
        if (std::chrono::steady_clock::now() < nextInitAttempt_) {
            return;
        }
        tryInitializeSensor();
        return;
    }

    Bno055Sample sample{};
    if (!driver_.readSample(sample)) {
        ++consecutiveErrors_;
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Transient I2C read error from BNO055 (consecutive=%u).", consecutiveErrors_);
        if (consecutiveErrors_ >= 10) {
            RCLCPP_ERROR(get_logger(), "BNO055 stalled; attempting I2C bus re-initialization.");
            i2cBus_.close();
            sensorReady_ = false;
            consecutiveErrors_ = 0;
            retryDelay_ = kInitialRetryDelay;
            scheduleInitRetry();
        }
        return;
    }
    consecutiveErrors_ = 0;

    // Apply optional mounting rotation: q_base = q_sensor * q_mount^-1, v_base = q_mount * v_sensor * q_mount^-1
    const Quat qMountInv{mountQuat_.w, -mountQuat_.x, -mountQuat_.y, -mountQuat_.z};
    const Quat qOut = multiplyQuat(Quat{sample.qw, sample.qx, sample.qy, sample.qz}, qMountInv);

    double gx = 0.0, gy = 0.0, gz = 0.0;
    rotateVectorByQuat(mountQuat_, sample.gx, sample.gy, sample.gz, gx, gy, gz);

    double ax = 0.0, ay = 0.0, az = 0.0;
    rotateVectorByQuat(mountQuat_, sample.ax, sample.ay, sample.az, ax, ay, az);

    sensor_msgs::msg::Imu msg;
    msg.header.stamp = now();
    msg.header.frame_id = frameId_;

    msg.orientation.w = qOut.w;
    msg.orientation.x = qOut.x;
    msg.orientation.y = qOut.y;
    msg.orientation.z = qOut.z;

    msg.angular_velocity.x = gx;
    msg.angular_velocity.y = gy;
    msg.angular_velocity.z = gz;

    msg.linear_acceleration.x = ax;
    msg.linear_acceleration.y = ay;
    msg.linear_acceleration.z = az;

    const double oriVar = calibToVariance(sample.calib.sys, 0.0025, 0.01, 0.05, 0.5);
    const double gyrVar = calibToVariance(sample.calib.gyr, 0.0001, 0.001, 0.01, 0.1);
    const double accVar = calibToVariance(sample.calib.acc, 0.01, 0.05, 0.2, 1.0);

    msg.orientation_covariance = {
        oriVar, 0.0, 0.0,
        0.0, oriVar, 0.0,
        0.0, 0.0, oriVar
    };
    msg.angular_velocity_covariance = {
        gyrVar, 0.0, 0.0,
        0.0, gyrVar, 0.0,
        0.0, 0.0, gyrVar
    };
    msg.linear_acceleration_covariance = {
        accVar, 0.0, 0.0,
        0.0, accVar, 0.0,
        0.0, 0.0, accVar
    };

    imuPublisher_->publish(msg);
}

Bno055ImuNode::Quat Bno055ImuNode::rpyDegToQuat(double rollDeg, double pitchDeg, double yawDeg) noexcept {
    constexpr double kDegToRad = std::numbers::pi / 180.0;
    const double r = rollDeg * kDegToRad * 0.5;
    const double p = pitchDeg * kDegToRad * 0.5;
    const double y = yawDeg * kDegToRad * 0.5;

    const double cr = std::cos(r), sr = std::sin(r);
    const double cp = std::cos(p), sp = std::sin(p);
    const double cy = std::cos(y), sy = std::sin(y);

    return Quat{
        .w = cr * cp * cy + sr * sp * sy,
        .x = sr * cp * cy - cr * sp * sy,
        .y = cr * sp * cy + sr * cp * sy,
        .z = cr * cp * sy - sr * sp * cy
    };
}

Bno055ImuNode::Quat Bno055ImuNode::multiplyQuat(const Quat& a, const Quat& b) noexcept {
    return Quat{
        .w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        .x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        .y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        .z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

void Bno055ImuNode::rotateVectorByQuat(const Quat& q, double vx, double vy, double vz,
                                       double& ox, double& oy, double& oz) noexcept {
    const Quat v{0.0, vx, vy, vz};
    const Quat qConj{q.w, -q.x, -q.y, -q.z};
    const Quat res = multiplyQuat(multiplyQuat(q, v), qConj);
    ox = res.x;
    oy = res.y;
    oz = res.z;
}

double Bno055ImuNode::calibToVariance(uint8_t calibLevel, double v3, double v2, double v1, double v0) noexcept {
    switch (calibLevel) {
        case 3:
            return v3;
        case 2:
            return v2;
        case 1:
            return v1;
        default:
            return v0;
    }
}

}  // namespace hexapod::hardware
