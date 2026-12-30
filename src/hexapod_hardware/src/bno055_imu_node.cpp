// BNO055 (NDOF fusion mode) over I2C -> /imu/data.
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <numbers>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace hexapod::hardware {
namespace {
using namespace std::chrono_literals;

constexpr uint8_t kRegChipId = 0x00, kChipId = 0xA0;
constexpr uint8_t kRegData = 0x08;  // accel 0x08 .. calibration status 0x35
constexpr uint8_t kRegUnitSel = 0x3B, kRegOprMode = 0x3D, kRegPwrMode = 0x3E;
constexpr uint8_t kModeConfig = 0x00, kModeNdof = 0x0C;

struct Quat {
    double w{1.0}, x{0.0}, y{0.0}, z{0.0};
    Quat conjugate() const { return {w, -x, -y, -z}; }
    Quat operator*(const Quat& b) const {
        return {w * b.w - x * b.x - y * b.y - z * b.z, w * b.x + x * b.w + y * b.z - z * b.y,
                w * b.y - x * b.z + y * b.w + z * b.x, w * b.z + x * b.y - y * b.x + z * b.w};
    }
    static Quat fromRpyDeg(double roll, double pitch, double yaw) {
        const double half = std::numbers::pi / 360.0;
        return Quat{std::cos(yaw * half), 0, 0, std::sin(yaw * half)} *
               Quat{std::cos(pitch * half), 0, std::sin(pitch * half), 0} *
               Quat{std::cos(roll * half), std::sin(roll * half), 0, 0};
    }
};
}  // namespace

class Bno055ImuNode : public rclcpp::Node {
public:
    Bno055ImuNode() : Node("bno055_imu_node") {
        device_ = declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
        address_ = static_cast<uint8_t>(std::clamp<int64_t>(declare_parameter<int64_t>("i2c_address", 0x28), 0, 127));
        frameId_ = declare_parameter<std::string>("frame_id", "base_link");
        double rate = declare_parameter<double>("publish_rate_hz", 100.0);
        if (!std::isfinite(rate) || rate <= 0.0) rate = 100.0;
        const auto rpy = declare_parameter<std::vector<double>>("mount_rpy_deg", {0.0, 0.0, 0.0});
        if (rpy.size() == 3 && std::all_of(rpy.begin(), rpy.end(), [](double v) { return std::isfinite(v); })) {
            mount_ = Quat::fromRpyDeg(rpy[0], rpy[1], rpy[2]);
        } else {
            RCLCPP_WARN(get_logger(), "Invalid 'mount_rpy_deg', using identity.");
        }
        publisher_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", 20);
        tryInitialize();
        timer_ = rclcpp::create_timer(this, get_clock(),
                                      rclcpp::Duration::from_seconds(1.0 / std::max(1.0, rate)),
                                      [this] { onTimer(); });
    }

    ~Bno055ImuNode() override { closeBus(); }

private:
    void closeBus() {
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
        ready_ = false;
    }

    bool writeRegister(uint8_t reg, uint8_t value) {
        const uint8_t data[2]{reg, value};
        ssize_t n;
        do {
            n = ::write(fd_, data, 2);
        } while (n < 0 && errno == EINTR);
        return n == 2;
    }

    bool readRegisters(uint8_t reg, uint8_t* out, uint16_t length) {
        i2c_msg messages[2]{{address_, 0, 1, &reg}, {address_, I2C_M_RD, length, out}};
        i2c_rdwr_ioctl_data data{messages, 2};
        int result;
        do {
            result = ::ioctl(fd_, I2C_RDWR, &data);
        } while (result < 0 && errno == EINTR);
        return result == 2;
    }

    bool initialize() {
        fd_ = ::open(device_.c_str(), O_RDWR | O_CLOEXEC);
        if (fd_ < 0 || ::ioctl(fd_, I2C_SLAVE, address_) < 0) return false;
        uint8_t id = 0;
        if (!readRegisters(kRegChipId, &id, 1) || id != kChipId) return false;
        if (!writeRegister(kRegOprMode, kModeConfig)) return false;
        std::this_thread::sleep_for(25ms);
        if (!writeRegister(kRegPwrMode, 0)) return false;
        std::this_thread::sleep_for(10ms);
        if (!writeRegister(kRegUnitSel, 0) || !writeRegister(kRegOprMode, kModeNdof)) return false;
        std::this_thread::sleep_for(25ms);
        return true;
    }

    void scheduleRetry() {
        nextAttempt_ = std::chrono::steady_clock::now() + retryDelay_;
        retryDelay_ = std::min(retryDelay_ * 2, std::chrono::milliseconds(5000));
    }

    void tryInitialize() {
        if (!initialize()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "BNO055 not available on %s, retrying.",
                                 device_.c_str());
            closeBus();
            scheduleRetry();
            return;
        }
        ready_ = true;
        errors_ = 0;
        retryDelay_ = 500ms;
        RCLCPP_INFO(get_logger(), "BNO055 initialized on %s (0x%02X).", device_.c_str(), address_);
    }

    void onTimer() {
        if (!ready_) {
            if (std::chrono::steady_clock::now() >= nextAttempt_) tryInitialize();
            return;
        }
        std::array<uint8_t, 46> raw{};
        if (!readRegisters(kRegData, raw.data(), raw.size())) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "BNO055 read error.");
            if (++errors_ >= 10) {
                RCLCPP_ERROR(get_logger(), "BNO055 stalled, re-initializing.");
                closeBus();
                retryDelay_ = 500ms;
                scheduleRetry();
            }
            return;
        }
        errors_ = 0;

        // Little endian int16 at a byte offset from kRegData.
        const auto value = [&raw](int offset, double scale) {
            return static_cast<int16_t>(raw[offset] | (raw[offset + 1] << 8)) * scale;
        };
        const auto vector = [&](int offset, double scale) {
            const Quat v{0.0, value(offset, scale), value(offset + 2, scale), value(offset + 4, scale)};
            return mount_ * v * mount_.conjugate();  // sensor -> base frame
        };
        const Quat accel = vector(0, 1.0 / 100.0);
        const Quat gyro = vector(12, std::numbers::pi / 180.0 / 16.0);
        Quat q{value(24, 1.0 / 16384), value(26, 1.0 / 16384), value(28, 1.0 / 16384), value(30, 1.0 / 16384)};
        const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        q = norm > 1e-6 ? Quat{q.w / norm, q.x / norm, q.y / norm, q.z / norm} : Quat{};
        q = q * mount_.conjugate();

        sensor_msgs::msg::Imu msg;
        msg.header.stamp = now();
        msg.header.frame_id = frameId_;
        msg.orientation.w = q.w;
        msg.orientation.x = q.x;
        msg.orientation.y = q.y;
        msg.orientation.z = q.z;
        msg.angular_velocity.x = gyro.x;
        msg.angular_velocity.y = gyro.y;
        msg.angular_velocity.z = gyro.z;
        msg.linear_acceleration.x = accel.x;
        msg.linear_acceleration.y = accel.y;
        msg.linear_acceleration.z = accel.z;

        // Variance from the calibration level (0..3) of the sensor.
        const uint8_t calibration = raw[45];
        const auto diagonal = [](std::array<double, 9>& covariance, int level, std::array<double, 4> variance) {
            covariance[0] = covariance[4] = covariance[8] = variance[level];
        };
        diagonal(msg.orientation_covariance, (calibration >> 6) & 3, {0.5, 0.05, 0.01, 0.0025});
        diagonal(msg.angular_velocity_covariance, (calibration >> 4) & 3, {0.1, 0.01, 0.001, 0.0001});
        diagonal(msg.linear_acceleration_covariance, (calibration >> 2) & 3, {1.0, 0.2, 0.05, 0.01});
        publisher_->publish(msg);
    }

    std::string device_, frameId_;
    uint8_t address_{0x28};
    Quat mount_{};
    int fd_{-1};
    bool ready_{false};
    int errors_{0};
    std::chrono::steady_clock::time_point nextAttempt_{};
    std::chrono::milliseconds retryDelay_{500};
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace hexapod::hardware

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<hexapod::hardware::Bno055ImuNode>());
    rclcpp::shutdown();
    return 0;
}
