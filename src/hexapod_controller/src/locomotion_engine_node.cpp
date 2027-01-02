// ROS 2 wrapper around core::LocomotionEngine: topics in, 18 joint commands + odometry out.
#include <algorithm>
#include <chrono>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "hexapod_controller/simple_odometry.hpp"
#include "hexapod_core/locomotion_engine.hpp"

namespace hexapod::controller {
namespace {

constexpr uint32_t kAllJoints = (1u << 18) - 1u;
using SteadyClock = std::chrono::steady_clock;

struct Euler {
    double roll, pitch, yaw;
};

/// Returns false for a non finite or null quaternion.
bool toEuler(const geometry_msgs::msg::Quaternion& q, Euler& out) {
    const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!std::isfinite(norm) || norm < 1e-6) return false;
    const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
    out.roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    out.pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
    out.yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    return true;
}

/// Index 0..17 of "leg_<0-5>_<coxa|femur|tibia>_joint", or -1.
int jointIndex(const std::string& name) {
    static const auto names = [] {
        std::array<std::string, 18> out;
        const char* parts[] = {"coxa", "femur", "tibia"};
        for (int i = 0; i < 18; ++i) out[i] = "leg_" + std::to_string(i / 3) + "_" + parts[i % 3] + "_joint";
        return out;
    }();
    const auto it = std::find(names.begin(), names.end(), name);
    return it == names.end() ? -1 : static_cast<int>(it - names.begin());
}

}  // namespace

class LocomotionEngineNode : public rclcpp::Node {
public:
    LocomotionEngineNode() : Node("locomotion_engine_node") {
        engine_ = std::make_unique<core::LocomotionEngine>(loadConfig());
        createInterfaces();
    }

private:
    template <typename T>
    void param(const char* name, T& value) {
        value = declare_parameter<T>(name, value);
    }

    template <size_t N>
    void param(const char* name, std::array<double, N>& value) {
        const auto v = declare_parameter<std::vector<double>>(name, {value.begin(), value.end()});
        if (v.size() == N) {
            std::copy(v.begin(), v.end(), value.begin());
        } else {
            RCLCPP_WARN(get_logger(), "Parameter '%s' needs %zu values, keeping the default.", name, N);
        }
    }

    void positiveParam(const char* name, double& value) {
        const double fallback = value;
        param(name, value);
        if (!std::isfinite(value) || value <= 0.0) {
            RCLCPP_WARN(get_logger(), "Parameter '%s' must be > 0, using %.3f.", name, fallback);
            value = fallback;
        }
    }

    core::Config loadConfig() {
        core::Config c;
        param("sitting_height", c.sittingHeight);
        param("standing_height", c.standingHeight);
        param("stance_radius", c.stanceRadius);
        positiveParam("standing_transition_time_sec", c.standingTransitionTimeSec);
        param("body_pose_filter_tau_sec", c.bodyPoseFilterTauSec);
        param("min_foot_separation", c.minFootSeparation);

        std::string gait = declare_parameter<std::string>("gait_type", "tripod");
        double duty = 0.50;  // minimum stance share for the legs never lifted together to stay down
        if (gait == "quadruped") {
            duty = 2.0 / 3.0;
            c.phaseOffsets = {0.0, 2.0 / 3.0, 1.0 / 3.0, 0.0, 2.0 / 3.0, 1.0 / 3.0};
        } else if (gait == "wave") {
            duty = 5.0 / 6.0;
            c.phaseOffsets = {2.0 / 6.0, 1.0 / 6.0, 0.0, 3.0 / 6.0, 4.0 / 6.0, 5.0 / 6.0};
        } else if (gait != "tripod") {
            RCLCPP_WARN(get_logger(), "Unknown gait_type '%s', using tripod.", gait.c_str());
        }
        const double requestedDuty = declare_parameter<double>("duty_factor", c.dutyFactor);
        c.dutyFactor = std::max(requestedDuty, duty);  // below the gait minimum, too many legs lift at once
        if (requestedDuty > 0.0 && requestedDuty < duty) {
            RCLCPP_WARN(get_logger(), "duty_factor %.2f is too low for gait '%s', using %.2f.", requestedDuty,
                        gait.c_str(), duty);
        }
        positiveParam("cycle_period_sec", c.cyclePeriodSec);
        param("max_step_radius", c.maxStepRadius);

        param("step_height", c.stepHeight);
        param("swing_vertical_margin_ratio", c.swingVerticalMarginRatio);
        param("probe_velocity", c.probeVelocity);
        param("max_probing_distance", c.maxProbingDistance);
        param("step_height_boost", c.stepHeightBoost);

        param("enable_contact_detection", c.enableContactDetection);
        param("contact_model.coxa_offsets", c.coxaOffsets);
        param("contact_model.femur_offsets", c.femurOffsets);
        param("contact_model.coxa_slopes", c.coxaSlopes);
        param("contact_model.femur_slopes", c.femurSlopes);
        param("contact_model.friction_width", c.frictionWidth);
        param("contact_model.femur_threshold", c.femurContactThreshold);
        param("contact_model.coxa_threshold", c.coxaObstacleThreshold);
        param("contact_model.femur_free_threshold", c.femurFreeThreshold);
        param("contact_model.debounce_samples", c.contactDebounceSamples);
        param("contact_model.tracking_delay_sec", c.trackingDelaySec);
        param("contact_model.touchdown_window", c.touchdownWindow);
        param("contact_model.obstacle_window", c.obstacleWindow);

        param("enable_terrain_adaptation", c.enableTerrainAdaptation);
        param("terrain_attitude_decay_tau_sec", c.terrainAttitudeDecayTauSec);
        param("imu_weight", c.imuWeight);
        param("max_tilt_angle_rad", c.maxTiltAngleRad);
        param("max_com_shift_m", c.maxComShiftM);
        return c;
    }

    void createInterfaces() {
        param("control_rate_hz", controlRateHz_);
        if (!std::isfinite(controlRateHz_) || controlRateHz_ <= 0.0) controlRateHz_ = 50.0;
        positiveParam("cmd_vel_timeout_sec", cmdVelTimeoutSec_);
        positiveParam("joint_state_timeout_sec", jointStateTimeoutSec_);
        positiveParam("imu_timeout_sec", imuTimeoutSec_);
        param("auto_stand", autoStand_);
        param("odom_frame_id", odomFrameId_);
        param("base_frame_id", baseFrameId_);
        const char* multipliers[] = {"joint_mapping.coxa_multiplier", "joint_mapping.femur_multiplier",
                                     "joint_mapping.tibia_multiplier"};
        for (int j = 0; j < 3; ++j) {
            sign_[j] = declare_parameter<double>(multipliers[j], sign_[j]) < 0.0 ? -1.0 : 1.0;
        }
        const auto topic = [this](const char* name, const char* fallback) {
            return declare_parameter<std::string>(name, fallback);
        };

        commandPub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            topic("command_topic", "/forward_position_controller/commands"), 10);
        odomPub_ = create_publisher<nav_msgs::msg::Odometry>(topic("odom_topic", "/odom"), 20);
        if (declare_parameter<bool>("publish_odom_tf", true)) {
            tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        }
        cmdVelSub_ = create_subscription<geometry_msgs::msg::Twist>(
            topic("cmd_vel_topic", "/cmd_vel"), 10,
            [this](const geometry_msgs::msg::Twist& msg) { onCmdVel(msg); });
        jointSub_ = create_subscription<sensor_msgs::msg::JointState>(
            topic("joint_states_topic", "/joint_states"), rclcpp::QoS(10),  // every sample counts
            [this](const sensor_msgs::msg::JointState& msg) { onJointStates(msg); });
        imuSub_ = create_subscription<sensor_msgs::msg::Imu>(
            topic("imu_topic", "/imu/data"), rclcpp::QoS(1),
            [this](const sensor_msgs::msg::Imu& msg) { onImu(msg); });
        poseSub_ = create_subscription<geometry_msgs::msg::Pose>(
            topic("body_pose_topic", "/hexapod/body_pose_cmd"), 10,
            [this](const geometry_msgs::msg::Pose& msg) { onBodyPose(msg); });

        using Trigger = std_srvs::srv::Trigger;
        standSrv_ = create_service<Trigger>(
            "/hexapod/stand", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
                onPosture(true, *res);
            });
        sitSrv_ = create_service<Trigger>(
            "/hexapod/sit", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
                onPosture(false, *res);
            });

        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / std::max(1.0, controlRateHz_)));
        timer_ = rclcpp::create_timer(this, get_clock(), period, [this] { onTimer(); });
    }

    static bool isFresh(SteadyClock::time_point stamp, double timeoutSec) {
        return SteadyClock::now() - stamp <= std::chrono::duration<double>(timeoutSec);
    }

    bool hasFreshFeedback() const {
        return seenJoints_ == kAllJoints && isFresh(jointStamp_, jointStateTimeoutSec_);
    }

    void onTimer() {
        if (hasImu_ && !isFresh(imuStamp_, imuTimeoutSec_)) {
            hasImu_ = false;
            engine_->setImuOrientation(0.0, 0.0, false);
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "IMU timed out.");
        }

        const auto time = now();
        const bool hasPrevious = lastTimer_.nanoseconds() > 0;
        const double dt = hasPrevious ? (time - lastTimer_).seconds() : 1.0 / std::max(1.0, controlRateHz_);
        lastTimer_ = time;
        if (hasPrevious && dt < 0.0) odometry_.reset();

        const bool fresh = hasFreshFeedback();
        engine_->setJointFeedbackValid(fresh);
        if (!fresh) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Waiting for all 18 joints (seen mask 0x%05X); holding output.", seenJoints_);
            return;
        }
        if (posturePending_) {
            posturePending_ = false;
            engine_->startPosture(autoStand_);
            odometry_.reset();
        }

        const bool first = !published_;
        if (first || !hasPrevious) {
            publishOdometry(time, 0.0);
        } else if (dt > 0.0) {
            publishOdometry(time, dt);
        }

        if (hasCmdVel_) {
            const double age = (time - cmdVelStamp_).seconds();
            if (age > cmdVelTimeoutSec_ || age < 0.0) {
                engine_->setVelocityCommand({}, {});
                hasCmdVel_ = false;
            }
        }

        engine_->update((first || dt <= 0.0) ? 0.0 : std::min(dt, 0.100));

        std_msgs::msg::Float64MultiArray command;
        command.data.resize(18);
        for (int i = 0; i < 18; ++i) command.data[i] = sign_[i % 3] * engine_->leg(i / 3).target[i % 3];
        commandPub_->publish(command);
        published_ = true;
    }

    void publishOdometry(const rclcpp::Time& stamp, double dt) {
        const core::BodyPose tilt{.roll = hasImu_ ? imu_.roll : 0.0, .pitch = hasImu_ ? imu_.pitch : 0.0};
        std::array<core::Point3D, 6> feet{};
        std::array<bool, 6> stance{};
        for (int i = 0; i < 6; ++i) {
            const core::Point3D foot = engine_->leg(i).currentFoot();
            feet[i] = hasImu_ ? tilt.applyBodyFk(foot) : foot;
            stance[i] = engine_->isLegInStance(i);
        }
        if (engine_->isLocomoting()) {
            odometry_.update(dt, feet, stance);
        } else {
            odometry_.syncFrozen(feet, stance);
        }
        const auto& state = odometry_.getState();

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = odomFrameId_;
        odom.child_frame_id = baseFrameId_;
        odom.pose.pose.position.x = state.x;
        odom.pose.pose.position.y = state.y;
        odom.pose.pose.orientation.z = std::sin(0.5 * state.yaw);
        odom.pose.pose.orientation.w = std::cos(0.5 * state.yaw);
        odom.pose.covariance[0] = odom.pose.covariance[7] = 1e-3;
        odom.pose.covariance[35] = 1e-2;
        odom.twist.twist.linear.x = state.vx;
        odom.twist.twist.linear.y = state.vy;
        odom.twist.twist.angular.z = state.wz;
        odom.twist.covariance[0] = odom.twist.covariance[7] = 1e-2;
        odom.twist.covariance[35] = 1e-1;
        odomPub_->publish(odom);

        if (tf_) {
            geometry_msgs::msg::TransformStamped tf;
            tf.header = odom.header;
            tf.child_frame_id = baseFrameId_;
            tf.transform.translation.x = state.x;
            tf.transform.translation.y = state.y;
            tf.transform.rotation = odom.pose.pose.orientation;
            tf_->sendTransform(tf);
        }
    }

    void onCmdVel(const geometry_msgs::msg::Twist& msg) {
        if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.linear.y) || !std::isfinite(msg.angular.z)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected non finite velocity.");
            return;
        }
        cmdVelStamp_ = now();
        hasCmdVel_ = true;
        engine_->setVelocityCommand({msg.linear.x, msg.linear.y, 0.0}, {0.0, 0.0, msg.angular.z});
    }

    void onJointStates(const sensor_msgs::msg::JointState& msg) {
        jointStamp_ = SteadyClock::now();
        seenJoints_ = 0;
        const size_t n = msg.name.size();
        if (msg.position.size() != n) return;
        const bool hasVelocity = msg.velocity.size() == n;
        const bool hasEffort = msg.effort.size() == n;
        for (size_t i = 0; i < n; ++i) {
            const int index = jointIndex(msg.name[i]);
            // The hardware interface publishes NaN velocity/effort when a servo stops answering.
            if (index < 0 || !std::isfinite(msg.position[i]) ||
                (hasVelocity && !std::isfinite(msg.velocity[i])) ||
                (hasEffort && !std::isfinite(msg.effort[i]))) {
                continue;
            }
            core::Leg& leg = engine_->leg(index / 3);
            leg.position[index % 3] = sign_[index % 3] * msg.position[i];
            leg.effort[index % 3] = hasEffort ? sign_[index % 3] * msg.effort[i] : 0.0;
            seenJoints_ |= 1u << index;
        }
        if (seenJoints_ == kAllJoints && hasEffort) {
            engine_->addJointSample(rclcpp::Time(msg.header.stamp).seconds());
        }
    }

    void onImu(const sensor_msgs::msg::Imu& msg) {
        Euler e;
        if (!toEuler(msg.orientation, e)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected invalid IMU orientation.");
            return;
        }
        imu_ = e;
        imuStamp_ = SteadyClock::now();
        hasImu_ = true;
        engine_->setImuOrientation(e.roll, e.pitch, true);
    }

    void onBodyPose(const geometry_msgs::msg::Pose& msg) {
        const auto& p = msg.position;
        Euler e;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !toEuler(msg.orientation, e)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected invalid body pose.");
            return;
        }
        engine_->setBodyPoseCommand({std::clamp(p.x, -0.050, 0.050), std::clamp(p.y, -0.050, 0.050),
                                     std::clamp(p.z, -0.040, 0.040), std::clamp(e.roll, -0.35, 0.35),
                                     std::clamp(e.pitch, -0.35, 0.35), std::clamp(e.yaw, -0.40, 0.40)});
    }

    void onPosture(bool stand, std_srvs::srv::Trigger::Response& res) {
        const auto reply = [&](bool success, const char* message) {
            res.success = success;
            res.message = message;
            RCLCPP_INFO(get_logger(), "%s: %s", stand ? "stand" : "sit", message);
        };
        if (!hasFreshFeedback()) return reply(false, "Waiting for fresh feedback from all 18 joints.");
        if (engine_->isLocomoting()) return reply(false, "Robot is walking. Stop it first.");
        if (engine_->isTransitioning()) return reply(false, "A posture transition is already in progress.");

        engine_->setJointFeedbackValid(true);
        if (posturePending_) {
            posturePending_ = false;
            odometry_.reset();
            engine_->startPosture(stand);
        } else if (stand ? engine_->isStanding() : engine_->isSitting()) {
            return reply(false, "Already in this posture.");
        } else {
            engine_->requestPosture(stand);
        }
        reply(true, engine_->isTransitioning() ? "Transition started." : "Posture already reached.");
    }

    std::unique_ptr<core::LocomotionEngine> engine_;
    SimpleOdometry odometry_;

    double controlRateHz_{50.0};
    double cmdVelTimeoutSec_{0.5};
    double jointStateTimeoutSec_{0.25};
    double imuTimeoutSec_{0.25};
    bool autoStand_{true};
    std::string odomFrameId_{"odom"};
    std::string baseFrameId_{"base_footprint"};
    std::array<double, 3> sign_{-1.0, 1.0, -1.0};  ///< Kinematics <-> URDF, per joint

    uint32_t seenJoints_{0};
    bool posturePending_{true};
    bool published_{false};
    bool hasImu_{false};
    bool hasCmdVel_{false};
    Euler imu_{};
    SteadyClock::time_point jointStamp_{}, imuStamp_{};
    rclcpp::Time cmdVelStamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time lastTimer_{0, 0, RCL_ROS_TIME};

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr commandPub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr poseSub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr standSrv_, sitSrv_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace hexapod::controller

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<hexapod::controller::LocomotionEngineNode>());
    rclcpp::shutdown();
    return 0;
}
