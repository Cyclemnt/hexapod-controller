#ifndef HEXAPOD_CONTROLLER_LOCOMOTION_ENGINE_NODE_HPP_
#define HEXAPOD_CONTROLLER_LOCOMOTION_ENGINE_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "hexapod_controller/joint_mapping.hpp"
#include "hexapod_controller/simple_odometry.hpp"
#include "hexapod_core/locomotion/locomotion_engine.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace hexapod::controller {

class LocomotionEngineNode : public rclcpp::Node {
public:
    explicit LocomotionEngineNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~LocomotionEngineNode() override = default;

    [[nodiscard]] const core::LocomotionEngine& getEngine() const noexcept { return *engine_; }

private:
    void initParameters();
    void initEngine();
    void initInterfaces();

    void timerCallback();
    [[nodiscard]] bool hasFreshJointFeedback() const noexcept;
    void updateAndPublishOdometry(const rclcpp::Time& stamp, double dt);
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void bodyPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg);

    void handleStandService(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void handleSitService(
        const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void handlePostureService(
        bool toStanding,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    // ROS communications
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr commandPublisher_{};
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPublisher_{};
    std::unique_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster_{};
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSubscriber_{};
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointStatesSubscriber_{};
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuSubscriber_{};
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr bodyPoseSubscriber_{};

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr standService_{};
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr sitService_{};

    rclcpp::TimerBase::SharedPtr timer_{};

    // Configuration parameters
    double controlRateHz_{50.0};
    double cmdVelTimeoutSec_{0.5};
    double jointStateTimeoutSec_{0.25};
    double imuTimeoutSec_{0.25};
    std::string commandTopic_{"/forward_position_controller/commands"};
    std::string cmdVelTopic_{"/cmd_vel"};
    std::string jointStatesTopic_{"/joint_states"};
    std::string imuTopic_{"/imu/data"};
    std::string bodyPoseTopic_{"/hexapod/body_pose_cmd"};
    std::string odomTopic_{"/odom"};
    std::string odomFrameId_{"odom"};
    std::string baseFrameId_{"base_footprint"};
    bool publishOdomTf_{true};

    double sittingHeight_{0.010};
    double standingHeight_{-0.102454};  // tibia straight: -0.102454 (tibia 0 deg: -0.100859)
    double stanceRadius_{0.135};        // tibia straight: 0.135 (tibia 0 deg: 0.1545)
    double standingTransitionTimeSec_{2.5};
    double bodyPoseFilterTauSec_{0.12};
    double minFootSeparation_{0.080};
    bool autoStand_{true};

    std::string gaitType_{"tripod"};
    double cyclePeriodSec_{4.0};
    double dutyFactor_{0.60};
    double stepHeight_{0.030};
    double swingVerticalMarginRatio_{0.15};
    double maxStepRadius_{0.035};
    double probeVelocity_{0.0};
    double maxProbingDist_{0.0};
    double stepHeightBoost_{0.0};

    bool enableContactDetection_{false};
    double effortThreshold_{0.55};
    double criticalEffortThreshold_{0.95};
    double trackingErrorThresholdRad_{0.06};
    double obstacleEffortThreshold_{1.20};

    bool enableTerrainAdaptation_{false};
    double terrainAttitudeDecayTauSec_{2.0};
    double imuWeight_{1.00};
    double maxTiltAngleRad_{0.35};
    double maxComShiftM_{0.035};

    // Runtime state
    std::unique_ptr<core::LocomotionEngine> engine_{};
    UrdfJointMapper jointMapper_{};
    SimpleOdometry odometry_{};
    std_msgs::msg::Float64MultiArray commandMsg_{};
    uint32_t seenJointMask_{0};
    bool startupPosturePending_{true};
    bool firstCommandPublished_{false};
    double latestImuRoll_{0.0};
    double latestImuPitch_{0.0};
    bool hasImu_{false};

    std::chrono::steady_clock::time_point lastJointStateReceivedTime_{};
    std::chrono::steady_clock::time_point lastImuReceivedTime_{};
    rclcpp::Time lastCmdVelTime_{0, 0, RCL_ROS_TIME};
    rclcpp::Time lastTimerCall_{0, 0, RCL_ROS_TIME};
    bool hasReceivedJointStates_{false};
    bool hasReceivedCmdVel_{false};
};

}  // namespace hexapod::controller

#endif  // HEXAPOD_CONTROLLER_LOCOMOTION_ENGINE_NODE_HPP_
