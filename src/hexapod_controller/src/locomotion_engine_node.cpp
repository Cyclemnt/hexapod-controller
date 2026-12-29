#include "hexapod_controller/locomotion_engine_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace hexapod::controller {

namespace {

void quaternionToEuler(double qx, double qy, double qz, double qw, double& roll, double& pitch, double& yaw) noexcept {
    const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
    const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0 * (qw * qy - qz * qx);
    if (std::abs(sinp) >= 1.0) {
        pitch = std::copysign(std::numbers::pi / 2.0, sinp);
    } else {
        pitch = std::asin(sinp);
    }

    const double siny_cosp = 2.0 * (qw * qz + qx * qy);
    const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    yaw = std::atan2(siny_cosp, cosy_cosp);
}

bool extractValidatedEuler(const geometry_msgs::msg::Quaternion& q,
                           double& roll, double& pitch, double& yaw,
                           const char*& errorReason) noexcept {
    if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z) || !std::isfinite(q.w)) {
        errorReason = "NaN or Inf orientation values";
        return false;
    }

    const double qNormSq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    const double qNorm = std::sqrt(qNormSq);
    if (!std::isfinite(qNorm) || qNorm < 1e-6) {
        errorReason = "zero or invalid quaternion norm";
        return false;
    }

    quaternionToEuler(q.x / qNorm, q.y / qNorm, q.z / qNorm, q.w / qNorm,
                      roll, pitch, yaw);
    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
        errorReason = "computed Euler angles are not finite";
        return false;
    }
    return true;
}

constexpr uint32_t kAllJointsMask = (1u << 18) - 1u;

}  // namespace

LocomotionEngineNode::LocomotionEngineNode(const rclcpp::NodeOptions& options)
    : Node("locomotion_engine_node", options) {
    initParameters();
    initEngine();
    initInterfaces();

    const auto& scheduler = engine_->getGaitScheduler();
    const double overlapSec = (scheduler.getConfig().type == core::GaitType::kTripod &&
                               scheduler.getDutyFactor() > 0.50)
                                  ? (scheduler.getDutyFactor() - 0.50) * scheduler.getCyclePeriod()
                                  : 0.0;
    RCLCPP_INFO(get_logger(),
                "LocomotionEngineNode initialized successfully at %.1f Hz "
                "(gait: %s, cycle: %.2fs, duty: %.2f, stance: %.2fs, swing: %.2fs, overlap: %.2fs/transfer, "
                "auto_stand: %s, waiting for /joint_states).",
                controlRateHz_, gaitType_.c_str(), scheduler.getCyclePeriod(),
                scheduler.getDutyFactor(), scheduler.getStanceDuration(),
                scheduler.getSwingDuration(), overlapSec, autoStand_ ? "true" : "false");
}

void LocomotionEngineNode::initParameters() {
    // Control loop & topics
    auto declarePositiveDouble = [this](const char* name, double fallback) -> double {
        const double val = declare_parameter<double>(name, fallback);
        if (!std::isfinite(val) || val <= 0.0) {
            RCLCPP_WARN(get_logger(),
                        "Invalid parameter '%s' (%f); expected finite value > 0, using %.3f.",
                        name, val, fallback);
            return fallback;
        }
        return val;
    };

    controlRateHz_ = declarePositiveDouble("control_rate_hz", controlRateHz_);

    commandTopic_ = declare_parameter<std::string>("command_topic", commandTopic_);
    cmdVelTopic_ = declare_parameter<std::string>("cmd_vel_topic", cmdVelTopic_);
    jointStatesTopic_ = declare_parameter<std::string>("joint_states_topic", jointStatesTopic_);
    imuTopic_ = declare_parameter<std::string>("imu_topic", imuTopic_);
    bodyPoseTopic_ = declare_parameter<std::string>("body_pose_topic", bodyPoseTopic_);
    odomTopic_ = declare_parameter<std::string>("odom_topic", odomTopic_);
    odomFrameId_ = declare_parameter<std::string>("odom_frame_id", odomFrameId_);
    baseFrameId_ = declare_parameter<std::string>("base_frame_id", baseFrameId_);
    publishOdomTf_ = declare_parameter<bool>("publish_odom_tf", publishOdomTf_);
    cmdVelTimeoutSec_ = declarePositiveDouble("cmd_vel_timeout_sec", cmdVelTimeoutSec_);
    jointStateTimeoutSec_ = declarePositiveDouble("joint_state_timeout_sec", jointStateTimeoutSec_);
    imuTimeoutSec_ = declarePositiveDouble("imu_timeout_sec", imuTimeoutSec_);

    // Stance & posture geometry
    sittingHeight_ = declare_parameter<double>("sitting_height", sittingHeight_);
    standingHeight_ = declare_parameter<double>("standing_height", standingHeight_);
    stanceRadius_ = declare_parameter<double>("stance_radius", stanceRadius_);
    standingTransitionTimeSec_ = declarePositiveDouble("standing_transition_time_sec", standingTransitionTimeSec_);
    bodyPoseFilterTauSec_ = declare_parameter<double>("body_pose_filter_tau_sec", bodyPoseFilterTauSec_);
    minFootSeparation_ = declare_parameter<double>("min_foot_separation", minFootSeparation_);
    autoStand_ = declare_parameter<bool>("auto_stand", autoStand_);

    // Gait parameters
    gaitType_ = declare_parameter<std::string>("gait_type", gaitType_);
    cyclePeriodSec_ = declarePositiveDouble("cycle_period_sec", cyclePeriodSec_);
    dutyFactor_ = declare_parameter<double>("duty_factor", dutyFactor_);
    maxStepRadius_ = declare_parameter<double>("max_step_radius", maxStepRadius_);
    stepHeight_ = declare_parameter<double>("step_height", stepHeight_);
    swingVerticalMarginRatio_ = declare_parameter<double>("swing_vertical_margin_ratio", swingVerticalMarginRatio_);
    probeVelocity_ = declare_parameter<double>("probe_velocity", probeVelocity_);
    maxProbingDist_ = declare_parameter<double>("max_probing_distance", maxProbingDist_);
    stepHeightBoost_ = declare_parameter<double>("step_height_boost", stepHeightBoost_);

    // Proprioceptive contact detection thresholds
    enableContactDetection_ = declare_parameter<bool>("enable_contact_detection", enableContactDetection_);
    effortThreshold_ = declare_parameter<double>("effort_threshold", effortThreshold_);
    criticalEffortThreshold_ = declare_parameter<double>("critical_effort_threshold", criticalEffortThreshold_);
    trackingErrorThresholdRad_ = declare_parameter<double>("tracking_error_threshold_rad", trackingErrorThresholdRad_);
    obstacleEffortThreshold_ = declare_parameter<double>("obstacle_effort_threshold", obstacleEffortThreshold_);

    // Terrain estimation & IMU fusion
    enableTerrainAdaptation_ = declare_parameter<bool>("enable_terrain_adaptation", enableTerrainAdaptation_);
    terrainAttitudeDecayTauSec_ = declare_parameter<double>("terrain_attitude_decay_tau_sec", terrainAttitudeDecayTauSec_);
    const double rawImuWeight = declare_parameter<double>("imu_weight", imuWeight_);
    if (!std::isfinite(rawImuWeight)) {
        RCLCPP_WARN(get_logger(),
                    "Invalid parameter 'imu_weight' (%f); expected finite value in [0.0, 1.0], using %.2f.",
                    rawImuWeight, imuWeight_);
    } else if (rawImuWeight < 0.0 || rawImuWeight > 1.0) {
        imuWeight_ = std::clamp(rawImuWeight, 0.0, 1.0);
        RCLCPP_WARN(get_logger(),
                    "Parameter 'imu_weight' (%.3f) out of [0.0, 1.0]; clamped to %.2f.",
                    rawImuWeight, imuWeight_);
    } else {
        imuWeight_ = rawImuWeight;
    }
    maxTiltAngleRad_ = declare_parameter<double>("max_tilt_angle_rad", maxTiltAngleRad_);
    maxComShiftM_ = declare_parameter<double>("max_com_shift_m", maxComShiftM_);

    // Joint mapping multipliers
    const double coxaMult = declare_parameter<double>("joint_mapping.coxa_multiplier", -1.0);
    const double femurMult = declare_parameter<double>("joint_mapping.femur_multiplier", 1.0);
    const double tibiaMult = declare_parameter<double>("joint_mapping.tibia_multiplier", -1.0);

    for (size_t i = 0; i < 6; ++i) {
        jointMapper_.setLegConfig(i, LegJointConfig{
            .coxa = JointAxisConfig{.multiplier = coxaMult, .offsetRad = 0.0},
            .femur = JointAxisConfig{.multiplier = femurMult, .offsetRad = 0.0},
            .tibia = JointAxisConfig{.multiplier = tibiaMult, .offsetRad = 0.0}
        });
    }
}

void LocomotionEngineNode::initEngine() {
    core::LocomotionEngineConfig config{};
    config.sittingHeight = sittingHeight_;
    config.targetStandingHeight = standingHeight_;
    config.stanceRadius = stanceRadius_;
    config.standingTransitionTimeSec = standingTransitionTimeSec_;
    config.bodyPoseFilterTauSec = bodyPoseFilterTauSec_;
    config.minFootSeparation = minFootSeparation_;
    config.enableTerrainAdaptation = enableTerrainAdaptation_;
    config.terrainAttitudeDecayTauSec = std::max(0.0, terrainAttitudeDecayTauSec_);

    if (gaitType_ == "quadruped") {
        config.gaitConfig = core::GaitConfig::createQuadruped(cyclePeriodSec_);
    } else if (gaitType_ == "wave") {
        config.gaitConfig = core::GaitConfig::createWave(cyclePeriodSec_);
    } else if (gaitType_ == "tripod") {
        config.gaitConfig = core::GaitConfig::createTripod(cyclePeriodSec_);
    } else {
        RCLCPP_WARN(
            get_logger(),
            "Unknown parameter 'gait_type'='%s' (expected 'tripod', 'quadruped', or 'wave'); falling back to 'tripod'.",
            gaitType_.c_str());
        gaitType_ = "tripod";
        config.gaitConfig = core::GaitConfig::createTripod(cyclePeriodSec_);
    }

    if (dutyFactor_ > 0.0) {
        const double clampedDuty = std::clamp(dutyFactor_, 0.05, 0.95);
        if (dutyFactor_ < 0.05 || dutyFactor_ > 0.95) {
            RCLCPP_WARN(get_logger(),
                        "Parameter 'duty_factor' (%.3f) out of [0.05, 0.95]; clamped to %.2f.",
                        dutyFactor_, clampedDuty);
        }
        config.gaitConfig.dutyFactor = clampedDuty;
    }

    config.legConfig.swingConfig.stepHeight = stepHeight_;
    const double clampedMargin = std::clamp(swingVerticalMarginRatio_, 0.0, 0.45);
    if (swingVerticalMarginRatio_ < 0.0 || swingVerticalMarginRatio_ > 0.45) {
        RCLCPP_WARN(get_logger(),
                    "Parameter 'swing_vertical_margin_ratio' (%.3f) out of [0.0, 0.45]; clamped to %.2f.",
                    swingVerticalMarginRatio_, clampedMargin);
    }
    config.legConfig.swingConfig.verticalMarginRatio = clampedMargin;
    config.gaitConfig.maxStepRadius = maxStepRadius_;
    config.legConfig.swingConfig.probeVelocity = probeVelocity_;
    config.legConfig.swingConfig.maxProbingDistance = maxProbingDist_;
    config.legConfig.stepHeightBoost = stepHeightBoost_;

    config.legConfig.contactConfig.enabled = enableContactDetection_;
    config.legConfig.contactConfig.effortThreshold = effortThreshold_;
    config.legConfig.contactConfig.criticalEffortThreshold = criticalEffortThreshold_;
    config.legConfig.contactConfig.trackingErrorThresholdRad = trackingErrorThresholdRad_;
    config.legConfig.contactConfig.obstacleEffortThreshold = obstacleEffortThreshold_;

    config.terrainConfig.nominalHeight = std::abs(standingHeight_);
    config.terrainConfig.imuWeight = imuWeight_;
    config.terrainConfig.maxTiltAngleRad = maxTiltAngleRad_;
    config.terrainConfig.maxComShiftMeters = maxComShiftM_;

    engine_ = std::make_unique<core::LocomotionEngine>(config);
    engine_->setJointFeedbackValid(false);
    startupPosturePending_ = true;
    firstCommandPublished_ = false;
}

void LocomotionEngineNode::initInterfaces() {
    commandPublisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(commandTopic_, 10);
    commandMsg_.data.assign(UrdfJointMapper::kNumJoints, 0.0);
    odomPublisher_ = create_publisher<nav_msgs::msg::Odometry>(odomTopic_, 20);
    if (publishOdomTf_) {
        tfBroadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    cmdVelSubscriber_ = create_subscription<geometry_msgs::msg::Twist>(
        cmdVelTopic_, 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) { cmdVelCallback(msg); });

    // State streams are sampled at the control loop's pace; keep only the newest sample.
    jointStatesSubscriber_ = create_subscription<sensor_msgs::msg::JointState>(
        jointStatesTopic_, rclcpp::QoS(1),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { jointStatesCallback(msg); });

    imuSubscriber_ = create_subscription<sensor_msgs::msg::Imu>(
        imuTopic_, rclcpp::QoS(1),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) { imuCallback(msg); });

    bodyPoseSubscriber_ = create_subscription<geometry_msgs::msg::Pose>(
        bodyPoseTopic_, 10,
        [this](const geometry_msgs::msg::Pose::SharedPtr msg) { bodyPoseCallback(msg); });

    standService_ = create_service<std_srvs::srv::Trigger>(
        "/hexapod/stand",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            handleStandService(req, res);
        });

    sitService_ = create_service<std_srvs::srv::Trigger>(
        "/hexapod/sit",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            handleSitService(req, res);
        });

    const auto timerPeriod = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / std::max(1.0, controlRateHz_)));
    timer_ = rclcpp::create_timer(this, get_clock(), timerPeriod, [this]() { timerCallback(); });
}

bool LocomotionEngineNode::hasFreshJointFeedback() const noexcept {
    if (!hasReceivedJointStates_ || seenJointMask_ != kAllJointsMask) {
        return false;
    }

    const auto age = std::chrono::steady_clock::now() - lastJointStateReceivedTime_;
    return age <= std::chrono::duration<double>(jointStateTimeoutSec_);
}

void LocomotionEngineNode::timerCallback() {
    const auto steadyNow = std::chrono::steady_clock::now();
    if (hasImu_ && (steadyNow - lastImuReceivedTime_) >
                       std::chrono::duration<double>(imuTimeoutSec_)) {
        hasImu_ = false;
        engine_->setImuOrientation(0.0, 0.0, 0.0, false);
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "IMU data on '%s' timed out; falling back to leg-based terrain estimation.",
            imuTopic_.c_str());
    }

    const auto currentTime = now();
    const bool hasPrevCall = (lastTimerCall_.nanoseconds() > 0);
    const double rawDt = hasPrevCall
                             ? (currentTime - lastTimerCall_).seconds()
                             : (1.0 / std::max(1.0, controlRateHz_));
    lastTimerCall_ = currentTime;

    // Reset odometry if simulation time jumps backward.
    if (hasPrevCall && rawDt < 0.0) {
        odometry_.reset();
    }

    const bool hasAllJoints = hasFreshJointFeedback();
    engine_->setJointFeedbackValid(hasAllJoints);

    // Do not advance transitions or publish commands until all 18 joint positions are received.
    if (!hasAllJoints) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Waiting for fresh feedback from all 18 joints on '%s' (seen_mask=0x%05X/0x%05X); holding command output.",
            jointStatesTopic_.c_str(),
            static_cast<unsigned int>(seenJointMask_),
            static_cast<unsigned int>(kAllJointsMask));
        return;
    }

    // One-time startup posture initialization from actual measured FK.
    if (startupPosturePending_) {
        engine_->initializePostureFromFeedback(autoStand_);
        startupPosturePending_ = false;
        odometry_.reset();
        RCLCPP_INFO(
            get_logger(),
            "All 18 joint positions received; posture initialized (auto_stand=%s, state=%s, transitioning=%s).",
            autoStand_ ? "true" : "false",
            engine_->isStanding() ? "standing" : "sitting",
            engine_->isTransitioning() ? "true" : "false");
    }

    const bool isFirstCommand = !firstCommandPublished_;

    // Update and publish odometry BEFORE engine_->update() so leg stance flags
    // match the interval that just elapsed.
    if (isFirstCommand || !hasPrevCall) {
        updateAndPublishOdometry(currentTime, 0.0);
    } else if (rawDt > 0.0) {
        updateAndPublishOdometry(currentTime, rawDt);
    }

    // Safety watchdog: reset velocity commands if cmd_vel stream timed out
    if (hasReceivedCmdVel_) {
        const double elapsedSinceCmd = (currentTime - lastCmdVelTime_).seconds();
        if (elapsedSinceCmd > cmdVelTimeoutSec_ || elapsedSinceCmd < 0.0) {
            engine_->setVelocityCommand(core::Point3D{0.0, 0.0, 0.0}, core::Point3D{0.0, 0.0, 0.0});
            hasReceivedCmdVel_ = false;
        }
    }

    // Advance engine update by dt (0.0 on the first published tick or duplicate/backward timestamps).
    const double clampedDt = (isFirstCommand || rawDt <= 0.0) ? 0.0 : std::min(rawDt, 0.100);
    engine_->update(clampedDt);

    // Collect kinematic target angles for all 6 legs
    std::array<core::LegJointAngles, 6> kinematicAngles{};
    for (size_t i = 0; i < 6; ++i) {
        kinematicAngles[i] = engine_->getLeg(i).getTargetJointAngles();
    }

    // Map kinematic angles to URDF joint order and signs
    const auto urdfCommandValues = jointMapper_.mapToUrdf(kinematicAngles);
    std::copy(urdfCommandValues.begin(), urdfCommandValues.end(), commandMsg_.data.begin());
    commandPublisher_->publish(commandMsg_);
    firstCommandPublished_ = true;
}

void LocomotionEngineNode::updateAndPublishOdometry(const rclcpp::Time& stamp, double dt) {
    if (!hasFreshJointFeedback()) {
        return;
    }

    std::array<core::Point3D, 6> feetLevelFrame{};
    std::array<bool, 6> stanceMask{};
    const core::BodyPoseCommand tiltOnly{
        .roll = hasImu_ ? latestImuRoll_ : 0.0,
        .pitch = hasImu_ ? latestImuPitch_ : 0.0,
    };
    for (size_t i = 0; i < 6; ++i) {
        const core::Point3D footBody = engine_->getLeg(i).getCurrentFootInBodyFrame();
        feetLevelFrame[i] = hasImu_ ? tiltOnly.applyBodyFk(footBody) : footBody;
        stanceMask[i] = engine_->getLegController(i).isStance();
    }

    if (engine_->isLocomoting()) {
        odometry_.update(dt, feetLevelFrame, stanceMask);
    } else {
        odometry_.syncFrozen(feetLevelFrame, stanceMask);
    }
    const auto& state = odometry_.getState();

    const double halfYaw = 0.5 * state.yaw;
    const double qz = std::sin(halfYaw);
    const double qw = std::cos(halfYaw);

    nav_msgs::msg::Odometry odomMsg;
    odomMsg.header.stamp = stamp;
    odomMsg.header.frame_id = odomFrameId_;
    odomMsg.child_frame_id = baseFrameId_;

    odomMsg.pose.pose.position.x = state.x;
    odomMsg.pose.pose.position.y = state.y;
    odomMsg.pose.pose.position.z = 0.0;
    odomMsg.pose.pose.orientation.x = 0.0;
    odomMsg.pose.pose.orientation.y = 0.0;
    odomMsg.pose.pose.orientation.z = qz;
    odomMsg.pose.pose.orientation.w = qw;

    // Placeholder diagonal covariances for downstream EKF fusion (e.g. robot_localization).
    odomMsg.pose.covariance[0] = 1e-3;
    odomMsg.pose.covariance[7] = 1e-3;
    odomMsg.pose.covariance[35] = 1e-2;

    odomMsg.twist.twist.linear.x = state.vx;
    odomMsg.twist.twist.linear.y = state.vy;
    odomMsg.twist.twist.linear.z = 0.0;
    odomMsg.twist.twist.angular.x = 0.0;
    odomMsg.twist.twist.angular.y = 0.0;
    odomMsg.twist.twist.angular.z = state.wz;

    odomMsg.twist.covariance[0] = 1e-2;
    odomMsg.twist.covariance[7] = 1e-2;
    odomMsg.twist.covariance[35] = 1e-1;

    odomPublisher_->publish(odomMsg);

    if (publishOdomTf_ && tfBroadcaster_) {
        geometry_msgs::msg::TransformStamped tfMsg;
        tfMsg.header.stamp = stamp;
        tfMsg.header.frame_id = odomFrameId_;
        tfMsg.child_frame_id = baseFrameId_;
        tfMsg.transform.translation.x = state.x;
        tfMsg.transform.translation.y = state.y;
        tfMsg.transform.translation.z = 0.0;
        tfMsg.transform.rotation.x = 0.0;
        tfMsg.transform.rotation.y = 0.0;
        tfMsg.transform.rotation.z = qz;
        tfMsg.transform.rotation.w = qw;
        tfBroadcaster_->sendTransform(tfMsg);
    }
}

void LocomotionEngineNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) || !std::isfinite(msg->angular.z)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Rejected %s message containing NaN or Inf velocity values.",
            cmdVelTopic_.c_str());
        return;
    }

    lastCmdVelTime_ = now();
    hasReceivedCmdVel_ = true;

    // Linear translation (vx, vy in m/s) and yaw rotation (wz in rad/s)
    const core::Point3D linearVel{msg->linear.x, msg->linear.y, 0.0};
    const core::Point3D angularVel{0.0, 0.0, msg->angular.z};
    engine_->setVelocityCommand(linearVel, angularVel);
}

void LocomotionEngineNode::jointStatesCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    lastJointStateReceivedTime_ = std::chrono::steady_clock::now();
    hasReceivedJointStates_ = true;
    // /joint_states from joint_state_broadcaster contains the full configured joint list.
    // Rebuild the mask on every message so a missing/invalid joint cannot stay latched as valid.
    seenJointMask_ = 0U;

    const size_t nameCount = msg->name.size();
    const bool hasPositions = msg->position.size() == nameCount;
    const bool hasVelocities = msg->velocity.size() == nameCount;
    const bool hasEfforts = msg->effort.size() == nameCount;

    for (size_t i = 0; i < nameCount; ++i) {
        const int jointIdx = UrdfJointMapper::findJointIndex(msg->name[i]);
        if (jointIdx < 0) {
            continue;
        }

        const size_t legIndex = static_cast<size_t>(jointIdx / 3);
        const size_t jointInLeg = static_cast<size_t>(jointIdx % 3);
        auto& leg = engine_->getLeg(legIndex);
        core::Joint& joint = (jointInLeg == 0)
                                 ? leg.getCoxaJoint()
                                 : (jointInLeg == 1 ? leg.getFemurJoint() : leg.getTibiaJoint());

        // Position is mandatory for feedback used by FK/IK. When velocity or effort
        // interfaces are present, non-finite values mark a hardware read failure.
        if (!hasPositions || !std::isfinite(msg->position[i])) {
            continue;
        }
        if ((hasVelocities && !std::isfinite(msg->velocity[i])) ||
            (hasEfforts && !std::isfinite(msg->effort[i]))) {
            continue;
        }

        const double kinPos = jointMapper_.mapPositionFromUrdf(
            legIndex, jointInLeg, msg->position[i]);
        const double kinVel = hasVelocities
                                  ? jointMapper_.mapVelocityFromUrdf(legIndex, jointInLeg, msg->velocity[i])
                                  : 0.0;
        const double kinEff = hasEfforts
                                  ? jointMapper_.mapEffortFromUrdf(legIndex, jointInLeg, msg->effort[i])
                                  : 0.0;

        joint.setPresentState(kinPos, kinVel, kinEff);
        seenJointMask_ |= (1u << static_cast<uint32_t>(jointIdx));
    }
}

void LocomotionEngineNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    const char* errReason = nullptr;
    if (!extractValidatedEuler(msg->orientation, roll, pitch, yaw, errReason)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Rejected %s message: %s.",
            imuTopic_.c_str(), errReason);
        return;
    }

    latestImuRoll_ = roll;
    latestImuPitch_ = pitch;
    lastImuReceivedTime_ = std::chrono::steady_clock::now();
    hasImu_ = true;
    engine_->setImuOrientation(roll, pitch, yaw, true);
}

void LocomotionEngineNode::bodyPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg) {
    if (!std::isfinite(msg->position.x) || !std::isfinite(msg->position.y) ||
        !std::isfinite(msg->position.z)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Rejected /hexapod/body_pose_cmd message containing NaN or Inf position values.");
        return;
    }

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    const char* errReason = nullptr;
    if (!extractValidatedEuler(msg->orientation, roll, pitch, yaw, errReason)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Rejected /hexapod/body_pose_cmd message: %s.",
            errReason);
        return;
    }

    core::BodyPoseCommand poseCmd{};
    poseCmd.x = std::clamp(msg->position.x, -0.050, 0.050);
    poseCmd.y = std::clamp(msg->position.y, -0.050, 0.050);
    poseCmd.z = std::clamp(msg->position.z, -0.040, 0.040);
    poseCmd.roll = std::clamp(roll, -0.35, 0.35);
    poseCmd.pitch = std::clamp(pitch, -0.35, 0.35);
    poseCmd.yaw = std::clamp(yaw, -0.40, 0.40);

    engine_->setBodyPoseCommand(poseCmd);
}

void LocomotionEngineNode::handlePostureService(
    bool toStanding,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    const char* serviceName = toStanding ? "/hexapod/stand" : "/hexapod/sit";
    const char* label = toStanding ? "standing" : "sitting";
    const char* labelCap = toStanding ? "Standing" : "Sitting";

    if (!hasFreshJointFeedback()) {
        response->success = false;
        response->message = "Waiting for fresh /joint_states feedback from all 18 joints.";
        RCLCPP_WARN(get_logger(),
                    "Service %s rejected: joint feedback incomplete (seen_mask=0x%05X/0x%05X).",
                    serviceName,
                    static_cast<unsigned int>(seenJointMask_),
                    static_cast<unsigned int>(kAllJointsMask));
        return;
    }
    if (engine_->isLocomoting()) {
        response->success = false;
        response->message = toStanding
                                ? "Robot is already locomoting. Stop the robot first."
                                : "Cannot sit down while locomoting. Stop the robot first.";
        RCLCPP_WARN(get_logger(), "Service %s rejected: robot is locomoting.", serviceName);
        return;
    }
    if (engine_->isTransitioning()) {
        response->success = false;
        response->message = "A posture transition is already in progress.";
        RCLCPP_WARN(get_logger(), "Service %s rejected: transition already in progress.", serviceName);
        return;
    }
    engine_->setJointFeedbackValid(true);
    if (startupPosturePending_) {
        startupPosturePending_ = false;
        odometry_.reset();
        engine_->initializePostureFromFeedback(toStanding);
    } else if (toStanding ? engine_->isStanding() : engine_->isSitting()) {
        response->success = false;
        response->message = toStanding ? "Robot is already standing." : "Robot is already sitting.";
        RCLCPP_WARN(get_logger(), "Service %s rejected: robot is already %s.", serviceName, label);
        return;
    } else if (toStanding) {
        engine_->requestStanding();
    } else {
        engine_->requestSitting();
    }
    if (engine_->isTransitioning()) {
        response->success = true;
        response->message = std::string(labelCap) + " transition requested.";
        RCLCPP_INFO(get_logger(), "Service %s called: %s transition requested.", serviceName, label);
    } else {
        response->success = true;
        response->message = std::string(labelCap) + " posture reached (already within tolerance).";
        RCLCPP_INFO(get_logger(), "Service %s called: %s posture reached (already within tolerance).",
                    serviceName, label);
    }
}

void LocomotionEngineNode::handleStandService(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    handlePostureService(true, response);
}

void LocomotionEngineNode::handleSitService(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    handlePostureService(false, response);
}

}  // namespace hexapod::controller
