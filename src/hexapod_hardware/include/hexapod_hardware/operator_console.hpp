#pragma once
#include <atomic>
#include <memory>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace hexapod::hardware {

/// ROS side of the plugin: E-stop / reset services and diagnostics, on their own
/// thread. The control loop only polls the requests below; it never blocks on them.
class OperatorConsole {
public:
    enum class ResetResult { kOk, kReadFailed, kTorqueFailed, kPreempted };

    ~OperatorConsole() { stop(); }

    void start();
    void stop();

    // All of these are called by the control thread.
    void discardRequests();
    bool takeEstop();     ///< True once per new E-stop request
    void confirmEstop();  ///< The torque disable broadcast has been sent
    bool takeReset();     ///< True once per reset request, which finishReset() must then answer
    void finishReset(ResetResult result);
    void publish(const diagnostic_msgs::msg::DiagnosticArray& msg);

private:
    using Trigger = std_srvs::srv::Trigger;
    enum class Reset { kIdle, kPending, kRunning, kOk, kReadFailed, kTorqueFailed, kPreempted };

    void onEstop(Trigger::Response& response);
    void onReset(Trigger::Response& response);

    std::atomic<uint64_t> estopRequested_{0}, estopDone_{0};
    uint64_t estopSeen_{0};
    std::atomic<Reset> reset_{Reset::kIdle};

    rclcpp::Node::SharedPtr node_;
    rclcpp::CallbackGroup::SharedPtr estopGroup_, resetGroup_;
    rclcpp::Service<Trigger>::SharedPtr estopService_, resetService_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagPublisher_;
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread thread_;
    std::atomic<bool> stopping_{false}, spinDone_{false};
};

}  // namespace hexapod::hardware
