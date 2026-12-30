#include "hexapod_hardware/operator_console.hpp"

#include <chrono>

namespace hexapod::hardware {
namespace {
using namespace std::chrono_literals;
constexpr auto kTimeout = 1000ms;
constexpr auto kPoll = 5ms;
}  // namespace

void OperatorConsole::start() {
    if (node_ || !rclcpp::ok()) return;
    stopping_ = false;
    spinDone_ = false;
    node_ = std::make_shared<rclcpp::Node>("hexapod_hardware_diagnostics");
    diagPublisher_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/hexapod/hardware_status", 10);
    // Separate groups: an E-stop must not wait behind a blocked reset.
    estopGroup_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    resetGroup_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    estopService_ = node_->create_service<Trigger>(
        "/hexapod/estop",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) { onEstop(*res); },
        rclcpp::ServicesQoS(), estopGroup_);
    resetService_ = node_->create_service<Trigger>(
        "/hexapod/reset_safety",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) { onReset(*res); },
        rclcpp::ServicesQoS(), resetGroup_);
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions{}, 3);
    executor_->add_node(node_);
    thread_ = std::thread([this] {
        executor_->spin();
        spinDone_ = true;
    });
}

void OperatorConsole::stop() {
    stopping_ = true;
    if (thread_.joinable()) {
        while (!spinDone_) {  // Repeated: a cancel() issued before spin() starts would be lost.
            executor_->cancel();
            std::this_thread::sleep_for(1ms);
        }
        thread_.join();
    }
    executor_.reset();
    resetService_.reset();
    estopService_.reset();
    diagPublisher_.reset();
    estopGroup_.reset();
    resetGroup_.reset();
    node_.reset();
}

void OperatorConsole::onEstop(Trigger::Response& response) {
    const uint64_t request = ++estopRequested_;
    const auto deadline = std::chrono::steady_clock::now() + kTimeout;
    while (estopDone_ < request && !stopping_ && rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(kPoll);
    }
    response.success = estopDone_ >= request;
    response.message = response.success ? "E-stop: torque disable broadcast sent."
                                        : "E-stop latched, but write() did not confirm it in time.";
}

void OperatorConsole::onReset(Trigger::Response& response) {
    response.success = false;
    Reset expected = Reset::kIdle;
    if (!reset_.compare_exchange_strong(expected, Reset::kPending)) {
        response.message = "Safety reset already in progress.";
        return;
    }
    const auto deadline = std::chrono::steady_clock::now() + kTimeout;
    while (reset_ == Reset::kPending || reset_ == Reset::kRunning) {
        // Cancel only if write() has not picked the request up yet.
        expected = Reset::kPending;
        if ((stopping_ || !rclcpp::ok() || std::chrono::steady_clock::now() >= deadline) &&
            reset_.compare_exchange_strong(expected, Reset::kIdle)) {
            response.message = "Safety reset timed out before write() started it.";
            return;
        }
        std::this_thread::sleep_for(kPoll);
    }
    const Reset result = reset_.exchange(Reset::kIdle);
    response.success = result == Reset::kOk;
    response.message = result == Reset::kOk            ? "Safety reset applied: torque re-enabled."
                       : result == Reset::kReadFailed   ? "Safety reset failed: cannot read all servos."
                       : result == Reset::kTorqueFailed ? "Safety reset failed: cannot re-enable torque (E-stop latched)."
                                                        : "Safety reset ignored: E-stop took priority.";
}

void OperatorConsole::discardRequests() {
    estopSeen_ = estopRequested_;
    estopDone_ = estopSeen_;
    reset_ = Reset::kIdle;
}

bool OperatorConsole::takeEstop() {
    const uint64_t requested = estopRequested_;
    if (requested == estopSeen_) return false;
    estopSeen_ = requested;
    return true;
}

void OperatorConsole::confirmEstop() {
    estopDone_ = estopSeen_;
}

bool OperatorConsole::takeReset() {
    Reset expected = Reset::kPending;
    return reset_.compare_exchange_strong(expected, Reset::kRunning);
}

void OperatorConsole::finishReset(ResetResult result) {
    reset_ = result == ResetResult::kOk             ? Reset::kOk
             : result == ResetResult::kReadFailed   ? Reset::kReadFailed
             : result == ResetResult::kTorqueFailed ? Reset::kTorqueFailed
                                                    : Reset::kPreempted;
}

void OperatorConsole::publish(const diagnostic_msgs::msg::DiagnosticArray& msg) {
    if (diagPublisher_) diagPublisher_->publish(msg);
}

}  // namespace hexapod::hardware
