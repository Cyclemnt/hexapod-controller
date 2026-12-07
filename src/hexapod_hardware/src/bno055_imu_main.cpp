#include <memory>

#include "hexapod_hardware/bno055_imu_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<hexapod::hardware::Bno055ImuNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
