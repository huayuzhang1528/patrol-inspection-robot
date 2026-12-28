#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "patrol_inspection/controller_node.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<patrol_inspection::ControllerNode>());
    rclcpp::shutdown();
    return 0;
}
