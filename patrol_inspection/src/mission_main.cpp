#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "patrol_inspection/mission_node.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<patrol_inspection::MissionNode>());
    rclcpp::shutdown();
    return 0;
}
