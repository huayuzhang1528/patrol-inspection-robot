#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "climate_sensor/simulated_board.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<climate_sensor::SimulatedBoard>());
    rclcpp::shutdown();
    return 0;
}
