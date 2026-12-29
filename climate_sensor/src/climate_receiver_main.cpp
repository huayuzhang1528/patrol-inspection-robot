#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "climate_sensor/climate_receiver.hpp"

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<climate_sensor::ClimateReceiver>());
    rclcpp::shutdown();
    return 0;
}
