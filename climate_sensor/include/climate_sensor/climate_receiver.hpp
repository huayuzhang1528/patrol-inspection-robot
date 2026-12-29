#pragma once
#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <patrol_interfaces/msg/climate.hpp>
#include <rclcpp/rclcpp.hpp>

#include "climate_sensor/udp_socket.hpp"
#include "sensor_packet.h"

namespace climate_sensor {

/**
 * @brief The computer's side of the climate sensor.
 *
 * Answers the board's NTP requests from the clock of this computer, and publishes its readings.
 * A reading is published only when the board says that its clock is synchronized, so the time in
 * the header can be compared with the clock of this computer.
 */
class ClimateReceiver : public rclcpp::Node {
  public:
    explicit ClimateReceiver(const rclcpp::NodeOptions &options = rclcpp::NodeOptions{});
    ~ClimateReceiver() override;

    std::uint16_t sensor_port() const { return sensor_socket_.port(); }
    std::uint16_t time_port() const { return time_socket_.port(); }

  private:
    void serve_time();
    void receive_readings();
    void handle(const sensor_packet_t &packet);
    void publish_diagnostics();

    UdpSocket sensor_socket_;
    UdpSocket time_socket_;
    std::string frame_id_{};

    std::mutex mutex_{}; ///< for the four below
    std::optional<sensor_packet_t> last_{};
    std::int64_t last_received_ns_{0};
    std::uint32_t lost_{0};
    std::uint32_t damaged_{0};

    rclcpp::Publisher<patrol_interfaces::msg::Climate>::SharedPtr climate_pub_{};
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_{};
    rclcpp::TimerBase::SharedPtr timer_{};
    std::atomic<bool> running_{true};
    std::thread time_thread_{};
    std::thread sensor_thread_{};
};

} // namespace climate_sensor
