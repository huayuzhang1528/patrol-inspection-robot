#pragma once
#include <cstdint>
#include <random>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "clock_sync.h"
#include "climate_sensor/board_clock.hpp"
#include "climate_sensor/udp_socket.hpp"

namespace climate_sensor {

/**
 * @brief Stands in for the STM32 when there is no board.
 *
 * Runs the firmware's own time synchronization and message code on a clock that starts at 1970
 * and drifts. Its sensor feels one warm spot in an otherwise even building, at the place where
 * the simulated robot is.
 */
class SimulatedBoard : public rclcpp::Node {
  public:
    explicit SimulatedBoard(const rclcpp::NodeOptions &options = rclcpp::NodeOptions{});

    bool synced() const { return sync_.synced; }
    /// How far the board's clock is ahead of this computer. Only a simulation can know this.
    std::int64_t clock_error_ns() const { return clock_.now_ns() - system_time_ns(); }

  private:
    void start_clock_timer();
    void synchronize();
    bool exchange(clock_sample_t &sample);
    void send_reading();

    BoardClock clock_;
    clock_sync_t sync_{};
    clock_sample_t sample_{};
    std::int32_t rate_ppb_{0};
    std::uint32_t sync_interval_ms_{};
    std::int64_t last_exchange_ns_{0};
    std::uint32_t sequence_{0};
    std::mt19937_64 random_{std::random_device{}()};
    std::uint32_t boot_id_{static_cast<std::uint32_t>(random_())};

    UdpSocket socket_{0};
    sockaddr_in readings_to_{};
    sockaddr_in time_server_{};

    double temperature_c_{};
    double humidity_percent_{};
    double warm_x_{}, warm_y_{}, warm_radius_m_{}, warm_rise_c_{};
    double x_{0.0}, y_{0.0};

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_{};
    rclcpp::TimerBase::SharedPtr clock_timer_{};
    rclcpp::TimerBase::SharedPtr sensor_timer_{};
};

} // namespace climate_sensor
