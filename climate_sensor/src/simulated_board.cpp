#include "climate_sensor/simulated_board.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <string>

#include "ntp.h"
#include "sensor_packet.h"

namespace climate_sensor {

namespace {

constexpr std::chrono::milliseconds kReplyTimeout{100};

/// Warm air holds more water, so its relative humidity is lower: about 6 % less per degree.
constexpr double kHumidityPerDegree{0.06};

} // namespace

SimulatedBoard::SimulatedBoard(const rclcpp::NodeOptions &options)
    : rclcpp::Node{"simulated_board", options},
      clock_{declare_parameter<double>("crystal_error_ppm", 40.0)} {
    const auto ip{declare_parameter<std::string>("computer_ip", "127.0.0.1")};
    const auto port{[this, &ip](const std::string &name, int value) {
        return address(ip, static_cast<std::uint16_t>(declare_parameter<int>(name, value)));
    }};
    readings_to_ = port("sensor_port", 9870);
    time_server_ = port("time_port", 9871);
    temperature_c_ = declare_parameter<double>("temperature_c", 21.0);
    humidity_percent_ = declare_parameter<double>("humidity_percent", 45.0);
    warm_x_ = declare_parameter<double>("warm_x", 0.0);
    warm_y_ = declare_parameter<double>("warm_y", 0.0);
    warm_radius_m_ = declare_parameter<double>("warm_radius_m", 1.0);
    warm_rise_c_ = declare_parameter<double>("warm_rise_c", 0.0);
    clock_sync_init(&sync_);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
            x_ = msg->pose.pose.position.x;
            y_ = msg->pose.pose.position.y;
        });
    // Wall timers: the board does not know about simulated time.
    sync_interval_ms_ = static_cast<std::uint32_t>(declare_parameter<int>("sync_interval_ms", 2000));
    start_clock_timer();
    sensor_timer_ = create_wall_timer(
        std::chrono::milliseconds{declare_parameter<int>("sensor_interval_ms", 500)},
        [this]() { send_reading(); });
}

void SimulatedBoard::start_clock_timer() {
    clock_timer_ = create_wall_timer(
        std::chrono::milliseconds{clock_sync_interval_ms(&sync_, sync_interval_ms_)}, [this]() {
            const bool was_synced{sync_.synced};
            synchronize();
            if (sync_.synced != was_synced) {
                start_clock_timer();
            }
        });
}

void SimulatedBoard::synchronize() {
    if (sync_.synced) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "clock error %.1f us",
                             static_cast<double>(clock_error_ns()) / 1000.0);
    }
    if (!exchange(sample_)) {
        clock_sync_missed(&sync_);
        return;
    }
    const std::int64_t now{clock_.now_ns()};
    const clock_command_t command{clock_sync_update(
        &sync_, sample_, static_cast<double>(now - last_exchange_ns_) * 1e-9)};
    last_exchange_ns_ = now;
    if (command.action != CLOCK_KEEP) {
        clock_.set_rate(command.rate_ppb);
        rate_ppb_ = command.rate_ppb;
    }
    if (command.action == CLOCK_STEP) {
        clock_.step(command.step_ns);
        last_exchange_ns_ += command.step_ns;
    }
}

bool SimulatedBoard::exchange(clock_sample_t &sample) {
    std::array<std::uint8_t, 128> buffer{};
    while (socket_.receive(buffer, std::chrono::milliseconds{0})) { // late answers
    }
    const std::uint64_t cookie{random_()};
    std::array<std::uint8_t, NTP_PACKET_SIZE> request{};
    ntp_write_request(request.data(), cookie);
    const std::int64_t t1{clock_.now_ns()};
    if (!socket_.send(request, time_server_)) {
        return false;
    }
    const auto answer{socket_.receive(buffer, kReplyTimeout)};
    const std::int64_t t4{clock_.now_ns()};
    ntp_reply_t reply{};
    if (!answer
        || ntp_read_reply(answer->data.data(), static_cast<std::uint32_t>(answer->data.size()),
                          cookie, &reply)
               != NTP_OK) {
        return false;
    }
    sample = clock_sample(t1, reply.receive_ns, reply.transmit_ns, t4);
    return true;
}

void SimulatedBoard::send_reading() {
    const double distance{std::hypot(x_ - warm_x_, y_ - warm_y_) / warm_radius_m_};
    const double rise{warm_rise_c_ * std::exp(-0.5 * distance * distance)};
    const double humidity{humidity_percent_ * std::exp(-kHumidityPerDegree * rise)};

    sensor_packet_t packet{};
    packet.flags = SENSOR_FLAG_SIMULATED | SENSOR_FLAG_READING
                   | (sync_.synced ? SENSOR_FLAG_SYNCED : 0U);
    packet.sequence = sequence_++;
    packet.boot_id = boot_id_;
    packet.time_ns = clock_.now_ns();
    packet.temperature_centi =
        static_cast<std::int32_t>(std::lround((temperature_c_ + rise) * 100.0));
    packet.humidity_centi = static_cast<std::uint32_t>(std::lround(humidity * 100.0));
    // The simulation has one kind of time stamp only.
    packet.hw_offset_ns = packet.sw_offset_ns = static_cast<std::int32_t>(
        std::clamp<std::int64_t>(sample_.offset_ns, INT32_MIN, INT32_MAX));
    packet.delay_ns = static_cast<std::uint32_t>(
        std::clamp<std::int64_t>(sample_.delay_ns, 0, UINT32_MAX));
    packet.rate_ppb = rate_ppb_;

    std::array<std::uint8_t, SENSOR_PACKET_SIZE> bytes{};
    sensor_packet_write(bytes.data(), &packet);
    socket_.send(bytes, readings_to_);
}

} // namespace climate_sensor
