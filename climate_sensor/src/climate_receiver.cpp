#include "climate_sensor/climate_receiver.hpp"

#include <array>
#include <chrono>
#include <string>

#include "ntp.h"

namespace climate_sensor {

namespace {

constexpr std::chrono::milliseconds kPoll{100};
constexpr std::int64_t kSilentNs{2'000'000'000};

std::uint16_t port_parameter(rclcpp::Node &node, const std::string &name, int value) {
    return static_cast<std::uint16_t>(node.declare_parameter<int>(name, value));
}

} // namespace

ClimateReceiver::ClimateReceiver(const rclcpp::NodeOptions &options)
    : rclcpp::Node{"climate_receiver", options},
      sensor_socket_{port_parameter(*this, "sensor_port", 9870)},
      time_socket_{port_parameter(*this, "time_port", 9871)} {
    frame_id_ = declare_parameter<std::string>("frame_id", "climate_link");
    climate_pub_ = create_publisher<patrol_interfaces::msg::Climate>("climate", 10);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
    timer_ = create_wall_timer(std::chrono::seconds{1}, [this]() { publish_diagnostics(); });
    // The time server has a thread of its own, so that nothing delays its answers.
    time_thread_ = std::thread{[this]() { serve_time(); }};
    sensor_thread_ = std::thread{[this]() { receive_readings(); }};
}

ClimateReceiver::~ClimateReceiver() {
    running_ = false;
    time_thread_.join();
    sensor_thread_.join();
}

void ClimateReceiver::serve_time() {
    std::array<std::uint8_t, 128> buffer{};
    while (running_) {
        const auto request{time_socket_.receive(buffer, kPoll)};
        if (request && ntp_write_reply(buffer.data(), static_cast<std::uint32_t>(request->data.size()),
                                       request->received_ns, system_time_ns())) {
            time_socket_.send(std::span{buffer}.first(NTP_PACKET_SIZE), request->from);
        }
    }
}

void ClimateReceiver::receive_readings() {
    std::array<std::uint8_t, 128> buffer{};
    while (running_) {
        const auto message{sensor_socket_.receive(buffer, kPoll)};
        if (!message) {
            continue;
        }
        sensor_packet_t packet{};
        if (sensor_packet_read(message->data.data(),
                               static_cast<std::uint32_t>(message->data.size()), &packet)) {
            handle(packet);
        } else {
            const std::lock_guard lock{mutex_};
            ++damaged_;
        }
    }
}

void ClimateReceiver::handle(const sensor_packet_t &packet) {
    {
        const std::lock_guard lock{mutex_};
        if (last_ && last_->boot_id == packet.boot_id) {
            const auto step{static_cast<std::int32_t>(packet.sequence - last_->sequence)};
            if (step <= 0) {
                return; // a copy, or overtaken by a newer message
            }
            lost_ += static_cast<std::uint32_t>(step - 1);
        }
        last_ = packet;
        last_received_ns_ = system_time_ns();
    }
    if (!(packet.flags & SENSOR_FLAG_SYNCED) || !(packet.flags & SENSOR_FLAG_READING)) {
        return;
    }
    patrol_interfaces::msg::Climate climate{};
    climate.header.stamp = rclcpp::Time{packet.time_ns};
    climate.header.frame_id = frame_id_;
    climate.temperature_c = static_cast<float>(packet.temperature_centi) / 100.0F;
    climate.humidity_percent = static_cast<float>(packet.humidity_centi) / 100.0F;
    climate_pub_->publish(climate);
}

void ClimateReceiver::publish_diagnostics() {
    using diagnostic_msgs::msg::DiagnosticStatus;
    DiagnosticStatus status{};
    status.name = "climate_sensor";
    const auto add{[&status](const std::string &key, auto value) {
        diagnostic_msgs::msg::KeyValue item{};
        item.key = key;
        item.value = std::to_string(value);
        status.values.push_back(item);
    }};
    {
        const std::lock_guard lock{mutex_};
        if (!last_ || system_time_ns() - last_received_ns_ > kSilentNs) {
            status.level = DiagnosticStatus::STALE;
            status.message = "no messages from the board";
        } else if (!(last_->flags & SENSOR_FLAG_READING)) {
            status.level = DiagnosticStatus::ERROR;
            status.message = "the sensor does not answer";
        } else if (!(last_->flags & SENSOR_FLAG_SYNCED)) {
            status.level = DiagnosticStatus::WARN;
            status.message = "the clock is not synchronized";
        } else {
            status.level = DiagnosticStatus::OK;
            status.message = "ok";
        }
        if (last_) {
            status.hardware_id = last_->flags & SENSOR_FLAG_SIMULATED ? "simulated" : "stm32";
            add("clock offset, hardware time stamps [us]", last_->hw_offset_ns / 1000.0);
            add("clock offset, software time stamps [us]", last_->sw_offset_ns / 1000.0);
            add("network delay [us]", last_->delay_ns / 1000.0);
            add("clock rate correction [ppm]", last_->rate_ppb / 1000.0);
        }
        add("lost messages", lost_);
        add("damaged messages", damaged_);
    }
    diagnostic_msgs::msg::DiagnosticArray array{};
    array.header.stamp = now();
    array.status.push_back(status);
    diagnostics_pub_->publish(array);
}

} // namespace climate_sensor
