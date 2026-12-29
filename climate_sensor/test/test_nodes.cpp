// The simulated board and the receiver talk to each other over real UDP sockets.
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "climate_sensor/climate_receiver.hpp"
#include "climate_sensor/simulated_board.hpp"

using climate_sensor::ClimateReceiver;
using climate_sensor::SimulatedBoard;
using climate_sensor::system_time_ns;
using patrol_interfaces::msg::Climate;

class Nodes : public ::testing::Test {
  protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override {
        receiver = std::make_shared<ClimateReceiver>(
            rclcpp::NodeOptions{}.parameter_overrides({{"sensor_port", 0}, {"time_port", 0}}));
        board = make_board(receiver->time_port());
        helper = std::make_shared<rclcpp::Node>("helper");
        subscription = helper->create_subscription<Climate>(
            "climate", 10, [this](Climate::ConstSharedPtr msg) {
                delays_ns.push_back(system_time_ns() - rclcpp::Time{msg->header.stamp}.nanoseconds());
                readings.push_back(*msg);
            });
        odom = helper->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        executor.add_node(receiver);
        executor.add_node(board);
        executor.add_node(helper);
    }

    std::shared_ptr<SimulatedBoard> make_board(int time_port) const {
        return std::make_shared<SimulatedBoard>(rclcpp::NodeOptions{}.parameter_overrides(
            {{"sensor_port", static_cast<int>(receiver->sensor_port())},
             {"time_port", time_port},
             {"sync_interval_ms", 50},
             {"sensor_interval_ms", 20},
             {"crystal_error_ppm", 80.0},
             {"warm_x", 3.0},
             {"warm_radius_m", 1.0},
             {"warm_rise_c", 10.0}}));
    }

    bool spin_until(const std::function<bool()> &done, double seconds) {
        const auto end{std::chrono::steady_clock::now() + std::chrono::duration<double>{seconds}};
        while (!done() && std::chrono::steady_clock::now() < end) {
            executor.spin_once(std::chrono::milliseconds{5});
        }
        return done();
    }

    std::shared_ptr<ClimateReceiver> receiver{};
    std::shared_ptr<SimulatedBoard> board{};
    std::shared_ptr<rclcpp::Node> helper{};
    rclcpp::Subscription<Climate>::SharedPtr subscription{};
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom{};
    std::vector<Climate> readings{};
    std::vector<std::int64_t> delays_ns{};
    rclcpp::executors::SingleThreadedExecutor executor{};
};

TEST_F(Nodes, ReadingsCarryTheTimeOfThisComputer) {
    EXPECT_LT(board->clock_error_ns(), -1'000'000'000'000LL); // the board starts in 1970
    ASSERT_TRUE(spin_until([this]() { return readings.size() > 50; }, 10.0));
    EXPECT_LT(std::llabs(board->clock_error_ns()), 1'000'000);
    for (const std::int64_t delay : delays_ns) {
        EXPECT_GT(delay, -1'000'000);
        EXPECT_LT(delay, 500'000'000);
    }
    EXPECT_NEAR(readings.back().humidity_percent, 44.70, 0.01); // the warm spot is 3 m away
}

TEST_F(Nodes, TemperatureFollowsTheRobot) {
    ASSERT_TRUE(spin_until([this]() { return !readings.empty(); }, 10.0));
    EXPECT_NEAR(readings.back().temperature_c, 21.11, 0.01);
    nav_msgs::msg::Odometry at_the_warm_spot{};
    at_the_warm_spot.pose.pose.position.x = 3.0;
    const auto timer{helper->create_wall_timer(std::chrono::milliseconds{50},
                                               [&]() { odom->publish(at_the_warm_spot); })};
    ASSERT_TRUE(spin_until([this]() { return readings.back().temperature_c > 30.9F; }, 5.0));
    EXPECT_LT(readings.back().humidity_percent, 30.0F);
}

TEST_F(Nodes, NothingIsPublishedWithoutASynchronizedClock) {
    executor.remove_node(board);
    board = make_board(1); // nobody answers there
    executor.add_node(board);
    EXPECT_FALSE(spin_until([this]() { return !readings.empty(); }, 1.5));
}
