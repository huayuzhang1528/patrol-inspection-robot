// Closed loop: the controller drives a simulated unicycle robot.
#include <cmath>
#include <functional>
#include <numbers>

#include <gtest/gtest.h>

#include "patrol_inspection/angles.hpp"
#include "patrol_inspection/controller_node.hpp"

using namespace patrol_inspection;
using namespace std::chrono_literals;
using Action = ControllerNode::NavigateToPose;
using Handle = rclcpp_action::ClientGoalHandle<Action>;
constexpr double kPi{std::numbers::pi};

class ControllerTest : public ::testing::Test {
  protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void start(std::vector<rclcpp::Parameter> parameters = {}) {
        // Faster than the real robot, to keep the test short.
        parameters.emplace_back("max_linear_mps", 1.5);
        parameters.emplace_back("max_angular_rps", 3.0);
        parameters.emplace_back("kp_linear", 2.0);
        parameters.emplace_back("kp_angular", 4.0);
        controller = std::make_shared<ControllerNode>(
            rclcpp::NodeOptions{}.parameter_overrides(parameters));
        robot = std::make_shared<rclcpp::Node>("robot");
        odom_pub = robot->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        scan_pub = robot->create_publisher<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS{});
        cmd_sub = robot->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, [this](const geometry_msgs::msg::Twist &msg) {
                cmd = msg;
                max_speed = std::max(max_speed, std::abs(msg.linear.x));
            });
        client = rclcpp_action::create_client<Action>(robot, "navigate_to_pose");
        timer = robot->create_wall_timer(10ms, [this]() { step(0.01); });
        executor.add_node(controller);
        executor.add_node(robot);
        ASSERT_TRUE(spin_until([this]() {
            return client->action_server_is_ready() && cmd_sub->get_publisher_count() > 0 &&
                   odom_pub->get_subscription_count() > 0 && scan_pub->get_subscription_count() > 0;
        }));
    }

    void step(double dt) {
        x += cmd.linear.x * std::cos(yaw) * dt;
        y += cmd.linear.x * std::sin(yaw) * dt;
        yaw += cmd.angular.z * dt;
        if (!odom_on) {
            return;
        }
        nav_msgs::msg::Odometry odom{};
        odom.pose.pose.position.x = x;
        odom.pose.pose.position.y = y;
        odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
        odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
        odom_pub->publish(odom);
    }

    /// One scan with an object at this range, in the direction that the lidar calls angle.
    void publish_obstacle(double angle, float range) {
        sensor_msgs::msg::LaserScan scan{};
        scan.angle_min = static_cast<float>(-kPi);
        scan.angle_increment = static_cast<float>(2.0 * kPi / 360.0);
        scan.range_min = 0.05F;
        scan.range_max = 12.0F;
        scan.ranges.assign(360, 8.0F);
        const int center{static_cast<int>(std::lround((angle + kPi) / scan.angle_increment))};
        for (int k{-12}; k <= 12; ++k) {
            scan.ranges[static_cast<std::size_t>((center + k + 360) % 360)] = range;
        }
        scan_pub->publish(scan);
    }

    bool spin_until(const std::function<bool()> &done, std::chrono::seconds limit = 15s) {
        const auto end{std::chrono::steady_clock::now() + limit};
        while (!done()) {
            if (std::chrono::steady_clock::now() > end) {
                return false;
            }
            executor.spin_some(5ms);
            std::this_thread::sleep_for(1ms);
        }
        return true;
    }

    struct Drive {
        bool answered{false};
        Handle::SharedPtr handle{};
        std::optional<Handle::WrappedResult> result{};
        int feedback{0};
    };

    std::shared_ptr<Drive> send(double gx, double gy, double gyaw, const std::string &frame = "odom") {
        auto drive{std::make_shared<Drive>()};
        Action::Goal goal{};
        goal.pose.header.frame_id = frame;
        goal.pose.pose.position.x = gx;
        goal.pose.pose.position.y = gy;
        goal.pose.pose.orientation.z = std::sin(gyaw / 2.0);
        goal.pose.pose.orientation.w = std::cos(gyaw / 2.0);
        rclcpp_action::Client<Action>::SendGoalOptions options{};
        options.goal_response_callback = [drive](const Handle::SharedPtr &handle) {
            drive->answered = true;
            drive->handle = handle;
        };
        options.feedback_callback = [drive](const Handle::SharedPtr &,
                                            const std::shared_ptr<const Action::Feedback> &) {
            ++drive->feedback;
        };
        options.result_callback = [drive](const Handle::WrappedResult &r) { drive->result = r; };
        client->async_send_goal(goal, options);
        return drive;
    }

    void expect_reached(double gx, double gy, double gyaw) {
        const auto drive{send(gx, gy, gyaw)};
        ASSERT_TRUE(spin_until([&]() { return drive->result.has_value(); }));
        EXPECT_EQ(drive->result->code, rclcpp_action::ResultCode::SUCCEEDED);
        EXPECT_LT(std::hypot(gx - x, gy - y), 0.06);
        EXPECT_LT(std::abs(shortest_turn(yaw, gyaw)), 0.06);
        EXPECT_GT(drive->feedback, 0);
    }

    double x{0.0}, y{0.0}, yaw{0.0}, max_speed{0.0};
    bool odom_on{true};
    geometry_msgs::msg::Twist cmd{};
    std::shared_ptr<ControllerNode> controller{};
    rclcpp::Node::SharedPtr robot{};
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub{};
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub{};
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub{};
    rclcpp_action::Client<Action>::SharedPtr client{};
    rclcpp::TimerBase::SharedPtr timer{};
    rclcpp::executors::SingleThreadedExecutor executor{};
};

TEST_F(ControllerTest, ReachesPosesInFrontAndBehind) {
    start();
    expect_reached(1.5, 0.5, kPi / 2.0);
    expect_reached(-0.5, 0.0, kPi); // behind the robot, heading on the seam
    EXPECT_LE(max_speed, 1.5 + 1e-9);
}

TEST_F(ControllerTest, StopsAtAnObstacle) {
    start();
    const auto drive{send(5.0, 0.0, 0.0)};
    ASSERT_TRUE(spin_until([&]() { return x > 0.3; }));
    publish_obstacle(0.0, 0.3F);
    ASSERT_TRUE(spin_until([&]() { return drive->result.has_value(); }));
    EXPECT_EQ(drive->result->code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(drive->result->result->error_code, ControllerNode::kErrorObstacle);
    ASSERT_TRUE(spin_until([&]() { return cmd.linear.x == 0.0 && cmd.angular.z == 0.0; }));
}

TEST_F(ControllerTest, TurnsAwayFromAnObstacleThatIsNotInTheWay) {
    start();
    publish_obstacle(0.0, 0.3F);
    const auto drive{send(-1.0, 0.0, kPi)}; // behind the robot
    ASSERT_TRUE(spin_until([&]() { return std::abs(yaw) > 1.0; }));
    EXPECT_FALSE(drive->result.has_value());
    EXPECT_NEAR(x, 0.0, 1e-6); // turned on the spot
    publish_obstacle(0.0, 8.0F); // now the way ahead is free
    ASSERT_TRUE(spin_until([&]() { return drive->result.has_value(); }));
    EXPECT_EQ(drive->result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(ControllerTest, BackwardsLidarLooksAheadAtPi) {
    start({{"scan_forward_angle_rad", kPi}});
    const auto drive{send(5.0, 0.0, 0.0)};
    ASSERT_TRUE(spin_until([&]() { return x > 0.2; }));
    publish_obstacle(0.0, 0.3F); // behind the robot: no reason to stop
    const double before{x};
    ASSERT_TRUE(spin_until([&]() { return x > before + 0.3; }));
    EXPECT_FALSE(drive->result.has_value());
    publish_obstacle(kPi, 0.3F);
    ASSERT_TRUE(spin_until([&]() { return drive->result.has_value(); }));
    EXPECT_EQ(drive->result->result->error_code, ControllerNode::kErrorObstacle);
}

TEST_F(ControllerTest, CancelStopsTheRobot) {
    start();
    const auto drive{send(5.0, 0.0, 0.0)};
    ASSERT_TRUE(spin_until([&]() { return x > 0.3; }));
    client->async_cancel_goal(drive->handle);
    ASSERT_TRUE(spin_until([&]() { return drive->result.has_value(); }));
    EXPECT_EQ(drive->result->code, rclcpp_action::ResultCode::CANCELED);
    ASSERT_TRUE(spin_until([&]() { return cmd.linear.x == 0.0; }));
}

TEST_F(ControllerTest, NewGoalReplacesTheOld) {
    start();
    const auto first{send(5.0, 0.0, 0.0)};
    ASSERT_TRUE(spin_until([&]() { return x > 0.2; }));
    const auto second{send(1.0, 0.0, 0.0)};
    ASSERT_TRUE(spin_until([&]() { return second->result.has_value(); }));
    ASSERT_TRUE(first->result.has_value());
    EXPECT_EQ(first->result->result->error_code, ControllerNode::kErrorReplaced);
    EXPECT_EQ(second->result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(ControllerTest, TimeoutStartsAtTheFirstPose) {
    odom_on = false;
    start({{"goal_timeout_s", 0.5}});
    const auto drive{send(50.0, 0.0, 0.0)};
    const auto wait_end{std::chrono::steady_clock::now() + 1s};
    spin_until([&]() { return std::chrono::steady_clock::now() > wait_end; });
    EXPECT_FALSE(drive->result.has_value()); // no pose yet, so the clock has not started
    odom_on = true;
    ASSERT_TRUE(spin_until([&]() { return drive->result.has_value(); }));
    EXPECT_EQ(drive->result->result->error_code, ControllerNode::kErrorTimeout);
}

TEST_F(ControllerTest, RejectsAnotherFrame) {
    start();
    const auto drive{send(1.0, 0.0, 0.0, "map")};
    ASSERT_TRUE(spin_until([&]() { return drive->answered; }));
    EXPECT_EQ(drive->handle, nullptr);
}
