// The mission runs against a scripted navigation server and scripted sensors.
#include <cmath>
#include <functional>

#include <gtest/gtest.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include "patrol_inspection/mission_node.hpp"

using namespace patrol_inspection;
using namespace std::chrono_literals;
using Action = MissionNode::NavigateToPose;
using ServerHandle = rclcpp_action::ServerGoalHandle<Action>;
using Report = patrol_interfaces::msg::InspectionReport;

class MissionTest : public ::testing::Test {
  protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    /// Checkpoint 1 is a room at x = 1, checkpoint 2 a door at x = 2, 1.5 m from its doorway.
    void start(std::vector<rclcpp::Parameter> extra = {}) {
        std::vector<rclcpp::Parameter> parameters{
            {"checkpoint_ids", std::vector<std::int64_t>{1, 2}},
            {"kind", std::vector<std::int64_t>{0, 1}},
            {"x", std::vector<double>{1.0, 2.0}},
            {"y", std::vector<double>{0.0, 0.0}},
            {"heading", std::vector<double>{0.0, 0.0}},
            {"doorway_distance_m", std::vector<double>{0.0, 1.5}},
            {"sensor_timeout_s", 0.5}};
        parameters.insert(parameters.end(), extra.begin(), extra.end());

        world = std::make_shared<rclcpp::Node>("world");
        server = rclcpp_action::create_server<Action>(
            world, "navigate_to_pose",
            [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal>) {
                if (rejections > 0) {
                    --rejections;
                    return rclcpp_action::GoalResponse::REJECT;
                }
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [](const std::shared_ptr<ServerHandle> &) {
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](const std::shared_ptr<ServerHandle> &handle) {
                running = handle;
                goals.push_back(handle->get_goal()->pose.pose.position.x);
            });
        scan_pub = world->create_publisher<sensor_msgs::msg::LaserScan>("scan",
                                                                        rclcpp::SensorDataQoS{});
        camera_pub = world->create_publisher<ros_gz_interfaces::msg::LogicalCameraImage>(
            "logical_camera", 10);
        climate_pub = world->create_publisher<patrol_interfaces::msg::Climate>("climate", 10);
        report_sub = world->create_subscription<Report>(
            "inspection_report", rclcpp::QoS{50}.transient_local(),
            [this](const Report &report) { reports.push_back(report); });
        active_client = world->create_client<std_srvs::srv::SetBool>("set_patrol_active");
        tf = std::make_unique<tf2_ros::StaticTransformBroadcaster>(world);
        geometry_msgs::msg::TransformStamped odom_to_lidar{};
        odom_to_lidar.header.frame_id = "odom";
        odom_to_lidar.child_frame_id = "lidar";
        odom_to_lidar.transform.translation.x = 10.0;
        odom_to_lidar.transform.rotation.w = 1.0;
        tf->sendTransform(odom_to_lidar);
        timer = world->create_wall_timer(20ms, [this]() { step(); });

        mission = std::make_shared<MissionNode>(
            rclcpp::NodeOptions{}.parameter_overrides(parameters));
        executor.add_node(world);
        executor.add_node(mission);
    }

    void step() {
        if (running && running->is_canceling()) {
            running->canceled(std::make_shared<Action::Result>());
            running.reset();
            ++cancelled;
        } else if (running && !hold) {
            const auto done{std::exchange(running, nullptr)};
            if (failures > 0) {
                --failures;
                done->abort(std::make_shared<Action::Result>());
            } else {
                done->succeed(std::make_shared<Action::Result>());
            }
        }
        if (!sensors_on) {
            return;
        }
        sensor_msgs::msg::LaserScan scan{};
        scan.header.stamp = world->now();
        scan.header.frame_id = "lidar";
        scan.angle_min = -3.1415F;
        scan.angle_increment = 0.0174533F;
        scan.range_max = 12.0F;
        scan.ranges.assign(360, range);
        scan_pub->publish(scan);
        ros_gz_interfaces::msg::LogicalCameraImage image{};
        image.header.stamp = world->now();
        image.header.frame_id = "lidar";
        for (const auto &[name, distance] : models) {
            auto &model{image.model.emplace_back()};
            model.name = name;
            model.pose.position.x = distance;
            model.pose.orientation.w = 1.0;
        }
        camera_pub->publish(image);
        patrol_interfaces::msg::Climate climate{};
        climate.header.stamp = rclcpp::Clock{RCL_SYSTEM_TIME}.now() + climate_clock_error;
        climate.temperature_c = temperature_c;
        climate_pub->publish(climate);
    }

    void set_active(bool active) {
        ASSERT_TRUE(spin_until([this]() { return active_client->service_is_ready(); }));
        auto request{std::make_shared<std_srvs::srv::SetBool::Request>()};
        request->data = active;
        auto answer{active_client->async_send_request(request)};
        ASSERT_TRUE(spin_until([&]() { return answer.wait_for(0s) == std::future_status::ready; }));
        EXPECT_TRUE(answer.get()->success);
    }

    bool spin_until(const std::function<bool()> &done, std::chrono::milliseconds limit = 10s) {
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

    bool hold{false};
    bool sensors_on{true};
    int failures{0};
    int rejections{0};
    int cancelled{0};
    float range{3.0F};
    float temperature_c{21.0F};
    rclcpp::Duration climate_clock_error{0, 0};
    std::vector<std::pair<std::string, double>> models{};
    std::vector<double> goals{};
    std::vector<Report> reports{};
    std::shared_ptr<ServerHandle> running{};

    rclcpp::Node::SharedPtr world{};
    std::shared_ptr<MissionNode> mission{};
    rclcpp_action::Server<Action>::SharedPtr server{};
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub{};
    rclcpp::Publisher<ros_gz_interfaces::msg::LogicalCameraImage>::SharedPtr camera_pub{};
    rclcpp::Publisher<patrol_interfaces::msg::Climate>::SharedPtr climate_pub{};
    rclcpp::Subscription<Report>::SharedPtr report_sub{};
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr active_client{};
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf{};
    rclcpp::TimerBase::SharedPtr timer{};
    rclcpp::executors::SingleThreadedExecutor executor{};
};

TEST_F(MissionTest, VisitsAndReportsInOrder) {
    models = {{"wall_east", 1.0}, {"crate", 2.0}, {"person", 6.0}}; // the person is out of sight
    start();
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
    EXPECT_EQ(goals, (std::vector<double>{1.0, 2.0}));
    EXPECT_EQ(reports[0].finding, Report::CLEAR);
    EXPECT_EQ(reports[1].finding, Report::DOOR_OPEN); // 3.0 m is past the doorway at 1.5 m
    EXPECT_NEAR(reports[0].range_m, 3.0, 1e-4);
    ASSERT_EQ(reports[0].objects.size(), 1U);
    EXPECT_EQ(reports[0].objects[0].name, "crate");
    EXPECT_NEAR(reports[0].objects[0].position.x, 12.0, 1e-6); // in odom, not in the camera frame
}

TEST_F(MissionTest, FailedCheckpointIsTriedAgainAtTheEnd) {
    failures = 1;
    range = 0.6F;
    start();
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
    EXPECT_EQ(goals, (std::vector<double>{1.0, 2.0, 1.0}));
    EXPECT_EQ(reports[0].finding, Report::DOOR_CLOSED);
    EXPECT_EQ(reports[1].finding, Report::BLOCKED);
    EXPECT_EQ(reports[1].attempts, 2);
}

TEST_F(MissionTest, GivesUpAfterTheLastAttempt) {
    failures = 4;
    start();
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
    EXPECT_EQ(goals.size(), 4U);
    EXPECT_EQ(reports[0].finding, Report::NOT_REACHED);
    EXPECT_EQ(reports[1].finding, Report::NOT_REACHED);
}

TEST_F(MissionTest, PauseCancelsAndResumeSendsTheSameGoal) {
    hold = true;
    start();
    ASSERT_TRUE(spin_until([this]() { return goals.size() == 1; }));
    set_active(false);
    ASSERT_TRUE(spin_until([this]() { return cancelled == 1; }));
    EXPECT_FALSE(spin_until([this]() { return goals.size() > 1; }, 500ms)); // stays paused
    hold = false;
    set_active(true);
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
    EXPECT_EQ(goals, (std::vector<double>{1.0, 1.0, 2.0}));
    EXPECT_EQ(reports[0].attempts, 1); // the pause is not a failed attempt
}

TEST_F(MissionTest, RejectedGoalIsNotAFailedAttempt) {
    rejections = 2;
    start();
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
    EXPECT_EQ(goals, (std::vector<double>{1.0, 2.0}));
    EXPECT_EQ(reports[0].attempts, 1);
}

TEST_F(MissionTest, WaitsForTheOperator) {
    start({{"autostart", false}});
    EXPECT_FALSE(spin_until([this]() { return !goals.empty(); }, 500ms));
    set_active(true);
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
}

TEST_F(MissionTest, ReportsMissingSensorData) {
    sensors_on = false;
    start();
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
    EXPECT_EQ(reports[0].finding, Report::NO_DATA);
}

TEST_F(MissionTest, ReportsTheClimateMeasuredAtTheCheckpoint) {
    temperature_c = 35.0F;
    start({{"use_climate", true}, {"max_temperature_c", 30.0}});
    ASSERT_TRUE(spin_until([this]() { return !reports.empty(); }));
    ASSERT_EQ(reports[0].climate.size(), 1U);
    EXPECT_FLOAT_EQ(reports[0].climate[0].temperature_c, 35.0F);
    EXPECT_TRUE(reports[0].too_warm);
}

TEST_F(MissionTest, IgnoresAReadingFromBeforeTheArrival) {
    climate_clock_error = rclcpp::Duration::from_seconds(-60.0);
    start({{"use_climate", true}, {"climate_timeout_s", 1.0}});
    ASSERT_TRUE(spin_until([this]() { return reports.size() == 2; }));
    EXPECT_TRUE(reports[0].climate.empty());
    EXPECT_FALSE(reports[0].too_warm);
    EXPECT_EQ(reports[0].finding, Report::CLEAR); // the rest of the inspection still counts
}
