#include <cmath>
#include <limits>
#include <numbers>

#include <gtest/gtest.h>

#include "patrol_inspection/angles.hpp"
#include "patrol_inspection/checkpoint_params.hpp"
#include "patrol_inspection/inspection.hpp"
#include "patrol_inspection/patrol_queue.hpp"

using namespace patrol_inspection;
constexpr double kPi{std::numbers::pi};

namespace {

/// 360 beams over the full circle, one per degree, all at the same range.
sensor_msgs::msg::LaserScan full_scan(float range) {
    sensor_msgs::msg::LaserScan scan{};
    scan.angle_min = static_cast<float>(-kPi);
    scan.angle_increment = static_cast<float>(2.0 * kPi / 360.0);
    scan.angle_max = static_cast<float>(kPi) - scan.angle_increment;
    scan.range_min = 0.1F;
    scan.range_max = 12.0F;
    scan.ranges.assign(360, range);
    return scan;
}

constexpr double rad(double deg) { return deg * kPi / 180.0; }

} // namespace

TEST(ShortestTurn, CrossesTheSeam) {
    EXPECT_NEAR(shortest_turn(rad(170), rad(-170)), rad(20), 1e-9);
    EXPECT_NEAR(shortest_turn(rad(-170), rad(170)), rad(-20), 1e-9);
    EXPECT_NEAR(shortest_turn(0.0, rad(90) + 6.0 * kPi), rad(90), 1e-9);
}

TEST(ConeAverage, UsesOnlyTheBeamsInTheCone) {
    auto scan{full_scan(5.0F)};
    for (int beam{175}; beam <= 185; ++beam) { // 5 degrees to each side of straight ahead
        scan.ranges[static_cast<std::size_t>(beam)] = 1.0F;
    }
    EXPECT_NEAR(cone_average(scan, 0.0, rad(5)).value(), 1.0, 1e-6);
    EXPECT_NEAR(cone_average(scan, rad(90), rad(5)).value(), 5.0, 1e-6);
}

TEST(ConeAverage, WrapsAroundForALidarMountedBackwards) {
    auto scan{full_scan(5.0F)};
    for (int offset{-5}; offset <= 5; ++offset) {
        scan.ranges[static_cast<std::size_t>((offset + 360) % 360)] = 2.0F;
    }
    EXPECT_NEAR(cone_average(scan, kPi, rad(5)).value(), 2.0, 1e-6);
}

TEST(ConeAverage, SkipsInvalidRanges) {
    auto scan{full_scan(std::numeric_limits<float>::infinity())};
    EXPECT_FALSE(cone_average(scan, 0.0, rad(5)));
    scan.ranges[180] = 3.0F;
    scan.ranges[181] = 0.01F; // below range_min
    scan.ranges[182] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_NEAR(cone_average(scan, 0.0, rad(5)).value(), 3.0, 1e-6);
    EXPECT_FALSE(cone_average(sensor_msgs::msg::LaserScan{}, 0.0, rad(5)));
}

TEST(ConeAverage, DoesNotWrapAPartialScan) {
    sensor_msgs::msg::LaserScan scan{full_scan(4.0F)};
    scan.angle_min = static_cast<float>(-kPi / 2.0);
    scan.ranges.assign(181, 4.0F);
    EXPECT_TRUE(cone_average(scan, 0.0, rad(5)));
    EXPECT_FALSE(cone_average(scan, kPi, rad(5)));
}

TEST(Inspection, DoorAndRoom) {
    EXPECT_FALSE(door_is_open(1.55, 1.55, 0.4));
    EXPECT_FALSE(door_is_open(1.9, 1.55, 0.4));
    EXPECT_TRUE(door_is_open(2.0, 1.55, 0.4));
    EXPECT_TRUE(door_is_open(std::nullopt, 1.55, 0.4));
    EXPECT_TRUE(room_is_blocked(0.8, 1.0));
    EXPECT_FALSE(room_is_blocked(1.2, 1.0));
    EXPECT_FALSE(room_is_blocked(std::nullopt, 1.0));
}

TEST(Inspection, IgnoresTheBuilding) {
    const std::vector<std::string> ignored{"wall", "door"};
    EXPECT_FALSE(is_reportable("wall_north", ignored));
    EXPECT_TRUE(is_reportable("person", ignored));
    EXPECT_TRUE(is_reportable("firewall_box", ignored)); // only the start counts
}

TEST(Inspection, WallHidesTheObjectBehindIt) {
    const auto scan{full_scan(2.0F)};
    EXPECT_TRUE(has_line_of_sight(scan, 1.0, 0.5, 0.4));   // in front of the wall
    EXPECT_TRUE(has_line_of_sight(scan, 0.0, 2.2, 0.4));   // the object itself is hit
    EXPECT_FALSE(has_line_of_sight(scan, -3.0, 0.0, 0.4)); // behind the wall
}

TEST(PatrolQueue, VisitsInOrder) {
    PatrolQueue queue{3, 2};
    for (std::size_t expected{0}; expected < 3; ++expected) {
        EXPECT_EQ(queue.current(), expected);
        queue.reached();
        EXPECT_EQ(queue.attempts(expected), 1);
    }
    EXPECT_FALSE(queue.current());
}

TEST(PatrolQueue, RetriesAtTheEndThenGivesUp) {
    PatrolQueue queue{2, 2};
    EXPECT_TRUE(queue.failed()); // 0 goes to the back
    EXPECT_EQ(queue.current(), 1U);
    queue.reached();
    EXPECT_EQ(queue.current(), 0U);
    EXPECT_FALSE(queue.failed()); // second and last try
    EXPECT_FALSE(queue.current());
    EXPECT_EQ(queue.attempts(0), 2);
    EXPECT_FALSE(queue.failed()); // nothing left, no harm
}

TEST(LoadCheckpoints, JoinsTheArraysAndRefusesUnequalLengths) {
    rclcpp::init(0, nullptr);
    const std::vector<rclcpp::Parameter> good{
        {"checkpoint_ids", std::vector<std::int64_t>{7, 9}},
        {"kind", std::vector<std::int64_t>{0, 1}},
        {"x", std::vector<double>{1.0, 2.0}},
        {"y", std::vector<double>{3.0, 4.0}},
        {"heading", std::vector<double>{0.0, 1.5}},
        {"doorway_distance_m", std::vector<double>{0.0, 1.6}}};
    rclcpp::Node node{"good", rclcpp::NodeOptions{}.parameter_overrides(good)};
    const auto checkpoints{load_checkpoints(node)};
    ASSERT_EQ(checkpoints.size(), 2U);
    EXPECT_EQ(checkpoints[1].id, 9U);
    EXPECT_EQ(checkpoints[1].kind, kKindDoor);
    EXPECT_DOUBLE_EQ(checkpoints[1].doorway_distance_m, 1.6);

    auto bad{good};
    bad[2] = rclcpp::Parameter{"x", std::vector<double>{1.0}};
    rclcpp::Node bad_node{"bad", rclcpp::NodeOptions{}.parameter_overrides(bad)};
    EXPECT_TRUE(load_checkpoints(bad_node).empty());
    rclcpp::shutdown();
}
