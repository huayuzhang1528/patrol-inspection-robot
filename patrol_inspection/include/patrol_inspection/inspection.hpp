#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <sensor_msgs/msg/laser_scan.hpp>

#include "patrol_inspection/scan_cone.hpp"

namespace patrol_inspection {

/// A door is open when the laser looks past the plane of the doorway.
/// No range at all means that nothing is within reach of the lidar, so also open.
inline bool door_is_open(std::optional<double> range_ahead_m, double doorway_distance_m,
                         double tolerance_m) {
    return !range_ahead_m || *range_ahead_m > doorway_distance_m + tolerance_m;
}

/// Something stands right in front of the robot.
inline bool room_is_blocked(std::optional<double> range_ahead_m, double blocked_range_m) {
    return range_ahead_m && *range_ahead_m < blocked_range_m;
}

/// Models that belong to the building are matched by the start of their name.
inline bool is_reportable(const std::string &model_name,
                          const std::vector<std::string> &ignored_prefixes) {
    return std::none_of(ignored_prefixes.begin(), ignored_prefixes.end(),
                        [&model_name](const std::string &prefix) {
                            return model_name.starts_with(prefix);
                        });
}

/**
 * @brief Whether the lidar has a free line to a point.
 *
 * The simulated camera also lists models behind walls. A beam that ends well short of
 * the object means that something hides it. Objects lower than the lidar give a longer
 * range and count as visible.
 *
 * @param x_m, y_m The point in the lidar frame.
 * @param margin_m Allowance for the size of the object itself.
 */
inline bool has_line_of_sight(const sensor_msgs::msg::LaserScan &scan, double x_m, double y_m,
                              double margin_m) {
    constexpr double half_cone_rad{0.02};
    const auto range{cone_average(scan, std::atan2(y_m, x_m), half_cone_rad)};
    return !range || *range > std::hypot(x_m, y_m) - margin_m;
}

} // namespace patrol_inspection
