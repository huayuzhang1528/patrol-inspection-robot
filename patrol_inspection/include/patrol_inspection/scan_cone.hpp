#pragma once
#include <cmath>
#include <numbers>
#include <optional>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace patrol_inspection {

/**
 * @brief Average of the finite ranges within a cone of a scan.
 * @param scan The scan.
 * @param forward_angle_rad Angle in the scan's frame that points straight ahead of the
 *        robot: 0 for a lidar facing forward, pi for a lidar mounted backwards.
 * @param half_angle_rad Half the width of the cone.
 * @return The average in meters, or nothing when no beam in the cone has a finite range
 *         between range_min and range_max.
 */
inline std::optional<double> cone_average(const sensor_msgs::msg::LaserScan &scan,
                                   double forward_angle_rad, double half_angle_rad) {
    if (scan.ranges.empty() || scan.angle_increment == 0.0F) {
        return std::nullopt;
    }
    // Index of the beam closest to straight ahead: its angle from angle_min, taken in
    // [0, 2 pi), divided by the increment. pi on a scan from -pi to pi gives the last beam
    // (or index 0, the same direction).
    const double two_pi{2.0 * std::numbers::pi};
    const double increment{static_cast<double>(scan.angle_increment)};
    double from_min{std::fmod(forward_angle_rad - scan.angle_min, two_pi)};
    if (from_min < 0.0) {
        from_min += two_pi;
    }
    const auto count{static_cast<long>(scan.ranges.size())};
    const long center{std::lround(from_min / increment)};
    const long half_beams{std::lround(half_angle_rad / increment)};
    // A scan over the full circle wraps around; a partial one uses only the beams it has.
    const bool full_circle{static_cast<double>(count) * increment > two_pi - 2.0 * increment};

    double sum{0.0};
    int used{0};
    for (long k{-half_beams}; k <= half_beams; ++k) {
        long index{center + k};
        if (full_circle) {
            index = ((index % count) + count) % count;
        } else if (index < 0 || index >= count) {
            continue;
        }
        const float range{scan.ranges[static_cast<std::size_t>(index)]};
        if (std::isfinite(range) && range >= scan.range_min && range <= scan.range_max) {
            sum += range;
            ++used;
        }
    }
    if (used == 0) {
        return std::nullopt;
    }
    return sum / used;
}

} // namespace patrol_inspection
