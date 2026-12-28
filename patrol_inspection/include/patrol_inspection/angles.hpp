#pragma once
#include <cmath>
#include <numbers>

namespace patrol_inspection {

/// Shortest signed turn from one heading to another, in [-pi, pi].
inline double shortest_turn(double from, double to) {
    return std::remainder(to - from, 2.0 * std::numbers::pi);
}

} // namespace patrol_inspection
