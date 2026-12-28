#pragma once
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace patrol_inspection {

// The kinds of checkpoint in the kind array of the YAML file.
inline constexpr std::int64_t kKindRoom{0};
inline constexpr std::int64_t kKindDoor{1};

/// One checkpoint, read from the parameters of the YAML file.
struct Checkpoint {
    std::uint32_t id{};
    std::int64_t kind{};
    double x{};
    double y{};
    double heading{};
    double doorway_distance_m{};
};

/**
 * @brief Declare the checkpoint arrays on a node and read them.
 *
 * Declares checkpoint_ids, kind, x, y, heading and doorway_distance_m, each with an
 * empty default, and joins them into one Checkpoint per id. Logs an error and returns
 * an empty vector when the arrays do not all have the same length.
 */
inline std::vector<Checkpoint> load_checkpoints(rclcpp::Node &node) {
    const auto ids{node.declare_parameter<std::vector<std::int64_t>>("checkpoint_ids",
                                                                     std::vector<std::int64_t>{})};
    const auto kinds{node.declare_parameter<std::vector<std::int64_t>>("kind",
                                                                       std::vector<std::int64_t>{})};
    const auto xs{node.declare_parameter<std::vector<double>>("x", std::vector<double>{})};
    const auto ys{node.declare_parameter<std::vector<double>>("y", std::vector<double>{})};
    const auto headings{node.declare_parameter<std::vector<double>>("heading", std::vector<double>{})};
    const auto doorways{node.declare_parameter<std::vector<double>>("doorway_distance_m",
                                                                    std::vector<double>{})};

    const std::size_t count{ids.size()};
    if (kinds.size() != count || xs.size() != count || ys.size() != count ||
        headings.size() != count || doorways.size() != count) {
        RCLCPP_ERROR(node.get_logger(),
                     "checkpoint arrays differ in length: ids %zu, kind %zu, x %zu, y %zu, "
                     "heading %zu, doorway_distance_m %zu",
                     count, kinds.size(), xs.size(), ys.size(), headings.size(), doorways.size());
        return {};
    }
    if (count == 0) {
        RCLCPP_WARN(node.get_logger(), "no checkpoints in the parameters");
    }

    std::vector<Checkpoint> checkpoints{};
    checkpoints.reserve(count);
    for (std::size_t i{0}; i < count; ++i) {
        checkpoints.push_back(Checkpoint{static_cast<std::uint32_t>(ids[i]), kinds[i], xs[i], ys[i],
                                         headings[i], doorways[i]});
    }
    return checkpoints;
}

} // namespace patrol_inspection
