#pragma once
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace patrol_inspection {

/**
 * @brief Drives the robot straight to a pose with a proportional controller.
 *
 * Serves the same NavigateToPose action as Nav2, so either can carry out the patrol.
 * A 20 Hz loop steers toward the goal, then turns on the spot to its heading. It stops
 * in front of obstacles and does not go around them.
 */
class ControllerNode : public rclcpp::Node {
  public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;

    // Why a drive was aborted, in the error_code of the result.
    static constexpr std::uint16_t kErrorObstacle{1};
    static constexpr std::uint16_t kErrorTimeout{2};
    static constexpr std::uint16_t kErrorReplaced{3};

    explicit ControllerNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions{});

  private:
    enum class Outcome { kReached, kCancelled, kObstacle, kTimedOut, kReplaced };

    struct Pose2D {
        double x{};
        double y{};
        double yaw{};
    };

    void accepted_callback(const std::shared_ptr<GoalHandle> &goal_handle);
    void odom_callback(const nav_msgs::msg::Odometry &msg);
    void control_timer_callback();
    void feedback_timer_callback();

    /// Publish a velocity command of the type the robot takes.
    void publish_velocity(double linear_x, double angular_z);
    /// Stop the robot, send the result of the running goal and end it.
    void finish_goal(Outcome outcome);

    // Parameters.
    std::string goal_frame_{};
    double kp_linear_{};
    double kp_angular_{};
    double max_linear_mps_{};
    double max_angular_rps_{};
    double distance_tolerance_m_{};
    double yaw_tolerance_rad_{};
    double stop_range_m_{};
    double goal_timeout_s_{};
    double cone_half_angle_rad_{};
    double scan_forward_angle_rad_{};
    bool stamped_cmd_vel_{};

    // Robot state from the sensors.
    std::optional<Pose2D> pose_{};
    std::optional<sensor_msgs::msg::LaserScan> latest_scan_{};

    // The running goal. goal_handle_ is null when no goal runs.
    std::shared_ptr<GoalHandle> goal_handle_{};
    Pose2D goal_{};
    std::optional<rclcpp::Time> goal_start_{}; // set at the first pose of the goal
    bool turning_in_place_{false};             // within distance, turning to the heading
    double distance_left_m_{0.0};

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_{};
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_pub_{};
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_{};
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_{};
    rclcpp_action::Server<NavigateToPose>::SharedPtr action_server_{};
    rclcpp::TimerBase::SharedPtr control_timer_{};
    rclcpp::TimerBase::SharedPtr feedback_timer_{};
};

} // namespace patrol_inspection
