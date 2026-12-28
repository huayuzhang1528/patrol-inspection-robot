#include "patrol_inspection/controller_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "patrol_inspection/angles.hpp"
#include "patrol_inspection/scan_cone.hpp"

namespace patrol_inspection {

ControllerNode::ControllerNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node{"controller_node", options} {
    goal_frame_ = declare_parameter<std::string>("goal_frame", "odom");
    kp_linear_ = declare_parameter<double>("kp_linear", 0.8);
    kp_angular_ = declare_parameter<double>("kp_angular", 1.5);
    max_linear_mps_ = declare_parameter<double>("max_linear_mps", 0.5);
    max_angular_rps_ = declare_parameter<double>("max_angular_rps", 1.0);
    distance_tolerance_m_ = declare_parameter<double>("distance_tolerance_m", 0.04);
    yaw_tolerance_rad_ = declare_parameter<double>("yaw_tolerance_rad", 0.025);
    stop_range_m_ = declare_parameter<double>("stop_range_m", 0.35);
    goal_timeout_s_ = declare_parameter<double>("goal_timeout_s", 90.0);
    cone_half_angle_rad_ =
        declare_parameter<double>("cone_half_angle_deg", 10.0) * std::numbers::pi / 180.0;
    scan_forward_angle_rad_ = declare_parameter<double>("scan_forward_angle_rad", 0.0);
    stamped_cmd_vel_ = declare_parameter<bool>("stamped_cmd_vel", false);
    const double control_rate_hz{declare_parameter<double>("control_rate_hz", 20.0)};
    const double feedback_rate_hz{declare_parameter<double>("feedback_rate_hz", 2.0)};

    // Some bases take Twist and some TwistStamped: create only the one in use.
    if (stamped_cmd_vel_) {
        cmd_vel_stamped_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    } else {
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", 10, [this](const nav_msgs::msg::Odometry &msg) { odom_callback(msg); });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS{},
        [this](const sensor_msgs::msg::LaserScan &msg) { latest_scan_ = msg; });

    action_server_ = rclcpp_action::create_server<NavigateToPose>(
        this, "navigate_to_pose",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal> goal) {
            // Odometry is the only pose this node has, so it cannot serve other frames.
            if (goal->pose.header.frame_id != goal_frame_) {
                RCLCPP_WARN(get_logger(), "goal rejected: frame '%s', expected '%s'",
                            goal->pose.header.frame_id.c_str(), goal_frame_.c_str());
                return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        // The control loop sees the request and stops the robot.
        [](const std::shared_ptr<GoalHandle> &) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<GoalHandle> &goal_handle) { accepted_callback(goal_handle); });

    // create_timer uses the node clock: simulation time in Gazebo.
    control_timer_ = create_timer(std::chrono::duration<double>{1.0 / control_rate_hz},
                                  [this]() { control_timer_callback(); });
    feedback_timer_ = create_timer(std::chrono::duration<double>{1.0 / feedback_rate_hz},
                                   [this]() { feedback_timer_callback(); });
}

void ControllerNode::accepted_callback(const std::shared_ptr<GoalHandle> &goal_handle) {
    if (goal_handle_) {
        finish_goal(Outcome::kReplaced);
    }
    const auto &pose{goal_handle->get_goal()->pose.pose};
    goal_handle_ = goal_handle;
    goal_ = Pose2D{pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)};
    turning_in_place_ = false;
    // The timeout clock starts at the first pose, not when the goal arrives.
    goal_start_.reset();
    if (pose_) {
        goal_start_ = now();
        distance_left_m_ = std::hypot(goal_.x - pose_->x, goal_.y - pose_->y);
    }
    RCLCPP_INFO(get_logger(), "drive to (%.2f, %.2f), heading %.2f rad", goal_.x, goal_.y,
                goal_.yaw);
}

void ControllerNode::odom_callback(const nav_msgs::msg::Odometry &msg) {
    pose_ = Pose2D{msg.pose.pose.position.x, msg.pose.pose.position.y,
                   tf2::getYaw(msg.pose.pose.orientation)};
    if (goal_handle_ && !goal_start_) {
        goal_start_ = now();
    }
}

void ControllerNode::control_timer_callback() {
    if (!goal_handle_) {
        return;
    }
    if (goal_handle_->is_canceling()) {
        finish_goal(Outcome::kCancelled);
        return;
    }
    if (!pose_ || !goal_start_) {
        return; // still waiting for the first pose
    }
    // Timeout, counted with the node clock (simulation time in Gazebo).
    if ((now() - *goal_start_).seconds() > goal_timeout_s_) {
        finish_goal(Outcome::kTimedOut);
        return;
    }

    distance_left_m_ = std::hypot(goal_.x - pose_->x, goal_.y - pose_->y);

    // Within the distance: stop driving and turn to the goal heading. The phase is kept
    // so that a few millimeters of drift while turning does not restart the drive; it
    // ends only if the robot drifts twice the tolerance away.
    if (distance_left_m_ <= distance_tolerance_m_) {
        turning_in_place_ = true;
    } else if (distance_left_m_ > 2.0 * distance_tolerance_m_) {
        turning_in_place_ = false;
    }

    if (turning_in_place_) {
        const double heading_error{shortest_turn(pose_->yaw, goal_.yaw)};
        const bool heading_ok{std::abs(heading_error) <= yaw_tolerance_rad_};
        if (heading_ok && distance_left_m_ <= distance_tolerance_m_) {
            finish_goal(Outcome::kReached);
            return;
        }
        if (!heading_ok) {
            publish_velocity(0.0, std::clamp(kp_angular_ * heading_error, -max_angular_rps_,
                                             max_angular_rps_));
            return;
        }
        // Heading reached but the turn drifted the robot out of the distance tolerance:
        // drive back in, then turn again.
        turning_in_place_ = false;
    }

    // Drive: both commands at once, so the robot follows a curve.
    const double bearing{std::atan2(goal_.y - pose_->y, goal_.x - pose_->x)};
    const double bearing_error{shortest_turn(pose_->yaw, bearing)};
    const double angular{
        std::clamp(kp_angular_ * bearing_error, -max_angular_rps_, max_angular_rps_)};

    // Something is close ahead: give up if it is in the way of the goal, otherwise turn
    // away from it before driving on.
    const auto ahead{latest_scan_ ? cone_average(*latest_scan_, scan_forward_angle_rad_,
                                                 cone_half_angle_rad_)
                                  : std::nullopt};
    if (ahead && *ahead < stop_range_m_) {
        if (std::abs(bearing_error) <= cone_half_angle_rad_) {
            RCLCPP_WARN(get_logger(), "obstacle at %.2f m ahead", *ahead);
            finish_goal(Outcome::kObstacle);
        } else {
            publish_velocity(0.0, angular);
        }
        return;
    }

    // cos(error) <= 0 when the goal is beside or behind: turn on the spot.
    const double linear{std::min(kp_linear_ * distance_left_m_, max_linear_mps_) *
                        std::max(0.0, std::cos(bearing_error))};
    publish_velocity(linear, angular);
}

void ControllerNode::feedback_timer_callback() {
    if (!goal_handle_ || !pose_ || !goal_start_) {
        return;
    }
    auto feedback{std::make_shared<NavigateToPose::Feedback>()};
    feedback->current_pose.header.stamp = now();
    feedback->current_pose.header.frame_id = goal_frame_;
    feedback->current_pose.pose.position.x = pose_->x;
    feedback->current_pose.pose.position.y = pose_->y;
    tf2::Quaternion rotation{};
    rotation.setRPY(0.0, 0.0, pose_->yaw);
    feedback->current_pose.pose.orientation = tf2::toMsg(rotation);
    feedback->navigation_time = now() - *goal_start_;
    feedback->distance_remaining = static_cast<float>(distance_left_m_);
    goal_handle_->publish_feedback(feedback);
}

void ControllerNode::publish_velocity(double linear_x, double angular_z) {
    geometry_msgs::msg::TwistStamped cmd{};
    cmd.twist.linear.x = linear_x;
    cmd.twist.angular.z = angular_z;
    if (stamped_cmd_vel_) {
        cmd.header.stamp = now();
        cmd.header.frame_id = "base_link";
        cmd_vel_stamped_pub_->publish(cmd);
    } else {
        cmd_vel_pub_->publish(cmd.twist);
    }
}

void ControllerNode::finish_goal(Outcome outcome) {
    publish_velocity(0.0, 0.0);
    auto result{std::make_shared<NavigateToPose::Result>()};
    const auto abort{[&](std::uint16_t code, const char *reason) {
        result->error_code = code;
        result->error_msg = reason;
        RCLCPP_WARN(get_logger(), "drive aborted: %s, %.2f m left", reason, distance_left_m_);
        goal_handle_->abort(result);
    }};
    switch (outcome) {
        case Outcome::kReached:
            RCLCPP_INFO(get_logger(), "goal reached, %.3f m off", distance_left_m_);
            goal_handle_->succeed(result);
            break;
        case Outcome::kCancelled:
            RCLCPP_INFO(get_logger(), "drive cancelled, %.2f m left", distance_left_m_);
            goal_handle_->canceled(result);
            break;
        case Outcome::kObstacle: abort(kErrorObstacle, "obstacle ahead"); break;
        case Outcome::kTimedOut: abort(kErrorTimeout, "timed out"); break;
        case Outcome::kReplaced: abort(kErrorReplaced, "replaced by a new goal"); break;
    }
    goal_handle_.reset();
    goal_start_.reset();
    turning_in_place_ = false;
}

} // namespace patrol_inspection
