#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <patrol_interfaces/msg/climate.hpp>
#include <patrol_interfaces/msg/inspection_report.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros_gz_interfaces/msg/logical_camera_image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "patrol_inspection/checkpoint_params.hpp"
#include "patrol_inspection/patrol_queue.hpp"

namespace patrol_inspection {

/**
 * @brief Runs the patrol: drive to a checkpoint, inspect it, report, go to the next.
 *
 * Driving is left to whoever serves the NavigateToPose action. A 10 Hz loop moves the
 * mission from one phase to the next, so every wait has a timeout and no callback blocks.
 */
class MissionNode : public rclcpp::Node {
  public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
    using Report = patrol_interfaces::msg::InspectionReport;

    explicit MissionNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions{});

  private:
    enum class Phase { kPaused, kReady, kDriving, kInspecting, kDone };

    void tick();
    void set_active(bool active);
    void send_goal();
    void drive_ended(bool reached);
    /// Inspect once the sensor data is newer than the arrival.
    void try_inspection();
    /// The latest climate reading, if it was measured after the arrival.
    bool climate_is_new() const;
    std::vector<patrol_interfaces::msg::DetectedObject> find_objects();
    /// Publish the report, log it and add it to the report file.
    void publish_report(Report report, std::optional<double> range_m);

    // Parameters.
    std::vector<Checkpoint> checkpoints_{};
    std::string goal_frame_{};
    std::string report_file_{};
    std::vector<std::string> ignored_models_{};
    double cone_half_angle_rad_{};
    double scan_forward_angle_rad_{};
    double door_tolerance_m_{};
    double blocked_range_m_{};
    double sight_margin_m_{};
    double sensor_timeout_s_{};
    bool use_climate_{};
    double climate_timeout_s_{};
    double max_temperature_c_{};
    bool exit_when_done_{};

    PatrolQueue queue_{0, 1};
    Phase phase_{Phase::kPaused};
    /// Grows with every goal sent or given up, so that late answers can be told apart.
    std::uint64_t drive_id_{0};
    GoalHandle::SharedPtr goal_handle_{};
    rclcpp::Time arrival_{};
    /// The same moment in system time, which the climate sensor uses.
    rclcpp::Time arrival_system_{0, 0, RCL_SYSTEM_TIME};
    /// Rejected goals in a row. Nav2 rejects goals until it has finished starting.
    int rejections_{0};
    rclcpp::Time next_goal_{};

    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_{};
    ros_gz_interfaces::msg::LogicalCameraImage::ConstSharedPtr camera_{};
    patrol_interfaces::msg::Climate::ConstSharedPtr climate_{};

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_{};
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_{};
    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_{};
    rclcpp::Publisher<Report>::SharedPtr report_pub_{};
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_{};
    rclcpp::Subscription<ros_gz_interfaces::msg::LogicalCameraImage>::SharedPtr camera_sub_{};
    rclcpp::Subscription<patrol_interfaces::msg::Climate>::SharedPtr climate_sub_{};
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr active_srv_{};
    rclcpp::TimerBase::SharedPtr timer_{};
};

} // namespace patrol_inspection
