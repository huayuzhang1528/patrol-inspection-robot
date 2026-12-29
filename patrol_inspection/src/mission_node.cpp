#include "patrol_inspection/mission_node.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <limits>
#include <numbers>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "patrol_inspection/inspection.hpp"

namespace patrol_inspection {

namespace {

const char *finding_name(std::uint8_t finding) {
    using Report = patrol_interfaces::msg::InspectionReport;
    switch (finding) {
        case Report::CLEAR: return "clear";
        case Report::BLOCKED: return "blocked";
        case Report::DOOR_OPEN: return "door_open";
        case Report::DOOR_CLOSED: return "door_closed";
        case Report::NOT_REACHED: return "not_reached";
        default: return "no_data";
    }
}

// A rejected goal is sent again every second, this many times.
constexpr int kMaxRejections{30};

/// UTC with milliseconds, such as 2026-12-28T20:15:03.120Z.
std::string utc_text(const builtin_interfaces::msg::Time &stamp) {
    const std::time_t seconds{stamp.sec};
    std::tm utc{};
    gmtime_r(&seconds, &utc);
    char date[32];
    std::strftime(date, sizeof(date), "%Y-%m-%dT%H:%M:%S", &utc);
    char text[48];
    std::snprintf(text, sizeof(text), "%s.%03uZ", date, stamp.nanosec / 1'000'000U);
    return text;
}

} // namespace

MissionNode::MissionNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node{"mission_node", options} {
    checkpoints_ = load_checkpoints(*this);
    goal_frame_ = declare_parameter<std::string>("goal_frame", "odom");
    report_file_ = declare_parameter<std::string>("report_file", "");
    ignored_models_ = declare_parameter<std::vector<std::string>>(
        "ignored_models", std::vector<std::string>{"wall", "door", "floor", "patrol_robot"});
    cone_half_angle_rad_ =
        declare_parameter<double>("cone_half_angle_deg", 10.0) * std::numbers::pi / 180.0;
    scan_forward_angle_rad_ = declare_parameter<double>("scan_forward_angle_rad", 0.0);
    door_tolerance_m_ = declare_parameter<double>("door_tolerance_m", 0.4);
    blocked_range_m_ = declare_parameter<double>("blocked_range_m", 1.0);
    sight_margin_m_ = declare_parameter<double>("sight_margin_m", 0.4);
    sensor_timeout_s_ = declare_parameter<double>("sensor_timeout_s", 2.0);
    use_climate_ = declare_parameter<bool>("use_climate", false);
    // Longer than for the other sensors: the clock of the climate sensor may be synchronizing.
    climate_timeout_s_ = declare_parameter<double>("climate_timeout_s", 8.0);
    max_temperature_c_ = declare_parameter<double>("max_temperature_c", 30.0);
    exit_when_done_ = declare_parameter<bool>("exit_when_done", false);
    queue_ = PatrolQueue{checkpoints_.size(),
                         static_cast<int>(declare_parameter<int>("max_attempts", 2))};
    next_goal_ = now();
    phase_ = declare_parameter<bool>("autostart", true) ? Phase::kReady : Phase::kPaused;

    if (!report_file_.empty()) {
        std::ofstream{report_file_} << "checkpoint_id,finding,attempts,range_m,objects,"
                                       "temperature_c,humidity_percent,measured_at\n";
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    // Latched, so a monitor that starts late still gets the reports.
    report_pub_ = create_publisher<Report>("inspection_report",
                                           rclcpp::QoS{rclcpp::KeepLast{50}}.transient_local());
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS{},
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { scan_ = std::move(msg); });
    camera_sub_ = create_subscription<ros_gz_interfaces::msg::LogicalCameraImage>(
        "logical_camera", 10,
        [this](ros_gz_interfaces::msg::LogicalCameraImage::ConstSharedPtr msg) {
            camera_ = std::move(msg);
        });
    if (use_climate_) {
        climate_sub_ = create_subscription<patrol_interfaces::msg::Climate>(
            "climate", 10, [this](patrol_interfaces::msg::Climate::ConstSharedPtr msg) {
                climate_ = std::move(msg);
            });
    }
    active_srv_ = create_service<std_srvs::srv::SetBool>(
        "set_patrol_active", [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
                                    std_srvs::srv::SetBool::Response::SharedPtr response) {
            response->success = phase_ != Phase::kDone;
            response->message = response->success ? "" : "the patrol is over";
            if (response->success) {
                set_active(request->data);
            }
        });
    timer_ = create_timer(std::chrono::milliseconds{100}, [this]() { tick(); });
}

void MissionNode::tick() {
    if (phase_ == Phase::kReady) {
        if (!queue_.current()) {
            phase_ = Phase::kDone;
            RCLCPP_INFO(get_logger(), "patrol complete");
            if (exit_when_done_) {
                rclcpp::shutdown();
            }
        } else if (action_client_->action_server_is_ready()) {
            if (now() >= next_goal_) {
                send_goal();
            }
        } else {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for navigation");
        }
    } else if (phase_ == Phase::kInspecting) {
        try_inspection();
    }
}

void MissionNode::set_active(bool active) {
    if (active == (phase_ != Phase::kPaused)) {
        return;
    }
    RCLCPP_INFO(get_logger(), active ? "patrol resumed" : "patrol paused");
    if (active) {
        phase_ = Phase::kReady;
        return;
    }
    ++drive_id_; // answers of the running drive no longer count
    if (goal_handle_) {
        action_client_->async_cancel_goal(goal_handle_);
        goal_handle_.reset();
    }
    phase_ = Phase::kPaused;
}

void MissionNode::send_goal() {
    const Checkpoint &checkpoint{checkpoints_[*queue_.current()]};
    NavigateToPose::Goal goal{};
    goal.pose.header.frame_id = goal_frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = checkpoint.x;
    goal.pose.pose.position.y = checkpoint.y;
    goal.pose.pose.orientation.z = std::sin(checkpoint.heading / 2.0);
    goal.pose.pose.orientation.w = std::cos(checkpoint.heading / 2.0);

    const std::uint64_t id{++drive_id_};
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options{};
    options.goal_response_callback = [this, id](const GoalHandle::SharedPtr &handle) {
        if (id != drive_id_) {
            // Paused before the server answered: this drive must not go on.
            if (handle) {
                action_client_->async_cancel_goal(handle);
            }
        } else if (handle) {
            goal_handle_ = handle;
            rejections_ = 0;
        } else if (++rejections_ < kMaxRejections) {
            RCLCPP_WARN(get_logger(), "goal rejected, sending it again");
            next_goal_ = now() + rclcpp::Duration::from_seconds(1.0);
            phase_ = Phase::kReady;
        } else {
            rejections_ = 0;
            drive_ended(false);
        }
    };
    options.result_callback = [this, id](const GoalHandle::WrappedResult &result) {
        if (id == drive_id_) {
            drive_ended(result.code == rclcpp_action::ResultCode::SUCCEEDED);
        }
    };
    phase_ = Phase::kDriving;
    RCLCPP_INFO(get_logger(), "drive to checkpoint %u", checkpoint.id);
    action_client_->async_send_goal(goal, options);
}

void MissionNode::drive_ended(bool reached) {
    goal_handle_.reset();
    if (reached) {
        arrival_ = now();
        arrival_system_ = rclcpp::Clock{RCL_SYSTEM_TIME}.now();
        phase_ = Phase::kInspecting;
        return;
    }
    const std::size_t index{*queue_.current()};
    if (queue_.failed()) {
        RCLCPP_WARN(get_logger(), "checkpoint %u not reached, will try again later",
                    checkpoints_[index].id);
    } else {
        Report report{};
        report.checkpoint_id = checkpoints_[index].id;
        report.finding = Report::NOT_REACHED;
        report.attempts = static_cast<std::uint8_t>(queue_.attempts(index));
        publish_report(std::move(report), std::nullopt);
    }
    phase_ = Phase::kReady;
}

bool MissionNode::climate_is_new() const {
    return climate_
           && rclcpp::Time{climate_->header.stamp, RCL_SYSTEM_TIME} >= arrival_system_;
}

void MissionNode::try_inspection() {
    const auto is_new{[this](const auto &msg) {
        return msg && rclcpp::Time{msg->header.stamp, get_clock()->get_clock_type()} >= arrival_;
    }};
    const double waited_s{(now() - arrival_).seconds()};
    // Camera and climate sensor are optional: go on without them once the wait is over.
    if ((waited_s <= sensor_timeout_s_ && (!is_new(scan_) || !is_new(camera_)))
        || (waited_s <= climate_timeout_s_ && use_climate_ && !climate_is_new())) {
        return;
    }

    const std::size_t index{*queue_.current()};
    const Checkpoint &checkpoint{checkpoints_[index]};
    queue_.reached();

    Report report{};
    report.checkpoint_id = checkpoint.id;
    report.attempts = static_cast<std::uint8_t>(queue_.attempts(index));
    std::optional<double> range{};
    if (!is_new(scan_)) {
        report.finding = Report::NO_DATA;
    } else {
        range = cone_average(*scan_, scan_forward_angle_rad_, cone_half_angle_rad_);
        if (checkpoint.kind == kKindDoor) {
            report.finding = door_is_open(range, checkpoint.doorway_distance_m, door_tolerance_m_)
                                 ? Report::DOOR_OPEN
                                 : Report::DOOR_CLOSED;
        } else {
            report.finding =
                room_is_blocked(range, blocked_range_m_) ? Report::BLOCKED : Report::CLEAR;
        }
        if (is_new(camera_)) {
            report.objects = find_objects();
        }
    }
    if (climate_is_new()) {
        report.climate.push_back(*climate_);
        report.too_warm = climate_->temperature_c > max_temperature_c_;
    }
    publish_report(std::move(report), range);
    phase_ = Phase::kReady;
}

std::vector<patrol_interfaces::msg::DetectedObject> MissionNode::find_objects() {
    std::vector<patrol_interfaces::msg::DetectedObject> objects{};
    for (const auto &model : camera_->model) {
        if (!is_reportable(model.name, ignored_models_)) {
            continue;
        }
        geometry_msgs::msg::PoseStamped in_camera{};
        in_camera.header.frame_id = camera_->header.frame_id;
        in_camera.pose = model.pose;
        try {
            // Time zero takes the latest transform. The robot stands still here.
            const auto in_lidar{tf_buffer_->transform(in_camera, scan_->header.frame_id)};
            if (!has_line_of_sight(*scan_, in_lidar.pose.position.x, in_lidar.pose.position.y,
                                   sight_margin_m_)) {
                continue;
            }
            patrol_interfaces::msg::DetectedObject object{};
            object.name = model.name;
            object.position = tf_buffer_->transform(in_camera, goal_frame_).pose.position;
            objects.push_back(std::move(object));
        } catch (const tf2::TransformException &error) {
            RCLCPP_WARN(get_logger(), "cannot place '%s': %s", model.name.c_str(), error.what());
        }
    }
    return objects;
}

void MissionNode::publish_report(Report report, std::optional<double> range_m) {
    report.header.stamp = now();
    report.header.frame_id = goal_frame_;
    report.range_m =
        static_cast<float>(range_m.value_or(std::numeric_limits<double>::quiet_NaN()));
    report_pub_->publish(report);

    std::string objects{};
    for (const auto &object : report.objects) {
        char text[128];
        std::snprintf(text, sizeof(text), "%s%s@%.2f:%.2f", objects.empty() ? "" : " ",
                      object.name.c_str(), object.position.x, object.position.y);
        objects += text;
    }
    RCLCPP_INFO(get_logger(), "checkpoint %u: %s, range %.2f m, attempts %u, objects [%s]",
                report.checkpoint_id, finding_name(report.finding), report.range_m,
                report.attempts, objects.c_str());
    std::string climate{",,"}; // three empty columns
    if (!report.climate.empty()) {
        const auto &reading{report.climate.front()};
        char text[96];
        std::snprintf(text, sizeof(text), "%.2f,%.2f,%s", reading.temperature_c,
                      reading.humidity_percent, utc_text(reading.header.stamp).c_str());
        climate = text;
        RCLCPP_INFO(get_logger(), "checkpoint %u: %.1f C, %.0f %% humidity%s",
                    report.checkpoint_id, reading.temperature_c, reading.humidity_percent,
                    report.too_warm ? ", TOO WARM" : "");
    }
    if (!report_file_.empty()) {
        std::ofstream{report_file_, std::ios::app}
            << report.checkpoint_id << ',' << finding_name(report.finding) << ','
            << static_cast<int>(report.attempts) << ',' << report.range_m << ',' << objects << ','
            << climate << '\n';
    }
}

} // namespace patrol_inspection
