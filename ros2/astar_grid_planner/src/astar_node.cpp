#include "astar_grid_planner/grid.hpp"

#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace astar_grid_planner
{
namespace
{
double grid_yaw(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-9 || std::hypot(q.x, q.y) / norm > 1e-6) {
    throw std::invalid_argument("map origin must have a valid planar quaternion");
  }
  const double z = q.z / norm;
  const double w = q.w / norm;
  return std::atan2(2.0 * w * z, 1.0 - 2.0 * z * z);
}
}  // namespace

class AstarNode : public rclcpp::Node
{
public:
  AstarNode()
  : Node("astar_grid_planner"),
    base_frame_(declare_parameter<std::string>("base_frame", "base_footprint")),
    clearance_m_(declare_parameter<double>("clearance_m", 0.25)),
    occupied_threshold_(declare_parameter<int>("occupied_threshold", 1)),
    tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    if (base_frame_.empty() || !std::isfinite(clearance_m_) || clearance_m_ < 0.0 ||
      occupied_threshold_ < 1 || occupied_threshold_ > 100)
    {
      throw std::invalid_argument("invalid base_frame, clearance_m or occupied_threshold");
    }
    const auto retained = rclcpp::QoS(1).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("astar/path", retained);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", retained, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {on_map(*msg);});
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "astar/goal", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {on_goal(*msg);});
    RCLCPP_INFO(get_logger(), "Waiting for a map and goals. This node only publishes a path.");
  }

private:
  void clear_path()
  {
    if (!has_path_) {return;}
    nav_msgs::msg::Path empty;
    empty.header.frame_id = map_frame_;
    empty.header.stamp = now();
    path_pub_->publish(empty);
    has_path_ = false;
  }

  void on_map(const nav_msgs::msg::OccupancyGrid & msg)
  {
    clear_path();
    grid_.reset();
    try {
      if (msg.header.frame_id.empty() ||
        msg.info.width > static_cast<unsigned>(std::numeric_limits<int>::max()) ||
        msg.info.height > static_cast<unsigned>(std::numeric_limits<int>::max()))
      {
        throw std::invalid_argument("map frame or dimensions are invalid");
      }
      grid_.emplace(
        static_cast<int>(msg.info.width), static_cast<int>(msg.info.height),
        msg.info.resolution, Point{msg.info.origin.position.x, msg.info.origin.position.y},
        grid_yaw(msg.info.origin.orientation), msg.data);
      map_frame_ = msg.header.frame_id;
      RCLCPP_INFO(
        get_logger(), "Loaded map %u x %u at %.3f m/cell in frame '%s'.",
        msg.info.width, msg.info.height, msg.info.resolution, map_frame_.c_str());
    } catch (const std::invalid_argument & e) {
      RCLCPP_WARN(get_logger(), "Rejected map: %s", e.what());
    }
  }

  void on_goal(const geometry_msgs::msg::PoseStamped & msg)
  {
    clear_path();
    if (!grid_) {
      RCLCPP_WARN(get_logger(), "No valid map yet. Wait for /map and send the goal again.");
      return;
    }
    if (msg.header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "Goal must use the map frame '%s'.", map_frame_.c_str());
      return;
    }
    const auto goal = grid_->world_to_cell({msg.pose.position.x, msg.pose.position.y});
    if (!goal) {
      RCLCPP_WARN(get_logger(), "Goal is outside the map or has invalid coordinates.");
      return;
    }

    geometry_msgs::msg::TransformStamped robot;
    try {
      robot = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "Cannot read the robot pose from TF: %s", e.what());
      return;
    }
    const auto & t = robot.transform.translation;
    const auto start = grid_->world_to_cell({t.x, t.y});
    if (!start) {
      RCLCPP_WARN(get_logger(), "Robot pose is outside the map or has invalid coordinates.");
      return;
    }

    const auto begun = std::chrono::steady_clock::now();
    const auto result = grid_->search(*start, *goal, clearance_m_, occupied_threshold_);
    switch (result.status) {
      case Status::start_blocked:
        RCLCPP_WARN(get_logger(), "Start cell is blocked or lacks the configured clearance.");
        return;
      case Status::goal_blocked:
        RCLCPP_WARN(get_logger(), "Goal cell is blocked or lacks the configured clearance.");
        return;
      case Status::no_path:
        RCLCPP_WARN(get_logger(), "No path found after expanding %zu cells.", result.expanded);
        return;
      case Status::success:
        break;
    }
    const auto elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begun).count();

    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = now();
    path.poses.reserve(result.cells.size());
    double yaw = 0.0;
    for (std::size_t i = 0; i < result.cells.size(); ++i) {
      const auto p = grid_->cell_center(result.cells[i]);
      if (i + 1 < result.cells.size()) {
        const auto next = grid_->cell_center(result.cells[i + 1]);
        yaw = std::atan2(next.y - p.y, next.x - p.x);
      }
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = p.x;
      pose.pose.position.y = p.y;
      pose.pose.orientation.z = std::sin(0.5 * yaw);
      pose.pose.orientation.w = std::cos(0.5 * yaw);
      path.poses.push_back(std::move(pose));
    }
    const double length = (path.poses.size() - 1) * grid_->resolution();
    path_pub_->publish(path);
    has_path_ = true;
    RCLCPP_INFO(
      get_logger(), "Published %zu cells, %.2f m, %zu expanded, %.2f ms (search only).",
      path.poses.size(), length, result.expanded, elapsed_ms);
  }

  const std::string base_frame_;
  const double clearance_m_;
  const int occupied_threshold_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::optional<Grid> grid_;
  std::string map_frame_;
  bool has_path_ = false;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
};
}  // namespace astar_grid_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<astar_grid_planner::AstarNode>());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("astar_grid_planner"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
