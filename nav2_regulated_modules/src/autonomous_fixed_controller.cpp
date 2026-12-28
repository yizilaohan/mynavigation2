// 实现半自主冻结路径控制器：内联跟踪核心，叠加分段/换向、暂停恢复、障碍检查与终点复核。
// 与 fixed_path 模式的 FixedPathController 完全独立，不共享实现。
#include "nav2_regulated_modules/autonomous_fixed_controller.hpp"
#include "nav2_regulated_modules/detail/autonomous_navigation.hpp"
#include "nav2_regulated_modules/detail/braking_margin.hpp"
#include "nav2_regulated_modules/detail/fixed_path_progress.hpp"
#include "nav2_regulated_modules/detail/terminal_lookahead.hpp"
#include "nav2_regulated_modules/detail/terminal_position.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "spdlog_wrapper.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace nav2_regulated_modules
{
namespace
{
struct StanleyProjection
{
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
  double tangent_x = 0.0;
  double tangent_y = 0.0;
  double path_yaw = 0.0;
  double lateral_error = 0.0;
};

StanleyProjection projectOntoPath(
  const nav_msgs::msg::Path & path, const std::size_t nearest_index,
  const geometry_msgs::msg::Pose & robot)
{
  StanleyProjection result;
  if (path.poses.size() < 2)
  {
    return result;
  }
  const double robot_x = robot.position.x;
  const double robot_y = robot.position.y;
  double best_distance_squared = std::numeric_limits<double>::infinity();
  const auto consider = [&](const std::size_t segment)
  {
    const auto & a = path.poses[segment].pose.position;
    const auto & b = path.poses[segment + 1].pose.position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_squared = dx * dx + dy * dy;
    if (!std::isfinite(length_squared) || length_squared <= 1e-12)
    {
      return;
    }
    const double fraction = std::clamp(
      ((robot_x - a.x) * dx + (robot_y - a.y) * dy) / length_squared, 0.0, 1.0);
    const double projected_x = a.x + fraction * dx;
    const double projected_y = a.y + fraction * dy;
    const double distance_squared =
      (robot_x - projected_x) * (robot_x - projected_x) +
      (robot_y - projected_y) * (robot_y - projected_y);
    if (distance_squared >= best_distance_squared)
    {
      return;
    }
    const double length = std::sqrt(length_squared);
    best_distance_squared = distance_squared;
    result.valid = true;
    result.x = projected_x;
    result.y = projected_y;
    result.tangent_x = dx / length;
    result.tangent_y = dy / length;
    result.path_yaw = std::atan2(dy, dx);
    result.lateral_error =
      (robot_x - projected_x) * (-result.tangent_y) +
      (robot_y - projected_y) * result.tangent_x;
  };
  const std::size_t first_segment = nearest_index > 2 ? nearest_index - 2 : 0;
  const std::size_t last_segment = std::min(nearest_index + 2, path.poses.size() - 2);
  for (std::size_t segment = first_segment; segment <= last_segment; ++segment)
  {
    consider(segment);
  }
  if (!result.valid)
  {
    for (std::size_t segment = 0; segment + 1 < path.poses.size(); ++segment)
    {
      consider(segment);
    }
  }
  return result;
}

std::size_t curvatureArmIndex(
  const nav_msgs::msg::Path & path, const std::size_t from, const int direction,
  const double half_baseline)
{
  const std::size_t last = path.poses.size() - 1;
  std::size_t index = from;
  double arc = 0.0;
  while (arc < half_baseline)
  {
    if ((direction < 0 && index == 0) || (direction > 0 && index == last))
    {
      break;
    }
    const std::size_t next = direction < 0 ? index - 1 : index + 1;
    const auto & a = path.poses[index].pose.position;
    const auto & b = path.poses[next].pose.position;
    arc += std::hypot(b.x - a.x, b.y - a.y);
    index = next;
  }
  return index;
}

double signedCurvatureAt(
  const nav_msgs::msg::Path & path, const std::size_t index, const double max_curvature,
  const double half_baseline)
{
  if (path.poses.size() < 3 || index >= path.poses.size())
  {
    return 0.0;
  }
  const std::size_t prev = curvatureArmIndex(path, index, -1, half_baseline);
  const std::size_t next = curvatureArmIndex(path, index, 1, half_baseline);
  if (prev == index || next == index)
  {
    return 0.0;
  }
  const auto & a = path.poses[prev].pose.position;
  const auto & b = path.poses[index].pose.position;
  const auto & c = path.poses[next].pose.position;
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;
  const double bcx = c.x - b.x;
  const double bcy = c.y - b.y;
  const double cross = abx * bcy - aby * bcx;
  const double ab = std::hypot(abx, aby);
  const double bc = std::hypot(bcx, bcy);
  const double ac = std::hypot(c.x - a.x, c.y - a.y);
  const double area = 0.5 * std::abs(cross);
  if (area < 1e-5 || ab < 1e-3 || bc < 1e-3 || ac < 1e-3)
  {
    return 0.0;
  }
  const double radius = (ab * bc * ac) / (4.0 * area);
  const double curvature = (cross > 0.0 ? 1.0 : -1.0) / radius;
  return std::clamp(curvature, -max_curvature, max_curvature);
}

double previewMaxAbsCurvature(
  const nav_msgs::msg::Path & path, const std::size_t start,
  const double max_curvature, const double preview_distance, const double half_baseline)
{
  double max_abs = 0.0;
  double arc = 0.0;
  for (std::size_t index = start; index < path.poses.size(); ++index)
  {
    max_abs = std::max(
      max_abs, std::abs(signedCurvatureAt(path, index, max_curvature, half_baseline)));
    if (index + 1 < path.poses.size())
    {
      const auto & a = path.poses[index].pose.position;
      const auto & b = path.poses[index + 1].pose.position;
      arc += std::hypot(b.x - a.x, b.y - a.y);
    }
    if (arc >= preview_distance)
    {
      break;
    }
  }
  return max_abs;
}

double geometricCurvatureSpeedLimitAt(
  const nav_msgs::msg::Path & path, const std::size_t index,
  const double max_curvature, const double half_baseline,
  const double speed_ceiling, const double angular_speed_budget)
{
  const double kappa = std::abs(signedCurvatureAt(path, index, max_curvature, half_baseline));
  if (kappa <= 1e-6)
  {
    return speed_ceiling;
  }
  return std::min(
    speed_ceiling, std::min(angular_speed_budget / kappa, std::sqrt(0.1 / kappa)));
}

double previewMinCurvatureSpeedLimit(
  const nav_msgs::msg::Path & path, const std::size_t start,
  const double max_curvature, const double half_baseline,
  const double speed_ceiling, const double angular_speed_budget,
  const double clearance_distance)
{
  double minimum = geometricCurvatureSpeedLimitAt(
    path, start, max_curvature, half_baseline, speed_ceiling, angular_speed_budget);
  double arc = 0.0;
  for (std::size_t index = start + 1; index < path.poses.size(); ++index)
  {
    const auto & a = path.poses[index - 1].pose.position;
    const auto & b = path.poses[index].pose.position;
    arc += std::hypot(b.x - a.x, b.y - a.y);
    if (arc > clearance_distance)
    {
      break;
    }
    minimum = std::min(
      minimum, geometricCurvatureSpeedLimitAt(
        path, index, max_curvature, half_baseline, speed_ceiling, angular_speed_budget));
  }
  return minimum;
}

double coastingCurvatureSpeedLimit(
  const nav_msgs::msg::Path & path, const std::size_t start,
  const double max_curvature, const double half_baseline,
  const double speed_ceiling, const double angular_speed_budget,
  const double coast_deceleration, const double lookahead_distance)
{
  double target = geometricCurvatureSpeedLimitAt(
    path, start, max_curvature, half_baseline, speed_ceiling, angular_speed_budget);
  double arc = 0.0;
  for (std::size_t index = start + 1; index < path.poses.size(); ++index)
  {
    const auto & a = path.poses[index - 1].pose.position;
    const auto & b = path.poses[index].pose.position;
    arc += std::hypot(b.x - a.x, b.y - a.y);
    if (arc > lookahead_distance)
    {
      break;
    }
    const double local_limit = geometricCurvatureSpeedLimitAt(
      path, index, max_curvature, half_baseline, speed_ceiling, angular_speed_budget);
    const double allowed = std::sqrt(
      local_limit * local_limit + 2.0 * coast_deceleration * arc);
    target = std::min(target, allowed);
  }
  return target;
}

}

void AutonomousFixedPathController::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  node_ = parent.lock();
  if (!node_)
  {
    throw nav2_core::PlannerException("Autonomous fixed controller has no parent");
  }
  tf_ = tf;
  costmap_ = costmap;
  const auto parameter = [&](const std::string & key, const double value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + "." + key, rclcpp::ParameterValue(value));
    const double result = node_->get_parameter(name + "." + key).as_double();
    if (!std::isfinite(result) || result <= 0.0)
    {
      throw std::invalid_argument("Autonomous fixed controller parameter must be positive: " + key);
    }
    return result;
  };
  settle_duration_ = parameter("settle_duration", 0.5);
  brake_stable_duration_ = parameter("brake_stable_duration", 0.2);
  cusp_settle_duration_ = parameter("cusp_settle_duration", 0.25);
  cusp_brake_stable_duration_ = parameter("cusp_brake_stable_duration", 0.15);
  terminal_review_timeout_ = parameter("terminal_review_timeout", 2.0);
  terminal_capture_margin_ = parameter("terminal_capture_margin", 0.02);
  trim_limits_.max_speed = parameter("terminal_trim_max_speed", 0.02);
  trim_limits_.max_step = parameter("terminal_trim_max_step", 0.02);
  trim_limits_.max_distance = parameter("terminal_trim_max_distance", 0.03);
  trim_limits_.timeout = parameter("terminal_trim_timeout", 5.0);
  trim_confirm_duration_ = parameter("terminal_trim_confirm_duration", 0.2);
  nav2_util::declare_parameter_if_not_declared(node_, name + ".terminal_trim_max_attempts", rclcpp::ParameterValue(2));
  const auto attempts = node_->get_parameter(name + ".terminal_trim_max_attempts").as_int();
  if (attempts < 1 || attempts > 2 || trim_limits_.max_speed > 0.02 || trim_limits_.max_step > 0.02 || trim_limits_.max_distance > 0.03 || trim_limits_.max_step > trim_limits_.max_distance || trim_limits_.timeout > 5.0 || trim_confirm_duration_ >= terminal_review_timeout_)
  {
    throw std::invalid_argument("Autonomous fixed trim exceeds bounded speed, distance, attempts or review limits");
  }
  trim_limits_.max_attempts = static_cast<unsigned int>(attempts);
  // 跟踪核心参数：沿用 tracker. 前缀，与原 launch 的 tracker 字典一致。
  const auto track = [&](const std::string & key, const double value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + ".tracker." + key, rclcpp::ParameterValue(value));
    return node_->get_parameter(name + ".tracker." + key).as_double();
  };
  const auto track_bool = [&](const std::string & key, const bool value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + ".tracker." + key, rclcpp::ParameterValue(value));
    return node_->get_parameter(name + ".tracker." + key).as_bool();
  };
  const auto track_int = [&](const std::string & key, const int value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + ".tracker." + key, rclcpp::ParameterValue(value));
    return node_->get_parameter(name + ".tracker." + key).as_int();
  };
  base_linear_speed_ = track("desired_linear_vel", 1.5);
  speed_limit_ = base_linear_speed_;
  lookahead_dist_ = track("lookahead_dist", 0.45);
  min_lookahead_dist_ = track("min_lookahead_dist", 0.25);
  max_lookahead_dist_ = track("max_lookahead_dist", 0.75);
  lookahead_time_ = track("lookahead_time", 1.5);
  nav2_util::declare_parameter_if_not_declared(
    node_, name + ".tracking_mode", rclcpp::ParameterValue(std::string("stanley")));
  tracking_mode_ = node_->get_parameter(name + ".tracking_mode").as_string();
  std::transform(tracking_mode_.begin(), tracking_mode_.end(), tracking_mode_.begin(),
    [](const unsigned char c) {return static_cast<char>(std::tolower(c));});
  if (tracking_mode_ != "stanley" && tracking_mode_ != "rpp")
  {
    throw std::invalid_argument("Autonomous fixed tracking_mode must be 'stanley' or 'rpp'");
  }
  start_position_tolerance_ = track("start_position_tolerance", 1.20);
  direct_tracking_lateral_tolerance_ = track("direct_tracking_lateral_tolerance", 0.20);
  start_offset_speed_limit_ = track("start_offset_speed_limit", 0.30);
  start_speed_limit_distance_ = track("start_speed_limit_distance", 0.50);
  start_speed_release_yaw_tolerance_ = track("start_speed_release_yaw_tolerance", 0.3490658503988659);
  start_speed_release_stable_cycles_ = track_int("start_speed_release_stable_cycles", 10);
  direct_tracking_max_yaw_error_ = track("direct_tracking_max_yaw_error", 0.2617993877991494);
  initial_yaw_tolerance_ = track("initial_yaw_tolerance", 0.05235987755982989);
  rotate_to_heading_angular_vel_ = track("rotate_to_heading_angular_vel", 0.4);
  tracking_angular_vel_limit_ = track("tracking_angular_vel_limit", rotate_to_heading_angular_vel_);
  tracking_max_angular_accel_ = track("max_angular_accel", 0.8);
  rotate_to_heading_kp_ = track("rotate_to_heading_kp", 1.5);
  min_approach_linear_velocity_ = track("min_approach_linear_velocity", 0.005);
  approach_velocity_scaling_dist_ = track("approach_velocity_scaling_dist", 0.8);
  goal_linear_deceleration_ = track("goal_linear_deceleration", 0.25);
  goal_final_approach_velocity_ = track("goal_final_approach_velocity", 0.01);
  goal_stop_entry_tolerance_ = track("goal_stop_entry_tolerance", 0.0);
  terminal_convergence_enabled_ = track_bool("terminal_convergence_enabled", true);
  goal_braking_reaction_time_ = track("goal_braking_reaction_time", 0.1);
  goal_braking_distance_margin_ = track("goal_braking_distance_margin", 0.1);
  dynamic_goal_braking_margin_enabled_ = track_bool("dynamic_goal_braking_margin_enabled", true);
  goal_braking_min_distance_margin_ = track("goal_braking_min_distance_margin", 0.03);
  goal_braking_margin_transition_speed_ = track("goal_braking_margin_transition_speed", 0.3);
  goal_terminal_lookahead_dist_ = track("goal_terminal_lookahead_dist", 0.2);
  goal_terminal_lookahead_reference_speed_ = track("goal_terminal_lookahead_reference_speed", 0.75);
  goal_terminal_lookahead_speed_gain_ = track("goal_terminal_lookahead_speed_gain", 0.1);
  goal_terminal_lookahead_min_dist_ = track("goal_terminal_lookahead_min_dist", 0.15);
  goal_terminal_lookahead_max_dist_ = track("goal_terminal_lookahead_max_dist", 0.25);
  alignment_stable_cycles_ = track_int("alignment_stable_cycles", 1);
  transform_tolerance_ = track("transform_tolerance", 0.2);
  stanley_wheelbase_ = track("stanley_wheelbase", 0.40);
  stanley_heading_gain_ = track("stanley_heading_gain", 1.5);
  stanley_cross_track_gain_ = track("stanley_cross_track_gain", 2.0);
  stanley_speed_k_denominator_ = track("stanley_speed_k_denominator", 0.05);
  stanley_lateral_speed_denominator_ = track("stanley_lateral_speed_denominator", 0.1);
  stanley_curv_ff_gain_ = track("stanley_curv_ff_gain", 1.0);
  stanley_angular_filter_alpha_ = track("stanley_angular_filter_alpha", 0.3);
  stanley_max_curvature_ = track("stanley_max_curvature", 3.5);
  stanley_max_steering_ = track("stanley_max_steering", 0.80);
  stanley_curve_angular_budget_ratio_ = track("stanley_curve_angular_budget_ratio", 0.85);
  stanley_terminal_slowdown_distance_ = track("stanley_terminal_slowdown_distance", 0.65);
  stanley_terminal_speed_limit_ = track("stanley_terminal_speed_limit", 0.24);
  stanley_terminal_error_speed_limit_ = track("stanley_terminal_error_speed_limit", 0.12);
  stanley_terminal_lateral_error_threshold_ = track("stanley_terminal_lateral_error_threshold", 0.025);
  stanley_terminal_heading_error_threshold_ = track("stanley_terminal_heading_error_threshold", 0.12);
  stanley_speed_accel_limit_ = track("stanley_speed_accel_limit", 0.60);
  stanley_speed_decel_limit_ = track("stanley_speed_decel_limit", 0.80);
  stanley_speed_jerk_limit_ = track("stanley_speed_jerk_limit", 2.50);
  stanley_speed_tracking_gain_ = track("stanley_speed_tracking_gain", 4.0);
  stanley_coast_deceleration_ = track("stanley_coast_deceleration", 0.35);
  stanley_terminal_coast_deceleration_ = track("stanley_terminal_coast_deceleration", 0.40);
  stanley_coast_lookahead_distance_ = track("stanley_coast_lookahead_distance", 4.0);
  stanley_min_speed_rise_clearance_ = track("stanley_min_speed_rise_clearance", 1.20);
  stanley_terminal_heading_align_distance_ =
    track("stanley_terminal_heading_align_distance", 0.60);
  stanley_terminal_heading_align_gain_ =
    track("stanley_terminal_heading_align_gain", 1.20);
  stanley_terminal_heading_align_velocity_ =
    track("stanley_terminal_heading_align_velocity", 0.08);
  stanley_terminal_heading_align_deadband_ =
    track("stanley_terminal_heading_align_deadband", 0.017453292519943295);
  if (!std::isfinite(base_linear_speed_) || base_linear_speed_ <= 0.0 ||
    !std::isfinite(stanley_wheelbase_) || stanley_wheelbase_ <= 0.0 ||
    !std::isfinite(stanley_heading_gain_) || stanley_heading_gain_ <= 0.0 ||
    !std::isfinite(stanley_cross_track_gain_) || stanley_cross_track_gain_ <= 0.0 ||
    !std::isfinite(stanley_speed_k_denominator_) || stanley_speed_k_denominator_ <= 0.0 ||
    !std::isfinite(stanley_lateral_speed_denominator_) || stanley_lateral_speed_denominator_ <= 0.0 ||
    !std::isfinite(stanley_curv_ff_gain_) || stanley_curv_ff_gain_ < 0.0 ||
    !std::isfinite(stanley_angular_filter_alpha_) || stanley_angular_filter_alpha_ <= 0.0 ||
    stanley_angular_filter_alpha_ > 1.0 ||
    !std::isfinite(stanley_max_curvature_) || stanley_max_curvature_ <= 0.0 ||
    !std::isfinite(stanley_max_steering_) || stanley_max_steering_ <= 0.0 ||
    stanley_max_steering_ >= M_PI / 2.0 ||
    !std::isfinite(stanley_curve_angular_budget_ratio_) ||
    stanley_curve_angular_budget_ratio_ <= 0.0 || stanley_curve_angular_budget_ratio_ > 1.0 ||
    !std::isfinite(stanley_terminal_slowdown_distance_) || stanley_terminal_slowdown_distance_ <= 0.0 ||
    !std::isfinite(stanley_terminal_speed_limit_) || stanley_terminal_speed_limit_ <= 0.0 ||
    !std::isfinite(stanley_terminal_error_speed_limit_) || stanley_terminal_error_speed_limit_ <= 0.0 ||
    stanley_terminal_error_speed_limit_ > stanley_terminal_speed_limit_ ||
    !std::isfinite(stanley_terminal_lateral_error_threshold_) ||
    stanley_terminal_lateral_error_threshold_ <= 0.0 ||
    !std::isfinite(stanley_terminal_heading_error_threshold_) ||
    stanley_terminal_heading_error_threshold_ <= 0.0 ||
    !std::isfinite(stanley_speed_accel_limit_) || stanley_speed_accel_limit_ <= 0.0 ||
    !std::isfinite(stanley_speed_decel_limit_) || stanley_speed_decel_limit_ <= 0.0 ||
    !std::isfinite(stanley_speed_jerk_limit_) || stanley_speed_jerk_limit_ <= 0.0 ||
    !std::isfinite(stanley_speed_tracking_gain_) || stanley_speed_tracking_gain_ <= 0.0 ||
    !std::isfinite(stanley_coast_deceleration_) || stanley_coast_deceleration_ <= 0.0 ||
    stanley_coast_deceleration_ > stanley_speed_decel_limit_ ||
    !std::isfinite(stanley_terminal_coast_deceleration_) ||
    stanley_terminal_coast_deceleration_ <= 0.0 ||
    stanley_terminal_coast_deceleration_ > stanley_speed_decel_limit_ ||
    !std::isfinite(stanley_coast_lookahead_distance_) ||
    stanley_coast_lookahead_distance_ <= 0.0 ||
    !std::isfinite(stanley_min_speed_rise_clearance_) ||
    stanley_min_speed_rise_clearance_ <= 0.0 ||
    !std::isfinite(stanley_terminal_heading_align_distance_) ||
    stanley_terminal_heading_align_distance_ <= 0.0 ||
    !std::isfinite(stanley_terminal_heading_align_gain_) ||
    stanley_terminal_heading_align_gain_ <= 0.0 ||
    !std::isfinite(stanley_terminal_heading_align_velocity_) ||
    stanley_terminal_heading_align_velocity_ <= 0.0 ||
    !std::isfinite(stanley_terminal_heading_align_deadband_) ||
    stanley_terminal_heading_align_deadband_ < 0.0 ||
    lookahead_dist_ <= 0.0 || min_lookahead_dist_ <= 0.0 || max_lookahead_dist_ < min_lookahead_dist_ ||
    !std::isfinite(tracking_angular_vel_limit_) || tracking_angular_vel_limit_ <= 0.0 ||
    !std::isfinite(tracking_max_angular_accel_) || tracking_max_angular_accel_ <= 0.0 ||
    !std::isfinite(goal_linear_deceleration_) || goal_linear_deceleration_ <= 0.0 ||
    !std::isfinite(goal_final_approach_velocity_) || goal_final_approach_velocity_ < 0.0 ||
    !std::isfinite(goal_stop_entry_tolerance_) || goal_stop_entry_tolerance_ < 0.0 ||
    !std::isfinite(goal_terminal_lookahead_dist_) || goal_terminal_lookahead_min_dist_ <= 0.0 ||
    goal_terminal_lookahead_max_dist_ < goal_terminal_lookahead_min_dist_ ||
    goal_terminal_lookahead_dist_ < goal_terminal_lookahead_min_dist_ ||
    goal_terminal_lookahead_dist_ > goal_terminal_lookahead_max_dist_ ||
    min_approach_linear_velocity_ <= 0.0 || min_approach_linear_velocity_ > base_linear_speed_ ||
    !std::isfinite(start_offset_speed_limit_) || start_offset_speed_limit_ <= 0.0 ||
    !std::isfinite(start_speed_limit_distance_) || start_speed_limit_distance_ <= 0.0 ||
    start_speed_release_stable_cycles_ < 1)
  {
    throw std::invalid_argument("Autonomous fixed tracker parameters are invalid");
  }
  trim_speed_limit_ = std::min(base_linear_speed_, trim_limits_.max_speed);
  if (terminal_review_timeout_ <= settle_duration_)
  {
    throw std::invalid_argument("Terminal position review timeout must exceed settle duration");
  }
  if (cusp_settle_duration_ > settle_duration_ || cusp_brake_stable_duration_ > brake_stable_duration_)
  {
    throw std::invalid_argument("Cusp settle and brake durations must not exceed terminal durations");
  }
  max_angular_ = parameter("max_angular_velocity", 0.4);
  max_accel_ = parameter("max_angular_acceleration", 0.8);
  terminal_align_angular_velocity_ = parameter("terminal_align_angular_velocity", 0.08);
  terminal_align_angular_acceleration_ = parameter("terminal_align_angular_acceleration", 0.15);
  obstacle_timeout_ = parameter("obstacle_timeout", 60.0);
  // 局部 Costmap 足迹停车开关：false时不再因代价地图障碍下发零速
  nav2_util::declare_parameter_if_not_declared(node_, name + ".obstacle_check_enabled", rclcpp::ParameterValue(true));
  obstacle_check_enabled_ = node_->get_parameter(name + ".obstacle_check_enabled").as_bool();
  localization_timeout_ = parameter("localization_timeout", 0.3);
  tracking_localization_timeout_ = parameter("tracking_localization_timeout", std::max(0.6, localization_timeout_));
  terminal_localization_distance_ = parameter("terminal_localization_distance", 0.5);
  short_pause_timeout_ = parameter("short_pause_timeout", 0.5);
  resume_stable_duration_ = parameter("resume_stable_duration", 0.15);
  resume_distance_ = parameter("resume_distance", 0.2);
  resume_linear_acceleration_ = parameter("resume_linear_acceleration", 0.5);
  start_release_jerk_ = parameter("start_release_jerk", 1.0);
  nav2_util::declare_parameter_if_not_declared(node_, name + ".rotation_distance", rclcpp::ParameterValue(1e-6));
  rotation_distance_ = node_->get_parameter(name + ".rotation_distance").as_double();
  nav2_util::declare_parameter_if_not_declared(node_, name + ".rotation_position_tolerance", rclcpp::ParameterValue(0.0));
  rotation_position_tolerance_ = node_->get_parameter(name + ".rotation_position_tolerance").as_double();
  // 换向链路：换向点捕获半径、实测过零速度门限与前一段的换向减速度。
  reversal_capture_radius_ = parameter("reversal_capture_radius", 0.01);
  reversal_cross_speed_ = parameter("reversal_cross_speed", 0.03);
  // 旋转段到位门限：航向误差、残余角速度和位置捕获半径三项同时满足才交接。
  rotation_gate_yaw_ = parameter("rotation_gate_yaw", 0.0349065850398866);
  rotation_gate_rate_ = parameter("rotation_gate_rate", 0.05);
  rotation_timeout_ = parameter("rotation_timeout", 8.0);
  rotation_capture_radius_ = parameter("rotation_capture_radius", 0.01);
  if (resume_stable_duration_ >= short_pause_timeout_)
  {
    throw std::invalid_argument("Autonomous fixed resume stability must fit inside the short pause window");
  }
  if (tracking_localization_timeout_ < localization_timeout_)
  {
    throw std::invalid_argument("Autonomous fixed tracking localization timeout must cover the strict timeout");
  }
  period_ = 1.0 / node_->get_parameter("controller_frequency").as_double();
  control_duration_ = period_;  // 跟踪核心与包装器共用同一控制周期
  collision_ = std::make_unique<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(costmap_->getCostmap());
  status_pub_ = node_->create_publisher<std_msgs::msg::String>("autonomous_fixed/execution_status", rclcpp::QoS(10));
  // Controller Server 在加载插件后才构造 OdomSubscriber，故在这里先声明同一参数。
  nav2_util::declare_parameter_if_not_declared(node_, "odom_topic", rclcpp::ParameterValue(std::string("odom")));
  const auto odom_topic = node_->get_parameter("odom_topic").as_string();
  // 与 Controller Server 一致：motion_state 使用底盘反馈，其余话题保留 Odometry 兼容。
  if (odom_topic.substr(odom_topic.find_last_of('/') + 1) == "motion_state")
  {
    odom_sub_ = node_->create_subscription<byd_custom_msgs::msg::MotionState>(odom_topic, rclcpp::SensorDataQoS(), [this](byd_custom_msgs::msg::MotionState::ConstSharedPtr sample)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      odom_ = nav_msgs::msg::Odometry();
      odom_.header = sample->header;
      odom_.twist.twist.linear.x = sample->v_car;
      odom_.twist.twist.angular.z = sample->w_car;
      odom_received_ = std::chrono::steady_clock::now();
      has_odom_ = true;
    });
  }
  else
  {
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr sample)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      odom_ = *sample;
      odom_received_ = std::chrono::steady_clock::now();
      has_odom_ = true;
    });
  }
}

void AutonomousFixedPathController::activate()
{
}

void AutonomousFixedPathController::deactivate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  ready_ = false;
  terminal_review_.reset();
  trim_.reset();
  localization_pause_.reset();
  last_localized_pose_.reset();
  resume_ramp_active_ = false;
  rotation_leg_active_ = false;
  rotation_leg_since_ = -1.0;
  rotation_budget_ = 0.0;
  rotation_log_time_ = -1.0;
  handover_wait_since_ = -1.0;
  phase_ = Phase::STOPPED;
  track_stop_latched_ = false;
  last_angular_velocity_ = 0.0;
  last_track_telemetry_time_ = -1.0;
}

void AutonomousFixedPathController::cleanup()
{
  odom_sub_.reset();
  status_pub_.reset();
  collision_.reset();
  costmap_.reset();
  tf_.reset();
  node_.reset();
}

void AutonomousFixedPathController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto segments = detail::splitFixedPath(path, rotation_distance_);
  // 一次派发允许 1~4 段：单段、反方向平移对、[平移][旋转][平移]、[平移][平移][旋转][平移]
  // 等连续序列；旋转段最多一个且不能是末段（末段旋转仍按单段纯旋转处理）。
  const std::size_t rotations = static_cast<std::size_t>(std::count_if(
      segments.begin(), segments.end(), [](const detail::FixedSegment & segment) {return segment.rotation;}));
  const bool single = segments.size() == 1;
  const bool sequence_ok = segments.size() >= 2 && segments.size() <= 4 && rotations <= 1 && !segments.back().rotation;
  if (!single && !sequence_ok)
  {
    throw nav2_core::PlannerException(
            "Autonomous fixed controller requires one segment or a contiguous sequence of at most four segments with one inner rotation");
  }
  path_ = path;
  cursor_ = 0;
  legs_.clear();
  leg_kinds_.clear();
  leg_directions_.clear();
  leg_ = 0;
  rotation_leg_active_ = false;
  rotation_leg_since_ = -1.0;
  rotation_budget_ = 0.0;
  rotation_log_time_ = -1.0;
  handover_wait_since_ = -1.0;
  rotation_only_ = single && segments.front().rotation;
  for (const auto & segment : segments)
  {
    nav_msgs::msg::Path leg;
    leg.header = path.header;
    leg.poses.assign(path.poses.begin() + segment.first, path.poses.begin() + segment.last + 1);
    legs_.push_back(std::move(leg));
    leg_kinds_.push_back(segment.rotation ? LegKind::ROTATION : LegKind::TRANSLATION);
    leg_directions_.push_back(segment.direction);
  }
  if (!rotation_only_)
  {
    if (leg_kinds_.front() == LegKind::ROTATION)
    {
      // 序列以旋转开头：先原地转到目标朝向，再交给后续平移段。
      rotation_leg_active_ = true;
      trim_direction_ = leg_directions_.back();
      status("ROTATING");
    }
    else
    {
      // 链条第一段是穿越段性质：段末不锁停，按换向减速度直接降到捕获半径。
      trim_direction_ = leg_directions_.front();
      loadTrackPath(legs_.front(), false);
    }
  }
  tracker_loaded_ = !rotation_only_ && leg_kinds_.front() == LegKind::TRANSLATION;
  terminal_ = rotation_only_;
  ready_ = false;
  terminal_review_.reset();
  trim_.reset();
  stable_terminal_pose_.reset();
  trim_paused_ = false;
  trim_confirm_stamp_.reset();
  trim_resume_since_.reset();
  blocked_.reset();
  clear_.reset();
  localization_hard_wait_ = false;
  localization_hard_reason_.clear();
  localization_pause_.reset();
  localization_fresh_since_.reset();
  localization_fresh_frames_ = 0;
  localization_latest_stamp_ = 0.0;
  last_localized_pose_.reset();
  last_localized_stamp_ = 0.0;
  resume_ramp_active_ = false;
  localization_reason_ = "NONE";
  last_status_reason_.clear();
  diagnostic_pause_duration_ = 0.0;
  diagnostic_tf_stamp_ = 0;
  diagnostic_tf_age_ = 1e9;
  diagnostic_odom_age_ = 1e9;
  diagnostic_receive_age_ = 1e9;
  collision_log_time_ = -1.0;
  health_log_time_ = -1.0;
  collision_reason_.clear();
  last_phase_.clear();
  terminal_log_phase_.clear();
  terminal_log_time_ = -1.0;
  // 以旋转开头的序列首拍就是原地转向，状态不能报成 TRACKING。
  status(rotation_leg_active_ ? "ROTATING" : "TRACKING");
}

void AutonomousFixedPathController::setSpeedLimit(const double & speed, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // 与跟踪核心一致：无限速哨兵恢复基础速度，非有限或被拒绝的负值忽略。
  if (speed == nav2_costmap_2d::NO_SPEED_LIMIT)
  {
    speed_limit_ = base_linear_speed_;
  }
  else if (std::isfinite(speed) && speed >= 0.0)
  {
    const double limit = percentage ? base_linear_speed_ * std::clamp(speed / 100.0, 0.0, 1.0) : speed;
    speed_limit_ = std::min(base_linear_speed_, limit);
  }
  else
  {
    return;
  }
  trim_speed_limit_ = std::min(base_linear_speed_, std::min(trim_limits_.max_speed, speed_limit_));
}

bool AutonomousFixedPathController::isTerminalStopLatched()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return ready_;
}

bool AutonomousFixedPathController::isTerminalPositionAccurate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return ready_;
}

// 发布带执行标识的控制阶段状态，供协调器区分当前段心跳与迟到消息。
void AutonomousFixedPathController::status(const std::string & phase)
{
  const double time = node_->now().seconds();
  const std::string reason = phase == "WAIT_OBSTACLE" ? (collision_reason_.empty() ? "OBSTACLE_CLEARING" : collision_reason_) : localization_reason_;
  if (phase == last_phase_ && reason == last_status_reason_ && time >= last_status_time_ && time - last_status_time_ < 0.2)
  {
    return;
  }
  std::ostringstream stream;
  const auto finite_age = [](const double value)
  {
    return std::isfinite(value) ? value : 1e9;
  };
  stream << std::fixed << std::setprecision(6);
  stream << "{\"execution_id\":" << rclcpp::Time(path_.header.stamp).nanoseconds() << ",\"point_index\":" << cursor_ << ",\"phase\":\"" << phase << "\",\"reason\":\"" << reason << "\",\"tf_stamp_ns\":" << diagnostic_tf_stamp_ << ",\"tf_age\":" << finite_age(diagnostic_tf_age_) << ",\"odom_age\":" << finite_age(diagnostic_odom_age_) << ",\"receive_age\":" << finite_age(diagnostic_receive_age_) << ",\"pause_duration\":" << diagnostic_pause_duration_ << "}";
  std_msgs::msg::String message;
  message.data = stream.str();
  status_pub_->publish(message);
  const bool hard_transition = phase == "WAIT_LOCALIZATION" && phase != last_phase_;
  if (hard_transition || ((reason != last_status_reason_ || reason != "NONE") && (health_log_time_ < 0.0 || time < health_log_time_ || time - health_log_time_ >= 1.0)))
  {
    RCLCPP_INFO(node_->get_logger(), "Autonomous fixed execution health: execution=%lld phase=%s reason=%s tf_age=%.6f odom_age=%.6f receive_age=%.6f pause=%.3f", static_cast<long long>(rclcpp::Time(path_.header.stamp).nanoseconds()), phase.c_str(), reason.c_str(), diagnostic_tf_age_, diagnostic_odom_age_, diagnostic_receive_age_, diagnostic_pause_duration_);
    health_log_time_ = time;
  }
  last_phase_ = phase;
  last_status_reason_ = reason;
  last_status_time_ = time;
}

// 将定位失效转换为受控暂停，连续有效样本满足恢复条件后继续本段，持续异常交由超时处理。
bool AutonomousFixedPathController::pauseForLocalization(const bool valid, const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const double stamp, const double steady_time)
{
  if (!valid || localization_pause_.paused_since || localization_hard_wait_)
  {
    const bool invalid_expired = localization_pause_.update(valid, steady_time, short_pause_timeout_);
    diagnostic_pause_duration_ = localization_pause_.duration(steady_time);
    // 只清连续验收；已消耗的位置复核时间、微调次数／位移／截止时间继续保留。
    ready_ = false;
    terminal_review_.brake_complete = false;
    terminal_review_.brake_since.reset();
    terminal_review_.settled_since.reset();
    terminal_review_.last_time.reset();
    trim_paused_ = trim_.active;
    trim_confirm_stamp_.reset();
    trim_resume_since_.reset();
    clear_.reset();
    if (!localization_hard_wait_ && invalid_expired)
    {
      localization_hard_wait_ = true;
      localization_hard_reason_ = "SHORT_PAUSE_EXPIRED";
    }
    if (valid && !localization_hard_wait_)
    {
      // 首次启动曾缺数据时，用第一帧新鲜定位建立恢复基准，仍等待后续源帧稳定。
      if (!last_localized_pose_)
      {
        last_localized_pose_ = pose;
        last_localized_time_ = steady_time;
        last_localized_stamp_ = stamp;
      }
      // 旧位姿可能已滞后接近 TF 门限；按源时间间隔允许真实运动，不能只用本地接收间隔。
      const double elapsed = std::max(std::max(0.0, steady_time - last_localized_time_), stamp - last_localized_stamp_);
      detail::FixedSegment segment;
      segment.last = path_.poses.size() - 1;
      const auto nearest = detail::advanceFixedCursor(path_, segment, cursor_, pose);
      if (stamp < last_localized_stamp_ || (localization_fresh_since_ && stamp < localization_latest_stamp_) || (!rotation_only_ && !rotation_leg_active_ && measured.linear.x * trim_direction_ < -0.01) || detail::fixedDistance(pose, *last_localized_pose_) > base_linear_speed_ * elapsed + 0.05 || std::abs(detail::fixedAngle(tf2::getYaw(pose.pose.orientation) - tf2::getYaw(last_localized_pose_->pose.orientation))) > max_angular_ * elapsed + 0.1 || detail::fixedDistance(pose, path_.poses[nearest]) > resume_distance_)
      {
        localization_hard_wait_ = true;
        localization_hard_reason_ = "RESUME_POSE_DISCONTINUITY";
      }
      else if (stamp > last_localized_stamp_)
      {
        if (!localization_fresh_since_)
        {
          localization_fresh_since_ = steady_time;
          localization_first_fresh_stamp_ = stamp;
          localization_latest_stamp_ = stamp;
          localization_fresh_frames_ = 1;
        }
        else if (stamp > localization_latest_stamp_)
        {
          localization_latest_stamp_ = stamp;
          ++localization_fresh_frames_;
        }
        if (localization_fresh_frames_ >= 2 && stamp > localization_first_fresh_stamp_ && steady_time - *localization_fresh_since_ >= resume_stable_duration_)
        {
          localization_pause_.reset();
          localization_fresh_since_.reset();
          resume_command_ = measured;
          resume_command_time_ = steady_time;
          resume_ramp_active_ = true;
          localization_reason_ = "RESUMED";
          last_localized_pose_ = pose;
          last_localized_time_ = steady_time;
          last_localized_stamp_ = stamp;
          return false;
        }
        localization_reason_ = "RESUME_STABILIZING";
      }
      else
      {
        localization_fresh_since_.reset();
        localization_fresh_frames_ = 0;
        localization_reason_ = "RESUME_WAIT_NEW_TF";
      }
    }
    else if (!valid)
    {
      localization_fresh_since_.reset();
      localization_fresh_frames_ = 0;
    }
    if (localization_hard_wait_)
    {
      localization_reason_ = localization_hard_reason_;
    }
    status(localization_hard_wait_ ? "WAIT_LOCALIZATION" : "PAUSED_LOCALIZATION");
    return true;
  }
  diagnostic_pause_duration_ = 0.0;
  if (!last_localized_pose_ || stamp > last_localized_stamp_)
  {
    last_localized_pose_ = pose;
    last_localized_time_ = steady_time;
    last_localized_stamp_ = stamp;
  }
  return false;
}

// 对定位恢复后的指令逐周期限幅，避免暂停前后速度不连续。
geometry_msgs::msg::Twist AutonomousFixedPathController::limitResumeCommand(const geometry_msgs::msg::Twist & command, const double steady_time)
{
  if (!resume_ramp_active_)
  {
    return command;
  }
  const double dt = std::clamp(steady_time - resume_command_time_, 0.0, 0.05);
  const auto increase = [dt](const double previous, const double target, const double acceleration)
  {
    // 安全停车／降低限速立即生效；仅对恢复时幅值增加限加速度。
    if (previous * target < 0.0)
    {
      return 0.0;
    }
    return std::copysign(std::min(std::abs(target), std::abs(previous) + acceleration * dt), target);
  };
  auto result = command;
  result.linear.x = increase(resume_command_.linear.x, command.linear.x, resume_linear_acceleration_);
  result.angular.z = increase(resume_command_.angular.z, command.angular.z, max_accel_);
  resume_command_ = result;
  resume_command_time_ = steady_time;
  if (std::abs(result.linear.x - command.linear.x) < 1e-6 && std::abs(result.angular.z - command.angular.z) < 1e-6)
  {
    resume_ramp_active_ = false;
  }
  return result;
}

// 记录终点位置、航向、停稳及定位和反馈时间信息，便于逐项复核末端状态。
void AutonomousFixedPathController::logTerminalReview(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const double xy, const double yaw, const double xy_tolerance, const bool stationary, const double tf_stamp, const double tf_age, const double odom_age, const double receive_age)
{
  const double time = node_->now().seconds();
  const std::string phase = detail::fixedReviewPhaseName(terminal_review_.phase);
  if (phase == terminal_log_phase_ && time >= terminal_log_time_ && time - terminal_log_time_ < 1.0)
  {
    return;
  }
  const auto elapsed = [time](const std::optional<double> & since)
  {
    return since ? std::max(0.0, time - *since) : 0.0;
  };
  const double dx = pose.pose.position.x - path_.poses.back().pose.position.x;
  const double dy = pose.pose.position.y - path_.poses.back().pose.position.y;
  RCLCPP_INFO(node_->get_logger(), "Autonomous fixed terminal review: execution=%lld phase=%s xy=%.6fm tolerance=%.6fm dx=%.6fm dy=%.6fm yaw_error=%.6frad vx=%.6fm/s wz=%.6frad/s stopped=%s brake=%.3fs settle=%.3fs position_wait=%.3fs trim_attempts=%u trim_step=%.6fm trim_total=%.6fm pose_stamp=%.9f tf_stamp=%.9f tf_age=%.6fs odom_stamp=%.9f odom_age=%.6fs receive_age=%.6fs", static_cast<long long>(rclcpp::Time(path_.header.stamp).nanoseconds()), phase.c_str(), xy, xy_tolerance, dx, dy, yaw, measured.linear.x, measured.angular.z, stationary ? "true" : "false", elapsed(terminal_review_.brake_since), elapsed(terminal_review_.settled_since), elapsed(terminal_review_.position_since), trim_.attempts, trim_.step_distance, trim_.distance, rclcpp::Time(pose.header.stamp).seconds(), tf_stamp, tf_age, rclcpp::Time(odom_.header.stamp).seconds(), odom_age, receive_age);
  terminal_log_phase_ = phase;
  terminal_log_time_ = time;
}

// 按预测运动检查车体足迹和扫掠区域，覆盖当前命令与制动相关的运动范围。
bool AutonomousFixedPathController::trajectoryFree(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const geometry_msgs::msg::Twist & command)
{
  const auto reject = [&](const std::string & reason, const double x, const double y, const double yaw, const double cost, const int cell_x, const int cell_y, const int center_cost, const double predicted_time)
  {
    collision_reason_ = reason;
    const double time = node_->now().seconds();
    if (collision_log_time_ < 0.0 || time < collision_log_time_ || time - collision_log_time_ >= 1.0)
    {
      // 栅格是拒绝足迹的中心索引，不能把它等同于足迹边界的具体障碍点。
      RCLCPP_WARN(node_->get_logger(), "Autonomous fixed trajectory blocked: execution=%lld reason=%s frame=%s x=%.6f y=%.6f yaw=%.6f predicted_time=%.3f footprint_cost=%.1f center_cell=(%d,%d) center_cost=%d map_current=%s measured=(%.6f,%.6f) command=(%.6f,%.6f)", static_cast<long long>(rclcpp::Time(path_.header.stamp).nanoseconds()), reason.c_str(), pose.header.frame_id.c_str(), x, y, yaw, predicted_time, cost, cell_x, cell_y, center_cost, costmap_->isCurrent() ? "true" : "false", measured.linear.x, measured.angular.z, command.linear.x, command.angular.z);
      collision_log_time_ = time;
    }
    return false;
  };
  if (!costmap_->isCurrent())
  {
    return reject("COSTMAP_STALE", pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation), -1.0, -1, -1, -1, 0.0);
  }
  auto * map = costmap_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(map->getMutex()));
  const auto footprint = costmap_->getRobotFootprint();
  if (footprint.size() < 3)
  {
    throw nav2_core::PlannerException("Autonomous fixed footprint unavailable");
  }
  double path_x = 0.0;
  double path_y = 0.0;
  double path_yaw = 0.0;
  const bool trim_motion = trim_.active || (trim_.started && std::abs(measured.linear.x) > 0.001);
  if (trim_motion && pose.header.frame_id != path_.header.frame_id)
  {
    const auto transform = tf_->lookupTransform(path_.header.frame_id, pose.header.frame_id, tf2::TimePointZero);
    path_x = transform.transform.translation.x;
    path_y = transform.transform.translation.y;
    path_yaw = tf2::getYaw(transform.transform.rotation);
  }
  std::size_t samples = 0;
  const auto free = [&](const double x, const double y, const double yaw)
  {
    const double predicted_time = static_cast<double>(samples++) * std::min(period_, 0.02);
    unsigned int mx = 0;
    unsigned int my = 0;
    const bool inside = map->worldToMap(x, y, mx, my);
    const int cell_x = inside ? static_cast<int>(mx) : -1;
    const int cell_y = inside ? static_cast<int>(my) : -1;
    const int center_cost = inside ? static_cast<int>(map->getCost(mx, my)) : -1;
    if (trim_motion && !trimPoseAllowed(path_x + x * std::cos(path_yaw) - y * std::sin(path_yaw), path_y + x * std::sin(path_yaw) + y * std::cos(path_yaw)))
    {
      return reject("TRIM_CORRIDOR", x, y, yaw, -1.0, cell_x, cell_y, center_cost, predicted_time);
    }
    const double cost = collision_->footprintCostAtPose(x, y, yaw, footprint);
    if (cost >= 0.0 && cost < nav2_costmap_2d::LETHAL_OBSTACLE)
    {
      return true;
    }
    const double reaction = 0.1 + std::max(0.25 / 8.0, max_accel_ / 6.0);
    const std::string reason = predicted_time == 0.0 ? "CURRENT_FOOTPRINT" : predicted_time < reaction ? "REACTION_FOOTPRINT" : predicted_time < 0.5 + reaction ? "COMMAND_FOOTPRINT" : "BRAKING_FOOTPRINT";
    return reject(reason, x, y, yaw, cost, cell_x, cell_y, center_cost, predicted_time);
  };
  const bool safe = detail::autonomousTerminalTrajectory(pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation), measured.linear.x, measured.angular.z, command.linear.x, command.angular.z, max_accel_, period_, free);
  if (safe)
  {
    collision_reason_.clear();
  }
  return safe;
}

// 检查末端微调候选位置的几何与成本地图条件。
bool AutonomousFixedPathController::trimPoseAllowed(const double x, const double y) const
{
  if (rotation_only_ || path_.poses.size() < 2)
  {
    return false;
  }
  const auto & goal = path_.poses.back().pose.position;
  double tail = 0.0;
  double nearest = 1e9;
  bool end_plane = false;
  for (std::size_t i = path_.poses.size() - 1; i > 0 && tail < 0.2; --i)
  {
    const auto & a = path_.poses[i - 1].pose.position;
    const auto & b = path_.poses[i].pose.position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-6)
    {
      continue;
    }
    if (!end_plane)
    {
      // 不越过本段终点平面；微调也不能提前进入下一换向段。
      if ((x - goal.x) * dx / length + (y - goal.y) * dy / length > 0.0001)
      {
        return false;
      }
      end_plane = true;
    }
    const double first = std::max(0.0, 1.0 - (0.2 - tail) / length);
    const double projection = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / (length * length), first, 1.0);
    nearest = std::min(nearest, std::hypot(x - a.x - projection * dx, y - a.y - projection * dy));
    tail += length;
  }
  return end_plane && nearest <= std::min(0.02, terminal_capture_margin_);
}

// 在末端微调阶段生成受限平移或转向命令，结合误差与反馈速度决定动作。
geometry_msgs::msg::Twist AutonomousFixedPathController::trimCommand(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const double xy_tolerance)
{
  geometry_msgs::msg::Twist command;
  const auto & goal = path_.poses.back().pose.position;
  const double dx = goal.x - pose.pose.position.x;
  const double dy = goal.y - pose.pose.position.y;
  const double distance = std::hypot(dx, dy);
  // 在成功半径内留出停车余量；完成后必须重新执行 BRAKE 和完整精度验收。
  if (distance <= 0.5 * xy_tolerance + 0.2 * std::abs(measured.linear.x))
  {
    trim_.active = false;
    terminal_review_.reset();
    trim_confirm_stamp_.reset();
    return command;
  }
  const double bearing = std::atan2(dy, dx) + (trim_direction_ < 0 ? M_PI : 0.0);
  const double error = detail::fixedAngle(bearing - tf2::getYaw(pose.pose.orientation));
  command.angular.z = detail::autonomousHeadingCommand(error, measured.angular.z, max_angular_, max_accel_, period_, 0.04);
  command.linear.x = detail::fixedTrimLinear(trim_, trim_limits_, distance, xy_tolerance, error, measured.linear.x, measured.angular.z, trim_direction_, trim_speed_limit_, period_);
  terminal_review_.phase = std::abs(error) > 0.08 || std::abs(measured.angular.z) > 0.08 ? detail::FixedReviewPhase::TRIM_ALIGN : detail::FixedReviewPhase::POSITION_TRIM;
  return command;
}

geometry_msgs::msg::TwistStamped AutonomousFixedPathController::computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * checker)
{
  std::lock_guard<std::mutex> lock(mutex_);
  ready_ = false;
  geometry_msgs::msg::TwistStamped command;
  command.header.frame_id = costmap_->getBaseFrameID();
  command.header.stamp = node_->now();
  if (path_.poses.empty() || !checker)
  {
    throw nav2_core::PlannerException("Autonomous fixed path or goal checker unavailable");
  }
  const double time = node_->now().seconds();
  const double odom_age = has_odom_ ? time - rclcpp::Time(odom_.header.stamp).seconds() : 1e9;
  const double receive_age = has_odom_ ? std::chrono::duration<double>(std::chrono::steady_clock::now() - odom_received_).count() : 1e9;
  const auto & measured = odom_.twist.twist;
  const bool fresh = odom_age >= -0.05 && odom_age <= 0.2 && receive_age <= 0.2 && std::isfinite(measured.linear.x) && std::isfinite(measured.linear.y) && std::isfinite(measured.angular.z);
  const double steady_time = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (fresh && !detail::accountFixedTrim(trim_, steady_time, measured.linear.x))
  {
    status("FAILED");
    throw nav2_core::PlannerException("Autonomous fixed trim feedback gap or invalid budget timing");
  }
  if (trim_.started && (trim_.distance >= trim_limits_.max_distance || trim_.step_distance >= trim_limits_.max_step))
  {
    status("FAILED");
    throw nav2_core::PlannerException("Autonomous fixed trim displacement including brake coast exceeded budget");
  }
  double tf_stamp = 0.0;
  double tf_age = 1e9;
  bool transform_available = false;
  // 定位门控使用源时间戳，不能把查询缓存成功当作定位仍在更新。
  try
  {
    const auto transform = tf_->lookupTransform(path_.header.frame_id, costmap_->getBaseFrameID(), tf2::TimePointZero);
    tf_stamp = rclcpp::Time(transform.header.stamp).seconds();
    tf_age = time - tf_stamp;
    diagnostic_tf_stamp_ = std::max<int64_t>(0, rclcpp::Time(transform.header.stamp).nanoseconds());
    transform_available = tf_stamp > 0.0;
  }
  catch (const tf2::TransformException &)
  {
    diagnostic_tf_stamp_ = 0;
  }
  diagnostic_tf_age_ = tf_age;
  diagnostic_odom_age_ = odom_age;
  diagnostic_receive_age_ = receive_age;
  localization_reason_ = "NONE";
  if (!fresh)
  {
    localization_reason_ = !has_odom_ ? "ODOM_MISSING" : !std::isfinite(measured.linear.x) || !std::isfinite(measured.linear.y) || !std::isfinite(measured.angular.z) ? "ODOM_INVALID" : odom_age < -0.05 ? "ODOM_FUTURE" : odom_age > 0.2 ? "ODOM_STAMP_STALE" : "ODOM_RECEIVE_STALE";
  }
  else if (!transform_available)
  {
    localization_reason_ = "TF_UNAVAILABLE";
  }
  geometry_msgs::msg::PoseStamped robot;
  if (localization_reason_ != "NONE" || pose.header.frame_id == path_.header.frame_id)
  {
    robot = pose;
  }
  else
  {
    tf_->transform(pose, robot, path_.header.frame_id, tf2::durationFromSec(0.0));
  }
  const double goal_distance = detail::fixedDistance(robot, path_.poses.back());
  const double allowed_tf_age = detail::fixedLocalizationTimeout(last_localized_pose_.has_value(), terminal_, goal_distance, localization_timeout_, tracking_localization_timeout_, terminal_localization_distance_, base_linear_speed_, terminal_capture_margin_);
  if (localization_reason_ == "NONE" && !detail::freshAutonomousTransform(tf_age, allowed_tf_age))
  {
    localization_reason_ = tf_age < -0.05 ? "TF_FUTURE" : "TF_STALE";
  }
  const bool localized = localization_reason_ == "NONE";
  if (localized && tf_age > localization_timeout_)
  {
    localization_reason_ = "TF_DELAY_TOLERATED";
  }
  if (pauseForLocalization(localized, robot, measured, tf_stamp, steady_time))
  {
    stable_terminal_pose_.reset();
    resume_ramp_active_ = false;
    return command;
  }
  geometry_msgs::msg::Pose tolerance;
  geometry_msgs::msg::Twist stopped;
  if (!checker->getTolerances(tolerance, stopped))
  {
    throw nav2_core::PlannerException("Autonomous fixed goal tolerances unavailable");
  }
  const double xy = detail::fixedDistance(robot, path_.poses.back());
  const double yaw = detail::fixedAngle(tf2::getYaw(path_.poses.back().pose.orientation) - tf2::getYaw(robot.pose.orientation));
  const double yaw_tolerance = tf2::getYaw(tolerance.orientation);
  const double position_tolerance = (rotation_only_ && rotation_position_tolerance_ > 0.0) ? std::max(tolerance.position.x, rotation_position_tolerance_) : tolerance.position.x;
  const bool stationary = std::hypot(measured.linear.x, measured.linear.y) <= stopped.linear.x && std::abs(measured.angular.z) <= stopped.angular.z;
  const bool cusp_segment = dynamic_cast<const AutonomousCuspGoalChecker *>(checker) != nullptr;
  const double settle_duration = cusp_segment ? cusp_settle_duration_ : settle_duration_;
  const double brake_stable_duration = cusp_segment ? cusp_brake_stable_duration_ : brake_stable_duration_;
  detail::FixedSegment segments;
  segments.last = path_.poses.size() - 1;
  segments.rotation = rotation_only_;
  cursor_ = detail::advanceFixedCursor(path_, segments, cursor_, robot, std::max(0.10, std::abs(measured.linear.x) * period_ * 3.0 + 0.05));
  if (!terminal_ && tracker_loaded_)
  {
    // 段间交接：到达当前段末捕获半径且实测线速度过零后切换下一段。
    // 下一段是平移则直接翻转方向继续加速；下一段是旋转则停住后原地转到目标朝向。
    // 全程不做停稳计时、不做位置／朝向复核、也不重新启用起步限速。
    // 判据同时看欧氏距离与沿路径剩余弧长：路径点间距大于捕获半径时，最近点可能已经
    // 落在换向点上（弧长剩余为 0）而欧氏距离仍在门限外，只看欧氏距离会永远停住。
    const double cusp_euclid = detail::fixedDistance(robot, legs_[leg_].poses.back());
    double cusp_arc = cusp_euclid;
    if (track_path_.poses.size() >= 2)
    {
      try
      {
        cusp_arc = remainingDistance(nearest_index_, robot);
      }
      catch (const nav2_core::PlannerException &)
      {
        cusp_arc = cusp_euclid;
      }
    }
    const bool next_rotation =
      leg_ + 1 < legs_.size() && leg_kinds_[leg_ + 1] == LegKind::ROTATION;
    // 换向点必须按欧氏位置捕获；弧长最近点可能已到段末，但车仍停在数厘米外。
    const bool cusp_captured = next_rotation ?
      cusp_euclid <= rotation_capture_radius_ :
      cusp_euclid <= reversal_capture_radius_;
    const bool crossing_stopped = std::abs(velocity.linear.x) <= reversal_cross_speed_;
    // 推进到下一段：旋转段转入原地转向，平移段直接装载并继续加速。
    const auto advance_leg = [this, &velocity](const double cusp_distance, const char * cause)
      {
        ++leg_;
        if (leg_kinds_[leg_] == LegKind::ROTATION)
        {
          // 旋转段从零线速度开始，保留起步保护与已锁定的起点策略，供后续平移段直接加速。
          rotation_leg_active_ = true;
          rotation_leg_since_ = -1.0;
          tracker_loaded_ = false;
          status("ROTATING");
        }
        else
        {
          trim_direction_ = leg_directions_[leg_];
          loadTrackPath(legs_[leg_], true);
          status("REVERSING");
        }
        RCLCPP_INFO(node_->get_logger(),
          "Autonomous fixed leg handover: leg=%zu rotation=%d cusp_distance=%.4f v=%.4f cause=%s",
          leg_, leg_kinds_[leg_] == LegKind::ROTATION ? 1 : 0, cusp_distance, velocity.linear.x, cause);
      };
    if (leg_ + 1 < legs_.size() && crossing_stopped && cusp_captured)
    {
      handover_wait_since_ = -1.0;
      advance_leg(cusp_euclid, "captured");
    }
    else if (leg_ + 1 < legs_.size() && crossing_stopped &&
      cusp_arc <= reversal_capture_radius_ + 0.05 &&
      cusp_euclid <= reversal_capture_radius_ + 0.05)
    {
      if (handover_wait_since_ < 0.0)
      {
        handover_wait_since_ = time;
      }
      const double waited = time - handover_wait_since_;
      const bool near_cusp = cusp_euclid <= reversal_capture_radius_ + 0.02;
      if (waited >= 1.0 && near_cusp)
      {
        // 已在容差附近停住，说明是路径离散化把车留在门限外，直接交接。
        handover_wait_since_ = -1.0;
        advance_leg(cusp_euclid, "forced_near_cusp");
      }
      else if (waited >= 3.0)
      {
        status("FAILED");
        RCLCPP_ERROR(node_->get_logger(),
          "Autonomous fixed cusp handover stalled: leg=%zu euclid=%.4f arc=%.4f v=%.4f waited=%.1fs capture=%.4f force=%.4f",
          leg_, cusp_euclid, cusp_arc, velocity.linear.x, waited, reversal_capture_radius_, reversal_capture_radius_ + 0.02);
        throw nav2_core::PlannerException(
                "Autonomous fixed cusp handover stalled: robot is stopped but the cusp is not captured");
      }
      else if (waited >= 0.5)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
          "Autonomous fixed cusp handover waiting: leg=%zu euclid=%.4f arc=%.4f v=%.4f capture=%.4f force=%.4f",
          leg_, cusp_euclid, cusp_arc, velocity.linear.x, reversal_capture_radius_, reversal_capture_radius_ + 0.02);
      }
    }
    else
    {
      handover_wait_since_ = -1.0;
    }
    if (tracker_loaded_)
    {
      command = trackCommand(robot, velocity, tolerance, stopped);
      terminal_ = leg_ + 1 == legs_.size() && track_stop_latched_;
    }
  }
  // 独立判断而不是 else-if：交接当拍就能输出旋转指令，不必多等一个控制周期。
  if (!terminal_ && !tracker_loaded_ && rotation_leg_active_)
  {
    // 旋转段：原地转到目标朝向，线速度保持零；到位后直接交接给平移段，不进入停稳计时。
    const double target_yaw = tf2::getYaw(legs_[leg_].poses.back().pose.orientation);
    const double heading_error = detail::fixedAngle(target_yaw - tf2::getYaw(robot.pose.orientation));
    const double cusp_distance = detail::fixedDistance(robot, legs_[leg_].poses.front());
    if (rotation_leg_since_ < 0.0)
    {
      rotation_leg_since_ = time;
      rotation_log_time_ = -1.0;
      rotation_start_yaw_ = tf2::getYaw(robot.pose.orientation);
      rotation_required_ = heading_error;
      // 预算按所需转角和角速度上限推导；固定 8 s 会把 180° 这类大角度旋转直接判死。
      rotation_budget_ = std::max(rotation_timeout_, 2.0 * std::abs(heading_error) / std::max(max_angular_, 0.1) + 3.0);
      RCLCPP_INFO(node_->get_logger(),
        "Autonomous fixed rotation start: leg=%zu required=%.3frad budget=%.1fs capture=%.3fm", leg_,
        heading_error, rotation_budget_, cusp_distance);
    }
    // 已经下达角速度但航向两秒内几乎不动，说明指令没有落到轮上，直接报卡死而不是等超时。
    const double rotated = std::abs(detail::fixedAngle(tf2::getYaw(robot.pose.orientation) - rotation_start_yaw_));
    if (time - rotation_leg_since_ > 2.0 && rotated < 0.05 && std::abs(rotation_required_) > 0.1)
    {
      status("FAILED");
      RCLCPP_ERROR(node_->get_logger(),
        "Autonomous fixed rotation stalled: leg=%zu rotated=%.3frad required=%.3frad w=%.3frad/s",
        leg_, rotated, rotation_required_, measured.angular.z);
      throw nav2_core::PlannerException(
              "Autonomous fixed rotation stalled: angular command issued but the heading never changed");
    }
    const bool heading_ok = std::abs(heading_error) <= rotation_gate_yaw_;
    const bool rate_ok = std::abs(measured.angular.z) <= rotation_gate_rate_;
    const bool position_ok = cusp_distance <= rotation_capture_radius_ + 0.02;
    const bool has_next_translation =
      leg_ + 1 < legs_.size() && leg_kinds_[leg_ + 1] == LegKind::TRANSLATION;
    const double handover_position_limit = std::max(
      rotation_capture_radius_ + 0.02, rotation_position_tolerance_);
    const bool handover_with_position_error =
      has_next_translation && !position_ok && cusp_distance <= handover_position_limit;
    if (heading_ok && rate_ok && !position_ok && !handover_with_position_error)
    {
      status("FAILED");
      throw nav2_core::PlannerException(
              "Autonomous fixed rotation cannot finish: position " + std::to_string(cusp_distance) +
              " m exceeds handover limit " + std::to_string(handover_position_limit) +
              " m; heading is already aligned");
    }
    if (time - rotation_leg_since_ > rotation_budget_)
    {
      status("FAILED");
      RCLCPP_ERROR(node_->get_logger(),
        "Autonomous fixed rotation timeout: leg=%zu err=%.3frad w=%.3frad/s capture=%.3fm elapsed=%.1fs budget=%.1fs",
        leg_, heading_error, measured.angular.z, cusp_distance, time - rotation_leg_since_, rotation_budget_);
      throw nav2_core::PlannerException("Autonomous fixed rotation leg exceeded its timeout");
    }
    // 限频记录门限三项，便于区分"角度没到"和"角速度未归零"。
    if (rotation_log_time_ < 0.0 || time - rotation_log_time_ >= 1.0)
    {
      rotation_log_time_ = time;
      RCLCPP_INFO(node_->get_logger(),
        "Autonomous fixed rotation progress: leg=%zu err=%.3frad w=%.3frad/s capture=%.3fm elapsed=%.1fs",
        leg_, heading_error, measured.angular.z, cusp_distance, time - rotation_leg_since_);
    }
    command.twist = geometry_msgs::msg::Twist();
    command.header.frame_id = costmap_->getBaseFrameID();
    command.header.stamp = node_->now();
    const bool aligned = heading_ok && rate_ok && (position_ok || handover_with_position_error);
    if (aligned && leg_ + 1 < legs_.size())
    {
      if (!position_ok)
      {
        RCLCPP_WARN(node_->get_logger(),
          "Autonomous fixed rotation handover with position offset: leg=%zu cusp_distance=%.4fm limit=%.4fm; next translation leg will correct",
          leg_, cusp_distance, handover_position_limit);
      }
      ++leg_;
      rotation_leg_active_ = false;
      trim_direction_ = leg_directions_[leg_];
      loadTrackPath(legs_[leg_], true);
      tracker_loaded_ = true;
      RCLCPP_INFO(node_->get_logger(),
        "Autonomous fixed rotation handover: leg=%zu heading_error=%.4f cusp_distance=%.4f",
        leg_, heading_error, cusp_distance);
      command = trackCommand(robot, velocity, tolerance, stopped);
      terminal_ = leg_ + 1 == legs_.size() && track_stop_latched_;
    }
    else
    {
      command.twist.angular.z = detail::autonomousHeadingCommand(
        heading_error, measured.angular.z, max_angular_, max_accel_, period_, rotation_gate_yaw_ * 0.5);
      status("ROTATING");
    }
  }
  const bool stable_terminal_candidate = terminal_ && !cusp_segment && !rotation_only_ &&
    !trim_.active && !blocked_ && stationary && xy <= position_tolerance &&
    std::abs(yaw) <= yaw_tolerance && tf_age <= localization_timeout_;
  if (!stable_terminal_candidate)
  {
    stable_terminal_pose_.reset();
  }
  else if (!stable_terminal_pose_ || tf_stamp < stable_terminal_tf_stamp_ ||
    detail::fixedDistance(robot, *stable_terminal_pose_) > 0.010 ||
    std::abs(detail::fixedAngle(tf2::getYaw(robot.pose.orientation) -
    tf2::getYaw(stable_terminal_pose_->pose.orientation))) > 0.04)
  {
    stable_terminal_pose_ = robot;
    stable_terminal_since_ = steady_time;
    stable_terminal_tf_stamp_ = tf_stamp;
  }
  if (terminal_)
  {
    command.twist = geometry_msgs::msg::Twist();
    if (stable_terminal_pose_)
    {
      if (steady_time - stable_terminal_since_ >= 1.0 && tf_stamp > stable_terminal_tf_stamp_)
      {
        terminal_review_.phase = detail::FixedReviewPhase::READY;
      }
      else
      {
        terminal_review_.reset();
      }
    }
    else if (trim_.active)
    {
      if (xy > position_tolerance + terminal_capture_margin_ || !trimPoseAllowed(robot.pose.position.x, robot.pose.position.y) || !detail::fixedTrimWithinBudget(trim_, trim_limits_, steady_time))
      {
        status("FAILED");
        throw nav2_core::PlannerException("Autonomous fixed trim capture, corridor, distance or time budget exceeded");
      }
      if (trim_paused_ && !blocked_ && detail::autonomousSettled(stationary, steady_time, brake_stable_duration, trim_resume_since_))
      {
        trim_paused_ = false;
      }
      if (!blocked_ && !trim_paused_)
      {
        command.twist = trimCommand(robot, measured, position_tolerance);
      }
    }
    else
    {
      detail::reviewFixedTerminal(terminal_review_, xy, yaw, stationary, time, position_tolerance, yaw_tolerance, brake_stable_duration, settle_duration, terminal_review_timeout_, terminal_capture_margin_);
      if (terminal_review_.phase == detail::FixedReviewPhase::WAIT_POSITION && !rotation_only_ && !blocked_)
      {
        if (!trim_confirm_stamp_)
        {
          trim_confirm_stamp_ = tf_stamp;
        }
        // 至少两个不同源时间戳，且持续超差 0.2 s，才允许新微调；短暂回圈仍按原规则验收。
        if (terminal_review_.position_since && time - *terminal_review_.position_since >= trim_confirm_duration_ && tf_stamp > *trim_confirm_stamp_)
        {
          if (!trimPoseAllowed(robot.pose.position.x, robot.pose.position.y))
          {
            status("FAILED");
            throw nav2_core::PlannerException("Autonomous fixed trim rejected: pose outside original segment or corridor");
          }
          if (!detail::beginFixedTrim(trim_, trim_limits_, steady_time))
          {
            status("FAILED");
            throw nav2_core::PlannerException("Autonomous fixed trim rejected: attempt, distance or time budget unavailable");
          }
          terminal_review_.reset();
          trim_paused_ = false;
          trim_resume_since_.reset();
          command.twist = trimCommand(robot, measured, position_tolerance);
        }
      }
      else
      {
        trim_confirm_stamp_.reset();
      }
    }
    const auto phase = terminal_review_.phase;
    logTerminalReview(robot, measured, xy, yaw, position_tolerance, stationary, tf_stamp, tf_age, odom_age, receive_age);
    if (terminal_review_.failed())
    {
      status("FAILED");
      throw nav2_core::PlannerException(std::string("Autonomous fixed terminal review failed: ") + detail::fixedReviewPhaseName(phase));
    }
    if (phase == detail::FixedReviewPhase::ALIGN_GOAL)
    {
      const double align_tolerance = yaw_tolerance * 0.25;
      command.twist.angular.z = rotateCommand(
        yaw, align_tolerance, terminal_align_angular_velocity_,
        terminal_align_angular_acceleration_, rotate_to_heading_kp_, measured).twist.angular.z;
    }
    ready_ = phase == detail::FixedReviewPhase::READY;
    status(detail::fixedReviewPhaseName(phase));
  }
  command.twist = limitResumeCommand(command.twist, steady_time);
  // obstacle_check_enabled=false 时不基于局部 Costmap 的零速停车
  if (obstacle_check_enabled_ && !trajectoryFree(pose, measured, command.twist))
  {
    ready_ = false;
    stable_terminal_pose_.reset();
    terminal_review_.reset();
    trim_paused_ = trim_.active;
    trim_confirm_stamp_.reset();
    trim_resume_since_.reset();
    clear_.reset();
    if (!blocked_)
    {
      blocked_ = time;
    }
    if (time - *blocked_ > obstacle_timeout_)
    {
      status("FAILED");
      throw nav2_core::PlannerException("Autonomous fixed obstacle wait expired");
    }
    command.twist = geometry_msgs::msg::Twist();
    status("WAIT_OBSTACLE");
  }
  else if (blocked_)
  {
    ready_ = false;
    stable_terminal_pose_.reset();
    terminal_review_.reset();
    trim_paused_ = trim_.active;
    trim_confirm_stamp_.reset();
    trim_resume_since_.reset();
    command.twist = geometry_msgs::msg::Twist();
    if (detail::autonomousSettled(true, time, 0.5, clear_))
    {
      blocked_.reset();
      clear_.reset();
    }
    status("WAIT_OBSTACLE");
  }
  else if (!terminal_ && !rotation_leg_active_)
  {
    status("TRACKING");
  }
  if (resume_ramp_active_)
  {
    // 障碍等待产生的零输出也进入恢复历史，不能积累未实际下发的加速量。
    resume_command_ = command.twist;
  }
  return command;
}

// ===== 跟踪核心：仅服务本插件，与 fixed_path 模式的 FixedPathController 无共享实现 =====

// 装载一段跟踪路径。preserve_start 为真时是换向后的续段：保留起步保护与已锁定的起点策略，
// 直接进入路径跟踪，不再原地对准，也不重新启用起步限速。
void AutonomousFixedPathController::loadTrackPath(const nav_msgs::msg::Path & path, const bool preserve_start)
{
  if (path.poses.size() < 2 || path.header.frame_id.empty())
  {
    throw nav2_core::PlannerException("Fixed path requires a frame and at least two poses");
  }
  std::size_t tangent_index = 1;
  while (tangent_index < path.poses.size() && detail::fixedDistance(path.poses.front(), path.poses[tangent_index]) <= 1e-6)
  {
    ++tangent_index;
  }
  if (tangent_index >= path.poses.size())
  {
    throw nav2_core::PlannerException("Fixed path has no valid tangent");
  }
  std::size_t goal_tangent_index = path.poses.size() - 2;
  while (goal_tangent_index > 0 && detail::fixedDistance(path.poses[goal_tangent_index], path.poses.back()) <= 1e-6)
  {
    --goal_tangent_index;
  }
  if (detail::fixedDistance(path.poses[goal_tangent_index], path.poses.back()) <= 1e-6)
  {
    throw nav2_core::PlannerException("Fixed path has no valid goal tangent");
  }
  const double start_motion_yaw = std::atan2(
    path.poses[tangent_index].pose.position.y - path.poses.front().pose.position.y,
    path.poses[tangent_index].pose.position.x - path.poses.front().pose.position.x);
  const double goal_tangent_x = path.poses.back().pose.position.x - path.poses[goal_tangent_index].pose.position.x;
  const double goal_tangent_y = path.poses.back().pose.position.y - path.poses[goal_tangent_index].pose.position.y;
  const double goal_tangent_length = std::hypot(goal_tangent_x, goal_tangent_y);
  const double goal_path_yaw = std::atan2(goal_tangent_y, goal_tangent_x);
  const double direction_cosine = std::cos(detail::fixedAngle(tf2::getYaw(path.poses.front().pose.orientation) - start_motion_yaw));
  if (!std::isfinite(direction_cosine) || std::abs(direction_cosine) < 0.5)
  {
    throw nav2_core::PlannerException("Fixed path orientation does not encode a clear direction");
  }
  track_path_ = path;
  start_path_points_.clear();
  start_path_points_.reserve(path.poses.size());
  for (const auto & path_pose : path.poses)
  {
    start_path_points_.emplace_back(path_pose.pose.position.x, path_pose.pose.position.y);
  }
  if (!preserve_start)
  {
    start_speed_guard_.reset();
    start_speed_prebraking_ = true;
  }
  nearest_index_ = 0;
  start_release_speed_limit_ = 0.0;
  start_release_acceleration_ = 0.0;
  speed_plan_initialized_ = false;
  speed_plan_v_ = 0.0;
  speed_plan_a_ = 0.0;
  speed_plan_last_desired_ = 0.0;
  speed_plan_feedforward_ = 0.0;
  last_speed_rise_target_initialized_ = false;
  last_angular_velocity_ = 0.0;
  last_track_telemetry_time_ = -1.0;
  goal_tangent_index_ = goal_tangent_index;
  direction_sign_ = direction_cosine > 0.0 ? 1 : -1;
  start_path_yaw_ = detail::fixedAngle(start_motion_yaw);
  goal_path_yaw_ = goal_path_yaw;
  terminal_tangent_x_ = goal_tangent_x / goal_tangent_length;
  terminal_tangent_y_ = goal_tangent_y / goal_tangent_length;
  stable_cycles_ = 0;
  goal_braking_active_ = false;
  goal_braking_target_limit_ = std::min(base_linear_speed_, speed_limit_);
  goal_braking_margin_latched_ = 0.0;
  track_stop_latched_ = false;
  track_position_accurate_ = false;
  terminal_tracking_yaw_error_ = 0.0;
  if (preserve_start)
  {
    // 续段：换向点两侧车头朝向相同，不需要重新对准，也不重新启用起步限速。
    start_speed_prebraking_ = false;
    start_strategy_evaluated_ = true;
    direct_start_tracking_ = true;
    phase_ = Phase::TRACK_PATH;
  }
  else
  {
    start_strategy_evaluated_ = false;
    direct_start_tracking_ = false;
    phase_ = Phase::ALIGN_START;
  }
  double track_length = 0.0;
  for (std::size_t index = 1; index < track_path_.poses.size(); ++index)
  {
    track_length += detail::fixedDistance(track_path_.poses[index - 1], track_path_.poses[index]);
  }
  const double track_heading_change = detail::fixedAngle(goal_path_yaw_ - start_path_yaw_);
  const double mean_curvature = track_length > 1e-3 ? std::abs(track_heading_change) / track_length : 0.0;
  stanley_curvature_half_baseline_ = std::clamp(0.35 * track_length, 0.05, 0.5);
  const double front_orientation = tf2::getYaw(path.poses.front().pose.orientation);
  const double desired_front_yaw = detail::fixedAngle(
    start_motion_yaw + (direction_sign_ < 0 ? M_PI : 0.0));
  const double front_heading_offset = detail::fixedAngle(front_orientation - desired_front_yaw);
  LOG_INFO("固定路径跟踪段已装载，frame={}，路径点数={}，长度={:.3f}m，方向={}，起点切线={:.6f}rad，终点切线={:.6f}rad，航向变化={:.6f}rad，平均曲率={:.3f}1/m，曲率半臂={:.3f}m，起点姿态偏差={:.4f}rad，续段={}", track_path_.header.frame_id, track_path_.poses.size(), track_length, direction_sign_ > 0 ? "forward" : "backward", start_path_yaw_, goal_path_yaw_, track_heading_change, mean_curvature, stanley_curvature_half_baseline_, front_heading_offset, preserve_start ? 1 : 0);
}

// 按当前跟踪段生成速度命令。robot 已变换到路径坐标系，容差由调用方读取。
// 换向链路的前一段是穿越段：段末是换向点而非终点，不锁停，用换向减速度降到捕获半径。
geometry_msgs::msg::TwistStamped AutonomousFixedPathController::trackCommand(
  const geometry_msgs::msg::PoseStamped & robot, const geometry_msgs::msg::Twist & measured,
  const geometry_msgs::msg::Pose & pose_tolerance, const geometry_msgs::msg::Twist & velocity_tolerance)
{
  if (track_path_.poses.size() < 2)
  {
    throw nav2_core::PlannerException("Fixed path controller has no valid plan");
  }
  // 每段按最终点跟踪：直接行驶到终点容差内停车。
  const double goal_xy_tolerance = pose_tolerance.position.x;
  const double linear_stopped_velocity = velocity_tolerance.linear.x;
  const double angular_stopped_velocity = velocity_tolerance.angular.z;
  if (goal_stop_entry_tolerance_ > goal_xy_tolerance)
  {
    throw nav2_core::PlannerException("Autonomous fixed stop entry tolerance exceeds goal tolerance");
  }
  const double stop_tolerance = goal_stop_entry_tolerance_ > 0.0 ? goal_stop_entry_tolerance_ : goal_xy_tolerance;
  if (!std::isfinite(goal_xy_tolerance) || !std::isfinite(linear_stopped_velocity) ||
    !std::isfinite(angular_stopped_velocity) || goal_xy_tolerance <= 0.0 ||
    linear_stopped_velocity < 0.0 || angular_stopped_velocity < 0.0)
  {
    throw nav2_core::PlannerException("Autonomous fixed requires valid position and stopped-velocity tolerances");
  }
  if (!std::isfinite(stop_tolerance) || stop_tolerance <= 0.0 ||
    !std::isfinite(goal_linear_deceleration_) || goal_linear_deceleration_ <= 0.0)
  {
    throw nav2_core::PlannerException("Autonomous fixed stop tolerance or deceleration is invalid");
  }
  const double start_distance = detail::fixedDistance(robot, track_path_.poses.front());
  // 移动中接收新路径时先平滑减速，不把减速和原地转向计入保护距离。
  if (start_speed_prebraking_)
  {
    if (detail::requiresStartPrebraking(measured.linear.x, std::min(start_offset_speed_limit_, speed_limit_)))
    {
      return zeroCommand();
    }
    start_speed_prebraking_ = false;
  }
  if (phase_ == Phase::ALIGN_START)
  {
    if (start_distance > start_position_tolerance_)
    {
      throw nav2_core::PlannerException("Robot is outside fixed path start position tolerance");
    }
    const double vehicle_motion_yaw = detail::fixedAngle(tf2::getYaw(robot.pose.orientation) + (direction_sign_ < 0 ? M_PI : 0.0));
    const double yaw_error = detail::fixedAngle(start_path_yaw_ - vehicle_motion_yaw);
    const double start_delta_x = robot.pose.position.x - track_path_.poses.front().pose.position.x;
    const double start_delta_y = robot.pose.position.y - track_path_.poses.front().pose.position.y;
    const double lateral_error = std::abs(-std::sin(start_path_yaw_) * start_delta_x + std::cos(start_path_yaw_) * start_delta_y);
    if (!start_strategy_evaluated_)
    {
      direct_start_tracking_ = lateral_error <= direct_tracking_lateral_tolerance_;
      start_strategy_evaluated_ = true;
      if (start_speed_guard_.evaluateStart())
      {
        LOG_INFO("固定路径起步限速已进入：横向偏差={:.3f}m，航向误差={:.3f}rad，纵向上限={:.3f}m/s，保护距离={:.3f}m", lateral_error, yaw_error, start_offset_speed_limit_, start_speed_limit_distance_);
      }
      LOG_INFO("固定路径起点策略已锁定，方向={}，起点距离={:.3f}m，横向误差={:.3f}m，运动方向航向误差={:.3f}rad，策略={}", direction_sign_ > 0 ? "forward" : "backward", start_distance, lateral_error, yaw_error, direct_start_tracking_ ? "direct_tracking" : "strict_alignment");
    }
    if (direct_start_tracking_)
    {
      if (std::abs(yaw_error) <= direct_tracking_max_yaw_error_)
      {
        phase_ = Phase::TRACK_PATH;
        stable_cycles_ = 0;
      }
      else
      {
        const double rotate_target_tolerance = 0.5 * direct_tracking_max_yaw_error_;
        return rotateCommand(yaw_error, rotate_target_tolerance, rotate_to_heading_angular_vel_, tracking_max_angular_accel_, rotate_to_heading_kp_, measured);
      }
    }
    else
    {
      if (std::abs(yaw_error) <= initial_yaw_tolerance_)
      {
        ++stable_cycles_;
      }
      else
      {
        stable_cycles_ = 0;
      }
      if (stable_cycles_ >= alignment_stable_cycles_)
      {
        phase_ = Phase::TRACK_PATH;
        stable_cycles_ = 0;
      }
      else
      {
        return rotateCommand(yaw_error, 0.0, rotate_to_heading_angular_vel_, tracking_max_angular_accel_, rotate_to_heading_kp_, measured);
      }
    }
  }
  const double goal_distance = detail::fixedDistance(robot, track_path_.poses.back());
  const double vehicle_motion_yaw = detail::fixedAngle(tf2::getYaw(robot.pose.orientation) + (direction_sign_ < 0 ? M_PI : 0.0));
  const double goal_yaw_error = detail::fixedAngle(goal_path_yaw_ - vehicle_motion_yaw);
  nearest_index_ = findNearestIndex(robot);
  if (start_speed_guard_.active())
  {
    double local_lateral_error = 0.0;
    double local_heading_error = 0.0;
    double start_progress = 0.0;
    if (detail::calculateStartRecoveryErrors(start_path_points_, nearest_index_, robot.pose.position.x, robot.pose.position.y, tf2::getYaw(robot.pose.orientation), direction_sign_, local_lateral_error, local_heading_error, &start_progress))
    {
      start_speed_guard_.observe(local_lateral_error, local_heading_error, direct_tracking_lateral_tolerance_, start_speed_release_yaw_tolerance_, start_speed_release_stable_cycles_, start_progress, start_speed_limit_distance_);
    }
    else
    {
      start_speed_guard_.resetStability();
    }
  }
  const double speed_ceiling = std::min(base_linear_speed_, speed_limit_);
  const double active_ceiling = start_speed_guard_.active() ?
    std::min(start_offset_speed_limit_, speed_ceiling) : speed_ceiling;
  if (start_release_speed_limit_ > active_ceiling)
  {
    start_release_speed_limit_ = active_ceiling;
    start_release_acceleration_ = 0.0;
  }
  else if (start_release_speed_limit_ < active_ceiling)
  {
    const double jerk = std::max(start_release_jerk_, 1e-3);
    const double max_acceleration = std::max(resume_linear_acceleration_, 0.0);
    const double remaining = active_ceiling - start_release_speed_limit_;
    const double stopping_gain =
      0.5 * start_release_acceleration_ * start_release_acceleration_ / jerk;
    if (remaining <= stopping_gain)
    {
      start_release_acceleration_ = std::max(0.0, start_release_acceleration_ - jerk * period_);
    }
    else
    {
      start_release_acceleration_ = std::min(max_acceleration, start_release_acceleration_ + jerk * period_);
    }
    start_release_speed_limit_ = std::min(
      active_ceiling, start_release_speed_limit_ + start_release_acceleration_ * period_);
    if (start_release_speed_limit_ >= active_ceiling)
    {
      start_release_speed_limit_ = active_ceiling;
      start_release_acceleration_ = 0.0;
    }
  }
  else
  {
    start_release_acceleration_ = 0.0;
  }
  const double effective_linear_limit = start_release_speed_limit_;
  const auto & goal_position = track_path_.poses.back().pose.position;
  const double goal_delta_x = robot.pose.position.x - goal_position.x;
  const double goal_delta_y = robot.pose.position.y - goal_position.y;
  const double terminal_projection = goal_delta_x * terminal_tangent_x_ + goal_delta_y * terminal_tangent_y_;
  const bool goal_plane_crossed = nearest_index_ >= goal_tangent_index_ && terminal_projection >= 0.0;
  const double remaining = remainingDistance(nearest_index_, robot);
  // 最近点可能已跳到段末，remaining=0 但车还在终点外；此时用实际目标距离补足。
  // 一旦越过终点切平面，制动距离立即归零，绝不继续倒退。
  double braking_distance = remaining;
  if (goal_plane_crossed)
  {
    braking_distance = 0.0;
  }
  else if (remaining <= stop_tolerance)
  {
    braking_distance = goal_distance;
  }
  const double effective_remaining = std::max(braking_distance - stop_tolerance, 0.0);
  if (goal_plane_crossed && track_stop_latched_)
  {
    return zeroCommand();
  }
  // 制动幅值始终按任务方向计算，倒车符号在最终输出附加。
  const double current_linear_velocity = std::max(0.0, static_cast<double>(direction_sign_) * measured.linear.x);
  const double stopping_distance = current_linear_velocity * current_linear_velocity / (2.0 * goal_linear_deceleration_);
  const auto terminal_position = detail::terminalPosition(goal_distance, goal_xy_tolerance, goal_stop_entry_tolerance_, goal_plane_crossed, track_stop_latched_, track_position_accurate_);
  if (!track_stop_latched_ && terminal_position.stopped)
  {
    track_stop_latched_ = true;
    track_position_accurate_ = terminal_position.accurate;
    terminal_tracking_yaw_error_ = goal_yaw_error;
    phase_ = Phase::STOPPED;
    LOG_INFO("固定路径终点停车已锁存，位置误差={:.4f}m，容差={:.4f}m，入口容差={:.4f}m，终点纵向投影={:.4f}m，锁存跟踪航向误差={:.3f}rad（{:.2f}deg）", goal_distance, goal_xy_tolerance, stop_tolerance, terminal_projection, terminal_tracking_yaw_error_, terminal_tracking_yaw_error_ * 180.0 / M_PI);
  }
  else if (track_stop_latched_ && (goal_stop_entry_tolerance_ > 0.0 || terminal_convergence_enabled_))
  {
    track_position_accurate_ = terminal_convergence_enabled_ ? goal_distance <= goal_xy_tolerance : terminal_position.accurate;
  }
  else if (track_stop_latched_ && !track_position_accurate_ && goal_distance <= goal_xy_tolerance)
  {
    track_position_accurate_ = true;
  }
  if (track_stop_latched_)
  {
    return zeroCommand();
  }
  const bool use_stanley = tracking_mode_ == "stanley";
  const auto projection = projectOntoPath(track_path_, nearest_index_, robot.pose);
  if (!projection.valid)
  {
    throw nav2_core::PlannerException("Unable to project robot onto fixed path");
  }
  const double path_heading_error = detail::fixedAngle(projection.path_yaw - vehicle_motion_yaw);
  const double steering_speed = std::abs(measured.linear.x);
  const double current_path_curvature =
    signedCurvatureAt(
      track_path_, nearest_index_, stanley_max_curvature_, stanley_curvature_half_baseline_);
  const std::size_t lookahead_index = std::min(nearest_index_ + 1, track_path_.poses.size() - 1);
  const double lookahead_path_curvature =
    signedCurvatureAt(
      track_path_, lookahead_index, stanley_max_curvature_, stanley_curvature_half_baseline_);
  const double preview_curvature = previewMaxAbsCurvature(
    track_path_, nearest_index_, stanley_max_curvature_,
    std::clamp(base_linear_speed_, 0.5, 1.2), stanley_curvature_half_baseline_);
  double feedback_curvature = 0.0;
  double curvature = 0.0;
  double steering_speed_curvature = 0.0;
  if (use_stanley)
  {
    const double scaled_cross_track_gain = stanley_cross_track_gain_ *
      (steering_speed / (stanley_speed_k_denominator_ + steering_speed));
    const double lateral_steering = std::atan2(
      scaled_cross_track_gain * projection.lateral_error,
      steering_speed + stanley_lateral_speed_denominator_);
    const double feedback_steering = std::clamp(
      stanley_heading_gain_ * path_heading_error - lateral_steering,
      -stanley_max_steering_, stanley_max_steering_);
    feedback_curvature = std::tan(feedback_steering) / stanley_wheelbase_;
    const double path_curvature =
      std::abs(lookahead_path_curvature) > std::abs(current_path_curvature) ?
      lookahead_path_curvature : current_path_curvature;
    curvature = std::clamp(
      stanley_curv_ff_gain_ * path_curvature + feedback_curvature,
      -stanley_max_curvature_, stanley_max_curvature_);
    steering_speed_curvature =
      std::max(std::abs(curvature), std::abs(feedback_curvature));
  }
  else
  {
    const double expected_linear_velocity = terminal_convergence_enabled_ ?
      std::abs(measured.linear.x) : std::max(0.0, effective_linear_limit);
    const double dynamic_terminal_lookahead_distance = std::clamp(
      goal_terminal_lookahead_dist_ + goal_terminal_lookahead_speed_gain_ *
      (expected_linear_velocity - goal_terminal_lookahead_reference_speed_),
      goal_terminal_lookahead_min_dist_, goal_terminal_lookahead_max_dist_);
    const double nominal_lookahead_distance = std::clamp(
      std::max(lookahead_dist_, steering_speed * lookahead_time_),
      min_lookahead_dist_, max_lookahead_dist_);
    const double normal_lookahead_distance = std::min(
      nominal_lookahead_distance,
      std::max(dynamic_terminal_lookahead_distance, goal_distance));
    const double lookahead_distance = terminal_convergence_enabled_ ?
      detail::terminalLookahead(normal_lookahead_distance, dynamic_terminal_lookahead_distance, goal_distance) :
      normal_lookahead_distance;
    auto carrot = selectCarrot(nearest_index_, lookahead_distance);
    carrot.header.frame_id = track_path_.header.frame_id;
    carrot.header.stamp = robot.header.stamp;
    geometry_msgs::msg::PoseStamped local_carrot;
    if (!transformPose(costmap_->getBaseFrameID(), carrot, local_carrot))
    {
      throw nav2_core::PlannerException("Unable to transform fixed path lookahead point into robot frame");
    }
    const double carrot_distance_squared =
      local_carrot.pose.position.x * local_carrot.pose.position.x +
      local_carrot.pose.position.y * local_carrot.pose.position.y;
    const double rpp_curvature = carrot_distance_squared > 1e-6 ?
      2.0 * local_carrot.pose.position.y / carrot_distance_squared : 0.0;
    curvature = std::clamp(
      static_cast<double>(direction_sign_) * rpp_curvature, -10.0, 10.0);
    feedback_curvature = curvature;
    steering_speed_curvature =
      std::max(std::abs(curvature), std::abs(preview_curvature));
  }
  const double angular_speed_budget = use_stanley ?
    tracking_angular_vel_limit_ * stanley_curve_angular_budget_ratio_ :
    tracking_angular_vel_limit_;
  double curvature_speed_target = coastingCurvatureSpeedLimit(
    track_path_, nearest_index_, stanley_max_curvature_, stanley_curvature_half_baseline_,
    speed_ceiling, angular_speed_budget, stanley_coast_deceleration_,
    stanley_coast_lookahead_distance_);
  if (steering_speed_curvature > 1e-6)
  {
    curvature_speed_target = std::min(
      curvature_speed_target,
      std::min(
        angular_speed_budget / steering_speed_curvature,
        std::sqrt(0.1 / steering_speed_curvature)));
  }
  if (effective_remaining > stanley_terminal_slowdown_distance_)
  {
    const double terminal_coast_allowed = std::sqrt(
      stanley_terminal_speed_limit_ * stanley_terminal_speed_limit_ +
      2.0 * stanley_terminal_coast_deceleration_ *
      (effective_remaining - stanley_terminal_slowdown_distance_));
    curvature_speed_target = std::min(curvature_speed_target, terminal_coast_allowed);
  }
  if (!last_speed_rise_target_initialized_)
  {
    last_speed_rise_target_ = curvature_speed_target;
    last_speed_rise_target_initialized_ = true;
  }
  else if (curvature_speed_target > last_speed_rise_target_ + 1e-4)
  {
    const double ahead_minimum = previewMinCurvatureSpeedLimit(
      track_path_, nearest_index_, stanley_max_curvature_, stanley_curvature_half_baseline_,
      speed_ceiling, angular_speed_budget, stanley_min_speed_rise_clearance_);
    if (ahead_minimum < curvature_speed_target - 1e-3)
    {
      curvature_speed_target = std::min(curvature_speed_target, last_speed_rise_target_);
    }
  }
  last_speed_rise_target_ = curvature_speed_target;
  bool terminal_slow_active = false;
  bool terminal_error_slow_active = false;
  if (effective_remaining <= stanley_terminal_slowdown_distance_)
  {
    terminal_slow_active = true;
    double terminal_speed_target = stanley_terminal_speed_limit_;
    const double lateral_ratio =
      std::abs(projection.lateral_error) / stanley_terminal_lateral_error_threshold_;
    const double heading_ratio =
      std::abs(path_heading_error) / stanley_terminal_heading_error_threshold_;
    const double error_ratio = std::max(lateral_ratio, heading_ratio);
    if (error_ratio > 1.0)
    {
      terminal_error_slow_active = true;
      const double blend = std::clamp((error_ratio - 1.0) / 0.5, 0.0, 1.0);
      terminal_speed_target =
        stanley_terminal_speed_limit_ * (1.0 - blend) +
        stanley_terminal_error_speed_limit_ * blend;
    }
    curvature_speed_target = std::min(curvature_speed_target, terminal_speed_target);
  }
  double desired_speed = std::min(curvature_speed_target, effective_linear_limit);
  const double effective_braking_margin = detail::brakingMargin(
    dynamic_goal_braking_margin_enabled_, false, measured.linear.x,
    goal_braking_min_distance_margin_, goal_braking_distance_margin_,
    goal_braking_margin_transition_speed_);
  const double braking_reaction_distance =
    current_linear_velocity * goal_braking_reaction_time_ + effective_braking_margin;
  const double braking_activation_distance = std::max(
    approach_velocity_scaling_dist_, stopping_distance + braking_reaction_distance);
  if (!goal_braking_active_ && effective_remaining <= braking_activation_distance)
  {
    goal_braking_active_ = true;
    goal_braking_margin_latched_ = std::max(braking_reaction_distance, 0.0);
    goal_braking_target_limit_ = speed_ceiling;
    LOG_INFO("固定路径进入终点平滑制动，剩余距离={:.4f}m，当前速度={:.4f}m/s，制动距离={:.4f}m，目标减速度={:.3f}m/s^2", remaining, current_linear_velocity, stopping_distance, goal_linear_deceleration_);
  }
  if (goal_braking_active_)
  {
    const double braking_distance_remaining =
      std::max(effective_remaining - goal_braking_margin_latched_, 0.0);
    double braking_target =
      std::sqrt(2.0 * goal_linear_deceleration_ * braking_distance_remaining);
    if (goal_distance > stop_tolerance)
    {
      braking_target = std::max(
        braking_target,
        std::min(goal_final_approach_velocity_, goal_braking_target_limit_));
    }
    goal_braking_target_limit_ = std::min(goal_braking_target_limit_, braking_target);
    desired_speed = std::min(desired_speed, goal_braking_target_limit_);
  }
  if (!speed_plan_initialized_)
  {
    speed_plan_v_ = std::min(std::abs(measured.linear.x), speed_ceiling);
    speed_plan_a_ = 0.0;
    speed_plan_last_desired_ = desired_speed;
    speed_plan_feedforward_ = 0.0;
    speed_plan_initialized_ = true;
  }
  const double dt = std::max(period_, 1e-4);
  const double desired_rate = std::clamp(
    (desired_speed - speed_plan_last_desired_) / dt,
    -stanley_speed_decel_limit_, stanley_speed_accel_limit_);
  constexpr double kDesiredRateFilterTau = 0.15;
  const double feedforward_alpha = dt / (kDesiredRateFilterTau + dt);
  speed_plan_feedforward_ += feedforward_alpha * (desired_rate - speed_plan_feedforward_);
  speed_plan_last_desired_ = desired_speed;
  const double speed_error = desired_speed - speed_plan_v_;
  const double tracking_gain = speed_error < 0.0 ?
    2.0 * stanley_speed_tracking_gain_ : stanley_speed_tracking_gain_;
  const double accel_reference = std::clamp(
    tracking_gain * speed_error + speed_plan_feedforward_,
    -stanley_speed_decel_limit_, stanley_speed_accel_limit_);
  double next_accel = std::clamp(
    accel_reference,
    speed_plan_a_ - stanley_speed_jerk_limit_ * dt,
    speed_plan_a_ + stanley_speed_jerk_limit_ * dt);
  double next_speed = speed_plan_v_ + next_accel * dt;
  if (desired_speed >= speed_plan_v_)
  {
    if (next_speed > desired_speed)
    {
      next_speed = desired_speed;
      next_accel = 0.0;
    }
  }
  else if (next_speed < desired_speed)
  {
    next_speed = desired_speed;
    next_accel = 0.0;
  }
  if (next_speed <= 0.0)
  {
    next_speed = 0.0;
    next_accel = 0.0;
  }
  speed_plan_v_ = next_speed;
  speed_plan_a_ = next_accel;
  const double linear_magnitude = speed_plan_v_;
  geometry_msgs::msg::TwistStamped command;
  command.header.frame_id = costmap_->getBaseFrameID();
  command.header.stamp = node_->now();
  command.twist.linear.x = static_cast<double>(direction_sign_) * linear_magnitude;
  double terminal_heading_angular = 0.0;
  if (effective_remaining <= stanley_terminal_heading_align_distance_)
  {
    const double fade_distance =
      std::min(0.20, 0.4 * stanley_terminal_heading_align_distance_);
    const double align_blend = std::clamp(
      (stanley_terminal_heading_align_distance_ - effective_remaining) /
      std::max(fade_distance, 1e-3), 0.0, 1.0);
    const double lateral_abs = std::abs(projection.lateral_error);
    const double lateral_gate_full = 0.3 * stanley_terminal_lateral_error_threshold_;
    const double lateral_gate_zero = 0.6 * stanley_terminal_lateral_error_threshold_;
    const double lateral_gate = std::clamp(
      (lateral_gate_zero - lateral_abs) /
      std::max(lateral_gate_zero - lateral_gate_full, 1e-3), 0.0, 1.0);
    const double path_heading_abs = std::abs(path_heading_error);
    const double heading_gate = std::clamp(
      (stanley_terminal_heading_error_threshold_ - path_heading_abs) /
      std::max(0.5 * stanley_terminal_heading_error_threshold_, 1e-3), 0.0, 1.0);
    const double terminal_align_error = detail::fixedAngle(
      tf2::getYaw(track_path_.poses.back().pose.orientation) -
      tf2::getYaw(robot.pose.orientation));
    const double abs_error = std::abs(terminal_align_error);
    if (abs_error > stanley_terminal_heading_align_deadband_)
    {
      const double effective_error = std::copysign(
        abs_error - stanley_terminal_heading_align_deadband_, terminal_align_error);
      terminal_heading_angular = std::clamp(
        stanley_terminal_heading_align_gain_ * effective_error * align_blend *
        lateral_gate * heading_gate,
        -stanley_terminal_heading_align_velocity_,
        stanley_terminal_heading_align_velocity_);
    }
  }
  const double raw_angular = std::clamp(
    linear_magnitude * curvature + terminal_heading_angular,
    -tracking_angular_vel_limit_, tracking_angular_vel_limit_);
  last_angular_velocity_ = stanley_angular_filter_alpha_ * raw_angular +
    (1.0 - stanley_angular_filter_alpha_) * last_angular_velocity_;
  command.twist.angular.z = std::clamp(
    last_angular_velocity_, -tracking_angular_vel_limit_, tracking_angular_vel_limit_);
  const double telemetry_time = node_->now().seconds();
  const double telemetry_period =
    effective_remaining <= stanley_terminal_slowdown_distance_ ? 0.1 : 0.5;
  if (last_track_telemetry_time_ < 0.0 || telemetry_time < last_track_telemetry_time_ ||
    telemetry_time - last_track_telemetry_time_ >= telemetry_period)
  {
    last_track_telemetry_time_ = telemetry_time;
    LOG_INFO(
      "Stanley 诊断: leg={} dir={} 点={} 剩余={:.3f}m 终点距={:.3f}m 横偏={:.4f}m 航偏={:.4f}rad "
      "实测v={:.3f} 目标v原={:.3f} 目标v滤={:.3f} 限速v={:.3f} 指令v={:.3f} "
      "κ当前={:.3f} κ前瞻={:.3f} κ反馈={:.3f} κ预览={:.3f} κ指令={:.3f} "
      "弯道w预算={:.3f} 段末降速={} 误差降速={} w原={:.3f} w滤={:.3f} 容差={:.3f}",
      leg_, direction_sign_ > 0 ? "forward" : "backward", track_path_.poses.size(),
      effective_remaining, goal_distance, projection.lateral_error, path_heading_error,
      steering_speed, curvature_speed_target, desired_speed, speed_plan_v_,
      static_cast<double>(direction_sign_) * linear_magnitude,
      current_path_curvature, lookahead_path_curvature, feedback_curvature,
      preview_curvature, curvature,
      angular_speed_budget,
      terminal_slow_active ? "ON" : "OFF", terminal_error_slow_active ? "ON" : "OFF",
      raw_angular, last_angular_velocity_, goal_xy_tolerance);
  }
  return command;
}

bool AutonomousFixedPathController::transformPose(const std::string & frame, const geometry_msgs::msg::PoseStamped & input, geometry_msgs::msg::PoseStamped & output) const
{
  if (input.header.frame_id == frame)
  {
    output = input;
    return true;
  }
  try
  {
    tf_->transform(input, output, frame, tf2::durationFromSec(transform_tolerance_));
    output.header.frame_id = frame;
    return true;
  }
  catch (const tf2::TransformException & error)
  {
    RCLCPP_ERROR(node_->get_logger(), "Fixed path transform failed: %s", error.what());
    return false;
  }
}

std::size_t AutonomousFixedPathController::findNearestIndex(const geometry_msgs::msg::PoseStamped & robot_pose)
{
  std::size_t best_index = nearest_index_;
  double best_distance = std::numeric_limits<double>::max();
  double searched_arc = 0.0;
  // 仅向前搜索，防止定位抖动让最近点索引回退并重复跟踪已通过路径。
  for (std::size_t index = nearest_index_; index < track_path_.poses.size(); ++index)
  {
    if (index > nearest_index_ && nearest_search_window_ > 0.0)
    {
      searched_arc += detail::fixedDistance(track_path_.poses[index - 1], track_path_.poses[index]);
      if (searched_arc > nearest_search_window_)
      {
        break;
      }
    }
    const double distance = detail::fixedDistance(robot_pose, track_path_.poses[index]);
    if (distance < best_distance)
    {
      best_distance = distance;
      best_index = index;
    }
  }
  return best_index;
}

double AutonomousFixedPathController::remainingDistance(const std::size_t start_index, const geometry_msgs::msg::PoseStamped & robot_pose) const
{
  const double distance = detail::projectedRemainingDistance(start_path_points_, start_index, robot_pose.pose.position.x, robot_pose.pose.position.y);
  if (!std::isfinite(distance))
  {
    throw nav2_core::PlannerException("Unable to project robot pose onto fixed path");
  }
  return distance;
}

geometry_msgs::msg::PoseStamped AutonomousFixedPathController::selectCarrot(const std::size_t start_index, const double lookahead_distance) const
{
  double accumulated = 0.0;
  for (std::size_t index = start_index + 1; index < track_path_.poses.size(); ++index)
  {
    accumulated += detail::fixedDistance(track_path_.poses[index - 1], track_path_.poses[index]);
    if (accumulated >= lookahead_distance)
    {
      return track_path_.poses[index];
    }
  }
  // 路径末段不足前视距离时沿终点切线延长 carrot，避免终点前视塌缩。
  auto carrot = track_path_.poses.back();
  const double extension_distance = std::max(lookahead_distance - accumulated, 0.0);
  carrot.pose.position.x += terminal_tangent_x_ * extension_distance;
  carrot.pose.position.y += terminal_tangent_y_ * extension_distance;
  return carrot;
}

geometry_msgs::msg::TwistStamped AutonomousFixedPathController::zeroCommand() const
{
  geometry_msgs::msg::TwistStamped command;
  command.header.frame_id = costmap_->getBaseFrameID();
  command.header.stamp = node_->now();
  return command;
}

geometry_msgs::msg::TwistStamped AutonomousFixedPathController::rotateCommand(
  const double yaw_error, const double yaw_tolerance, const double max_angular_velocity,
  const double max_angular_accel, const double angular_kp, const geometry_msgs::msg::Twist & velocity) const
{
  auto command = zeroCommand();
  const double remaining_error = std::abs(yaw_error) - yaw_tolerance;
  if (remaining_error <= 0.0)
  {
    return command;
  }
  const double direction = yaw_error > 0.0 ? 1.0 : -1.0;
  const double proportional_velocity = angular_kp * remaining_error;
  const double stopping_velocity = std::sqrt(2.0 * max_angular_accel * remaining_error);
  const double target_velocity = direction * std::min({max_angular_velocity, proportional_velocity, stopping_velocity});
  command.twist.angular.z = std::clamp(target_velocity, velocity.angular.z - max_angular_accel * control_duration_, velocity.angular.z + max_angular_accel * control_duration_);
  return command;
}

const char * AutonomousFixedPathController::phaseName(const Phase phase)
{
  switch (phase)
  {
    case Phase::ALIGN_START:
      return "ALIGN_START";
    case Phase::TRACK_PATH:
      return "TRACK_PATH";
    case Phase::STOPPED:
      return "STOPPED";
  }
  return "UNKNOWN";
}

}
PLUGINLIB_EXPORT_CLASS(nav2_regulated_modules::AutonomousFixedPathController, nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(nav2_regulated_modules::AutonomousCuspGoalChecker, nav2_core::GoalChecker)
