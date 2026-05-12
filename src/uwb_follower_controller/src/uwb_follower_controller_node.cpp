#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

using namespace std::chrono_literals;

namespace
{

constexpr double kPi = 3.14159265358979323846;

double clampValue(double value, double lower, double upper)
{
  return std::max(lower, std::min(upper, value));
}

double normalizeAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double moveToward(double current, double target, double max_step)
{
  if (target > current) {
    return std::min(target, current + max_step);
  }
  return std::max(target, current - max_step);
}

}  // namespace

namespace uwb_follower_controller
{

class UwbFollowerControllerNode : public rclcpp::Node
{
public:
  UwbFollowerControllerNode()
  : Node("uwb_follower_controller_node")
  {
    target_topic_ = this->declare_parameter<std::string>("target_topic", "/uwb/target_pose");
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 30.0);
    target_timeout_s_ = this->declare_parameter<double>("target_timeout_s", 0.50);
    desired_distance_m_ = this->declare_parameter<double>("desired_distance_m", 1.20);
    distance_deadband_m_ = this->declare_parameter<double>("distance_deadband_m", 0.15);
    heading_deadband_rad_ = this->declare_parameter<double>("heading_deadband_rad", 0.08);
    rotate_in_place_angle_rad_ =
      this->declare_parameter<double>("rotate_in_place_angle_rad", 0.80);
    behind_heading_threshold_rad_ =
      this->declare_parameter<double>("behind_heading_threshold_rad", 1.57);
    linear_kp_ = this->declare_parameter<double>("linear_kp", 0.70);
    angular_kp_ = this->declare_parameter<double>("angular_kp", 1.80);
    behind_angular_kp_ = this->declare_parameter<double>("behind_angular_kp", 2.20);
    max_linear_speed_mps_ = this->declare_parameter<double>("max_linear_speed_mps", 0.60);
    max_reverse_speed_mps_ = this->declare_parameter<double>("max_reverse_speed_mps", 0.25);
    min_linear_speed_mps_ = this->declare_parameter<double>("min_linear_speed_mps", 0.05);
    max_angular_speed_rps_ = this->declare_parameter<double>("max_angular_speed_rps", 1.20);
    linear_accel_limit_mps2_ = this->declare_parameter<double>("linear_accel_limit_mps2", 0.80);
    angular_accel_limit_rps2_ =
      this->declare_parameter<double>("angular_accel_limit_rps2", 1.50);
    reverse_enabled_ = this->declare_parameter<bool>("reverse_enabled", true);

    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    target_subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      target_topic_,
      10,
      std::bind(&UwbFollowerControllerNode::targetCallback, this, std::placeholders::_1));

    const auto control_period_ms =
      std::max(1, static_cast<int>(std::round(1000.0 / std::max(1.0, control_rate_hz_))));
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(control_period_ms),
      std::bind(&UwbFollowerControllerNode::controlLoop, this));

    last_control_time_ = this->now();
    current_command_.linear.x = 0.0;
    current_command_.angular.z = 0.0;

    RCLCPP_INFO(
      this->get_logger(),
      "UWB follower controller started. desired_distance=%.2f m max_linear=%.2f m/s",
      desired_distance_m_,
      max_linear_speed_mps_);
  }

private:
  void targetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    last_target_pose_ = *message;
  }

  geometry_msgs::msg::Twist computeDesiredCommand(const rclcpp::Time & now) const
  {
    geometry_msgs::msg::Twist command;

    if (!last_target_pose_.has_value()) {
      return command;
    }

    if ((now - last_target_pose_->header.stamp) > rclcpp::Duration::from_seconds(target_timeout_s_)) {
      return command;
    }

    const double x = last_target_pose_->pose.position.x;
    const double y = last_target_pose_->pose.position.y;
    const double range = std::hypot(x, y);
    const double bearing = normalizeAngle(std::atan2(y, x));
    const double distance_error = range - desired_distance_m_;

    const bool target_is_behind =
      (x < 0.0) || (std::abs(bearing) >= behind_heading_threshold_rad_);

    if (target_is_behind) {
      command.linear.x = 0.0;
      command.angular.z = clampValue(
        behind_angular_kp_ * bearing,
        -max_angular_speed_rps_,
        max_angular_speed_rps_);
      return command;
    }

    if (std::abs(bearing) > heading_deadband_rad_) {
      command.angular.z = clampValue(
        angular_kp_ * bearing,
        -max_angular_speed_rps_,
        max_angular_speed_rps_);
    }

    if (std::abs(distance_error) > distance_deadband_m_) {
      const double heading_scale = std::clamp(std::cos(bearing), 0.0, 1.0);
      double desired_linear = linear_kp_ * distance_error * heading_scale;

      if (!reverse_enabled_ && desired_linear < 0.0) {
        desired_linear = 0.0;
      }

      desired_linear = clampValue(
        desired_linear,
        -max_reverse_speed_mps_,
        max_linear_speed_mps_);

      if (desired_linear > 0.0 && desired_linear < min_linear_speed_mps_) {
        desired_linear = min_linear_speed_mps_;
      }
      if (desired_linear < 0.0 && std::abs(desired_linear) < min_linear_speed_mps_) {
        desired_linear = -min_linear_speed_mps_;
      }

      command.linear.x = desired_linear;
    }

    if (std::abs(bearing) > rotate_in_place_angle_rad_) {
      command.linear.x = 0.0;
    }

    return command;
  }

  geometry_msgs::msg::Twist applyCommandLimits(
    const geometry_msgs::msg::Twist & desired,
    double dt)
  {
    geometry_msgs::msg::Twist limited = current_command_;
    const double linear_step = std::max(0.0, linear_accel_limit_mps2_) * dt;
    const double angular_step = std::max(0.0, angular_accel_limit_rps2_) * dt;

    limited.linear.x = moveToward(current_command_.linear.x, desired.linear.x, linear_step);
    limited.angular.z = moveToward(current_command_.angular.z, desired.angular.z, angular_step);
    return limited;
  }

  void controlLoop()
  {
    const auto now = this->now();
    const double dt = std::max(1e-3, (now - last_control_time_).seconds());
    last_control_time_ = now;

    const auto desired_command = computeDesiredCommand(now);
    current_command_ = applyCommandLimits(desired_command, dt);
    cmd_vel_publisher_->publish(current_command_);
  }

  std::string target_topic_;
  std::string cmd_vel_topic_;
  double control_rate_hz_;
  double target_timeout_s_;
  double desired_distance_m_;
  double distance_deadband_m_;
  double heading_deadband_rad_;
  double rotate_in_place_angle_rad_;
  double behind_heading_threshold_rad_;
  double linear_kp_;
  double angular_kp_;
  double behind_angular_kp_;
  double max_linear_speed_mps_;
  double max_reverse_speed_mps_;
  double min_linear_speed_mps_;
  double max_angular_speed_rps_;
  double linear_accel_limit_mps2_;
  double angular_accel_limit_rps2_;
  bool reverse_enabled_;

  std::optional<geometry_msgs::msg::PoseStamped> last_target_pose_;
  geometry_msgs::msg::Twist current_command_;
  rclcpp::Time last_control_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace uwb_follower_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uwb_follower_controller::UwbFollowerControllerNode>());
  rclcpp::shutdown();
  return 0;
}
