#include "uwb_follower_localization/serial_line_reader.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace std::chrono_literals;

namespace
{

constexpr double kPi = 3.14159265358979323846;

double degreesToRadians(double degrees)
{
  return degrees * kPi / 180.0;
}

double clampValue(double value, double lower, double upper)
{
  return std::max(lower, std::min(upper, value));
}

std::string trimCopy(const std::string & input)
{
  const auto begin = input.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  const auto end = input.find_last_not_of(" \t\r\n");
  return input.substr(begin, end - begin + 1U);
}

std::vector<std::string> split(const std::string & input, char delimiter)
{
  std::vector<std::string> tokens;
  std::stringstream stream(input);
  std::string token;
  while (std::getline(stream, token, delimiter)) {
    tokens.push_back(trimCopy(token));
  }
  return tokens;
}

bool parseIntToken(const std::string & token, int * value)
{
  if (value == nullptr) {
    return false;
  }
  try {
    std::size_t consumed = 0U;
    const int parsed = std::stoi(token, &consumed, 10);
    if (consumed != token.size()) {
      return false;
    }
    *value = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

bool parseHexToken(const std::string & token, int * value)
{
  if (value == nullptr) {
    return false;
  }
  try {
    std::size_t consumed = 0U;
    const int parsed = std::stoi(token, &consumed, 16);
    if (consumed != token.size()) {
      return false;
    }
    *value = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

bool parseDoubleToken(const std::string & token, double * value)
{
  if (value == nullptr) {
    return false;
  }
  try {
    std::size_t consumed = 0U;
    const double parsed = std::stod(token, &consumed);
    if (consumed != token.size()) {
      return false;
    }
    *value = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.x = 0.0;
  quaternion.y = 0.0;
  quaternion.z = std::sin(yaw * 0.5);
  quaternion.w = std::cos(yaw * 0.5);
  return quaternion;
}

double planarDistance(
  const geometry_msgs::msg::Point & first,
  const geometry_msgs::msg::Point & second)
{
  return std::hypot(first.x - second.x, first.y - second.y);
}

}  // namespace

namespace uwb_follower_localization
{

enum class SensorSlot
{
  Front,
  Rear
};

struct BaseConfig
{
  SensorSlot slot;
  std::string label;
  std::string port;
  int baud_rate;
  bool enabled;
  double mount_x_m;
  double mount_y_m;
  double mount_yaw_deg;
  double aoa_sign;
};

struct PdoaFrame
{
  rclcpp::Time stamp;
  int tag_id{0};
  double vendor_x_m{0.0};
  double vendor_y_m{0.0};
  double distance_m{0.0};
  int range_number{0};
  double pdoa_deg{0.0};
  double aoa_deg{0.0};
  std::optional<double> distance_offset_m;
  std::optional<double> pdoa_offset_deg;
  std::optional<double> secondary_distance_m;
  std::optional<int> key_mask;
  std::optional<double> secondary_aoa_deg;
};

struct Observation
{
  SensorSlot slot;
  std::string source;
  rclcpp::Time stamp;
  int tag_id{0};
  double distance_m{0.0};
  double aoa_deg{0.0};
  geometry_msgs::msg::Point point;
};

struct FusedTarget
{
  rclcpp::Time stamp;
  geometry_msgs::msg::Point point;
  std::size_t contributors{0U};
};

class UwbLocalizationNode : public rclcpp::Node
{
public:
  UwbLocalizationNode()
  : Node("uwb_localization_node")
  {
    frame_id_ = this->declare_parameter<std::string>("frame_id", "base_link");
    target_pose_topic_ = this->declare_parameter<std::string>("target_pose_topic", "/uwb/target_pose");
    raw_target_pose_topic_ =
      this->declare_parameter<std::string>("raw_target_pose_topic", "/uwb/target_pose_raw");
    target_tag_id_ = this->declare_parameter<int>("target_tag_id", -1);
    poll_rate_hz_ = this->declare_parameter<double>("poll_rate_hz", 50.0);
    measurement_timeout_s_ =
      this->declare_parameter<double>("measurement_timeout_s", 0.30);
    filter_reset_timeout_s_ =
      this->declare_parameter<double>("filter_reset_timeout_s", 0.60);
    min_range_m_ = this->declare_parameter<double>("min_range_m", 0.50);
    max_range_m_ = this->declare_parameter<double>("max_range_m", 20.0);
    max_abs_aoa_deg_ = this->declare_parameter<double>("max_abs_aoa_deg", 75.0);
    fusion_consistency_threshold_m_ =
      this->declare_parameter<double>("fusion_consistency_threshold_m", 1.00);
    position_lowpass_alpha_ =
      clampValue(this->declare_parameter<double>("position_lowpass_alpha", 0.35), 0.0, 1.0);
    allow_front_embedded_rear_measurement_ =
      this->declare_parameter<bool>("allow_front_embedded_rear_measurement", true);

    front_config_ = loadBaseConfig("front", SensorSlot::Front, "/dev/ttyUSB0", 0.20, 0.0, 0.0);
    rear_config_ = loadBaseConfig("rear", SensorSlot::Rear, "/dev/ttyUSB1", -0.20, 0.0, 180.0);

    target_pose_publisher_ =
      this->create_publisher<geometry_msgs::msg::PoseStamped>(target_pose_topic_, 10);
    raw_target_pose_publisher_ =
      this->create_publisher<geometry_msgs::msg::PoseStamped>(raw_target_pose_topic_, 10);

    front_reader_ = std::make_unique<SerialLineReader>(
      front_config_.port, front_config_.baud_rate, this->get_logger());
    rear_reader_ = std::make_unique<SerialLineReader>(
      rear_config_.port, rear_config_.baud_rate, this->get_logger());

    front_retry_time_ = this->now();
    rear_retry_time_ = this->now();

    const auto poll_period_ms =
      std::max(1, static_cast<int>(std::round(1000.0 / std::max(1.0, poll_rate_hz_))));
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(poll_period_ms),
      std::bind(&UwbLocalizationNode::timerCallback, this));

    RCLCPP_INFO(
      this->get_logger(),
      "UWB localization node started. frame_id=%s target_tag_id=%d",
      frame_id_.c_str(),
      target_tag_id_);
  }

private:
  BaseConfig loadBaseConfig(
    const std::string & prefix,
    SensorSlot slot,
    const std::string & default_port,
    double default_mount_x,
    double default_mount_y,
    double default_mount_yaw_deg)
  {
    BaseConfig config;
    config.slot = slot;
    config.label = prefix;
    config.enabled = this->declare_parameter<bool>(prefix + ".enabled", true);
    config.port = this->declare_parameter<std::string>(prefix + ".port", default_port);
    config.baud_rate = this->declare_parameter<int>(prefix + ".baud_rate", 115200);
    config.mount_x_m = this->declare_parameter<double>(prefix + ".mount_x_m", default_mount_x);
    config.mount_y_m = this->declare_parameter<double>(prefix + ".mount_y_m", default_mount_y);
    config.mount_yaw_deg =
      this->declare_parameter<double>(prefix + ".mount_yaw_deg", default_mount_yaw_deg);
    config.aoa_sign = clampValue(
      this->declare_parameter<double>(prefix + ".aoa_sign", 1.0), -1.0, 1.0);
    return config;
  }

  void timerCallback()
  {
    pollReader(front_config_, front_reader_, front_retry_time_);
    pollReader(rear_config_, rear_reader_, rear_retry_time_);
    publishTargetIfAvailable();
  }

  void pollReader(
    const BaseConfig & config,
    std::unique_ptr<SerialLineReader> & reader,
    rclcpp::Time & retry_time)
  {
    if (!config.enabled) {
      return;
    }

    const auto now = this->now();
    if (!reader->isOpen()) {
      if (now < retry_time) {
        return;
      }

      std::string error_message;
      if (!reader->openPort(error_message)) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          2000,
          "Unable to open %s port %s: %s",
          config.label.c_str(),
          config.port.c_str(),
          error_message.c_str());
        retry_time = now + rclcpp::Duration::from_seconds(1.0);
        return;
      }
    }

    const auto lines = reader->readAvailableLines();
    if (!reader->isOpen()) {
      retry_time = now + rclcpp::Duration::from_seconds(1.0);
      return;
    }

    for (const auto & line : lines) {
      processLine(config, line);
    }
  }

  void processLine(const BaseConfig & config, const std::string & line)
  {
    if (line.rfind("MP", 0U) != 0U) {
      return;
    }

    const auto frame = parsePdoaFrame(line, this->now());
    if (!frame.has_value()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to parse PDOA line: %s",
        line.c_str());
      return;
    }

    if (target_tag_id_ >= 0 && frame->tag_id != target_tag_id_) {
      return;
    }

    const std::string primary_source =
      config.slot == SensorSlot::Front ? "front_serial" : "rear_serial";
    const auto primary_observation = buildObservation(
      *frame, config, frame->distance_m, frame->aoa_deg, primary_source);
    if (primary_observation.has_value()) {
      storeObservation(*primary_observation);
    }

    if (
      config.slot == SensorSlot::Front &&
      allow_front_embedded_rear_measurement_ &&
      frame->secondary_distance_m.has_value() &&
      frame->secondary_aoa_deg.has_value())
    {
      const auto embedded_rear_observation = buildObservation(
        *frame,
        rear_config_,
        *frame->secondary_distance_m,
        *frame->secondary_aoa_deg,
        "front_embedded_rear");
      if (embedded_rear_observation.has_value()) {
        storeObservation(*embedded_rear_observation);
      }
    }
  }

  std::optional<PdoaFrame> parsePdoaFrame(const std::string & line, const rclcpp::Time & stamp) const
  {
    const auto tokens = split(line, ',');
    if (tokens.size() < 8U || tokens[0].rfind("MP", 0U) != 0U) {
      return std::nullopt;
    }

    PdoaFrame frame;
    frame.stamp = stamp;

    int tag_id = 0;
    int x_cm = 0;
    int y_cm = 0;
    int distance_cm = 0;
    int range_number = 0;
    double pdoa_deg = 0.0;
    double aoa_deg = 0.0;

    if (
      !parseIntToken(tokens[1], &tag_id) ||
      !parseIntToken(tokens[2], &x_cm) ||
      !parseIntToken(tokens[3], &y_cm) ||
      !parseIntToken(tokens[4], &distance_cm) ||
      !parseIntToken(tokens[5], &range_number) ||
      !parseDoubleToken(tokens[6], &pdoa_deg) ||
      !parseDoubleToken(tokens[7], &aoa_deg))
    {
      return std::nullopt;
    }

    frame.tag_id = tag_id;
    frame.vendor_x_m = static_cast<double>(x_cm) / 100.0;
    frame.vendor_y_m = static_cast<double>(y_cm) / 100.0;
    frame.distance_m = static_cast<double>(distance_cm) / 100.0;
    frame.range_number = range_number;
    frame.pdoa_deg = pdoa_deg;
    frame.aoa_deg = aoa_deg;

    if (tokens.size() >= 9U) {
      double distance_offset_cm = 0.0;
      if (parseDoubleToken(tokens[8], &distance_offset_cm)) {
        frame.distance_offset_m = distance_offset_cm / 100.0;
      }
    }

    if (tokens.size() >= 10U) {
      double pdoa_offset_deg = 0.0;
      if (parseDoubleToken(tokens[9], &pdoa_offset_deg)) {
        frame.pdoa_offset_deg = pdoa_offset_deg;
      }
    }

    if (tokens.size() >= 11U) {
      double secondary_distance_cm = 0.0;
      if (parseDoubleToken(tokens[10], &secondary_distance_cm) && secondary_distance_cm > 0.0) {
        frame.secondary_distance_m = secondary_distance_cm / 100.0;
      }
    }

    if (tokens.size() >= 12U) {
      int key_mask = 0;
      if (parseHexToken(tokens[11], &key_mask)) {
        frame.key_mask = key_mask;
      }
    }

    if (tokens.size() >= 13U) {
      double secondary_aoa_deg = 0.0;
      if (parseDoubleToken(tokens[12], &secondary_aoa_deg)) {
        frame.secondary_aoa_deg = secondary_aoa_deg;
      }
    }

    return frame;
  }

  std::optional<Observation> buildObservation(
    const PdoaFrame & frame,
    const BaseConfig & config,
    double distance_m,
    double aoa_deg,
    const std::string & source) const
  {
    if (distance_m < min_range_m_ || distance_m > max_range_m_) {
      return std::nullopt;
    }

    if (std::abs(aoa_deg) > max_abs_aoa_deg_) {
      return std::nullopt;
    }

    Observation observation;
    observation.slot = config.slot;
    observation.source = source;
    observation.stamp = frame.stamp;
    observation.tag_id = frame.tag_id;
    observation.distance_m = distance_m;
    observation.aoa_deg = aoa_deg;

    const double signed_aoa_rad = degreesToRadians(aoa_deg * config.aoa_sign);
    const double local_x = distance_m * std::cos(signed_aoa_rad);
    const double local_y = distance_m * std::sin(signed_aoa_rad);

    const double mount_yaw_rad = degreesToRadians(config.mount_yaw_deg);
    const double cos_yaw = std::cos(mount_yaw_rad);
    const double sin_yaw = std::sin(mount_yaw_rad);

    observation.point.x = config.mount_x_m + cos_yaw * local_x - sin_yaw * local_y;
    observation.point.y = config.mount_y_m + sin_yaw * local_x + cos_yaw * local_y;
    observation.point.z = 0.0;
    return observation;
  }

  void storeObservation(const Observation & observation)
  {
    if (observation.slot == SensorSlot::Front) {
      front_observation_ = observation;
      return;
    }

    if (!rear_observation_.has_value()) {
      rear_observation_ = observation;
      return;
    }

    const bool current_is_serial = rear_observation_->source == "rear_serial";
    const bool new_is_serial = observation.source == "rear_serial";

    if (new_is_serial || !current_is_serial) {
      rear_observation_ = observation;
      return;
    }

    const auto age = this->now() - rear_observation_->stamp;
    if (age > rclcpp::Duration::from_seconds(0.05)) {
      rear_observation_ = observation;
    }
  }

  double scoreObservation(const Observation & observation, const rclcpp::Time & now) const
  {
    const double age_s = std::max(0.0, (now - observation.stamp).seconds());
    const double recency_score = std::max(0.1, 1.0 - age_s / measurement_timeout_s_);
    const double angle_score =
      std::max(0.15, std::cos(degreesToRadians(std::abs(observation.aoa_deg))));
    return recency_score * angle_score;
  }

  std::optional<FusedTarget> fuseObservations(const rclcpp::Time & now) const
  {
    std::vector<Observation> active_observations;
    if (
      front_observation_.has_value() &&
      (now - front_observation_->stamp) <= rclcpp::Duration::from_seconds(measurement_timeout_s_))
    {
      active_observations.push_back(*front_observation_);
    }

    if (
      rear_observation_.has_value() &&
      (now - rear_observation_->stamp) <= rclcpp::Duration::from_seconds(measurement_timeout_s_))
    {
      active_observations.push_back(*rear_observation_);
    }

    if (active_observations.empty()) {
      return std::nullopt;
    }

    if (active_observations.size() == 1U) {
      return FusedTarget{
        active_observations.front().stamp,
        active_observations.front().point,
        1U};
    }

    if (
      planarDistance(active_observations[0].point, active_observations[1].point) >
      fusion_consistency_threshold_m_)
    {
      const double first_score = scoreObservation(active_observations[0], now);
      const double second_score = scoreObservation(active_observations[1], now);
      const auto & best = first_score >= second_score ? active_observations[0] : active_observations[1];
      return FusedTarget{best.stamp, best.point, 1U};
    }

    FusedTarget fused;
    fused.stamp = active_observations.front().stamp;
    double weight_sum = 0.0;
    geometry_msgs::msg::Point weighted_point;
    weighted_point.x = 0.0;
    weighted_point.y = 0.0;
    weighted_point.z = 0.0;

    for (const auto & observation : active_observations) {
      const double weight = scoreObservation(observation, now);
      weight_sum += weight;
      weighted_point.x += observation.point.x * weight;
      weighted_point.y += observation.point.y * weight;
      weighted_point.z += observation.point.z * weight;
      if (observation.stamp > fused.stamp) {
        fused.stamp = observation.stamp;
      }
    }

    if (weight_sum <= 1e-6) {
      return std::nullopt;
    }

    fused.point.x = weighted_point.x / weight_sum;
    fused.point.y = weighted_point.y / weight_sum;
    fused.point.z = weighted_point.z / weight_sum;
    fused.contributors = active_observations.size();
    return fused;
  }

  geometry_msgs::msg::Point applyLowpassFilter(
    const geometry_msgs::msg::Point & raw_point,
    const rclcpp::Time & stamp)
  {
    if (
      !filtered_point_.has_value() ||
      (stamp - last_filtered_stamp_) > rclcpp::Duration::from_seconds(filter_reset_timeout_s_))
    {
      filtered_point_ = raw_point;
      last_filtered_stamp_ = stamp;
      return raw_point;
    }

    geometry_msgs::msg::Point filtered = *filtered_point_;
    filtered.x = position_lowpass_alpha_ * raw_point.x + (1.0 - position_lowpass_alpha_) * filtered.x;
    filtered.y = position_lowpass_alpha_ * raw_point.y + (1.0 - position_lowpass_alpha_) * filtered.y;
    filtered.z = position_lowpass_alpha_ * raw_point.z + (1.0 - position_lowpass_alpha_) * filtered.z;

    filtered_point_ = filtered;
    last_filtered_stamp_ = stamp;
    return filtered;
  }

  void publishPose(
    const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & publisher,
    const geometry_msgs::msg::Point & point,
    const rclcpp::Time & stamp) const
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = frame_id_;
    pose.pose.position = point;

    double yaw = 0.0;
    if (std::hypot(point.x, point.y) > 1e-6) {
      yaw = std::atan2(point.y, point.x);
    }
    pose.pose.orientation = quaternionFromYaw(yaw);
    publisher->publish(pose);
  }

  void publishTargetIfAvailable()
  {
    const auto now = this->now();
    const auto fused = fuseObservations(now);
    if (!fused.has_value()) {
      return;
    }

    publishPose(raw_target_pose_publisher_, fused->point, fused->stamp);
    const auto filtered_point = applyLowpassFilter(fused->point, fused->stamp);
    publishPose(target_pose_publisher_, filtered_point, fused->stamp);
  }

  std::string frame_id_;
  std::string target_pose_topic_;
  std::string raw_target_pose_topic_;
  int target_tag_id_;
  double poll_rate_hz_;
  double measurement_timeout_s_;
  double filter_reset_timeout_s_;
  double min_range_m_;
  double max_range_m_;
  double max_abs_aoa_deg_;
  double fusion_consistency_threshold_m_;
  double position_lowpass_alpha_;
  bool allow_front_embedded_rear_measurement_;

  BaseConfig front_config_;
  BaseConfig rear_config_;

  std::unique_ptr<SerialLineReader> front_reader_;
  std::unique_ptr<SerialLineReader> rear_reader_;
  rclcpp::Time front_retry_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time rear_retry_time_{0, 0, RCL_ROS_TIME};

  std::optional<Observation> front_observation_;
  std::optional<Observation> rear_observation_;
  std::optional<geometry_msgs::msg::Point> filtered_point_;
  rclcpp::Time last_filtered_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr raw_target_pose_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace uwb_follower_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uwb_follower_localization::UwbLocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
