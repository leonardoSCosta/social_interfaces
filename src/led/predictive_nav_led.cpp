#include "social_interfaces/led/predictive_nav_led.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "sd_msgs/msg/led_command.hpp"

namespace social_interfaces::led
{

PredictiveNavLed::PredictiveNavLed(const PredictiveNavConfig & config)
: config_(config)
{
}

void PredictiveNavLed::setConfig(const PredictiveNavConfig & config)
{
  config_ = config;
}

PredictiveTriggerMode PredictiveNavLed::parseTriggerMode(const std::string & mode_str)
{
  std::string lower = mode_str;
  std::transform(
    lower.begin(), lower.end(), lower.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (lower == "distance") {
    return PredictiveTriggerMode::kDistance;
  }
  if (lower == "time") {
    return PredictiveTriggerMode::kTime;
  }
  return PredictiveTriggerMode::kEither;
}

double PredictiveNavLed::normalizeAngle(double angle)
{
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double PredictiveNavLed::computeLookaheadDistance(double linear_vel_mps) const
{
  const double dist_la = std::max(0.0, config_.lookahead_dist_m);
  const double speed_for_time = std::max(
    std::abs(linear_vel_mps), std::max(0.05, config_.min_time_projection_speed_mps));
  const double time_la = speed_for_time * std::max(0.0, config_.lookahead_time_sec);

  switch (config_.trigger_mode) {
    case PredictiveTriggerMode::kDistance:
      return dist_la;
    case PredictiveTriggerMode::kTime:
      return time_la;
    case PredictiveTriggerMode::kEither:
    default:
      return std::max(dist_la, time_la);
  }
}

uint8_t PredictiveNavLed::classify(
  const Pose2D & robot_pose,
  double linear_vel_mps,
  double angular_vel_radps,
  const std::vector<PathPoint2D> & path) const
{
  using sd_msgs::msg::LEDCommand;

  // 1. Reverse motion takes immediate precedence.
  if (linear_vel_mps < -config_.min_linear_speed_mps) {
    if (angular_vel_radps > 0.15) {
      return LEDCommand::LED_SIGN_MOVE_BW_LEFT;
    }
    if (angular_vel_radps < -0.15) {
      return LEDCommand::LED_SIGN_MOVE_BW_RIGHT;
    }
    return LEDCommand::LED_SIGN_MOVE_BACKWARD;
  }

  // 2. Stationary rotation in place.
  const bool moving_forward = linear_vel_mps >= config_.min_linear_speed_mps;
  if (!moving_forward && std::abs(angular_vel_radps) >= config_.in_place_angular_speed_radps) {
    return (angular_vel_radps > 0.0)
      ? LEDCommand::LED_SIGN_TURN_LEFT
      : LEDCommand::LED_SIGN_TURN_RIGHT;
  }

  // 3. Look ahead along planned path when available.
  if (path.size() >= 2) {
    // Find closest vertex on path to robot pose.
    size_t closest_idx = 0;
    double best_dist_sq = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.size(); ++i) {
      const double dx = path[i].x - robot_pose.x;
      const double dy = path[i].y - robot_pose.y;
      const double dsq = dx * dx + dy * dy;
      if (dsq < best_dist_sq) {
        best_dist_sq = dsq;
        closest_idx = i;
      }
    }

    const double lookahead_m = computeLookaheadDistance(linear_vel_mps);
    double ref_yaw = robot_pose.yaw;
    bool have_ref_yaw = false;
    double accum_dist = 0.0;
    double max_signed_delta = 0.0;
    double max_abs_delta = 0.0;

    PathPoint2D prev_pt = path[closest_idx];
    for (size_t i = closest_idx + 1; i < path.size(); ++i) {
      const double dx = path[i].x - prev_pt.x;
      const double dy = path[i].y - prev_pt.y;
      const double seg_len = std::hypot(dx, dy);
      if (seg_len < config_.min_segment_length_m) {
        continue;
      }

      const double seg_yaw = std::atan2(dy, dx);
      if (!have_ref_yaw) {
        // Use initial forward tangent blended against current robot yaw.
        ref_yaw = robot_pose.yaw;
        have_ref_yaw = true;
      }

      const double delta = normalizeAngle(seg_yaw - ref_yaw);
      if (std::abs(delta) > max_abs_delta) {
        max_abs_delta = std::abs(delta);
        max_signed_delta = delta;
      }

      accum_dist += seg_len;
      prev_pt = path[i];
      if (accum_dist >= lookahead_m) {
        break;
      }
    }

    if (have_ref_yaw) {
      // Trigger turn/diagonal indication proactively even before accelerating if path is active.
      if (max_abs_delta >= config_.turn_angle_thresh_rad) {
        return (max_signed_delta > 0.0)
          ? LEDCommand::LED_SIGN_TURN_LEFT
          : LEDCommand::LED_SIGN_TURN_RIGHT;
      }
      if (max_abs_delta >= config_.diagonal_angle_thresh_rad) {
        return (max_signed_delta > 0.0)
          ? LEDCommand::LED_SIGN_MOVE_FW_LEFT
          : LEDCommand::LED_SIGN_MOVE_FW_RIGHT;
      }
      if (moving_forward || accum_dist > 0.15) {
        return LEDCommand::LED_SIGN_MOVE_FORWARD;
      }
    }
  }

  // 4. Fallback to velocity-only classification when no path is available.
  if (moving_forward) {
    if (angular_vel_radps >= config_.diagonal_angle_thresh_rad) {
      return LEDCommand::LED_SIGN_MOVE_FW_LEFT;
    }
    if (angular_vel_radps <= -config_.diagonal_angle_thresh_rad) {
      return LEDCommand::LED_SIGN_MOVE_FW_RIGHT;
    }
    return LEDCommand::LED_SIGN_MOVE_FORWARD;
  }

  return LEDCommand::LED_SIGN_UNSPECIFIED;
}

}  // namespace social_interfaces::led

