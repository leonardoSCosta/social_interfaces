#ifndef SOCIAL_INTERFACES__LED__PREDICTIVE_NAV_LED_HPP_
#define SOCIAL_INTERFACES__LED__PREDICTIVE_NAV_LED_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace social_interfaces::led
{

struct PathPoint2D
{
  double x{0.0};
  double y{0.0};
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

enum class PredictiveTriggerMode : uint8_t
{
  kDistance = 0,
  kTime = 1,
  kEither = 2
};

struct PredictiveNavConfig
{
  PredictiveTriggerMode trigger_mode{PredictiveTriggerMode::kEither};
  double lookahead_dist_m{3.0};
  double lookahead_time_sec{3.0};
  double min_linear_speed_mps{0.03};
  double min_time_projection_speed_mps{0.20};
  double in_place_angular_speed_radps{0.20};
  double diagonal_angle_thresh_rad{0.261799};  // 15 deg
  double turn_angle_thresh_rad{0.785398};      // 45 deg
  double min_segment_length_m{0.05};
};

/**
 * @brief Classifies upcoming navigation maneuvers along a planned path into
 *        ECU directional LED signs (12..19) with configurable time/distance lookahead.
 */
class PredictiveNavLed
{
public:
  explicit PredictiveNavLed(const PredictiveNavConfig & config = PredictiveNavConfig{});

  void setConfig(const PredictiveNavConfig & config);
  const PredictiveNavConfig & config() const { return config_; }

  static PredictiveTriggerMode parseTriggerMode(const std::string & mode_str);

  /**
   * @return ECU LED sign ID in {12..19}, or 0 (LED_SIGN_UNSPECIFIED) when idle.
   */
  uint8_t classify(
    const Pose2D & robot_pose,
    double linear_vel_mps,
    double angular_vel_radps,
    const std::vector<PathPoint2D> & path) const;

private:
  double computeLookaheadDistance(double linear_vel_mps) const;
  static double normalizeAngle(double angle);

  PredictiveNavConfig config_;
};

}  // namespace social_interfaces::led

#endif  // SOCIAL_INTERFACES__LED__PREDICTIVE_NAV_LED_HPP_

