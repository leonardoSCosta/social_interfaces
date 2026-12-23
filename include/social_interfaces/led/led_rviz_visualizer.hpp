#ifndef SOCIAL_INTERFACES__LED__LED_RVIZ_VISUALIZER_HPP_
#define SOCIAL_INTERFACES__LED__LED_RVIZ_VISUALIZER_HPP_

#include <array>
#include <cstdint>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace social_interfaces::led
{

struct LedRgb
{
  uint8_t r{0};
  uint8_t g{0};
  uint8_t b{0};

  LedRgb scale(uint8_t intensity) const
  {
    return {
      static_cast<uint8_t>((static_cast<uint16_t>(r) * intensity) >> 8),
      static_cast<uint8_t>((static_cast<uint16_t>(g) * intensity) >> 8),
      static_cast<uint8_t>((static_cast<uint16_t>(b) * intensity) >> 8)
    };
  }
};

struct LedPoint3D
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/**
 * @brief Ports the 90-LED perimeter strip geometry and ZoneAnimator patterns from
 *        main_controller_fw (render_led_animations.py / led_strip_controller.cpp)
 *        into ROS 2 base_footprint coordinates (+X = FRONT, +Y = LEFT).
 */
class LedRvizVisualizer
{
public:
  static constexpr size_t kNumLeds = 90;
  static constexpr double kRectWidthM = 0.38;    // Lateral (Y in base_footprint)
  static constexpr double kRectHeightM = 0.46;   // Longitudinal (X in base_footprint)
  static constexpr double kCornerRadiusM = 0.06;
  static constexpr int kCornerStartIdx = 7;

  explicit LedRvizVisualizer(
    const std::string & frame_id = "base_footprint",
    double x_offset_m = -0.12,
    double y_offset_m = 0.0,
    double z_offset_m = 0.08);

  void setSign(uint8_t ecu_sign_id);
  uint8_t activeSign() const { return current_sign_; }

  void stepAnimation();

  const std::array<LedPoint3D, kNumLeds> & positions() const { return positions_; }
  const std::array<LedRgb, kNumLeds> & colors() const { return leds_; }

  visualization_msgs::msg::MarkerArray buildMarkerArray(
    const builtin_interfaces::msg::Time & stamp) const;

private:
  enum class AnimType : uint8_t
  {
    kOff = 0,
    kSolid,
    kFadeInOut,
    kBlink,
    kChaseForward,
    kChaseReverse,
    kFill,
    kSparkles,
    kSinglePulse
  };

  struct LedZone
  {
    uint16_t start_index{0};
    uint16_t length{0};
    bool reversed{false};
  };

  struct AnimConfig
  {
    AnimType type{AnimType::kOff};
    LedRgb color{0, 0, 0};
    uint16_t speed{1};
    int16_t aux{-1};
  };

  struct AnimState
  {
    uint16_t tick_counter{0};
    int32_t current_index{0};
    int32_t intensity{0};
    int8_t direction{1};
    bool on{true};
    bool pulse_done{false};

    void reset()
    {
      tick_counter = 0;
      current_index = 0;
      intensity = 0;
      direction = 1;
      on = true;
      pulse_done = false;
    }
  };

  struct ZoneAnimator
  {
    LedZone zone;
    AnimConfig config;
    AnimState state;
  };

  void generatePerimeterPoints(double x_off, double y_off, double z_off);
  void clearAnimations();
  void setZonePixel(const LedZone & zone, uint16_t local_index, LedRgb color);
  void applySign(uint8_t ecu_sign_id);

  std::string frame_id_;
  uint8_t current_sign_{0};
  std::array<LedPoint3D, kNumLeds> positions_{};
  std::array<LedRgb, kNumLeds> leds_{};

  // Zones matching main_controller_fw/src/SD/Inc/led_strip_config.hpp + front-to-back sides
  static constexpr size_t kNumZones = 11;
  std::array<ZoneAnimator, kNumZones> animators_{{
    {{5, 10, false}, {}, {}},   // 0: CORNER_RL
    {{15, 14, false}, {}, {}},  // 1: LEFT
    {{29, 10, false}, {}, {}},  // 2: CORNER_FL
    {{39, 12, false}, {}, {}},  // 3: FRONT
    {{51, 10, false}, {}, {}},  // 4: CORNER_FR
    {{61, 14, false}, {}, {}},  // 5: RIGHT
    {{75, 10, false}, {}, {}},  // 6: CORNER_RR
    {{85, 10, false}, {}, {}},  // 7: REAR (wraps % 90)
    {{0, 90, false}, {}, {}},   // 8: ALL
    {{39, 25, true}, {}, {}},   // 9: SIDE_LEFT_FB (front->left->rear-left)
    {{50, 25, false}, {}, {}},  // 10: SIDE_RIGHT_FB (front->right->rear-right)
  }};
};

}  // namespace social_interfaces::led

#endif  // SOCIAL_INTERFACES__LED__LED_RVIZ_VISUALIZER_HPP_

