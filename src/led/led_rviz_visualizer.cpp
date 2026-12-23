#include "social_interfaces/led/led_rviz_visualizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "sd_msgs/msg/led_command.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "geometry_msgs/msg/point.hpp"

namespace social_interfaces::led
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

constexpr LedRgb kBlack{0, 0, 0};
constexpr LedRgb kRed{255, 0, 0};
constexpr LedRgb kDarkOrange{255, 140, 0};
constexpr LedRgb kOrangeRed{255, 69, 0};
constexpr LedRgb kYellow{255, 255, 0};
constexpr LedRgb kGreen{0, 255, 80};
constexpr LedRgb kCyan{0, 220, 255};
constexpr LedRgb kBlueViolet{138, 43, 226};

enum ZoneId : size_t
{
  kCornerRL = 0,
  kLeft = 1,
  kCornerFL = 2,
  kFront = 3,
  kCornerFR = 4,
  kRight = 5,
  kCornerRR = 6,
  kRear = 7,
  kAll = 8,
  kSideLeftFB = 9,
  kSideRightFB = 10
};
}  // namespace

LedRvizVisualizer::LedRvizVisualizer(
  const std::string & frame_id,
  double x_offset_m,
  double y_offset_m,
  double z_offset_m)
: frame_id_(frame_id)
{
  generatePerimeterPoints(x_offset_m, y_offset_m, z_offset_m);
  leds_.fill(kBlack);
}

void LedRvizVisualizer::generatePerimeterPoints(double x_off, double y_off, double z_off)
{
  // Mirrors generate_perimeter_points() from main_controller_fw/src/tools/render_led_animations.py
  // and transforms plot coords (+Y=FRONT, +X=RIGHT) into ROS base_footprint (+X=FRONT, +Y=LEFT).
  const double w = kRectWidthM;
  const double h = kRectHeightM;
  const double r = kCornerRadiusM;
  const double straight_w = w - 2.0 * r;
  const double straight_h = h - 2.0 * r;
  const double corner_len = 0.5 * kPi * r;
  const double perimeter = 2.0 * straight_w + 2.0 * straight_h + 4.0 * corner_len;

  auto get_plot_coord = [&](double s) -> std::pair<double, double> {
    s = std::fmod(s, perimeter);
    if (s < 0.0) {
      s += perimeter;
    }
    if (s < corner_len) {  // Bottom-Left (CORNER_RL)
      const double cx = -w / 2.0 + r;
      const double cy = -h / 2.0 + r;
      const double theta = 1.5 * kPi - (s / corner_len) * (0.5 * kPi);
      return {cx + r * std::cos(theta), cy + r * std::sin(theta)};
    }
    s -= corner_len;
    if (s < straight_h) {  // Left straight
      return {-w / 2.0, -h / 2.0 + r + s};
    }
    s -= straight_h;
    if (s < corner_len) {  // Top-Left (CORNER_FL)
      const double cx = -w / 2.0 + r;
      const double cy = h / 2.0 - r;
      const double theta = kPi - (s / corner_len) * (0.5 * kPi);
      return {cx + r * std::cos(theta), cy + r * std::sin(theta)};
    }
    s -= corner_len;
    if (s < straight_w) {  // Top straight (FRONT)
      return {-w / 2.0 + r + s, h / 2.0};
    }
    s -= straight_w;
    if (s < corner_len) {  // Top-Right (CORNER_FR)
      const double cx = w / 2.0 - r;
      const double cy = h / 2.0 - r;
      const double theta = 0.5 * kPi - (s / corner_len) * (0.5 * kPi);
      return {cx + r * std::cos(theta), cy + r * std::sin(theta)};
    }
    s -= corner_len;
    if (s < straight_h) {  // Right straight
      return {w / 2.0, h / 2.0 - r - s};
    }
    s -= straight_h;
    if (s < corner_len) {  // Bottom-Right (CORNER_RR)
      const double cx = w / 2.0 - r;
      const double cy = -h / 2.0 + r;
      const double theta = 0.0 - (s / corner_len) * (0.5 * kPi);
      return {cx + r * std::cos(theta), cy + r * std::sin(theta)};
    }
    s -= corner_len;
    // Bottom straight (REAR)
    return {w / 2.0 - r - s, -h / 2.0};
  };

  for (size_t i = 0; i < kNumLeds; ++i) {
    const double s_i = (static_cast<double>(i) - static_cast<double>(kCornerStartIdx)) *
      (perimeter / static_cast<double>(kNumLeds));
    const auto [plot_x, plot_y] = get_plot_coord(s_i);
    // Transform (+Y=FRONT, +X=RIGHT) -> ROS (+X=FRONT, +Y=LEFT)
    positions_[i] = {plot_y + x_off, -plot_x + y_off, z_off};
  }
}

void LedRvizVisualizer::clearAnimations()
{
  for (auto & a : animators_) {
    a.config = AnimConfig{};
    a.state.reset();
  }
}

void LedRvizVisualizer::setZonePixel(const LedZone & zone, uint16_t local_index, LedRgb color)
{
  if (local_index >= zone.length) {
    return;
  }
  int32_t phys = zone.reversed
    ? (static_cast<int32_t>(zone.start_index) - static_cast<int32_t>(local_index))
    : (static_cast<int32_t>(zone.start_index) + static_cast<int32_t>(local_index));
  phys %= static_cast<int32_t>(kNumLeds);
  if (phys < 0) {
    phys += static_cast<int32_t>(kNumLeds);
  }
  leds_[static_cast<size_t>(phys)] = color;
}

void LedRvizVisualizer::setSign(uint8_t ecu_sign_id)
{
  if (ecu_sign_id == current_sign_) {
    return;
  }
  current_sign_ = ecu_sign_id;
  applySign(ecu_sign_id);
}

void LedRvizVisualizer::applySign(uint8_t ecu_sign_id)
{
  using sd_msgs::msg::LEDCommand;
  clearAnimations();

  switch (ecu_sign_id) {
    case LEDCommand::LED_SIGN_RELOCALIZATION:
      animators_[kAll].config = {AnimType::kSparkles, kYellow, 6, -1};
      break;
    case LEDCommand::LED_SIGN_RECOVERY:
      animators_[kAll].config = {AnimType::kFill, kOrangeRed, 1, -1};
      break;
    case LEDCommand::LED_SIGN_TURN_LEFT:
      animators_[kAll].config = {AnimType::kChaseReverse, kBlueViolet, 1, -1};
      break;
    case LEDCommand::LED_SIGN_TURN_RIGHT:
      animators_[kAll].config = {AnimType::kChaseForward, kBlueViolet, 1, -1};
      break;
    case LEDCommand::LED_SIGN_MOVE_FW_LEFT:
      animators_[kCornerFL].config = {AnimType::kFadeInOut, kBlueViolet, 12, -1};
      break;
    case LEDCommand::LED_SIGN_MOVE_FW_RIGHT:
      animators_[kCornerFR].config = {AnimType::kFadeInOut, kBlueViolet, 12, -1};
      break;
    case LEDCommand::LED_SIGN_MOVE_BW_LEFT:
      animators_[kCornerRL].config = {AnimType::kFadeInOut, kBlueViolet, 12, -1};
      break;
    case LEDCommand::LED_SIGN_MOVE_BW_RIGHT:
      animators_[kCornerRR].config = {AnimType::kFadeInOut, kBlueViolet, 12, -1};
      break;
    case LEDCommand::LED_SIGN_MOVE_FORWARD:
      animators_[kFront].config = {AnimType::kFadeInOut, kBlueViolet, 12, -1};
      break;
    case LEDCommand::LED_SIGN_MOVE_BACKWARD:
      animators_[kRear].config = {AnimType::kFadeInOut, kBlueViolet, 12, -1};
      break;

    // Social signs (IDs 20..32)
    case LEDCommand::LED_SIGN_SOCIAL_VIOLATION_SEVERE:
      animators_[kAll].config = {AnimType::kBlink, kRed, 4, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_VIOLATION_MEDIUM:
      animators_[kAll].config = {AnimType::kBlink, kDarkOrange, 6, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_VIOLATION_LIGHT:
      animators_[kAll].config = {AnimType::kBlink, kYellow, 8, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_FORCED_PASSAGE:
      // Two progress bars starting from the front sweeping down both sides.
      animators_[kSideLeftFB].config = {AnimType::kFill, kDarkOrange, 1, -1};
      animators_[kSideRightFB].config = {AnimType::kFill, kDarkOrange, 1, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_SIDE_ALERT_YELLOW:
      animators_[kLeft].config = {AnimType::kBlink, kYellow, 6, -1};
      animators_[kRight].config = {AnimType::kBlink, kYellow, 6, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_REQUEST_YELLOW:
      animators_[kAll].config = {AnimType::kFadeInOut, kYellow, 14, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_YIELD_GREEN:
      animators_[kAll].config = {AnimType::kChaseForward, kGreen, 1, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_PASS_LEFT:
      animators_[kCornerFL].config = {AnimType::kChaseReverse, kCyan, 1, -1};
      animators_[kLeft].config = {AnimType::kChaseReverse, kCyan, 1, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_PASS_RIGHT:
      animators_[kCornerFR].config = {AnimType::kChaseForward, kCyan, 1, -1};
      animators_[kRight].config = {AnimType::kChaseForward, kCyan, 1, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_FREE_PASSAGE:
      animators_[kFront].config = {AnimType::kSolid, kCyan, 1, -1};
      animators_[kCornerFL].config = {AnimType::kSolid, kCyan, 1, -1};
      animators_[kCornerFR].config = {AnimType::kSolid, kCyan, 1, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_SUCCESS_GREEN:
      animators_[kAll].config = {AnimType::kBlink, kGreen, 5, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_THANK_GREEN:
      animators_[kAll].config = {AnimType::kSinglePulse, kGreen, 14, -1};
      break;
    case LEDCommand::LED_SIGN_SOCIAL_PERCEPTION_FAILURE:
      animators_[kFront].config = {AnimType::kBlink, kRed, 5, -1};
      animators_[kRear].config = {AnimType::kBlink, kRed, 5, -1};
      animators_[kLeft].config = {AnimType::kBlink, kDarkOrange, 5, -1};
      animators_[kRight].config = {AnimType::kBlink, kDarkOrange, 5, -1};
      break;

    case LEDCommand::LED_SIGN_UNSPECIFIED:
    default:
      break;
  }
}

void LedRvizVisualizer::stepAnimation()
{
  leds_.fill(kBlack);

  for (auto & anim : animators_) {
    const auto & cfg = anim.config;
    auto & st = anim.state;

    switch (cfg.type) {
      case AnimType::kOff:
        break;
      case AnimType::kSolid:
        for (uint16_t p = 0; p < anim.zone.length; ++p) {
          setZonePixel(anim.zone, p, cfg.color);
        }
        break;
      case AnimType::kFadeInOut:
        st.intensity += static_cast<int32_t>(cfg.speed) * st.direction;
        if (st.intensity >= 250) {
          st.intensity = 250;
          st.direction = -1;
        } else if (st.intensity <= 10) {
          st.intensity = 10;
          st.direction = 1;
        }
        for (uint16_t p = 0; p < anim.zone.length; ++p) {
          setZonePixel(anim.zone, p, cfg.color.scale(static_cast<uint8_t>(st.intensity)));
        }
        break;
      case AnimType::kSinglePulse:
        if (!st.pulse_done) {
          st.intensity += static_cast<int32_t>(cfg.speed) * st.direction;
          if (st.intensity >= 250) {
            st.intensity = 250;
            st.direction = -1;
          } else if (st.intensity <= 0 && st.direction < 0) {
            st.intensity = 0;
            st.pulse_done = true;
          }
          for (uint16_t p = 0; p < anim.zone.length; ++p) {
            setZonePixel(anim.zone, p, cfg.color.scale(static_cast<uint8_t>(st.intensity)));
          }
        }
        break;
      case AnimType::kBlink:
        st.tick_counter++;
        if (st.tick_counter >= std::max<uint16_t>(1, cfg.speed)) {
          st.tick_counter = 0;
          st.on = !st.on;
        }
        if (st.on) {
          for (uint16_t p = 0; p < anim.zone.length; ++p) {
            setZonePixel(anim.zone, p, cfg.color);
          }
        }
        break;
      case AnimType::kChaseForward:
        st.tick_counter++;
        if (st.tick_counter >= std::max<uint16_t>(1, cfg.speed)) {
          st.tick_counter = 0;
          st.current_index = (st.current_index + 1) % anim.zone.length;
        }
        for (int i = -4; i <= 4; ++i) {
          int32_t idx = (st.current_index + i) % static_cast<int32_t>(anim.zone.length);
          if (idx < 0) {
            idx += static_cast<int32_t>(anim.zone.length);
          }
          setZonePixel(anim.zone, static_cast<uint16_t>(idx), cfg.color);
        }
        break;
      case AnimType::kChaseReverse:
        st.tick_counter++;
        if (st.tick_counter >= std::max<uint16_t>(1, cfg.speed)) {
          st.tick_counter = 0;
          st.current_index--;
          if (st.current_index < 0) {
            st.current_index = static_cast<int32_t>(anim.zone.length) - 1;
          }
        }
        for (int i = -4; i <= 4; ++i) {
          int32_t idx = (st.current_index + i) % static_cast<int32_t>(anim.zone.length);
          if (idx < 0) {
            idx += static_cast<int32_t>(anim.zone.length);
          }
          setZonePixel(anim.zone, static_cast<uint16_t>(idx), cfg.color);
        }
        break;
      case AnimType::kFill:
        st.tick_counter++;
        if (st.tick_counter >= std::max<uint16_t>(1, cfg.speed)) {
          st.tick_counter = 0;
          st.current_index++;
          if (st.current_index >= static_cast<int32_t>(anim.zone.length)) {
            st.current_index = 0;
          }
        }
        for (int32_t i = 0; i <= st.current_index; ++i) {
          setZonePixel(anim.zone, static_cast<uint16_t>(i), cfg.color);
        }
        break;
      case AnimType::kSparkles:
        st.tick_counter++;
        for (uint16_t p = 0; p < anim.zone.length; ++p) {
          // Deterministic lightweight pseudo-random sparkle pattern (no global RNG state).
          const uint32_t h = (static_cast<uint32_t>(p) * 2654435761u) ^
            (static_cast<uint32_t>(st.tick_counter / std::max<uint16_t>(1, cfg.speed)) * 2246822519u);
          if ((h & 0x03u) == 0u) {
            const uint8_t inten = static_cast<uint8_t>((h >> 8) & 0xFFu);
            setZonePixel(anim.zone, p, cfg.color.scale(inten));
          }
        }
        break;
    }
  }
}

visualization_msgs::msg::MarkerArray LedRvizVisualizer::buildMarkerArray(
  const builtin_interfaces::msg::Time & stamp) const
{
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id_;
  marker.header.stamp = stamp;
  marker.ns = "led_strip";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 0.018;
  marker.scale.y = 0.018;
  marker.scale.z = 0.018;
  marker.pose.orientation.w = 1.0;

  marker.points.reserve(kNumLeds);
  marker.colors.reserve(kNumLeds);
  for (size_t i = 0; i < kNumLeds; ++i) {
    geometry_msgs::msg::Point pt;
    pt.x = positions_[i].x;
    pt.y = positions_[i].y;
    pt.z = positions_[i].z;
    marker.points.push_back(pt);

    std_msgs::msg::ColorRGBA col;
    col.r = static_cast<float>(leds_[i].r) / 255.0f;
    col.g = static_cast<float>(leds_[i].g) / 255.0f;
    col.b = static_cast<float>(leds_[i].b) / 255.0f;
    // Keep off LEDs faintly visible as dark housing spheres in RViz.
    const bool is_off = (leds_[i].r == 0 && leds_[i].g == 0 && leds_[i].b == 0);
    col.a = is_off ? 0.25f : 0.95f;
    marker.colors.push_back(col);
  }

  array.markers.push_back(std::move(marker));
  return array;
}

}  // namespace social_interfaces::led

