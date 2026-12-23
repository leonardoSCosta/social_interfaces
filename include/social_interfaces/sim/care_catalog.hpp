#ifndef SOCIAL_INTERFACES__SIM__CARE_CATALOG_HPP_
#define SOCIAL_INTERFACES__SIM__CARE_CATALOG_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>

#include "social_interfaces/audio/audio_catalog.hpp"
#include "social_interfaces/led/led_catalog.hpp"

namespace social_interfaces::sim
{

struct AudioChannelSpec
{
  std::string sign_id;
  audio::PlaybackMode mode{audio::PlaybackMode::kOneShot};
  double period_sec{0.0};
  double volume{-1.0};
};

struct LedChannelSpec
{
  std::string sign_id;
  std::string pattern{"off"};
  uint8_t r{0};
  uint8_t g{0};
  uint8_t b{0};
  double frequency_hz{0.0};
  uint8_t ecu_led_sign_id{0};
  bool active{false};
  led::LedMode mode{led::LedMode::kSustained};
  double duration_sec{0.0};
};

struct DisplayChannelSpec
{
  std::string content_type{"text"};
  std::string title;
  std::string message;
  std::string avatar_expression;
  double duration_sec{0.0};
};

struct KinematicSpec
{
  double max_linear_vel_mps{0.4};
};

struct CareSignSpec
{
  std::string id;
  std::optional<AudioChannelSpec> audio;
  std::optional<LedChannelSpec> led;
  std::optional<DisplayChannelSpec> display;
  std::optional<KinematicSpec> kinematic;
};

class CareCatalog
{
public:
  bool loadFromFile(const std::string & yaml_path, std::string * error_out = nullptr);

  const CareSignSpec * find(const std::string & id) const;

  const std::unordered_map<std::string, CareSignSpec> & entries() const
  {
    return entries_;
  }

  static uint8_t parseLedPattern(const std::string & pattern);
  static uint8_t parseDisplayContentType(const std::string & content_type);

private:
  std::unordered_map<std::string, CareSignSpec> entries_;
};

}  // namespace social_interfaces::sim

#endif  // SOCIAL_INTERFACES__SIM__CARE_CATALOG_HPP_

