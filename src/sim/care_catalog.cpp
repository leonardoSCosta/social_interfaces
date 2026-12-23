#include "social_interfaces/sim/care_catalog.hpp"

#include <algorithm>
#include <yaml-cpp/yaml.h>

#include "social_signs_msgs/msg/display_sign_command.hpp"
#include "social_signs_msgs/msg/led_sign_command.hpp"

namespace social_interfaces::sim
{

namespace
{
std::string toLower(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}
}  // namespace

uint8_t CareCatalog::parseLedPattern(const std::string & pattern)
{
  const std::string p = toLower(pattern);
  if (p == "solid") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_SOLID;
  }
  if (p == "pulse") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_PULSE;
  }
  if (p == "blink") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_BLINK;
  }
  if (p == "directional_left") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_DIRECTIONAL_LEFT;
  }
  if (p == "directional_right") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_DIRECTIONAL_RIGHT;
  }
  if (p == "progressive_bar") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_PROGRESSIVE_BAR;
  }
  if (p == "rotate") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_ROTATE;
  }
  if (p == "side_blink") {
    return social_signs_msgs::msg::LedSignCommand::PATTERN_SIDE_BLINK;
  }
  return social_signs_msgs::msg::LedSignCommand::PATTERN_OFF;
}

uint8_t CareCatalog::parseDisplayContentType(const std::string & content_type)
{
  const std::string c = toLower(content_type);
  if (c == "text") {
    return social_signs_msgs::msg::DisplaySignCommand::CONTENT_TEXT;
  }
  if (c == "avatar_state") {
    return social_signs_msgs::msg::DisplaySignCommand::CONTENT_AVATAR_STATE;
  }
  return social_signs_msgs::msg::DisplaySignCommand::CONTENT_CLEAR;
}

bool CareCatalog::loadFromFile(const std::string & yaml_path, std::string * error_out)
{
  try {
    YAML::Node root = YAML::LoadFile(yaml_path);
    if (!root || !root["signs"] || !root["signs"].IsMap()) {
      if (error_out) {
        *error_out = "CARE catalog missing 'signs' map: " + yaml_path;
      }
      return false;
    }

    std::unordered_map<std::string, CareSignSpec> loaded;
    for (const auto & item : root["signs"]) {
      CareSignSpec spec;
      spec.id = item.first.as<std::string>();
      const YAML::Node & node = item.second;

      if (node["audio"] && node["audio"].IsMap()) {
        const auto & a = node["audio"];
        AudioChannelSpec audio_spec;
        audio_spec.sign_id = a["sign_id"].as<std::string>("");
        if (a["mode"]) {
          audio_spec.mode = audio::AudioCatalog::parseMode(a["mode"].as<std::string>("one_shot"));
        }
        if (a["period_sec"]) {
          audio_spec.period_sec = a["period_sec"].as<double>(0.0);
        }
        if (a["volume"]) {
          audio_spec.volume = a["volume"].as<double>(-1.0);
        }
        spec.audio = std::move(audio_spec);
      }

      if (node["led"] && node["led"].IsMap()) {
        const auto & l = node["led"];
        LedChannelSpec led_spec;
        led_spec.sign_id = l["sign_id"].as<std::string>(spec.id);
        led_spec.pattern = l["pattern"].as<std::string>("off");
        if (l["rgb"] && l["rgb"].IsSequence() && l["rgb"].size() == 3) {
          led_spec.r = static_cast<uint8_t>(std::clamp(l["rgb"][0].as<int>(0), 0, 255));
          led_spec.g = static_cast<uint8_t>(std::clamp(l["rgb"][1].as<int>(0), 0, 255));
          led_spec.b = static_cast<uint8_t>(std::clamp(l["rgb"][2].as<int>(0), 0, 255));
        }
        led_spec.frequency_hz = l["frequency_hz"].as<double>(0.0);
        led_spec.ecu_led_sign_id = static_cast<uint8_t>(
          std::clamp(l["ecu_led_sign_id"].as<int>(0), 0, 255));
        led_spec.active = l["active"].as<bool>(false);
        if (l["mode"]) {
          led_spec.mode = led::LedCatalog::parseMode(l["mode"].as<std::string>("sustained"));
        }
        if (l["duration_sec"]) {
          led_spec.duration_sec = std::max(0.0, l["duration_sec"].as<double>(0.0));
        }
        spec.led = std::move(led_spec);
      }

      if (node["display"] && node["display"].IsMap()) {
        const auto & d = node["display"];
        DisplayChannelSpec disp_spec;
        disp_spec.content_type = d["content_type"].as<std::string>("text");
        disp_spec.title = d["title"].as<std::string>("");
        disp_spec.message = d["message"].as<std::string>("");
        disp_spec.avatar_expression = d["avatar_expression"].as<std::string>("");
        disp_spec.duration_sec = d["duration_sec"].as<double>(0.0);
        spec.display = std::move(disp_spec);
      }

      if (node["kinematic"] && node["kinematic"].IsMap()) {
        const auto & k = node["kinematic"];
        KinematicSpec kin_spec;
        kin_spec.max_linear_vel_mps = std::max(0.0, k["max_linear_vel_mps"].as<double>(0.4));
        spec.kinematic = std::move(kin_spec);
      }

      loaded[spec.id] = std::move(spec);
    }

    entries_ = std::move(loaded);
    return true;
  } catch (const std::exception & e) {
    if (error_out) {
      *error_out = std::string("Failed to load CARE catalog '") + yaml_path + "': " + e.what();
    }
    return false;
  }
}

const CareSignSpec * CareCatalog::find(const std::string & id) const
{
  const auto it = entries_.find(id);
  if (it == entries_.end()) {
    return nullptr;
  }
  return &it->second;
}

}  // namespace social_interfaces::sim

