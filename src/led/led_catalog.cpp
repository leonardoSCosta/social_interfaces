#include "social_interfaces/led/led_catalog.hpp"

#include <algorithm>
#include <yaml-cpp/yaml.h>

namespace social_interfaces::led
{

LedMode LedCatalog::parseMode(const std::string & mode_str)
{
  std::string lower = mode_str;
  std::transform(
    lower.begin(), lower.end(), lower.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (lower == "one_shot") {
    return LedMode::kOneShot;
  }
  if (lower == "stop") {
    return LedMode::kStop;
  }
  return LedMode::kSustained;
}

bool LedCatalog::loadFromFile(const std::string & yaml_path, std::string * error_out)
{
  try {
    YAML::Node root = YAML::LoadFile(yaml_path);
    if (!root || !root["signs"] || !root["signs"].IsMap()) {
      if (error_out) {
        *error_out = "LED catalog YAML missing 'signs' map: " + yaml_path;
      }
      return false;
    }

    std::unordered_map<std::string, LedSignEntry> loaded;
    for (const auto & item : root["signs"]) {
      const std::string sign_id = item.first.as<std::string>();
      const YAML::Node & node = item.second;

      LedSignEntry entry;
      entry.sign_id = sign_id;
      entry.ecu_sign_id = static_cast<uint8_t>(
        std::clamp(node["ecu_sign_id"].as<int>(0), 0, 255));
      entry.fallback_ecu_sign_id = static_cast<uint8_t>(
        std::clamp(node["fallback_ecu_sign_id"].as<int>(0), 0, 255));
      if (node["default_mode"]) {
        entry.default_mode = parseMode(node["default_mode"].as<std::string>("sustained"));
      }
      if (node["duration_sec"]) {
        entry.duration_sec = std::max(0.0, node["duration_sec"].as<double>(0.0));
      }
      if (node["rgb"] && node["rgb"].IsSequence() && node["rgb"].size() == 3) {
        entry.r = static_cast<uint8_t>(std::clamp(node["rgb"][0].as<int>(0), 0, 255));
        entry.g = static_cast<uint8_t>(std::clamp(node["rgb"][1].as<int>(0), 0, 255));
        entry.b = static_cast<uint8_t>(std::clamp(node["rgb"][2].as<int>(0), 0, 255));
      }
      if (node["pattern"]) {
        entry.pattern = node["pattern"].as<std::string>("off");
      }
      if (node["frequency_hz"]) {
        entry.frequency_hz = std::max(0.0, node["frequency_hz"].as<double>(0.0));
      }
      if (node["description"]) {
        entry.description = node["description"].as<std::string>("");
      }

      loaded[sign_id] = std::move(entry);
    }

    entries_ = std::move(loaded);
    return true;
  } catch (const std::exception & e) {
    if (error_out) {
      *error_out = std::string("Failed to load LED catalog '") + yaml_path + "': " + e.what();
    }
    return false;
  }
}

const LedSignEntry * LedCatalog::find(const std::string & sign_id) const
{
  const auto it = entries_.find(sign_id);
  if (it == entries_.end()) {
    return nullptr;
  }
  return &it->second;
}

}  // namespace social_interfaces::led

