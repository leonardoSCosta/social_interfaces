#include "social_interfaces/audio/audio_catalog.hpp"

#include <algorithm>
#include <filesystem>
#include <yaml-cpp/yaml.h>

namespace social_interfaces::audio
{

PlaybackMode AudioCatalog::parseMode(const std::string & mode_str)
{
  std::string lower = mode_str;
  std::transform(
    lower.begin(), lower.end(), lower.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (lower == "periodic") {
    return PlaybackMode::kPeriodic;
  }
  if (lower == "loop") {
    return PlaybackMode::kLoop;
  }
  if (lower == "stop") {
    return PlaybackMode::kStop;
  }
  return PlaybackMode::kOneShot;
}

bool AudioCatalog::loadFromFile(
  const std::string & yaml_path,
  const std::string & sounds_dir,
  std::string * error_out)
{
  try {
    YAML::Node root = YAML::LoadFile(yaml_path);
    if (!root || !root["signs"] || !root["signs"].IsMap()) {
      if (error_out) {
        *error_out = "Catalog YAML missing 'signs' map: " + yaml_path;
      }
      return false;
    }

    std::unordered_map<std::string, AudioSignEntry> loaded;
    const std::filesystem::path base_dir(sounds_dir);

    for (const auto & item : root["signs"]) {
      const std::string sign_id = item.first.as<std::string>();
      const YAML::Node & node = item.second;

      AudioSignEntry entry;
      entry.sign_id = sign_id;
      const std::string raw_file = node["file"].as<std::string>("");
      if (raw_file.empty()) {
        if (error_out) {
          *error_out = "Catalog entry '" + sign_id + "' missing 'file'";
        }
        return false;
      }
      std::filesystem::path p(raw_file);
      entry.file_path = p.is_absolute() ? p.string() : (base_dir / p).string();

      if (node["default_mode"]) {
        entry.default_mode = parseMode(node["default_mode"].as<std::string>("one_shot"));
      }
      if (node["period_sec"]) {
        entry.period_sec = std::max(0.0, node["period_sec"].as<double>(0.0));
      }
      if (node["volume"]) {
        entry.volume = std::clamp(node["volume"].as<double>(1.0), 0.0, 1.0);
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
      *error_out = std::string("Failed to load audio catalog '") + yaml_path + "': " + e.what();
    }
    return false;
  }
}

const AudioSignEntry * AudioCatalog::find(const std::string & sign_id) const
{
  const auto it = entries_.find(sign_id);
  if (it == entries_.end()) {
    return nullptr;
  }
  return &it->second;
}

}  // namespace social_interfaces::audio

