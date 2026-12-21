#ifndef SOCIAL_INTERFACES__AUDIO__AUDIO_CATALOG_HPP_
#define SOCIAL_INTERFACES__AUDIO__AUDIO_CATALOG_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>

namespace social_interfaces::audio
{

enum class PlaybackMode : uint8_t
{
  kOneShot = 0,
  kPeriodic = 1,
  kLoop = 2,
  kStop = 3
};

struct AudioSignEntry
{
  std::string sign_id;
  std::string file_path;  // Resolved absolute path
  PlaybackMode default_mode{PlaybackMode::kOneShot};
  double period_sec{0.0};
  double volume{1.0};
  std::string description;
};

class AudioCatalog
{
public:
  bool loadFromFile(
    const std::string & yaml_path,
    const std::string & sounds_dir,
    std::string * error_out = nullptr);

  const AudioSignEntry * find(const std::string & sign_id) const;

  const std::unordered_map<std::string, AudioSignEntry> & entries() const
  {
    return entries_;
  }

  static PlaybackMode parseMode(const std::string & mode_str);

private:
  std::unordered_map<std::string, AudioSignEntry> entries_;
};

}  // namespace social_interfaces::audio

#endif  // SOCIAL_INTERFACES__AUDIO__AUDIO_CATALOG_HPP_

