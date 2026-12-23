#ifndef SOCIAL_INTERFACES__LED__LED_CATALOG_HPP_
#define SOCIAL_INTERFACES__LED__LED_CATALOG_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>

namespace social_interfaces::led
{

enum class LedMode : uint8_t
{
  kSustained = 0,
  kOneShot = 1,
  kStop = 2
};

struct LedSignEntry
{
  std::string sign_id;
  uint8_t ecu_sign_id{0};           // 20..32 (or 0 for passive_navigation)
  uint8_t fallback_ecu_sign_id{0};  // 10..19 for legacy firmware compatibility
  LedMode default_mode{LedMode::kSustained};
  double duration_sec{0.0};         // Used for kOneShot
  uint8_t r{0};
  uint8_t g{0};
  uint8_t b{0};
  std::string pattern{"off"};
  double frequency_hz{0.0};
  std::string description;
};

class LedCatalog
{
public:
  bool loadFromFile(const std::string & yaml_path, std::string * error_out = nullptr);

  const LedSignEntry * find(const std::string & sign_id) const;

  const std::unordered_map<std::string, LedSignEntry> & entries() const
  {
    return entries_;
  }

  static LedMode parseMode(const std::string & mode_str);

private:
  std::unordered_map<std::string, LedSignEntry> entries_;
};

}  // namespace social_interfaces::led

#endif  // SOCIAL_INTERFACES__LED__LED_CATALOG_HPP_

