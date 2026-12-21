#ifndef SOCIAL_INTERFACES__SIM__MEDIA_CHANNEL_ARBITER_HPP_
#define SOCIAL_INTERFACES__SIM__MEDIA_CHANNEL_ARBITER_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>

#include "social_interfaces/sim/care_catalog.hpp"

namespace social_interfaces::sim
{

enum class MediaChannel : uint8_t
{
  kAudio = 0,
  kLed = 1,
  kDisplay = 2,
  kKinematic = 3
};

struct ChannelLease
{
  std::string owner_id;
  std::string sign_id;
  uint8_t priority{3};
};

struct ArbitrationResult
{
  bool audio_granted{false};
  bool led_granted{false};
  bool display_granted{false};
  bool kinematic_applied{false};
  bool p0_override_active{false};
  double effective_max_vel_mps{0.4};
  std::optional<AudioChannelSpec> effective_audio;
  std::optional<LedChannelSpec> effective_led;
  std::optional<DisplayChannelSpec> effective_display;
};

/**
 * @brief Implements the 4 deterministic arbitration rules from Section 5.3 of arquitetura.pdf:
 *   1. Orthogonal parallelism across disjoint physical media (audio, led, display, kinematic).
 *   2. Strict priority preemption (P0 > P1 > P2 > P3) on shared discrete channels.
 *   3. Conservative minimum rule for kinematic velocity constraints: v_max = min_i v_i.
 *   4. Unconditional P0 safety override preempting all discrete channels and forcing v_max = 0.
 */
class MediaChannelArbiter
{
public:
  explicit MediaChannelArbiter(double nominal_max_vel_mps = 0.4);

  ArbitrationResult acquire(
    const std::string & owner_id,
    uint8_t priority,
    const CareSignSpec & sign);

  void release(const std::string & owner_id);

  bool hasChannelOwner(MediaChannel channel, const std::string & owner_id) const;

  std::optional<ChannelLease> activeLease(MediaChannel channel) const;

  double effectiveMaxVelMps() const;

  bool isP0OverrideActive() const;

  void setNominalMaxVelMps(double vel_mps);

private:
  bool canAcquireDiscrete(
    const std::optional<ChannelLease> & current,
    const std::string & owner_id,
    uint8_t priority) const;

  double nominal_max_vel_mps_{0.4};

  std::optional<ChannelLease> audio_lease_;
  std::optional<AudioChannelSpec> audio_spec_;

  std::optional<ChannelLease> led_lease_;
  std::optional<LedChannelSpec> led_spec_;

  std::optional<ChannelLease> display_lease_;
  std::optional<DisplayChannelSpec> display_spec_;

  // owner_id -> (priority, v_max)
  std::unordered_map<std::string, std::pair<uint8_t, double>> kinematic_leases_;
  // Active P0 owners (unconditional override)
  std::unordered_map<std::string, std::string> p0_owners_;
};

}  // namespace social_interfaces::sim

#endif  // SOCIAL_INTERFACES__SIM__MEDIA_CHANNEL_ARBITER_HPP_

