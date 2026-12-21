#ifndef SOCIAL_INTERFACES__AUDIO__AUDIO_ARBITER_HPP_
#define SOCIAL_INTERFACES__AUDIO__AUDIO_ARBITER_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "social_interfaces/audio/audio_catalog.hpp"
#include "social_interfaces/audio/audio_player.hpp"

namespace social_interfaces::audio
{

struct AudioRequest
{
  std::string sign_id;
  std::string source_id;
  uint8_t priority{2};         // 0=P0 (highest) .. 3=P3 (lowest)
  PlaybackMode mode{PlaybackMode::kOneShot};
  double period_sec{0.0};      // Used for kPeriodic; <=0 uses catalog default
  double volume{-1.0};         // <0 uses catalog default
  double max_duration_sec{0.0};  // <=0 means unbounded
  uint64_t request_id{0};      // Optional correlation ID (e.g. action goal)
};

enum class AudioDecision : uint8_t
{
  kAccepted = 0,
  kPreemptedAndAccepted = 1,
  kStopped = 2,
  kRejectedLowerPriority = 3,
  kRejectedUnknownSign = 4,
  kIgnoredStop = 5
};

struct ActiveAudioState
{
  bool active{false};
  std::string sign_id;
  std::string source_id;
  uint8_t priority{3};
  PlaybackMode mode{PlaybackMode::kOneShot};
  double period_sec{0.0};
  double volume{1.0};
  double max_duration_sec{0.0};
  double started_at_sec{0.0};
  double last_trigger_sec{0.0};
  uint32_t play_count{0};
  uint64_t request_id{0};
};

struct AudioEvent
{
  uint64_t request_id{0};
  bool completed{false};
  bool preempted{false};
  bool stopped{false};
  double total_duration_sec{0.0};
};

/**
 * @brief Pure C++ priority arbiter and periodic scheduler for the audio channel.
 *
 * Enforces P0 > P1 > P2 > P3 strict priority ordering (numerically lower wins).
 */
class AudioArbiter
{
public:
  AudioArbiter(const AudioCatalog & catalog, IAudioBackend & backend);

  AudioDecision submit(
    const AudioRequest & req,
    double now_sec,
    std::optional<AudioEvent> * displaced_event = nullptr);

  std::optional<AudioEvent> update(double now_sec);

  bool cancelByRequestId(uint64_t request_id, double now_sec);

  const ActiveAudioState & activeState() const { return active_; }

  bool isActive() const { return active_.active; }

private:
  void finishActive(double now_sec, bool completed, bool preempted, bool stopped,
    std::optional<AudioEvent> * out_event);

  const AudioCatalog & catalog_;
  IAudioBackend & backend_;
  ActiveAudioState active_;
  uint64_t next_internal_id_{1};
};

}  // namespace social_interfaces::audio

#endif  // SOCIAL_INTERFACES__AUDIO__AUDIO_ARBITER_HPP_

