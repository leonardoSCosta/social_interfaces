#include "social_interfaces/audio/audio_arbiter.hpp"

#include <algorithm>

namespace social_interfaces::audio
{

AudioArbiter::AudioArbiter(const AudioCatalog & catalog, IAudioBackend & backend)
: catalog_(catalog), backend_(backend)
{
}

void AudioArbiter::finishActive(
  double now_sec,
  bool completed,
  bool preempted,
  bool stopped,
  std::optional<AudioEvent> * out_event)
{
  if (!active_.active) {
    return;
  }
  AudioEvent ev;
  ev.request_id = active_.request_id;
  ev.completed = completed;
  ev.preempted = preempted;
  ev.stopped = stopped;
  ev.total_duration_sec = std::max(0.0, now_sec - active_.started_at_sec);
  active_ = ActiveAudioState{};
  if (out_event != nullptr) {
    *out_event = ev;
  }
}

AudioDecision AudioArbiter::submit(
  const AudioRequest & req,
  double now_sec,
  std::optional<AudioEvent> * displaced_event)
{
  if (displaced_event != nullptr) {
    displaced_event->reset();
  }

  // Handle STOP command first.
  if (req.mode == PlaybackMode::kStop) {
    if (!active_.active) {
      return AudioDecision::kIgnoredStop;
    }
    const bool same_source = (!req.source_id.empty() && req.source_id == active_.source_id);
    const bool same_sign = (req.sign_id.empty() || req.sign_id == active_.sign_id);
    if (req.priority <= active_.priority || (same_source && same_sign)) {
      backend_.stop();
      finishActive(now_sec, false, false, true, displaced_event);
      return AudioDecision::kStopped;
    }
    return AudioDecision::kRejectedLowerPriority;
  }

  const AudioSignEntry * entry = catalog_.find(req.sign_id);
  if (entry == nullptr) {
    return AudioDecision::kRejectedUnknownSign;
  }

  // Enforce strict priority hierarchy: lower numeric value == higher priority.
  bool preempted = false;
  if (active_.active) {
    if (req.priority > active_.priority) {
      return AudioDecision::kRejectedLowerPriority;
    }
    backend_.stop();
    finishActive(now_sec, false, true, false, displaced_event);
    preempted = true;
  }

  const PlaybackMode mode = req.mode;
  const double period = (mode == PlaybackMode::kPeriodic)
    ? ((req.period_sec > 0.0) ? req.period_sec : (entry->period_sec > 0.0 ? entry->period_sec : 5.0))
    : 0.0;
  const double volume = (req.volume >= 0.0)
    ? std::clamp(req.volume, 0.0, 1.0)
    : entry->volume;
  const bool loop = (mode == PlaybackMode::kLoop);

  if (!backend_.play(entry->sign_id, volume, loop)) {
    return AudioDecision::kRejectedUnknownSign;
  }

  active_.active = true;
  active_.sign_id = entry->sign_id;
  active_.source_id = req.source_id;
  active_.priority = req.priority;
  active_.mode = mode;
  active_.period_sec = period;
  active_.volume = volume;
  active_.max_duration_sec = req.max_duration_sec;
  active_.started_at_sec = now_sec;
  active_.last_trigger_sec = now_sec;
  active_.play_count = 1;
  active_.request_id = (req.request_id != 0) ? req.request_id : (next_internal_id_++);

  return preempted ? AudioDecision::kPreemptedAndAccepted : AudioDecision::kAccepted;
}

std::optional<AudioEvent> AudioArbiter::update(double now_sec)
{
  if (!active_.active) {
    backend_.releaseDeviceIfIdle();
    return std::nullopt;
  }

  const double elapsed = std::max(0.0, now_sec - active_.started_at_sec);
  if (active_.max_duration_sec > 0.0 && elapsed >= active_.max_duration_sec) {
    backend_.stop();
    std::optional<AudioEvent> ev;
    finishActive(now_sec, true, false, false, &ev);
    return ev;
  }

  if (active_.mode == PlaybackMode::kOneShot) {
    if (!backend_.isPlaying()) {
      std::optional<AudioEvent> ev;
      finishActive(now_sec, true, false, false, &ev);
      return ev;
    }
  } else if (active_.mode == PlaybackMode::kPeriodic) {
    if (active_.period_sec > 0.0 && (now_sec - active_.last_trigger_sec) >= active_.period_sec) {
      if (backend_.play(active_.sign_id, active_.volume, false)) {
        active_.last_trigger_sec = now_sec;
        active_.play_count++;
      }
    }
  }

  return std::nullopt;
}

bool AudioArbiter::cancelByRequestId(uint64_t request_id, double now_sec)
{
  if (!active_.active || active_.request_id != request_id) {
    return false;
  }
  backend_.stop();
  std::optional<AudioEvent> ev;
  finishActive(now_sec, false, false, true, &ev);
  return true;
}

}  // namespace social_interfaces::audio

