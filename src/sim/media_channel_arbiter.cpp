#include "social_interfaces/sim/media_channel_arbiter.hpp"

#include <algorithm>
#include <limits>

namespace social_interfaces::sim
{

MediaChannelArbiter::MediaChannelArbiter(double nominal_max_vel_mps)
: nominal_max_vel_mps_(std::max(0.0, nominal_max_vel_mps))
{
}

bool MediaChannelArbiter::canAcquireDiscrete(
  const std::optional<ChannelLease> & current,
  const std::string & owner_id,
  uint8_t priority) const
{
  if (!current.has_value()) {
    return true;
  }
  if (current->owner_id == owner_id) {
    return true;
  }
  // Strict priority ordering: lower numeric value means higher priority (P0 < P1 < P2 < P3).
  return priority <= current->priority;
}

ArbitrationResult MediaChannelArbiter::acquire(
  const std::string & owner_id,
  uint8_t priority,
  const CareSignSpec & sign)
{
  ArbitrationResult res;

  // Rule 4: Unconditional P0 safety override.
  if (priority == 0) {
    p0_owners_[owner_id] = sign.id;
    kinematic_leases_[owner_id] = {0, 0.0};

    if (sign.audio.has_value()) {
      audio_lease_ = ChannelLease{owner_id, sign.id, 0};
      audio_spec_ = sign.audio;
      res.audio_granted = true;
      res.effective_audio = sign.audio;
    } else {
      audio_lease_ = ChannelLease{owner_id, sign.id, 0};
      audio_spec_.reset();
    }

    if (sign.led.has_value()) {
      led_lease_ = ChannelLease{owner_id, sign.id, 0};
      led_spec_ = sign.led;
      res.led_granted = true;
      res.effective_led = sign.led;
    } else {
      led_lease_ = ChannelLease{owner_id, sign.id, 0};
      led_spec_.reset();
    }

    if (sign.display.has_value()) {
      display_lease_ = ChannelLease{owner_id, sign.id, 0};
      display_spec_ = sign.display;
      res.display_granted = true;
      res.effective_display = sign.display;
    } else {
      display_lease_ = ChannelLease{owner_id, sign.id, 0};
      display_spec_.reset();
    }

    res.kinematic_applied = true;
    res.p0_override_active = true;
    res.effective_max_vel_mps = 0.0;
    return res;
  }

  // While any P0 owner is active, lower-priority discrete media requests are blocked,
  // though kinematic constraints may still be recorded (min rule keeps v_max = 0).
  const bool p0_active = !p0_owners_.empty();

  // Rules 1 & 2: Orthogonal parallelism across disjoint channels, strict preemption per channel.
  if (!p0_active && sign.audio.has_value() && canAcquireDiscrete(audio_lease_, owner_id, priority)) {
    audio_lease_ = ChannelLease{owner_id, sign.id, priority};
    audio_spec_ = sign.audio;
    res.audio_granted = true;
    res.effective_audio = sign.audio;
  }

  if (!p0_active && sign.led.has_value() && canAcquireDiscrete(led_lease_, owner_id, priority)) {
    led_lease_ = ChannelLease{owner_id, sign.id, priority};
    led_spec_ = sign.led;
    res.led_granted = true;
    res.effective_led = sign.led;
  }

  if (!p0_active && sign.display.has_value() &&
    canAcquireDiscrete(display_lease_, owner_id, priority))
  {
    display_lease_ = ChannelLease{owner_id, sign.id, priority};
    display_spec_ = sign.display;
    res.display_granted = true;
    res.effective_display = sign.display;
  }

  // Rule 3: Conservative minimum rule for kinematic velocity constraints.
  if (sign.kinematic.has_value()) {
    kinematic_leases_[owner_id] = {priority, std::max(0.0, sign.kinematic->max_linear_vel_mps)};
    res.kinematic_applied = true;
  } else {
    kinematic_leases_.erase(owner_id);
  }

  res.p0_override_active = p0_active;
  res.effective_max_vel_mps = effectiveMaxVelMps();
  return res;
}

void MediaChannelArbiter::release(const std::string & owner_id)
{
  p0_owners_.erase(owner_id);
  kinematic_leases_.erase(owner_id);

  if (audio_lease_.has_value() && audio_lease_->owner_id == owner_id) {
    audio_lease_.reset();
    audio_spec_.reset();
  }
  if (led_lease_.has_value() && led_lease_->owner_id == owner_id) {
    led_lease_.reset();
    led_spec_.reset();
  }
  if (display_lease_.has_value() && display_lease_->owner_id == owner_id) {
    display_lease_.reset();
    display_spec_.reset();
  }
}

bool MediaChannelArbiter::hasChannelOwner(
  MediaChannel channel,
  const std::string & owner_id) const
{
  switch (channel) {
    case MediaChannel::kAudio:
      return audio_lease_.has_value() && audio_lease_->owner_id == owner_id;
    case MediaChannel::kLed:
      return led_lease_.has_value() && led_lease_->owner_id == owner_id;
    case MediaChannel::kDisplay:
      return display_lease_.has_value() && display_lease_->owner_id == owner_id;
    case MediaChannel::kKinematic:
      return kinematic_leases_.find(owner_id) != kinematic_leases_.end();
  }
  return false;
}

std::optional<ChannelLease> MediaChannelArbiter::activeLease(MediaChannel channel) const
{
  switch (channel) {
    case MediaChannel::kAudio:
      return audio_lease_;
    case MediaChannel::kLed:
      return led_lease_;
    case MediaChannel::kDisplay:
      return display_lease_;
    case MediaChannel::kKinematic:
      if (kinematic_leases_.empty()) {
        return std::nullopt;
      }
      const auto * best = &(*kinematic_leases_.begin());
      for (const auto & kv : kinematic_leases_) {
        if (kv.second.second < best->second.second) {
          best = &kv;
        }
      }
      return ChannelLease{best->first, "", best->second.first};
  }
  return std::nullopt;
}

double MediaChannelArbiter::effectiveMaxVelMps() const
{
  if (!p0_owners_.empty()) {
    return 0.0;
  }
  if (kinematic_leases_.empty()) {
    return nominal_max_vel_mps_;
  }
  double vmin = nominal_max_vel_mps_;
  for (const auto & kv : kinematic_leases_) {
    vmin = std::min(vmin, kv.second.second);
  }
  return std::max(0.0, vmin);
}

bool MediaChannelArbiter::isP0OverrideActive() const
{
  return !p0_owners_.empty();
}

void MediaChannelArbiter::setNominalMaxVelMps(double vel_mps)
{
  nominal_max_vel_mps_ = std::max(0.0, vel_mps);
}

}  // namespace social_interfaces::sim

