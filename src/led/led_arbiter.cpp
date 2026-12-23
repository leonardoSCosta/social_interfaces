#include "social_interfaces/led/led_arbiter.hpp"

#include <algorithm>

namespace social_interfaces::led
{

LedArbiter::LedArbiter(const LedCatalog & catalog, ILedBackend & backend)
: catalog_(catalog), backend_(backend)
{
}

void LedArbiter::setPassiveMode(PassiveLedMode mode)
{
  passive_mode_ = mode;
}

void LedArbiter::setUseLegacyFallback(bool enable)
{
  use_legacy_fallback_ = enable;
}

uint8_t LedArbiter::resolveEcuSign(const LedSignEntry & entry) const
{
  if (use_legacy_fallback_ && entry.fallback_ecu_sign_id != 0) {
    return entry.fallback_ecu_sign_id;
  }
  return entry.ecu_sign_id;
}

void LedArbiter::applyPassive(uint8_t predictive_ecu_sign)
{
  if (passive_mode_ == PassiveLedMode::kPredictive && predictive_ecu_sign != 0) {
    backend_.setEcuSign(predictive_ecu_sign, true);
  } else {
    backend_.releaseToNativeControl();
  }
}

void LedArbiter::finishActive(
  double now_sec,
  bool completed,
  bool preempted,
  bool stopped,
  std::optional<LedEvent> * out_event)
{
  if (!active_.active) {
    return;
  }
  LedEvent ev;
  ev.request_id = active_.request_id;
  ev.completed = completed;
  ev.preempted = preempted;
  ev.stopped = stopped;
  ev.total_duration_sec = std::max(0.0, now_sec - active_.started_at_sec);
  active_ = ActiveLedState{};
  if (out_event != nullptr) {
    *out_event = ev;
  }
}

LedDecision LedArbiter::submit(
  const LedRequest & req,
  double now_sec,
  std::optional<LedEvent> * displaced_event)
{
  if (displaced_event != nullptr) {
    displaced_event->reset();
  }

  // Handle STOP command first.
  if (req.mode == LedMode::kStop) {
    if (!active_.active) {
      return LedDecision::kIgnoredStop;
    }
    const bool same_source = (!req.source_id.empty() && req.source_id == active_.source_id);
    const bool same_sign = (req.sign_id.empty() || req.sign_id == active_.sign_id);
    if (req.priority <= active_.priority || (same_source && same_sign)) {
      backend_.releaseToNativeControl();
      finishActive(now_sec, false, false, true, displaced_event);
      return LedDecision::kStopped;
    }
    return LedDecision::kRejectedLowerPriority;
  }

  uint8_t ecu_sign = req.ecu_sign_override;
  double duration = req.duration_sec;
  std::string resolved_sign_id = req.sign_id;

  if (const LedSignEntry * entry = catalog_.find(req.sign_id)) {
    ecu_sign = (req.ecu_sign_override != 0) ? req.ecu_sign_override : resolveEcuSign(*entry);
    if (req.mode == LedMode::kOneShot && duration <= 0.0) {
      duration = entry->duration_sec;
    }
  } else if (req.ecu_sign_override == 0) {
    return LedDecision::kRejectedUnknownSign;
  }

  bool preempted = false;
  if (active_.active) {
    if (req.priority > active_.priority) {
      return LedDecision::kRejectedLowerPriority;
    }
    finishActive(now_sec, false, true, false, displaced_event);
    preempted = true;
  }

  // Passive navigation (ecu_sign == 0) releases control or yields to predictive P3 in update().
  if (ecu_sign == 0) {
    if (passive_mode_ == PassiveLedMode::kStandard) {
      backend_.releaseToNativeControl();
    }
  } else {
    backend_.setEcuSign(ecu_sign, true);
  }

  active_.active = true;
  active_.sign_id = resolved_sign_id;
  active_.source_id = req.source_id;
  active_.priority = req.priority;
  active_.mode = req.mode;
  active_.ecu_sign_id = ecu_sign;
  active_.duration_sec = (req.mode == LedMode::kOneShot) ? std::max(0.0, duration) : 0.0;
  active_.started_at_sec = now_sec;
  active_.request_id = (req.request_id != 0) ? req.request_id : (next_internal_id_++);

  return preempted ? LedDecision::kPreemptedAndAccepted : LedDecision::kAccepted;
}

std::optional<LedEvent> LedArbiter::update(double now_sec, uint8_t predictive_ecu_sign)
{
  if (!active_.active) {
    applyPassive(predictive_ecu_sign);
    return std::nullopt;
  }

  if (active_.mode == LedMode::kOneShot) {
    const double elapsed = std::max(0.0, now_sec - active_.started_at_sec);
    if (active_.duration_sec <= 0.0 || elapsed >= active_.duration_sec) {
      std::optional<LedEvent> ev;
      finishActive(now_sec, true, false, false, &ev);
      applyPassive(predictive_ecu_sign);
      return ev;
    }
  } else if (active_.ecu_sign_id == 0) {
    // Active P3 passive_navigation lease delegates to standard or predictive mode.
    applyPassive(predictive_ecu_sign);
  }

  return std::nullopt;
}

bool LedArbiter::cancelByRequestId(uint64_t request_id, double now_sec)
{
  if (!active_.active || active_.request_id != request_id) {
    return false;
  }
  backend_.releaseToNativeControl();
  std::optional<LedEvent> ev;
  finishActive(now_sec, false, false, true, &ev);
  return true;
}

}  // namespace social_interfaces::led

