#ifndef SOCIAL_INTERFACES__LED__LED_ARBITER_HPP_
#define SOCIAL_INTERFACES__LED__LED_ARBITER_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "social_interfaces/led/led_catalog.hpp"
#include "social_interfaces/led/led_driver.hpp"

namespace social_interfaces::led
{

enum class PassiveLedMode : uint8_t
{
  kStandard = 0,   // Release external_led_control=false so ECU renders movement natively
  kPredictive = 1  // Actively drive IDs 12..19 using PredictiveNavLed lookahead
};

struct LedRequest
{
  std::string sign_id;
  std::string source_id;
  uint8_t priority{2};         // 0=P0 (highest) .. 3=P3 (lowest)
  LedMode mode{LedMode::kSustained};
  double duration_sec{0.0};    // <=0 uses catalog default (for kOneShot)
  uint8_t ecu_sign_override{0};
  uint64_t request_id{0};
};

enum class LedDecision : uint8_t
{
  kAccepted = 0,
  kPreemptedAndAccepted = 1,
  kStopped = 2,
  kRejectedLowerPriority = 3,
  kRejectedUnknownSign = 4,
  kIgnoredStop = 5
};

struct ActiveLedState
{
  bool active{false};
  std::string sign_id;
  std::string source_id;
  uint8_t priority{3};
  LedMode mode{LedMode::kSustained};
  uint8_t ecu_sign_id{0};
  double duration_sec{0.0};
  double started_at_sec{0.0};
  uint64_t request_id{0};
};

struct LedEvent
{
  uint64_t request_id{0};
  bool completed{false};
  bool preempted{false};
  bool stopped{false};
  double total_duration_sec{0.0};
};

/**
 * @brief Pure C++ priority arbiter for the LED strip channel (P0 > P1 > P2 > P3).
 *
 * Delegates P3 / idle state to either native ECU control (`kStandard`) or
 * predictive directional signs (`kPredictive`) in IDs 12..19.
 */
class LedArbiter
{
public:
  LedArbiter(const LedCatalog & catalog, ILedBackend & backend);

  LedDecision submit(
    const LedRequest & req,
    double now_sec,
    std::optional<LedEvent> * displaced_event = nullptr);

  std::optional<LedEvent> update(double now_sec, uint8_t predictive_ecu_sign = 0);

  bool cancelByRequestId(uint64_t request_id, double now_sec);

  void setPassiveMode(PassiveLedMode mode);
  PassiveLedMode passiveMode() const { return passive_mode_; }

  void setUseLegacyFallback(bool enable);
  bool useLegacyFallback() const { return use_legacy_fallback_; }

  const ActiveLedState & activeState() const { return active_; }
  bool isActive() const { return active_.active; }

  /**
   * @brief Returns the ECU sign ID currently rendered on the strip (for status / RViz).
   */
  uint8_t renderedEcuSign() const { return backend_.currentEcuSign(); }

private:
  uint8_t resolveEcuSign(const LedSignEntry & entry) const;
  void applyPassive(uint8_t predictive_ecu_sign);
  void finishActive(
    double now_sec,
    bool completed,
    bool preempted,
    bool stopped,
    std::optional<LedEvent> * out_event);

  const LedCatalog & catalog_;
  ILedBackend & backend_;
  ActiveLedState active_;
  PassiveLedMode passive_mode_{PassiveLedMode::kStandard};
  bool use_legacy_fallback_{false};
  uint64_t next_internal_id_{1};
};

}  // namespace social_interfaces::led

#endif  // SOCIAL_INTERFACES__LED__LED_ARBITER_HPP_

