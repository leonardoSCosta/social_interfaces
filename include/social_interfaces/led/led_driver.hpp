#ifndef SOCIAL_INTERFACES__LED__LED_DRIVER_HPP_
#define SOCIAL_INTERFACES__LED__LED_DRIVER_HPP_

#include <cstdint>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sd_msgs/msg/led_command.hpp"

namespace social_interfaces::led
{

class ILedBackend
{
public:
  virtual ~ILedBackend() = default;

  virtual void setEcuSign(uint8_t ecu_sign_id, bool active) = 0;
  virtual void releaseToNativeControl() = 0;
  virtual uint8_t currentEcuSign() const = 0;
  virtual bool externalControlActive() const = 0;
};

/**
 * @brief In-memory LED backend recording command history for GTest unit tests.
 */
class NullLedBackend : public ILedBackend
{
public:
  void setEcuSign(uint8_t ecu_sign_id, bool active) override;
  void releaseToNativeControl() override;
  uint8_t currentEcuSign() const override;
  bool externalControlActive() const override;

  std::vector<std::pair<uint8_t, bool>> history() const;
  void clearHistory();

private:
  mutable std::mutex mutex_;
  uint8_t current_sign_{0};
  bool external_control_{false};
  std::vector<std::pair<uint8_t, bool>> history_;
};

/**
 * @brief Publishes sd_msgs/msg/LEDCommand to robot_action/led_command with ECU bitmask hygiene.
 *
 * Guarantees that switching from one active ECU sign to another (or returning to
 * native ECU control) always emits `{prev_sign, active=false}` first so the
 * STM32 `activeSignsMask` never retains stale latched bits.
 */
class SerialTopicLedBackend : public ILedBackend
{
public:
  explicit SerialTopicLedBackend(
    const rclcpp::Publisher<sd_msgs::msg::LEDCommand>::SharedPtr & pub);

  void setEcuSign(uint8_t ecu_sign_id, bool active) override;
  void releaseToNativeControl() override;
  uint8_t currentEcuSign() const override;
  bool externalControlActive() const override;

private:
  void publishRaw(uint8_t sign_id, bool active);

  rclcpp::Publisher<sd_msgs::msg::LEDCommand>::SharedPtr pub_;
  mutable std::mutex mutex_;
  uint8_t current_sign_{0};
  bool external_control_{false};
};

}  // namespace social_interfaces::led

#endif  // SOCIAL_INTERFACES__LED__LED_DRIVER_HPP_

