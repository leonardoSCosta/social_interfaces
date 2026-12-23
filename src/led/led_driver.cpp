#include "social_interfaces/led/led_driver.hpp"

namespace social_interfaces::led
{

// --- NullLedBackend ---

void NullLedBackend::setEcuSign(uint8_t ecu_sign_id, bool active)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active) {
    if (ecu_sign_id == 0 || ecu_sign_id == current_sign_) {
      const uint8_t sign_to_clear = (ecu_sign_id != 0) ? ecu_sign_id : current_sign_;
      history_.emplace_back(sign_to_clear, false);
      current_sign_ = 0;
      external_control_ = false;
    } else {
      history_.emplace_back(ecu_sign_id, false);
    }
    return;
  }

  if (ecu_sign_id == 0) {
    if (current_sign_ != 0) {
      history_.emplace_back(current_sign_, false);
    } else if (external_control_) {
      history_.emplace_back(0, false);
    }
    current_sign_ = 0;
    external_control_ = false;
    return;
  }

  if (current_sign_ == ecu_sign_id && external_control_) {
    return;
  }

  // ECU bitmask hygiene: explicitly deactivate previous sign before activating new one.
  if (current_sign_ != 0 && current_sign_ != ecu_sign_id) {
    history_.emplace_back(current_sign_, false);
  }

  history_.emplace_back(ecu_sign_id, true);
  current_sign_ = ecu_sign_id;
  external_control_ = true;
}

void NullLedBackend::releaseToNativeControl()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!external_control_ && current_sign_ == 0) {
    return;
  }
  history_.emplace_back(current_sign_, false);
  current_sign_ = 0;
  external_control_ = false;
}

uint8_t NullLedBackend::currentEcuSign() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_sign_;
}

bool NullLedBackend::externalControlActive() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return external_control_;
}

std::vector<std::pair<uint8_t, bool>> NullLedBackend::history() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return history_;
}

void NullLedBackend::clearHistory()
{
  std::lock_guard<std::mutex> lock(mutex_);
  history_.clear();
}

// --- SerialTopicLedBackend ---

SerialTopicLedBackend::SerialTopicLedBackend(
  const rclcpp::Publisher<sd_msgs::msg::LEDCommand>::SharedPtr & pub)
: pub_(pub)
{
}

void SerialTopicLedBackend::publishRaw(uint8_t sign_id, bool active)
{
  if (!pub_) {
    return;
  }
  sd_msgs::msg::LEDCommand msg;
  msg.sign = sign_id;
  msg.active = active;
  pub_->publish(msg);
}

void SerialTopicLedBackend::setEcuSign(uint8_t ecu_sign_id, bool active)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active) {
    const uint8_t sign_to_clear = (ecu_sign_id != 0) ? ecu_sign_id : current_sign_;
    publishRaw(sign_to_clear, false);
    if (ecu_sign_id == 0 || ecu_sign_id == current_sign_) {
      current_sign_ = 0;
      external_control_ = false;
    }
    return;
  }

  if (ecu_sign_id == 0) {
    if (current_sign_ != 0 || external_control_) {
      publishRaw(current_sign_, false);
    }
    current_sign_ = 0;
    external_control_ = false;
    return;
  }

  if (current_sign_ == ecu_sign_id && external_control_) {
    return;
  }

  // Explicitly clear previous sign in ECU activeSignsMask before asserting new sign.
  if (current_sign_ != 0 && current_sign_ != ecu_sign_id) {
    publishRaw(current_sign_, false);
  }

  publishRaw(ecu_sign_id, true);
  current_sign_ = ecu_sign_id;
  external_control_ = true;
}

void SerialTopicLedBackend::releaseToNativeControl()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!external_control_ && current_sign_ == 0) {
    return;
  }
  publishRaw(current_sign_, false);
  current_sign_ = 0;
  external_control_ = false;
}

uint8_t SerialTopicLedBackend::currentEcuSign() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return current_sign_;
}

bool SerialTopicLedBackend::externalControlActive() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return external_control_;
}

}  // namespace social_interfaces::led

