#ifndef SOCIAL_INTERFACES__AUDIO__AUDIO_INTERFACE_NODE_HPP_
#define SOCIAL_INTERFACES__AUDIO__AUDIO_INTERFACE_NODE_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "social_interfaces/audio/audio_arbiter.hpp"
#include "social_interfaces/audio/audio_catalog.hpp"
#include "social_interfaces/audio/audio_player.hpp"
#include "social_signs_msgs/action/play_audio_sign.hpp"
#include "social_signs_msgs/msg/audio_sign_command.hpp"
#include "social_signs_msgs/msg/media_channel_status.hpp"

namespace social_interfaces::audio
{

class AudioInterfaceNode : public rclcpp::Node
{
public:
  using PlayAudioSign = social_signs_msgs::action::PlayAudioSign;
  using GoalHandlePlayAudioSign = rclcpp_action::ServerGoalHandle<PlayAudioSign>;

  explicit AudioInterfaceNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::unique_ptr<IAudioBackend> backend = nullptr);

  ~AudioInterfaceNode() override;

  std::string activeAudioDriver() const;

private:
  double nowSec() const;

  void onCommand(const social_signs_msgs::msg::AudioSignCommand::SharedPtr msg);

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const PlayAudioSign::Goal> goal);

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandlePlayAudioSign> goal_handle);

  void handleAccepted(const std::shared_ptr<GoalHandlePlayAudioSign> goal_handle);

  void onTimer();

  void finishGoal(
    uint64_t request_id,
    bool success,
    bool preempted,
    const std::string & message,
    double total_duration_sec);

  void publishStatus(double now_sec);

  rcl_interfaces::msg::SetParametersResult onParametersSet(
    const std::vector<rclcpp::Parameter> & params);

  AudioCatalog catalog_;
  std::unique_ptr<IAudioBackend> backend_;
  std::unique_ptr<AudioArbiter> arbiter_;

  mutable std::mutex mutex_;
  std::shared_ptr<GoalHandlePlayAudioSign> active_goal_handle_;
  uint64_t active_goal_request_id_{0};
  uint64_t next_request_id_{1};

  double master_volume_{0.85};
  std::string audio_driver_{"auto"};
  bool release_device_on_idle_{false};

  rclcpp::Subscription<social_signs_msgs::msg::AudioSignCommand>::SharedPtr cmd_sub_;
  rclcpp::Publisher<social_signs_msgs::msg::MediaChannelStatus>::SharedPtr status_pub_;
  rclcpp_action::Server<PlayAudioSign>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace social_interfaces::audio

#endif  // SOCIAL_INTERFACES__AUDIO__AUDIO_INTERFACE_NODE_HPP_

