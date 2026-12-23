#ifndef SOCIAL_INTERFACES__SIM__SOCIAL_INTERFACE_MANAGER_NODE_HPP_
#define SOCIAL_INTERFACES__SIM__SOCIAL_INTERFACE_MANAGER_NODE_HPP_

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "nav2_msgs/msg/speed_limit.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "social_interfaces/sim/bt_nodes.hpp"
#include "social_interfaces/sim/care_catalog.hpp"
#include "social_interfaces/sim/media_channel_arbiter.hpp"
#include "social_interfaces/sim/nav2_param_modulator.hpp"
#include "social_interfaces/sim/sim_bt_monitor.hpp"
#include "social_interfaces/sim/world_state_bridge.hpp"
#include "social_signs_msgs/action/play_audio_sign.hpp"
#include "social_signs_msgs/action/play_led_sign.hpp"
#include "social_signs_msgs/msg/audio_sign_command.hpp"
#include "social_signs_msgs/msg/bt_event.hpp"
#include "social_signs_msgs/msg/bt_topology.hpp"
#include "social_signs_msgs/msg/display_sign_command.hpp"
#include "social_signs_msgs/msg/led_sign_command.hpp"
#include "social_signs_msgs/msg/sim_status.hpp"
#include "social_signs_msgs/srv/trigger_social_sign.hpp"

namespace social_interfaces::sim
{

class SocialInterfaceManagerNode : public rclcpp::Node
{
public:
  using PlayAudioSign = social_signs_msgs::action::PlayAudioSign;
  using PlayLedSign = social_signs_msgs::action::PlayLedSign;

  explicit SocialInterfaceManagerNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SocialInterfaceManagerNode() override;

  void initialize();

  void tickOnce();

private:
  double nowSec() const;

  void dispatchAcquire(
    const std::string & owner_id,
    uint8_t priority,
    const CareSignSpec & spec,
    const ArbitrationResult & arb);

  void dispatchRelease(
    const std::string & owner_id,
    bool stop_audio,
    uint8_t priority);

  void publishSpeedLimit(double max_vel_mps);
  void publishStatus();

  void onTriggerSign(
    const std::shared_ptr<social_signs_msgs::srv::TriggerSocialSign::Request> req,
    std::shared_ptr<social_signs_msgs::srv::TriggerSocialSign::Response> res);

  std::string bt_xml_file_;
  std::string care_catalog_file_;
  double tick_rate_hz_{10.0};
  double nominal_max_vel_mps_{0.4};
  bool enable_groot2_{false};
  int groot2_port_{1667};
  bool enable_bt_monitor_topics_{true};
  int bt_monitor_keyframe_interval_ticks_{20};
  bool enable_sqlite_log_{true};
  std::string sqlite_log_dir_{"~/.ros/social_interfaces/logs"};
  std::string sqlite_log_tag_;
  bool enable_nav2_param_modulation_{true};
  std::string local_costmap_node_;
  std::string controller_node_;
  std::string speed_limit_topic_;

  CareCatalog care_catalog_;
  std::unique_ptr<MediaChannelArbiter> arbiter_;
  std::unique_ptr<WorldStateBridge> world_bridge_;
  std::unique_ptr<Nav2ParamModulator> param_modulator_;
  SimBtContext bt_ctx_;

  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  std::unique_ptr<BT::Groot2Publisher> groot2_pub_;
  std::unique_ptr<SimBtStatusLogger> bt_status_logger_;
  std::unique_ptr<SimSqliteRecorder> sqlite_recorder_;

  std::mutex state_mutex_;
  std::string active_sign_id_;
  uint8_t active_priority_{3};
  std::string active_audio_owner_;
  std::string active_audio_sign_;
  std::string active_led_owner_;
  std::string active_led_sign_;
  uint8_t active_led_r_{0};
  uint8_t active_led_g_{0};
  uint8_t active_led_b_{0};
  std::string active_led_pattern_{"off"};
  float active_led_freq_hz_{0.0f};
  uint8_t active_led_ecu_id_{0};
  std::string active_display_owner_;
  std::string active_display_title_;
  std::string active_display_message_;
  std::string active_display_expression_;
  bool multimedia_state_dirty_{false};
  double last_published_speed_limit_{-1.0};
  uint64_t tick_index_{0};
  std::map<std::string, std::string> last_blackboard_map_;
  bool tree_loaded_{false};

  rclcpp::Publisher<social_signs_msgs::msg::AudioSignCommand>::SharedPtr audio_cmd_pub_;
  rclcpp::Publisher<social_signs_msgs::msg::LedSignCommand>::SharedPtr led_cmd_pub_;
  rclcpp::Publisher<social_signs_msgs::msg::DisplaySignCommand>::SharedPtr display_cmd_pub_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  rclcpp::Publisher<social_signs_msgs::msg::SimStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<social_signs_msgs::msg::BtTopology>::SharedPtr bt_topology_pub_;
  rclcpp::Publisher<social_signs_msgs::msg::BtEvent>::SharedPtr bt_event_pub_;
  rclcpp_action::Client<PlayAudioSign>::SharedPtr audio_action_client_;
  rclcpp_action::Client<PlayLedSign>::SharedPtr led_action_client_;
  rclcpp::Service<social_signs_msgs::srv::TriggerSocialSign>::SharedPtr trigger_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace social_interfaces::sim

#endif  // SOCIAL_INTERFACES__SIM__SOCIAL_INTERFACE_MANAGER_NODE_HPP_

