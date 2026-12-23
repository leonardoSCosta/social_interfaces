#ifndef SOCIAL_INTERFACES__LED__LED_INTERFACE_NODE_HPP_
#define SOCIAL_INTERFACES__LED__LED_INTERFACE_NODE_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sd_msgs/msg/led_command.hpp"
#include "social_interfaces/led/led_arbiter.hpp"
#include "social_interfaces/led/led_catalog.hpp"
#include "social_interfaces/led/led_driver.hpp"
#include "social_interfaces/led/led_rviz_visualizer.hpp"
#include "social_interfaces/led/predictive_nav_led.hpp"
#include "social_signs_msgs/action/play_led_sign.hpp"
#include "social_signs_msgs/msg/led_sign_command.hpp"
#include "social_signs_msgs/msg/media_channel_status.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace social_interfaces::led
{

class LedInterfaceNode : public rclcpp::Node
{
public:
  using PlayLedSign = social_signs_msgs::action::PlayLedSign;
  using GoalHandlePlayLedSign = rclcpp_action::ServerGoalHandle<PlayLedSign>;

  explicit LedInterfaceNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::unique_ptr<ILedBackend> backend = nullptr);

  ~LedInterfaceNode() override;

private:
  double nowSec() const;
  uint8_t computePredictiveSign();

  void onCommand(const social_signs_msgs::msg::LedSignCommand::SharedPtr msg);
  void onTransformedPlan(const nav_msgs::msg::Path::SharedPtr msg);
  void onGlobalPlan(const nav_msgs::msg::Path::SharedPtr msg);
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const PlayLedSign::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandlePlayLedSign> goal_handle);
  void handleAccepted(const std::shared_ptr<GoalHandlePlayLedSign> goal_handle);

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

  LedCatalog catalog_;
  std::unique_ptr<ILedBackend> backend_;
  std::unique_ptr<LedArbiter> arbiter_;
  PredictiveNavLed predictive_nav_;
  std::unique_ptr<LedRvizVisualizer> rviz_visualizer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  mutable std::mutex mutex_;
  std::shared_ptr<GoalHandlePlayLedSign> active_goal_handle_;
  uint64_t active_goal_request_id_{0};
  uint64_t next_request_id_{1};

  std::string base_frame_{"base_footprint"};
  bool enable_rviz_markers_{true};
  double path_timeout_sec_{1.5};

  nav_msgs::msg::Path last_transformed_plan_;
  double last_transformed_plan_rx_sec_{-1.0};
  nav_msgs::msg::Path last_global_plan_;
  double last_global_plan_rx_sec_{-1.0};
  double current_v_lin_{0.0};
  double current_v_ang_{0.0};
  Pose2D odom_pose_{};
  std::string odom_frame_{"odom"};

  rclcpp::Publisher<sd_msgs::msg::LEDCommand>::SharedPtr ecu_led_pub_;
  rclcpp::Publisher<social_signs_msgs::msg::MediaChannelStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Subscription<social_signs_msgs::msg::LedSignCommand>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr transformed_plan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_plan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp_action::Server<PlayLedSign>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace social_interfaces::led

#endif  // SOCIAL_INTERFACES__LED__LED_INTERFACE_NODE_HPP_

