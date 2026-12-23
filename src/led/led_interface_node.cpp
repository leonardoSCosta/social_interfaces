#include "social_interfaces/led/led_interface_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace social_interfaces::led
{

namespace
{
LedMode toLedMode(uint8_t msg_mode)
{
  switch (msg_mode) {
    case social_signs_msgs::msg::LedSignCommand::MODE_ONE_SHOT:
      return LedMode::kOneShot;
    case social_signs_msgs::msg::LedSignCommand::MODE_STOP:
      return LedMode::kStop;
    case social_signs_msgs::msg::LedSignCommand::MODE_SUSTAINED:
    default:
      return LedMode::kSustained;
  }
}

uint8_t toMsgMode(LedMode mode)
{
  switch (mode) {
    case LedMode::kOneShot:
      return social_signs_msgs::msg::LedSignCommand::MODE_ONE_SHOT;
    case LedMode::kStop:
      return social_signs_msgs::msg::LedSignCommand::MODE_STOP;
    case LedMode::kSustained:
    default:
      return social_signs_msgs::msg::LedSignCommand::MODE_SUSTAINED;
  }
}

PassiveLedMode parsePassiveMode(const std::string & mode)
{
  std::string lower = mode;
  std::transform(
    lower.begin(), lower.end(), lower.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return (lower == "predictive") ? PassiveLedMode::kPredictive : PassiveLedMode::kStandard;
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}
}  // namespace

LedInterfaceNode::LedInterfaceNode(
  const rclcpp::NodeOptions & options,
  std::unique_ptr<ILedBackend> backend)
: Node("led_interface_node", options)
{
  std::string default_share;
  try {
    default_share = ament_index_cpp::get_package_share_directory("social_interfaces");
  } catch (const std::exception &) {
    default_share = "";
  }

  const std::string default_catalog = default_share.empty()
    ? ""
    : default_share + "/config/led_catalog.yaml";

  const std::string catalog_file = this->declare_parameter<std::string>(
    "catalog_file", default_catalog);
  const std::string ecu_topic = this->declare_parameter<std::string>(
    "ecu_led_topic", "robot_action/led_command");
  const std::string passive_mode_str = this->declare_parameter<std::string>(
    "passive_mode", "standard");
  const bool use_legacy_fallback = this->declare_parameter<bool>(
    "use_legacy_firmware_fallback", false);
  enable_rviz_markers_ = this->declare_parameter<bool>("enable_rviz_markers", true);
  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
  const std::string transformed_plan_topic = this->declare_parameter<std::string>(
    "transformed_plan_topic", "/transformed_global_plan");
  const std::string global_plan_topic = this->declare_parameter<std::string>(
    "global_plan_topic", "/plan");
  const std::string odom_topic = this->declare_parameter<std::string>(
    "odom_topic", "/odometry/filtered");
  path_timeout_sec_ = this->declare_parameter<double>("path_timeout_sec", 1.5);
  const double tick_rate_hz = this->declare_parameter<double>("tick_rate_hz", 20.0);

  PredictiveNavConfig pcfg;
  pcfg.trigger_mode = PredictiveNavLed::parseTriggerMode(
    this->declare_parameter<std::string>("predictive_trigger_mode", "either"));
  pcfg.lookahead_dist_m = this->declare_parameter<double>("lookahead_dist_m", 3.0);
  pcfg.lookahead_time_sec = this->declare_parameter<double>("lookahead_time_sec", 3.0);
  pcfg.min_linear_speed_mps = this->declare_parameter<double>("min_linear_speed_mps", 0.03);
  pcfg.in_place_angular_speed_radps = this->declare_parameter<double>(
    "in_place_angular_speed_radps", 0.20);
  predictive_nav_.setConfig(pcfg);

  const double rviz_x_off = this->declare_parameter<double>("strip_x_offset_m", -0.12);
  const double rviz_y_off = this->declare_parameter<double>("strip_y_offset_m", 0.0);
  const double rviz_z_off = this->declare_parameter<double>("strip_z_offset_m", 0.08);
  rviz_visualizer_ = std::make_unique<LedRvizVisualizer>(
    base_frame_, rviz_x_off, rviz_y_off, rviz_z_off);

  ecu_led_pub_ = this->create_publisher<sd_msgs::msg::LEDCommand>(
    ecu_topic, rclcpp::QoS(10).reliable());
  status_pub_ = this->create_publisher<social_signs_msgs::msg::MediaChannelStatus>(
    "/social_interfaces/led/status", rclcpp::QoS(10));
  markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/social_interfaces/led/markers", rclcpp::QoS(10));

  if (backend) {
    backend_ = std::move(backend);
  } else {
    backend_ = std::make_unique<SerialTopicLedBackend>(ecu_led_pub_);
  }

  std::string err;
  if (!catalog_file.empty()) {
    if (!catalog_.loadFromFile(catalog_file, &err)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load LED catalog: %s", err.c_str());
    } else {
      RCLCPP_INFO(
        this->get_logger(), "Loaded %zu LED signs from %s",
        catalog_.entries().size(), catalog_file.c_str());
    }
  }

  arbiter_ = std::make_unique<LedArbiter>(catalog_, *backend_);
  arbiter_->setPassiveMode(parsePassiveMode(passive_mode_str));
  arbiter_->setUseLegacyFallback(use_legacy_fallback);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&LedInterfaceNode::onParametersSet, this, std::placeholders::_1));

  cmd_sub_ = this->create_subscription<social_signs_msgs::msg::LedSignCommand>(
    "/social_interfaces/led/command",
    rclcpp::QoS(10).reliable(),
    std::bind(&LedInterfaceNode::onCommand, this, std::placeholders::_1));

  transformed_plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    transformed_plan_topic, rclcpp::SensorDataQoS(),
    std::bind(&LedInterfaceNode::onTransformedPlan, this, std::placeholders::_1));

  global_plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    global_plan_topic, rclcpp::QoS(5).reliable(),
    std::bind(&LedInterfaceNode::onGlobalPlan, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, rclcpp::SensorDataQoS(),
    std::bind(&LedInterfaceNode::onOdom, this, std::placeholders::_1));

  action_server_ = rclcpp_action::create_server<PlayLedSign>(
    this,
    "/social_interfaces/led/play_sign",
    std::bind(&LedInterfaceNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&LedInterfaceNode::handleCancel, this, std::placeholders::_1),
    std::bind(&LedInterfaceNode::handleAccepted, this, std::placeholders::_1));

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, tick_rate_hz));
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&LedInterfaceNode::onTimer, this));

  RCLCPP_INFO(
    this->get_logger(),
    "LED interface initialized (passive_mode='%s', legacy_fallback=%s, rviz_markers=%s, ecu_topic='%s')",
    passive_mode_str.c_str(),
    use_legacy_fallback ? "true" : "false",
    enable_rviz_markers_ ? "true" : "false",
    ecu_topic.c_str());
}

LedInterfaceNode::~LedInterfaceNode()
{
  if (backend_) {
    backend_->releaseToNativeControl();
  }
}

double LedInterfaceNode::nowSec() const
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

rcl_interfaces::msg::SetParametersResult LedInterfaceNode::onParametersSet(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::lock_guard<std::mutex> lock(mutex_);
  PredictiveNavConfig pcfg = predictive_nav_.config();
  bool pcfg_changed = false;

  for (const auto & p : params) {
    const auto & name = p.get_name();
    if (name == "passive_mode") {
      arbiter_->setPassiveMode(parsePassiveMode(p.as_string()));
    } else if (name == "use_legacy_firmware_fallback") {
      arbiter_->setUseLegacyFallback(p.as_bool());
    } else if (name == "enable_rviz_markers") {
      enable_rviz_markers_ = p.as_bool();
    } else if (name == "predictive_trigger_mode") {
      pcfg.trigger_mode = PredictiveNavLed::parseTriggerMode(p.as_string());
      pcfg_changed = true;
    } else if (name == "lookahead_dist_m") {
      pcfg.lookahead_dist_m = std::max(0.0, p.as_double());
      pcfg_changed = true;
    } else if (name == "lookahead_time_sec") {
      pcfg.lookahead_time_sec = std::max(0.0, p.as_double());
      pcfg_changed = true;
    }
  }

  if (pcfg_changed) {
    predictive_nav_.setConfig(pcfg);
  }
  return result;
}

void LedInterfaceNode::onTransformedPlan(const nav_msgs::msg::Path::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_transformed_plan_ = *msg;
  last_transformed_plan_rx_sec_ = nowSec();
}

void LedInterfaceNode::onGlobalPlan(const nav_msgs::msg::Path::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_global_plan_ = *msg;
  last_global_plan_rx_sec_ = nowSec();
}

void LedInterfaceNode::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  current_v_lin_ = msg->twist.twist.linear.x;
  current_v_ang_ = msg->twist.twist.angular.z;
  odom_pose_.x = msg->pose.pose.position.x;
  odom_pose_.y = msg->pose.pose.position.y;
  odom_pose_.yaw = yawFromQuaternion(msg->pose.pose.orientation);
  if (!msg->header.frame_id.empty()) {
    odom_frame_ = msg->header.frame_id;
  }
}

uint8_t LedInterfaceNode::computePredictiveSign()
{
  const double now = nowSec();
  const nav_msgs::msg::Path * active_path = nullptr;
  if (last_transformed_plan_rx_sec_ >= 0.0 &&
    (now - last_transformed_plan_rx_sec_) <= path_timeout_sec_ &&
    !last_transformed_plan_.poses.empty())
  {
    active_path = &last_transformed_plan_;
  } else if (last_global_plan_rx_sec_ >= 0.0 &&
    (now - last_global_plan_rx_sec_) <= path_timeout_sec_ &&
    !last_global_plan_.poses.empty())
  {
    active_path = &last_global_plan_;
  }

  Pose2D pose = odom_pose_;
  std::vector<PathPoint2D> pts;
  if (active_path != nullptr) {
    const std::string path_frame = active_path->header.frame_id.empty()
      ? odom_frame_
      : active_path->header.frame_id;

    if (tf_buffer_) {
      try {
        const auto tf = tf_buffer_->lookupTransform(path_frame, base_frame_, tf2::TimePointZero);
        pose.x = tf.transform.translation.x;
        pose.y = tf.transform.translation.y;
        pose.yaw = yawFromQuaternion(tf.transform.rotation);
      } catch (const tf2::TransformException &) {
        // Fallback to odometry pose if transform to path frame is unavailable.
      }
    }

    pts.reserve(active_path->poses.size());
    for (const auto & ps : active_path->poses) {
      pts.push_back({ps.pose.position.x, ps.pose.position.y});
    }
  }

  return predictive_nav_.classify(pose, current_v_lin_, current_v_ang_, pts);
}

void LedInterfaceNode::onCommand(const social_signs_msgs::msg::LedSignCommand::SharedPtr msg)
{
  std::optional<LedEvent> displaced;
  const double now = nowSec();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    LedRequest req;
    req.sign_id = msg->sign_id;
    req.source_id = msg->source_id;
    req.priority = msg->priority;
    req.mode = msg->active ? toLedMode(msg->mode) : LedMode::kStop;
    req.duration_sec = msg->duration_sec;
    req.ecu_sign_override = msg->ecu_led_sign_id;
    req.request_id = next_request_id_++;

    const auto decision = arbiter_->submit(req, now, &displaced);
    if (decision == LedDecision::kRejectedLowerPriority) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "Rejected LED command '%s' (P%u) because '%s' (P%u) is active",
        msg->sign_id.c_str(), msg->priority,
        arbiter_->activeState().sign_id.c_str(),
        arbiter_->activeState().priority);
    } else if (decision == LedDecision::kRejectedUnknownSign) {
      RCLCPP_WARN(
        this->get_logger(), "Unknown LED sign_id '%s' with no ecu_led_sign_id override",
        msg->sign_id.c_str());
    }
  }

  if (displaced.has_value()) {
    finishGoal(
      displaced->request_id,
      false,
      displaced->preempted,
      displaced->preempted ? "Preempted by higher-priority LED command" : "Stopped by command",
      displaced->total_duration_sec);
  }
  publishStatus(now);
}

rclcpp_action::GoalResponse LedInterfaceNode::handleGoal(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const PlayLedSign::Goal> goal)
{
  const auto & cmd = goal->command;
  if (cmd.active && cmd.mode != social_signs_msgs::msg::LedSignCommand::MODE_STOP &&
    cmd.ecu_led_sign_id == 0 && catalog_.find(cmd.sign_id) == nullptr)
  {
    RCLCPP_WARN(
      this->get_logger(), "Rejecting PlayLedSign goal: unknown sign_id '%s'",
      cmd.sign_id.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (arbiter_->isActive() && cmd.priority > arbiter_->activeState().priority &&
    cmd.active && cmd.mode != social_signs_msgs::msg::LedSignCommand::MODE_STOP)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Rejecting PlayLedSign goal '%s' (P%u): lower priority than active '%s' (P%u)",
      cmd.sign_id.c_str(), cmd.priority,
      arbiter_->activeState().sign_id.c_str(), arbiter_->activeState().priority);
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse LedInterfaceNode::handleCancel(
  const std::shared_ptr<GoalHandlePlayLedSign> goal_handle)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (goal_handle == active_goal_handle_) {
    arbiter_->cancelByRequestId(active_goal_request_id_, nowSec());
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void LedInterfaceNode::handleAccepted(
  const std::shared_ptr<GoalHandlePlayLedSign> goal_handle)
{
  std::optional<LedEvent> displaced;
  const double now = nowSec();
  uint64_t req_id = 0;
  LedDecision decision = LedDecision::kRejectedUnknownSign;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & cmd = goal_handle->get_goal()->command;
    req_id = next_request_id_++;

    LedRequest req;
    req.sign_id = cmd.sign_id;
    req.source_id = cmd.source_id;
    req.priority = cmd.priority;
    req.mode = cmd.active ? toLedMode(cmd.mode) : LedMode::kStop;
    req.duration_sec = cmd.duration_sec;
    req.ecu_sign_override = cmd.ecu_led_sign_id;
    req.request_id = req_id;

    decision = arbiter_->submit(req, now, &displaced);
    if (decision == LedDecision::kAccepted || decision == LedDecision::kPreemptedAndAccepted) {
      active_goal_handle_ = goal_handle;
      active_goal_request_id_ = req_id;
    }
  }

  if (displaced.has_value()) {
    finishGoal(
      displaced->request_id,
      false,
      displaced->preempted,
      displaced->preempted ? "Preempted by higher-priority LED goal" : "Stopped by command",
      displaced->total_duration_sec);
  }

  if (decision == LedDecision::kStopped || decision == LedDecision::kIgnoredStop) {
    auto result = std::make_shared<PlayLedSign::Result>();
    result->success = true;
    result->preempted = false;
    result->message = "LED stopped";
    result->total_duration_sec = 0.0f;
    goal_handle->succeed(result);
  } else if (decision == LedDecision::kRejectedLowerPriority ||
    decision == LedDecision::kRejectedUnknownSign)
  {
    auto result = std::make_shared<PlayLedSign::Result>();
    result->success = false;
    result->preempted = false;
    result->message = (decision == LedDecision::kRejectedLowerPriority)
      ? "Rejected due to lower priority"
      : "Unknown LED sign";
    result->total_duration_sec = 0.0f;
    goal_handle->abort(result);
  }

  publishStatus(now);
}

void LedInterfaceNode::finishGoal(
  uint64_t request_id,
  bool success,
  bool preempted,
  const std::string & message,
  double total_duration_sec)
{
  std::shared_ptr<GoalHandlePlayLedSign> handle;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_goal_handle_ || active_goal_request_id_ != request_id) {
      return;
    }
    handle = active_goal_handle_;
    active_goal_handle_.reset();
    active_goal_request_id_ = 0;
  }

  if (!handle->is_active()) {
    return;
  }

  auto result = std::make_shared<PlayLedSign::Result>();
  result->success = success;
  result->preempted = preempted;
  result->message = message;
  result->total_duration_sec = static_cast<float>(total_duration_sec);

  if (handle->is_canceling()) {
    handle->canceled(result);
  } else if (success) {
    handle->succeed(result);
  } else {
    handle->abort(result);
  }
}

void LedInterfaceNode::onTimer()
{
  const double now = nowSec();
  std::optional<LedEvent> completed;
  std::shared_ptr<GoalHandlePlayLedSign> fb_handle;
  PlayLedSign::Feedback feedback;
  uint8_t rendered_sign = 0;
  bool publish_markers = false;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint8_t pred_sign = (arbiter_->passiveMode() == PassiveLedMode::kPredictive)
      ? computePredictiveSign()
      : 0;
    completed = arbiter_->update(now, pred_sign);
    rendered_sign = arbiter_->renderedEcuSign();

    if (active_goal_handle_ && active_goal_handle_->is_active()) {
      const auto & st = arbiter_->activeState();
      if (st.active && st.request_id == active_goal_request_id_) {
        fb_handle = active_goal_handle_;
        feedback.active_ecu_sign = rendered_sign;
        feedback.elapsed_sec = static_cast<float>(std::max(0.0, now - st.started_at_sec));
        feedback.currently_active = (rendered_sign != 0);
      }
    }

    if (enable_rviz_markers_ && rviz_visualizer_) {
      rviz_visualizer_->setSign(rendered_sign);
      rviz_visualizer_->stepAnimation();
      publish_markers = true;
    }
  }

  if (fb_handle) {
    fb_handle->publish_feedback(std::make_shared<PlayLedSign::Feedback>(feedback));
  }

  if (completed.has_value()) {
    finishGoal(
      completed->request_id,
      completed->completed,
      completed->preempted,
      completed->completed ? "LED sign completed" : "LED sign ended",
      completed->total_duration_sec);
  }

  if (publish_markers && markers_pub_) {
    markers_pub_->publish(rviz_visualizer_->buildMarkerArray(this->now()));
  }

  publishStatus(now);
}

void LedInterfaceNode::publishStatus(double now_sec)
{
  social_signs_msgs::msg::MediaChannelStatus msg;
  msg.header.stamp = this->now();
  msg.channel_name = "led";

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & st = arbiter_->activeState();
    msg.active = st.active || (arbiter_->renderedEcuSign() != 0);
    msg.active_sign_id = st.sign_id;
    msg.active_source_id = st.source_id;
    msg.active_priority = st.active ? st.priority : 3;
    msg.active_mode = toMsgMode(st.mode);
    msg.elapsed_sec = st.active
      ? static_cast<float>(std::max(0.0, now_sec - st.started_at_sec))
      : 0.0f;
  }

  status_pub_->publish(msg);
}

}  // namespace social_interfaces::led

