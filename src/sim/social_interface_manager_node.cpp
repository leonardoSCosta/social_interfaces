#include "social_interfaces/sim/social_interface_manager_node.hpp"

#include <algorithm>
#include <chrono>
#include <functional>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace social_interfaces::sim
{

namespace
{
uint8_t toAudioMsgMode(audio::PlaybackMode mode)
{
  switch (mode) {
    case audio::PlaybackMode::kPeriodic:
      return social_signs_msgs::msg::AudioSignCommand::MODE_PERIODIC;
    case audio::PlaybackMode::kLoop:
      return social_signs_msgs::msg::AudioSignCommand::MODE_LOOP;
    case audio::PlaybackMode::kStop:
      return social_signs_msgs::msg::AudioSignCommand::MODE_STOP;
    case audio::PlaybackMode::kOneShot:
    default:
      return social_signs_msgs::msg::AudioSignCommand::MODE_ONE_SHOT;
  }
}
}  // namespace

SocialInterfaceManagerNode::SocialInterfaceManagerNode(const rclcpp::NodeOptions & options)
: Node("social_interface_manager_node", options)
{
  std::string default_share;
  try {
    default_share = ament_index_cpp::get_package_share_directory("social_interfaces");
  } catch (const std::exception &) {
    default_share = "";
  }

  bt_xml_file_ = this->declare_parameter<std::string>(
    "bt_xml_file",
    default_share.empty() ? "" : default_share + "/behavior_trees/default_sim_tree.xml");
  care_catalog_file_ = this->declare_parameter<std::string>(
    "care_catalog_file",
    default_share.empty() ? "" : default_share + "/config/care_signs.yaml");
  tick_rate_hz_ = this->declare_parameter<double>("tick_rate_hz", 10.0);
  nominal_max_vel_mps_ = this->declare_parameter<double>("nominal_max_vel_mps", 0.40);
  enable_groot2_ = this->declare_parameter<bool>("enable_groot2", false);
  groot2_port_ = this->declare_parameter<int>("groot2_port", 1667);
  enable_nav2_param_modulation_ = this->declare_parameter<bool>(
    "enable_nav2_param_modulation", true);
  local_costmap_node_ = this->declare_parameter<std::string>(
    "local_costmap_node", "/local_costmap/local_costmap");
  controller_node_ = this->declare_parameter<std::string>(
    "controller_node", "/controller_server");
  speed_limit_topic_ = this->declare_parameter<std::string>(
    "speed_limit_topic", "/speed_limit");

  audio_cmd_pub_ = this->create_publisher<social_signs_msgs::msg::AudioSignCommand>(
    "/social_interfaces/audio/command", rclcpp::QoS(10).reliable());
  led_cmd_pub_ = this->create_publisher<social_signs_msgs::msg::LedSignCommand>(
    "/social_interfaces/led/command", rclcpp::QoS(10).reliable());
  display_cmd_pub_ = this->create_publisher<social_signs_msgs::msg::DisplaySignCommand>(
    "/social_interfaces/display/command", rclcpp::QoS(10).reliable());
  speed_limit_pub_ = this->create_publisher<nav2_msgs::msg::SpeedLimit>(
    speed_limit_topic_, rclcpp::QoS(10).reliable());
  status_pub_ = this->create_publisher<social_signs_msgs::msg::SimStatus>(
    "/social_interfaces/sim/status", rclcpp::QoS(10));

  audio_action_client_ = rclcpp_action::create_client<PlayAudioSign>(
    this, "/social_interfaces/audio/play_sign");

  trigger_srv_ = this->create_service<social_signs_msgs::srv::TriggerSocialSign>(
    "/social_interfaces/sim/trigger_sign",
    std::bind(
      &SocialInterfaceManagerNode::onTriggerSign, this,
      std::placeholders::_1, std::placeholders::_2));
}

void SocialInterfaceManagerNode::initialize()
{
  WorldStateConfig ws_cfg;
  ws_cfg.base_frame = this->declare_parameter<std::string>("base_frame", "base_footprint");
  ws_cfg.people_topic = this->declare_parameter<std::string>("people_topic", "/people");
  ws_cfg.odom_topic = this->declare_parameter<std::string>("odom_topic", "/odometry/filtered");
  ws_cfg.diagnostics_topic = this->declare_parameter<std::string>(
    "diagnostics_topic", "/diagnostics");
  ws_cfg.watchdog_lock_topic = this->declare_parameter<std::string>(
    "watchdog_lock_topic", "/safety_layer/watchdog_lock");
  ws_cfg.proximity_lock_topic = this->declare_parameter<std::string>(
    "proximity_lock_topic", "/safety_layer/proximity_lock");
  ws_cfg.predicates_topic = this->declare_parameter<std::string>(
    "predicates_topic", "/social_interfaces/sim/predicates");
  ws_cfg.people_timeout_sec = this->declare_parameter<double>("people_timeout_sec", 1.5);
  ws_cfg.corridor_detection_dist_m = this->declare_parameter<double>(
    "corridor_detection_dist_m", 8.5);
  ws_cfg.proximity_dist_m = this->declare_parameter<double>("proximity_dist_m", 2.5);
  ws_cfg.light_infraction_dist_m = this->declare_parameter<double>(
    "light_infraction_dist_m", 1.2);
  ws_cfg.medium_infraction_dist_m = this->declare_parameter<double>(
    "medium_infraction_dist_m", 0.85);
  ws_cfg.grave_infraction_dist_m = this->declare_parameter<double>(
    "grave_infraction_dist_m", 0.55);

  arbiter_ = std::make_unique<MediaChannelArbiter>(nominal_max_vel_mps_);
  world_bridge_ = std::make_unique<WorldStateBridge>(shared_from_this(), ws_cfg);
  param_modulator_ = std::make_unique<Nav2ParamModulator>(
    shared_from_this(), enable_nav2_param_modulation_, local_costmap_node_, controller_node_);

  std::string err;
  if (!care_catalog_.loadFromFile(care_catalog_file_, &err)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load CARE catalog: %s", err.c_str());
  } else {
    RCLCPP_INFO(
      this->get_logger(), "Loaded %zu CARE signs from %s",
      care_catalog_.entries().size(), care_catalog_file_.c_str());
  }

  bt_ctx_.world = world_bridge_.get();
  bt_ctx_.care_catalog = &care_catalog_;
  bt_ctx_.arbiter = arbiter_.get();
  bt_ctx_.param_modulator = param_modulator_.get();
  bt_ctx_.callbacks.now_sec = [this]() { return nowSec(); };
  bt_ctx_.callbacks.on_acquire = [this](
    const std::string & owner_id,
    uint8_t priority,
    const CareSignSpec & spec,
    const ArbitrationResult & arb) {
      dispatchAcquire(owner_id, priority, spec, arb);
    };
  bt_ctx_.callbacks.on_release = [this](
    const std::string & owner_id,
    bool stop_audio,
    uint8_t priority) {
      dispatchRelease(owner_id, stop_audio, priority);
    };

  registerSimBtNodes(factory_, &bt_ctx_);

  if (!bt_xml_file_.empty()) {
    try {
      tree_ = factory_.createTreeFromFile(bt_xml_file_);
      tree_loaded_ = true;
      RCLCPP_INFO(
        this->get_logger(), "Loaded SIM BehaviorTree (BT.CPP v4) from %s",
        bt_xml_file_.c_str());
      if (enable_groot2_) {
        groot2_pub_ = std::make_unique<BT::Groot2Publisher>(
          tree_, static_cast<unsigned>(std::max(1024, groot2_port_)));
        RCLCPP_INFO(this->get_logger(), "Groot2Publisher active on port %d", groot2_port_);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        this->get_logger(), "Failed to load SIM BehaviorTree '%s': %s",
        bt_xml_file_.c_str(), e.what());
    }
  }

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, tick_rate_hz_));
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&SocialInterfaceManagerNode::tickOnce, this));
}

double SocialInterfaceManagerNode::nowSec() const
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void SocialInterfaceManagerNode::dispatchAcquire(
  const std::string & owner_id,
  uint8_t priority,
  const CareSignSpec & spec,
  const ArbitrationResult & arb)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (priority <= active_priority_ || active_sign_id_.empty()) {
      active_sign_id_ = spec.id;
      active_priority_ = priority;
    }
  }

  if (arb.audio_granted && arb.effective_audio.has_value()) {
    social_signs_msgs::msg::AudioSignCommand cmd;
    cmd.header.stamp = this->now();
    cmd.sign_id = arb.effective_audio->sign_id;
    cmd.source_id = owner_id;
    cmd.priority = priority;
    cmd.mode = toAudioMsgMode(arb.effective_audio->mode);
    cmd.period_sec = static_cast<float>(arb.effective_audio->period_sec);
    cmd.volume = static_cast<float>(arb.effective_audio->volume);
    cmd.max_duration_sec = 0.0f;

    // Publish directly for instant P0/periodic preemption; use action client when available for ONE_SHOT.
    if (priority > 0 &&
      arb.effective_audio->mode == audio::PlaybackMode::kOneShot &&
      audio_action_client_->action_server_is_ready())
    {
      PlayAudioSign::Goal goal;
      goal.command = cmd;
      audio_action_client_->async_send_goal(goal);
    } else {
      audio_cmd_pub_->publish(cmd);
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    active_audio_owner_ = owner_id;
    active_audio_sign_ = arb.effective_audio->sign_id;
  }

  if (arb.led_granted && arb.effective_led.has_value()) {
    social_signs_msgs::msg::LedSignCommand led;
    led.header.stamp = this->now();
    led.sign_id = arb.effective_led->sign_id;
    led.source_id = owner_id;
    led.priority = priority;
    led.pattern = CareCatalog::parseLedPattern(arb.effective_led->pattern);
    led.color_r = arb.effective_led->r;
    led.color_g = arb.effective_led->g;
    led.color_b = arb.effective_led->b;
    led.frequency_hz = static_cast<float>(arb.effective_led->frequency_hz);
    led.ecu_led_sign_id = arb.effective_led->ecu_led_sign_id;
    led.active = arb.effective_led->active;
    led_cmd_pub_->publish(led);
  }

  if (arb.display_granted && arb.effective_display.has_value()) {
    social_signs_msgs::msg::DisplaySignCommand disp;
    disp.header.stamp = this->now();
    disp.sign_id = spec.id;
    disp.source_id = owner_id;
    disp.priority = priority;
    disp.content_type = CareCatalog::parseDisplayContentType(arb.effective_display->content_type);
    disp.title = arb.effective_display->title;
    disp.message = arb.effective_display->message;
    disp.avatar_expression = arb.effective_display->avatar_expression;
    disp.duration_sec = static_cast<float>(arb.effective_display->duration_sec);
    display_cmd_pub_->publish(disp);
  }

  publishSpeedLimit(arb.effective_max_vel_mps);
}

void SocialInterfaceManagerNode::dispatchRelease(
  const std::string & owner_id,
  bool stop_audio,
  uint8_t priority)
{
  bool send_stop = false;
  std::string sign_to_stop;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (stop_audio && active_audio_owner_ == owner_id) {
      send_stop = true;
      sign_to_stop = active_audio_sign_;
      active_audio_owner_.clear();
      active_audio_sign_.clear();
    }
    if (active_priority_ == priority) {
      active_sign_id_.clear();
      active_priority_ = 3;
    }
  }

  if (send_stop) {
    social_signs_msgs::msg::AudioSignCommand cmd;
    cmd.header.stamp = this->now();
    cmd.sign_id = sign_to_stop;
    cmd.source_id = owner_id;
    cmd.priority = priority;
    cmd.mode = social_signs_msgs::msg::AudioSignCommand::MODE_STOP;
    audio_cmd_pub_->publish(cmd);
  }

  if (arbiter_) {
    publishSpeedLimit(arbiter_->effectiveMaxVelMps());
  }
}

void SocialInterfaceManagerNode::publishSpeedLimit(double max_vel_mps)
{
  const double clamped = std::max(0.0, max_vel_mps);
  if (std::abs(clamped - last_published_speed_limit_) < 1e-4) {
    return;
  }
  last_published_speed_limit_ = clamped;
  nav2_msgs::msg::SpeedLimit msg;
  msg.header.stamp = this->now();
  msg.percentage = false;
  msg.speed_limit = clamped;
  speed_limit_pub_->publish(msg);
}

void SocialInterfaceManagerNode::tickOnce()
{
  if (world_bridge_) {
    world_bridge_->update(this->now().seconds());
  }
  if (tree_loaded_) {
    tree_.tickOnce();
  }
  if (arbiter_) {
    publishSpeedLimit(arbiter_->effectiveMaxVelMps());
  }
  publishStatus();
}

void SocialInterfaceManagerNode::publishStatus()
{
  social_signs_msgs::msg::SimStatus msg;
  msg.header.stamp = this->now();
  msg.active_tree_id = "SocialInterfaceArbitration";
  msg.active_scenario = world_bridge_
    ? world_bridge_->getPredicate("local").value_or("open")
    : "unknown";
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    msg.active_sign_id = active_sign_id_;
    msg.active_priority = active_priority_;
  }
  msg.active_speed_limit_mps = arbiter_
    ? static_cast<float>(arbiter_->effectiveMaxVelMps())
    : static_cast<float>(nominal_max_vel_mps_);
  if (world_bridge_) {
    msg.perloc_infraction = world_bridge_->getPredicate("perloc_infraction").value_or("none");
    msg.perloc_preference = world_bridge_->getPredicate("perloc_preference").value_or("none");
    msg.safety_p0_active = world_bridge_->safetyP0Active();
    msg.perception_rupture_p1_active = world_bridge_->perceptionRuptureP1Active();
    msg.social_rupture_p1_active = world_bridge_->socialRuptureP1Active();
  }
  status_pub_->publish(msg);
}

void SocialInterfaceManagerNode::onTriggerSign(
  const std::shared_ptr<social_signs_msgs::srv::TriggerSocialSign::Request> req,
  std::shared_ptr<social_signs_msgs::srv::TriggerSocialSign::Response> res)
{
  const std::string owner = req->source_id.empty() ? "manual_trigger_srv" : req->source_id;
  if (req->stop) {
    arbiter_->release(owner);
    dispatchRelease(owner, true, req->priority);
    res->accepted = true;
    res->message = "Released leases for owner '" + owner + "'";
    return;
  }

  const CareSignSpec * spec = care_catalog_.find(req->sign_id);
  if (spec == nullptr) {
    res->accepted = false;
    res->message = "Unknown CARE sign_id: '" + req->sign_id + "'";
    return;
  }

  const auto arb = arbiter_->acquire(owner, req->priority, *spec);
  dispatchAcquire(owner, req->priority, *spec, arb);
  res->accepted = true;
  res->message = "Triggered CARE sign '" + req->sign_id + "'";
}

}  // namespace social_interfaces::sim

