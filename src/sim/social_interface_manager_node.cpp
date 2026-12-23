#include "social_interfaces/sim/social_interface_manager_node.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>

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

uint8_t toLedMsgMode(led::LedMode mode)
{
  switch (mode) {
    case led::LedMode::kOneShot:
      return social_signs_msgs::msg::LedSignCommand::MODE_ONE_SHOT;
    case led::LedMode::kStop:
      return social_signs_msgs::msg::LedSignCommand::MODE_STOP;
    case led::LedMode::kSustained:
    default:
      return social_signs_msgs::msg::LedSignCommand::MODE_SUSTAINED;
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
  enable_bt_monitor_topics_ = this->declare_parameter<bool>("enable_bt_monitor_topics", true);
  bt_monitor_keyframe_interval_ticks_ = this->declare_parameter<int>(
    "bt_monitor_keyframe_interval_ticks", 20);
  enable_sqlite_log_ = this->declare_parameter<bool>("enable_sqlite_log", true);
  sqlite_log_dir_ = this->declare_parameter<std::string>(
    "sqlite_log_dir", "~/.ros/social_interfaces/logs");
  sqlite_log_tag_ = this->declare_parameter<std::string>("sqlite_log_tag", "");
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
  bt_topology_pub_ = this->create_publisher<social_signs_msgs::msg::BtTopology>(
    "/social_interfaces/sim/bt_topology", rclcpp::QoS(1).reliable().transient_local());
  bt_event_pub_ = this->create_publisher<social_signs_msgs::msg::BtEvent>(
    "/social_interfaces/sim/bt_events", rclcpp::QoS(50).reliable());

  audio_action_client_ = rclcpp_action::create_client<PlayAudioSign>(
    this, "/social_interfaces/audio/play_sign");
  led_action_client_ = rclcpp_action::create_client<PlayLedSign>(
    this, "/social_interfaces/led/play_sign");

  trigger_srv_ = this->create_service<social_signs_msgs::srv::TriggerSocialSign>(
    "/social_interfaces/sim/trigger_sign",
    std::bind(
      &SocialInterfaceManagerNode::onTriggerSign, this,
      std::placeholders::_1, std::placeholders::_2));
}

SocialInterfaceManagerNode::~SocialInterfaceManagerNode()
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  bt_status_logger_.reset();
  groot2_pub_.reset();
  sqlite_recorder_.reset();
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

      std::string xml_source;
      {
        std::ifstream ifs(bt_xml_file_);
        if (ifs.is_open()) {
          std::ostringstream oss;
          oss << ifs.rdbuf();
          xml_source = oss.str();
        }
      }

      const std::string root_tree_id = tree_.subtrees.empty()
        ? "SocialInterfaceArbitration"
        : tree_.subtrees.front()->tree_ID;
      const std::string session_id = makeSessionId(sqlite_log_tag_);
      std::string db_path;

      if (enable_sqlite_log_) {
        try {
          auto initial_topo = extractTreeTopology(tree_, session_id, root_tree_id, xml_source, "");
          SqliteRecorderConfig rec_cfg;
          rec_cfg.log_dir = sqlite_log_dir_;
          rec_cfg.session_tag = sqlite_log_tag_;
          rec_cfg.bt_xml_file = bt_xml_file_;
          rec_cfg.tick_rate_hz = tick_rate_hz_;
          rec_cfg.nominal_max_vel_mps = nominal_max_vel_mps_;
          sqlite_recorder_ = std::make_unique<SimSqliteRecorder>(tree_, initial_topo, rec_cfg);
          db_path = sqlite_recorder_->dbPath();
          RCLCPP_INFO(
            this->get_logger(), "BT SQLite recorder active: %s", db_path.c_str());
        } catch (const std::exception & e) {
          RCLCPP_ERROR(
            this->get_logger(), "Failed to start BT SQLite recorder: %s", e.what());
        }
      }

      if (enable_bt_monitor_topics_) {
        bt_status_logger_ = std::make_unique<SimBtStatusLogger>(tree_);
        auto topo = extractTreeTopology(tree_, session_id, root_tree_id, xml_source, db_path);
        topo.header.stamp = this->now();
        bt_topology_pub_->publish(topo);
        RCLCPP_INFO(
          this->get_logger(),
          "BT monitor active (%zu nodes published on /social_interfaces/sim/bt_topology)",
          topo.nodes.size());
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
    multimedia_state_dirty_ = true;
  }

  const int64_t ts_us = highResEpochMicros();
  SignEventRecord rec;
  rec.timestamp_us = ts_us;
  rec.tick_index = tick_index_;
  rec.event_type = "acquire";
  rec.owner_id = owner_id;
  rec.priority = priority;
  rec.sign_id = spec.id;
  rec.speed_limit_mps = arb.effective_max_vel_mps;

  int channel_count = 0;
  std::string last_channel;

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

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_audio_owner_ = owner_id;
      active_audio_sign_ = arb.effective_audio->sign_id;
    }
    rec.audio_sign = arb.effective_audio->sign_id;
    rec.mode = (arb.effective_audio->mode == audio::PlaybackMode::kPeriodic) ? "periodic" :
      (arb.effective_audio->mode == audio::PlaybackMode::kLoop) ? "loop" : "one_shot";
    channel_count++;
    last_channel = "audio";
  }

  if (arb.led_granted && arb.effective_led.has_value()) {
    social_signs_msgs::msg::LedSignCommand led;
    led.header.stamp = this->now();
    led.sign_id = arb.effective_led->sign_id;
    led.source_id = owner_id;
    led.priority = priority;
    led.mode = toLedMsgMode(arb.effective_led->mode);
    led.pattern = CareCatalog::parseLedPattern(arb.effective_led->pattern);
    led.color_r = arb.effective_led->r;
    led.color_g = arb.effective_led->g;
    led.color_b = arb.effective_led->b;
    led.frequency_hz = static_cast<float>(arb.effective_led->frequency_hz);
    led.duration_sec = static_cast<float>(arb.effective_led->duration_sec);
    led.ecu_led_sign_id = arb.effective_led->ecu_led_sign_id;
    led.active = arb.effective_led->active;

    if (priority > 0 &&
      arb.effective_led->mode == led::LedMode::kOneShot &&
      led_action_client_->action_server_is_ready())
    {
      PlayLedSign::Goal goal;
      goal.command = led;
      led_action_client_->async_send_goal(goal);
    } else {
      led_cmd_pub_->publish(led);
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_led_owner_ = owner_id;
      active_led_sign_ = arb.effective_led->sign_id;
      active_led_r_ = arb.effective_led->r;
      active_led_g_ = arb.effective_led->g;
      active_led_b_ = arb.effective_led->b;
      active_led_pattern_ = arb.effective_led->pattern;
      active_led_freq_hz_ = static_cast<float>(arb.effective_led->frequency_hz);
      active_led_ecu_id_ = arb.effective_led->ecu_led_sign_id;
    }
    rec.led_sign = arb.effective_led->sign_id;
    rec.led_r = arb.effective_led->r;
    rec.led_g = arb.effective_led->g;
    rec.led_b = arb.effective_led->b;
    rec.led_pattern = arb.effective_led->pattern;
    rec.led_freq_hz = static_cast<float>(arb.effective_led->frequency_hz);
    rec.led_ecu_id = arb.effective_led->ecu_led_sign_id;
    channel_count++;
    last_channel = "led";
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

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_display_owner_ = owner_id;
      active_display_title_ = arb.effective_display->title;
      active_display_message_ = arb.effective_display->message;
      active_display_expression_ = arb.effective_display->avatar_expression;
    }
    rec.display_title = arb.effective_display->title;
    rec.display_message = arb.effective_display->message;
    rec.display_expression = arb.effective_display->avatar_expression;
    channel_count++;
    last_channel = "display";
  }

  if (sqlite_recorder_ && (channel_count > 0 || arb.kinematic_applied)) {
    rec.channel = (channel_count > 1) ? "multimodal" :
      (channel_count == 1 ? last_channel : "speed");
    sqlite_recorder_->recordSignEvent(rec);
  }

  publishSpeedLimit(arb.effective_max_vel_mps);
}

void SocialInterfaceManagerNode::dispatchRelease(
  const std::string & owner_id,
  bool stop_audio,
  uint8_t priority)
{
  bool send_stop_audio = false;
  std::string audio_to_stop;
  bool send_stop_led = false;
  std::string led_to_stop;
  bool cleared_display = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (stop_audio && active_audio_owner_ == owner_id) {
      send_stop_audio = true;
      audio_to_stop = active_audio_sign_;
      active_audio_owner_.clear();
      active_audio_sign_.clear();
    }
    if (active_led_owner_ == owner_id) {
      send_stop_led = true;
      led_to_stop = active_led_sign_;
      active_led_owner_.clear();
      active_led_sign_.clear();
      active_led_r_ = 0;
      active_led_g_ = 0;
      active_led_b_ = 0;
      active_led_pattern_ = "off";
      active_led_freq_hz_ = 0.0f;
      active_led_ecu_id_ = 0;
    }
    if (active_display_owner_ == owner_id) {
      cleared_display = true;
      active_display_owner_.clear();
      active_display_title_.clear();
      active_display_message_.clear();
      active_display_expression_.clear();
    }
    if (active_priority_ == priority) {
      active_sign_id_.clear();
      active_priority_ = 3;
    }
    if (send_stop_audio || send_stop_led || cleared_display) {
      multimedia_state_dirty_ = true;
    }
  }

  if (send_stop_audio) {
    social_signs_msgs::msg::AudioSignCommand cmd;
    cmd.header.stamp = this->now();
    cmd.sign_id = audio_to_stop;
    cmd.source_id = owner_id;
    cmd.priority = priority;
    cmd.mode = social_signs_msgs::msg::AudioSignCommand::MODE_STOP;
    audio_cmd_pub_->publish(cmd);
  }

  if (send_stop_led) {
    social_signs_msgs::msg::LedSignCommand led;
    led.header.stamp = this->now();
    led.sign_id = led_to_stop;
    led.source_id = owner_id;
    led.priority = priority;
    led.mode = social_signs_msgs::msg::LedSignCommand::MODE_STOP;
    led.active = false;
    led_cmd_pub_->publish(led);
  }

  if (sqlite_recorder_ && (send_stop_audio || send_stop_led || cleared_display)) {
    SignEventRecord rec;
    rec.timestamp_us = highResEpochMicros();
    rec.tick_index = tick_index_;
    rec.event_type = "release";
    rec.owner_id = owner_id;
    rec.priority = priority;
    rec.sign_id = !led_to_stop.empty() ? led_to_stop : audio_to_stop;
    const int n_ch = (send_stop_audio ? 1 : 0) + (send_stop_led ? 1 : 0) + (cleared_display ? 1 : 0);
    rec.channel = (n_ch > 1) ? "multimodal" :
      (send_stop_audio ? "audio" : (send_stop_led ? "led" : "display"));
    rec.mode = "stop";
    rec.speed_limit_mps = arbiter_ ? arbiter_->effectiveMaxVelMps() : nominal_max_vel_mps_;
    rec.audio_sign = audio_to_stop;
    rec.led_sign = led_to_stop;
    rec.led_pattern = "off";
    sqlite_recorder_->recordSignEvent(rec);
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

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    multimedia_state_dirty_ = true;
  }
  if (sqlite_recorder_) {
    SignEventRecord rec;
    rec.timestamp_us = highResEpochMicros();
    rec.tick_index = tick_index_;
    rec.event_type = "speed_limit";
    rec.owner_id = "sim_arbiter";
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      rec.priority = active_priority_;
      rec.sign_id = active_sign_id_;
      rec.audio_sign = active_audio_sign_;
      rec.led_sign = active_led_sign_;
      rec.led_r = active_led_r_;
      rec.led_g = active_led_g_;
      rec.led_b = active_led_b_;
      rec.led_pattern = active_led_pattern_;
      rec.led_freq_hz = active_led_freq_hz_;
      rec.led_ecu_id = active_led_ecu_id_;
      rec.display_title = active_display_title_;
      rec.display_message = active_display_message_;
      rec.display_expression = active_display_expression_;
    }
    rec.channel = "speed";
    rec.speed_limit_mps = clamped;
    sqlite_recorder_->recordSignEvent(rec);
  }
}

void SocialInterfaceManagerNode::tickOnce()
{
  tick_index_++;
  if (sqlite_recorder_) {
    sqlite_recorder_->setCurrentTick(tick_index_);
  }

  if (world_bridge_) {
    world_bridge_->update(this->now().seconds());
  }

  if (tree_loaded_) {
    if (world_bridge_) {
      auto bb = tree_.rootBlackboard();
      for (const auto & kv : world_bridge_->snapshot()) {
        bb->set<std::string>(kv.first, kv.second);
      }
      if (arbiter_) {
        bb->set<double>("active_speed_limit_mps", arbiter_->effectiveMaxVelMps());
      }
    }
    tree_.tickOnce();
  }

  if (arbiter_) {
    publishSpeedLimit(arbiter_->effectiveMaxVelMps());
  }

  const int64_t ts_us = highResEpochMicros();
  std::map<std::string, std::string> current_bb;
  if (world_bridge_) {
    const auto snap = world_bridge_->snapshot();
    current_bb.insert(snap.begin(), snap.end());
  }
  if (arbiter_) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3) << arbiter_->effectiveMaxVelMps();
    current_bb["active_speed_limit_mps"] = oss.str();
  }

  std::vector<std::pair<std::string, std::string>> bb_deltas;
  const bool is_first_tick = (tick_index_ == 1);
  if (is_first_tick) {
    bb_deltas.reserve(current_bb.size());
    for (const auto & kv : current_bb) {
      bb_deltas.emplace_back(kv.first, kv.second);
    }
  } else {
    for (const auto & kv : current_bb) {
      auto it = last_blackboard_map_.find(kv.first);
      if (it == last_blackboard_map_.end() || it->second != kv.second) {
        bb_deltas.emplace_back(kv.first, kv.second);
      }
    }
  }
  last_blackboard_map_ = current_bb;

  if (sqlite_recorder_ && !bb_deltas.empty()) {
    sqlite_recorder_->recordBlackboardDelta(ts_us, tick_index_, is_first_tick, bb_deltas);
  }

  if (bt_status_logger_ && bt_event_pub_) {
    auto transitions = bt_status_logger_->drainTransitions();
    bool multimedia_dirty = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      multimedia_dirty = multimedia_state_dirty_;
      multimedia_state_dirty_ = false;
    }
    const bool is_keyframe = is_first_tick ||
      (bt_monitor_keyframe_interval_ticks_ > 0 &&
      (tick_index_ % static_cast<uint64_t>(bt_monitor_keyframe_interval_ticks_)) == 0);

    if (is_keyframe || !transitions.empty() || !bb_deltas.empty() || multimedia_dirty) {
      social_signs_msgs::msg::BtEvent ev;
      ev.header.stamp = this->now();
      ev.tick_index = tick_index_;
      ev.timestamp_us = ts_us;
      ev.is_keyframe = is_keyframe;
      ev.transitions = std::move(transitions);

      if (is_keyframe) {
        ev.blackboard_deltas.reserve(current_bb.size());
        for (const auto & kv : current_bb) {
          social_signs_msgs::msg::SocialPredicate pred;
          pred.key = kv.first;
          pred.value = kv.second;
          ev.blackboard_deltas.push_back(std::move(pred));
        }
        auto snap_status = bt_status_logger_->snapshotStatuses();
        ev.snapshot_node_uids = std::move(snap_status.first);
        ev.snapshot_node_statuses = std::move(snap_status.second);
      } else {
        ev.blackboard_deltas.reserve(bb_deltas.size());
        for (const auto & kv : bb_deltas) {
          social_signs_msgs::msg::SocialPredicate pred;
          pred.key = kv.first;
          pred.value = kv.second;
          ev.blackboard_deltas.push_back(std::move(pred));
        }
      }

      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        ev.active_sign_id = active_sign_id_;
        ev.active_priority = active_priority_;
        ev.active_audio_sign = active_audio_sign_;
        ev.active_led_sign = active_led_sign_;
        ev.active_led_r = active_led_r_;
        ev.active_led_g = active_led_g_;
        ev.active_led_b = active_led_b_;
        ev.active_led_pattern = active_led_pattern_;
        ev.active_led_freq_hz = active_led_freq_hz_;
        ev.active_led_ecu_id = active_led_ecu_id_;
        ev.active_display_title = active_display_title_;
        ev.active_display_message = active_display_message_;
        ev.active_display_expression = active_display_expression_;
      }
      ev.active_speed_limit_mps = arbiter_
        ? static_cast<float>(arbiter_->effectiveMaxVelMps())
        : static_cast<float>(nominal_max_vel_mps_);

      bt_event_pub_->publish(ev);
    }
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

