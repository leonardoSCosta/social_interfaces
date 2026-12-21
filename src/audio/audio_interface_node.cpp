#include "social_interfaces/audio/audio_interface_node.hpp"

#include <algorithm>
#include <chrono>
#include <functional>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace social_interfaces::audio
{

namespace
{
PlaybackMode toPlaybackMode(uint8_t msg_mode)
{
  switch (msg_mode) {
    case social_signs_msgs::msg::AudioSignCommand::MODE_PERIODIC:
      return PlaybackMode::kPeriodic;
    case social_signs_msgs::msg::AudioSignCommand::MODE_LOOP:
      return PlaybackMode::kLoop;
    case social_signs_msgs::msg::AudioSignCommand::MODE_STOP:
      return PlaybackMode::kStop;
    case social_signs_msgs::msg::AudioSignCommand::MODE_ONE_SHOT:
    default:
      return PlaybackMode::kOneShot;
  }
}

uint8_t toMsgMode(PlaybackMode mode)
{
  switch (mode) {
    case PlaybackMode::kPeriodic:
      return social_signs_msgs::msg::AudioSignCommand::MODE_PERIODIC;
    case PlaybackMode::kLoop:
      return social_signs_msgs::msg::AudioSignCommand::MODE_LOOP;
    case PlaybackMode::kStop:
      return social_signs_msgs::msg::AudioSignCommand::MODE_STOP;
    case PlaybackMode::kOneShot:
    default:
      return social_signs_msgs::msg::AudioSignCommand::MODE_ONE_SHOT;
  }
}
}  // namespace

AudioInterfaceNode::AudioInterfaceNode(
  const rclcpp::NodeOptions & options,
  std::unique_ptr<IAudioBackend> backend)
: Node("audio_interface_node", options)
{
  std::string default_share;
  try {
    default_share = ament_index_cpp::get_package_share_directory("social_interfaces");
  } catch (const std::exception &) {
    default_share = "";
  }

  const std::string default_catalog = default_share.empty()
    ? ""
    : default_share + "/config/audio_catalog.yaml";
  const std::string default_sounds_dir = default_share.empty()
    ? ""
    : default_share + "/sounds/compiled";

  const std::string catalog_file = this->declare_parameter<std::string>(
    "catalog_file", default_catalog);
  const std::string sounds_dir = this->declare_parameter<std::string>(
    "sounds_dir", default_sounds_dir);
  audio_driver_ = this->declare_parameter<std::string>("audio_driver", "auto");
  master_volume_ = std::clamp(this->declare_parameter<double>("master_volume", 0.85), 0.0, 1.0);
  release_device_on_idle_ = this->declare_parameter<bool>("release_device_on_idle", false);
  const double tick_rate_hz = this->declare_parameter<double>("tick_rate_hz", 20.0);

  if (backend) {
    backend_ = std::move(backend);
  } else {
    auto sdl = std::make_unique<SdlMixerAudioBackend>();
    sdl->setReleaseOnIdle(release_device_on_idle_);
    backend_ = std::move(sdl);
  }

  std::string err;
  if (!backend_->initialize(audio_driver_, &err)) {
    RCLCPP_ERROR(
      this->get_logger(), "Failed to initialize audio backend (driver='%s'): %s",
      audio_driver_.c_str(), err.c_str());
  } else {
    backend_->setMasterVolume(master_volume_);
    RCLCPP_INFO(
      this->get_logger(),
      "Audio backend initialized with non-exclusive driver='%s' (requested='%s', release_on_idle=%s)",
      backend_->activeDriver().c_str(),
      audio_driver_.c_str(),
      release_device_on_idle_ ? "true" : "false");
  }

  if (!catalog_file.empty()) {
    if (!catalog_.loadFromFile(catalog_file, sounds_dir, &err)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load audio catalog: %s", err.c_str());
    } else {
      size_t loaded_count = 0;
      for (const auto & kv : catalog_.entries()) {
        std::string load_err;
        if (backend_->preload(kv.first, kv.second.file_path, &load_err)) {
          loaded_count++;
        } else {
          RCLCPP_WARN(
            this->get_logger(), "Could not preload sound '%s' (%s): %s",
            kv.first.c_str(), kv.second.file_path.c_str(), load_err.c_str());
        }
      }
      RCLCPP_INFO(
        this->get_logger(), "Loaded %zu / %zu audio signs from %s",
        loaded_count, catalog_.entries().size(), catalog_file.c_str());
    }
  }

  arbiter_ = std::make_unique<AudioArbiter>(catalog_, *backend_);

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&AudioInterfaceNode::onParametersSet, this, std::placeholders::_1));

  status_pub_ = this->create_publisher<social_signs_msgs::msg::MediaChannelStatus>(
    "/social_interfaces/audio/status", rclcpp::QoS(10));

  cmd_sub_ = this->create_subscription<social_signs_msgs::msg::AudioSignCommand>(
    "/social_interfaces/audio/command",
    rclcpp::QoS(10).reliable(),
    std::bind(&AudioInterfaceNode::onCommand, this, std::placeholders::_1));

  action_server_ = rclcpp_action::create_server<PlayAudioSign>(
    this,
    "/social_interfaces/audio/play_sign",
    std::bind(&AudioInterfaceNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&AudioInterfaceNode::handleCancel, this, std::placeholders::_1),
    std::bind(&AudioInterfaceNode::handleAccepted, this, std::placeholders::_1));

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, tick_rate_hz));
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&AudioInterfaceNode::onTimer, this));
}

AudioInterfaceNode::~AudioInterfaceNode()
{
  if (backend_) {
    backend_->shutdown();
  }
}

std::string AudioInterfaceNode::activeAudioDriver() const
{
  return backend_ ? backend_->activeDriver() : "none";
}

double AudioInterfaceNode::nowSec() const
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

rcl_interfaces::msg::SetParametersResult AudioInterfaceNode::onParametersSet(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & p : params) {
    if (p.get_name() == "master_volume") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
        p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER)
      {
        result.successful = false;
        result.reason = "master_volume must be numeric in [0.0, 1.0]";
        return result;
      }
      master_volume_ = std::clamp(p.as_double(), 0.0, 1.0);
      if (backend_) {
        backend_->setMasterVolume(master_volume_);
      }
    }
  }
  return result;
}

void AudioInterfaceNode::onCommand(
  const social_signs_msgs::msg::AudioSignCommand::SharedPtr msg)
{
  std::optional<AudioEvent> displaced;
  const double now = nowSec();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    AudioRequest req;
    req.sign_id = msg->sign_id;
    req.source_id = msg->source_id;
    req.priority = msg->priority;
    req.mode = toPlaybackMode(msg->mode);
    req.period_sec = msg->period_sec;
    req.volume = msg->volume;
    req.max_duration_sec = msg->max_duration_sec;
    req.request_id = next_request_id_++;

    const auto decision = arbiter_->submit(req, now, &displaced);
    if (decision == AudioDecision::kRejectedLowerPriority) {
      RCLCPP_DEBUG(
        this->get_logger(),
        "Rejected audio command '%s' (P%u) because '%s' (P%u) is active",
        msg->sign_id.c_str(), msg->priority,
        arbiter_->activeState().sign_id.c_str(),
        arbiter_->activeState().priority);
    } else if (decision == AudioDecision::kRejectedUnknownSign) {
      RCLCPP_WARN(
        this->get_logger(), "Unknown or unloaded audio sign_id: '%s'", msg->sign_id.c_str());
    }
  }

  if (displaced.has_value()) {
    finishGoal(
      displaced->request_id,
      false,
      displaced->preempted,
      displaced->preempted ? "Preempted by higher-priority audio command" : "Stopped by command",
      displaced->total_duration_sec);
  }
  publishStatus(now);
}

rclcpp_action::GoalResponse AudioInterfaceNode::handleGoal(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const PlayAudioSign::Goal> goal)
{
  if (goal->command.mode != social_signs_msgs::msg::AudioSignCommand::MODE_STOP &&
    catalog_.find(goal->command.sign_id) == nullptr)
  {
    RCLCPP_WARN(
      this->get_logger(), "Rejecting PlayAudioSign goal: unknown sign_id '%s'",
      goal->command.sign_id.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (arbiter_->isActive() && goal->command.priority > arbiter_->activeState().priority &&
    goal->command.mode != social_signs_msgs::msg::AudioSignCommand::MODE_STOP)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Rejecting PlayAudioSign goal '%s' (P%u): lower priority than active '%s' (P%u)",
      goal->command.sign_id.c_str(), goal->command.priority,
      arbiter_->activeState().sign_id.c_str(), arbiter_->activeState().priority);
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse AudioInterfaceNode::handleCancel(
  const std::shared_ptr<GoalHandlePlayAudioSign> goal_handle)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (goal_handle == active_goal_handle_) {
    arbiter_->cancelByRequestId(active_goal_request_id_, nowSec());
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

void AudioInterfaceNode::handleAccepted(
  const std::shared_ptr<GoalHandlePlayAudioSign> goal_handle)
{
  std::optional<AudioEvent> displaced;
  const double now = nowSec();
  uint64_t req_id = 0;
  AudioDecision decision = AudioDecision::kRejectedUnknownSign;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & cmd = goal_handle->get_goal()->command;
    req_id = next_request_id_++;

    AudioRequest req;
    req.sign_id = cmd.sign_id;
    req.source_id = cmd.source_id;
    req.priority = cmd.priority;
    req.mode = toPlaybackMode(cmd.mode);
    req.period_sec = cmd.period_sec;
    req.volume = cmd.volume;
    req.max_duration_sec = cmd.max_duration_sec;
    req.request_id = req_id;

    decision = arbiter_->submit(req, now, &displaced);
    if (decision == AudioDecision::kAccepted ||
      decision == AudioDecision::kPreemptedAndAccepted)
    {
      active_goal_handle_ = goal_handle;
      active_goal_request_id_ = req_id;
    }
  }

  if (displaced.has_value()) {
    finishGoal(
      displaced->request_id,
      false,
      displaced->preempted,
      displaced->preempted ? "Preempted by higher-priority audio goal" : "Stopped by command",
      displaced->total_duration_sec);
  }

  if (decision == AudioDecision::kStopped || decision == AudioDecision::kIgnoredStop) {
    auto result = std::make_shared<PlayAudioSign::Result>();
    result->success = true;
    result->preempted = false;
    result->message = "Audio stopped";
    result->total_duration_sec = 0.0f;
    goal_handle->succeed(result);
  } else if (decision == AudioDecision::kRejectedLowerPriority ||
    decision == AudioDecision::kRejectedUnknownSign)
  {
    auto result = std::make_shared<PlayAudioSign::Result>();
    result->success = false;
    result->preempted = false;
    result->message = (decision == AudioDecision::kRejectedLowerPriority)
      ? "Rejected due to lower priority"
      : "Unknown or unloaded audio sign";
    result->total_duration_sec = 0.0f;
    goal_handle->abort(result);
  }

  publishStatus(now);
}

void AudioInterfaceNode::finishGoal(
  uint64_t request_id,
  bool success,
  bool preempted,
  const std::string & message,
  double total_duration_sec)
{
  std::shared_ptr<GoalHandlePlayAudioSign> handle;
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

  auto result = std::make_shared<PlayAudioSign::Result>();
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

void AudioInterfaceNode::onTimer()
{
  const double now = nowSec();
  std::optional<AudioEvent> completed;
  std::shared_ptr<GoalHandlePlayAudioSign> fb_handle;
  PlayAudioSign::Feedback feedback;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    completed = arbiter_->update(now);

    if (active_goal_handle_ && active_goal_handle_->is_active()) {
      const auto & st = arbiter_->activeState();
      if (st.active && st.request_id == active_goal_request_id_) {
        fb_handle = active_goal_handle_;
        feedback.play_count = st.play_count;
        feedback.elapsed_sec = static_cast<float>(std::max(0.0, now - st.started_at_sec));
        feedback.currently_playing = backend_->isPlaying();
      }
    }
  }

  if (fb_handle) {
    fb_handle->publish_feedback(std::make_shared<PlayAudioSign::Feedback>(feedback));
  }

  if (completed.has_value()) {
    finishGoal(
      completed->request_id,
      completed->completed,
      completed->preempted,
      completed->completed ? "Playback completed" : "Playback ended",
      completed->total_duration_sec);
  }

  publishStatus(now);
}

void AudioInterfaceNode::publishStatus(double now_sec)
{
  social_signs_msgs::msg::MediaChannelStatus msg;
  msg.header.stamp = this->now();
  msg.channel_name = "audio";

  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & st = arbiter_->activeState();
    msg.active = st.active;
    msg.active_sign_id = st.sign_id;
    msg.active_source_id = st.source_id;
    msg.active_priority = st.priority;
    msg.active_mode = toMsgMode(st.mode);
    msg.elapsed_sec = st.active
      ? static_cast<float>(std::max(0.0, now_sec - st.started_at_sec))
      : 0.0f;
  }

  status_pub_->publish(msg);
}

}  // namespace social_interfaces::audio

