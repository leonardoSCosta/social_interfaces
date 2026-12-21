#include "social_interfaces/sim/world_state_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <sstream>

namespace social_interfaces::sim
{

namespace
{
std::string formatDouble(double val)
{
  std::ostringstream oss;
  oss.precision(3);
  oss << std::fixed << val;
  return oss.str();
}

std::string boolStr(bool val)
{
  return val ? "true" : "false";
}
}  // namespace

WorldStateBridge::WorldStateBridge(
  const rclcpp::Node::SharedPtr & node,
  const WorldStateConfig & config)
: node_(node), config_(config)
{
  // Seed default deterministic predicates so the BT always reads valid keys.
  predicates_["safety_p0_active"] = "false";
  predicates_["sensor_failure_detected"] = "false";
  predicates_["pedestrian_detected"] = "false";
  predicates_["proximity_active"] = "false";
  predicates_["social_rule_violated"] = "false";
  predicates_["infraction_level"] = "none";
  predicates_["min_pedestrian_distance"] = "99.0";
  predicates_["robot_speed"] = "0.0";
  predicates_["local"] = "open";
  predicates_["corridor_width_m"] = "2.0";
  predicates_["pedestrian_passed"] = "false";
  predicates_["perloc_infraction"] = "none";
  predicates_["perloc_preference"] = "none";
  predicates_["blind_corner_approaching"] = "false";
  predicates_["portal_approaching"] = "false";
  predicates_["portal_restricted"] = "false";
  predicates_["affordance_active"] = "false";
  predicates_["critical_interaction_active"] = "false";
  predicates_["pedestrian_changed_zone"] = "false";

  if (!node_) {
    return;
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  auto sensor_qos = rclcpp::SensorDataQoS();
  auto reliable_qos = rclcpp::QoS(10).reliable();

  watchdog_lock_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    config_.watchdog_lock_topic, reliable_qos,
    std::bind(&WorldStateBridge::onWatchdogLock, this, std::placeholders::_1));

  proximity_lock_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    config_.proximity_lock_topic, reliable_qos,
    std::bind(&WorldStateBridge::onProximityLock, this, std::placeholders::_1));

  diagnostics_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    config_.diagnostics_topic, sensor_qos,
    std::bind(&WorldStateBridge::onDiagnostics, this, std::placeholders::_1));

  people_sub_ = node_->create_subscription<people_msgs::msg::People>(
    config_.people_topic, sensor_qos,
    std::bind(&WorldStateBridge::onPeople, this, std::placeholders::_1));

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    config_.odom_topic, sensor_qos,
    std::bind(&WorldStateBridge::onOdom, this, std::placeholders::_1));

  predicates_sub_ = node_->create_subscription<social_signs_msgs::msg::SocialPredicateArray>(
    config_.predicates_topic, reliable_qos,
    std::bind(&WorldStateBridge::onExternalPredicates, this, std::placeholders::_1));
}

void WorldStateBridge::onWatchdogLock(const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  watchdog_lock_ = msg->data;
}

void WorldStateBridge::onProximityLock(const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  proximity_lock_ = msg->data;
}

void WorldStateBridge::onDiagnostics(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg)
{
  bool failure = false;
  for (const auto & st : msg->status) {
    if (st.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR ||
      st.level == diagnostic_msgs::msg::DiagnosticStatus::STALE)
    {
      // Treat watchdog / sensor errors as perception ruptures (P1).
      failure = true;
      break;
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  sensor_failure_ = failure;
}

void WorldStateBridge::onPeople(const people_msgs::msg::People::SharedPtr msg)
{
  double min_dist = std::numeric_limits<double>::infinity();
  const std::string people_frame = msg->header.frame_id.empty() ? "odom" : msg->header.frame_id;

  double rx = 0.0;
  double ry = 0.0;
  bool have_tf = false;
  if (tf_buffer_) {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        people_frame, config_.base_frame, tf2::TimePointZero);
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
      have_tf = true;
    } catch (const tf2::TransformException &) {
      have_tf = false;
    }
  }

  size_t active_people_count = 0;
  for (const auto & p : msg->people) {
    bool is_detected = true;
    const size_t n_tags = std::min(p.tagnames.size(), p.tags.size());
    for (size_t i = 0; i < n_tags; ++i) {
      if (p.tagnames[i] == "detected" &&
        (p.tags[i] == "false" || p.tags[i] == "0"))
      {
        is_detected = false;
        break;
      }
    }
    if (!is_detected) {
      continue;
    }
    ++active_people_count;
    const double dx = have_tf ? (p.position.x - rx) : p.position.x;
    const double dy = have_tf ? (p.position.y - ry) : p.position.y;
    const double d = std::hypot(dx, dy);
    if (d < min_dist) {
      min_dist = d;
    }
  }

  const double now_sec = node_ ? node_->now().seconds() : 0.0;
  std::lock_guard<std::mutex> lock(mutex_);
  last_people_rx_sec_ = now_sec;
  if (active_people_count > 0 && std::isfinite(min_dist)) {
    pedestrian_detected_ = min_dist <= config_.corridor_detection_dist_m;
    min_pedestrian_dist_m_ = min_dist;
  } else {
    pedestrian_detected_ = false;
    min_pedestrian_dist_m_ = -1.0;
  }
}

void WorldStateBridge::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const double v = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
  std::lock_guard<std::mutex> lock(mutex_);
  robot_speed_ = v;
}

void WorldStateBridge::onExternalPredicates(
  const social_signs_msgs::msg::SocialPredicateArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & p : msg->predicates) {
    if (p.value.empty()) {
      external_overrides_.erase(p.key);
    } else {
      external_overrides_[p.key] = p.value;
      predicates_[p.key] = p.value;
    }
  }
}

void WorldStateBridge::update(double now_sec)
{
  std::lock_guard<std::mutex> lock(mutex_);

  // Expire stale pedestrian tracks.
  if (last_people_rx_sec_ >= 0.0 && (now_sec - last_people_rx_sec_) > config_.people_timeout_sec) {
    pedestrian_detected_ = false;
    min_pedestrian_dist_m_ = -1.0;
  }

  const bool p0 = watchdog_lock_ || proximity_lock_;
  predicates_["safety_p0_active"] = boolStr(p0);
  predicates_["sensor_failure_detected"] = boolStr(sensor_failure_);
  predicates_["robot_speed"] = formatDouble(robot_speed_);

  if (pedestrian_detected_ && min_pedestrian_dist_m_ >= 0.0) {
    predicates_["pedestrian_detected"] = "true";
    predicates_["min_pedestrian_distance"] = formatDouble(min_pedestrian_dist_m_);
    predicates_["proximity_active"] = boolStr(min_pedestrian_dist_m_ <= config_.proximity_dist_m);

    if (min_pedestrian_dist_m_ <= config_.grave_infraction_dist_m) {
      predicates_["social_rule_violated"] = "true";
      predicates_["infraction_level"] = "grave";
    } else if (min_pedestrian_dist_m_ <= config_.medium_infraction_dist_m) {
      predicates_["social_rule_violated"] = "true";
      predicates_["infraction_level"] = "medio";
    } else if (min_pedestrian_dist_m_ <= config_.light_infraction_dist_m) {
      predicates_["social_rule_violated"] = "true";
      predicates_["infraction_level"] = "leve";
    } else {
      predicates_["social_rule_violated"] = "false";
      predicates_["infraction_level"] = "none";
    }
  } else {
    predicates_["pedestrian_detected"] = "false";
    predicates_["min_pedestrian_distance"] = "99.0";
    predicates_["proximity_active"] = "false";
    predicates_["social_rule_violated"] = "false";
    predicates_["infraction_level"] = "none";
  }

  // Apply external semantic overrides on top so tests/semantic maps take precedence.
  for (const auto & kv : external_overrides_) {
    predicates_[kv.first] = kv.second;
  }
}

std::optional<std::string> WorldStateBridge::getPredicate(const std::string & key) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = predicates_.find(key);
  if (it == predicates_.end()) {
    return std::nullopt;
  }
  return it->second;
}

void WorldStateBridge::setPredicate(const std::string & key, const std::string & value)
{
  std::lock_guard<std::mutex> lock(mutex_);
  predicates_[key] = value;
}

void WorldStateBridge::setExternalPredicate(const std::string & key, const std::string & value)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (value.empty()) {
    external_overrides_.erase(key);
  } else {
    external_overrides_[key] = value;
    predicates_[key] = value;
  }
}

std::unordered_map<std::string, std::string> WorldStateBridge::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return predicates_;
}

bool WorldStateBridge::safetyP0Active() const
{
  auto val = getPredicate("safety_p0_active");
  return val.has_value() && *val == "true";
}

bool WorldStateBridge::perceptionRuptureP1Active() const
{
  auto val = getPredicate("sensor_failure_detected");
  return val.has_value() && *val == "true";
}

bool WorldStateBridge::socialRuptureP1Active() const
{
  auto val = getPredicate("social_rule_violated");
  return val.has_value() && *val == "true";
}

}  // namespace social_interfaces::sim

