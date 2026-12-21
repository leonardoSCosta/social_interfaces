#ifndef SOCIAL_INTERFACES__SIM__WORLD_STATE_BRIDGE_HPP_
#define SOCIAL_INTERFACES__SIM__WORLD_STATE_BRIDGE_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "people_msgs/msg/people.hpp"
#include "rclcpp/rclcpp.hpp"
#include "social_signs_msgs/msg/social_predicate_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace social_interfaces::sim
{

struct WorldStateConfig
{
  std::string base_frame{"base_footprint"};
  std::string people_topic{"/people"};
  std::string odom_topic{"/odometry/filtered"};
  std::string diagnostics_topic{"/diagnostics"};
  std::string watchdog_lock_topic{"/safety_layer/watchdog_lock"};
  std::string proximity_lock_topic{"/safety_layer/proximity_lock"};
  std::string predicates_topic{"/social_interfaces/sim/predicates"};

  double people_timeout_sec{1.5};
  double corridor_detection_dist_m{8.5};
  double proximity_dist_m{2.5};
  double light_infraction_dist_m{1.2};
  double medium_infraction_dist_m{0.85};
  double grave_infraction_dist_m{0.55};
};

/**
 * @brief Thread-safe predicate store aggregating safety_layer, social_perception,
 *        odometry, and externally injected semantic predicates for the SIM BT.
 */
class WorldStateBridge
{
public:
  explicit WorldStateBridge(
    const rclcpp::Node::SharedPtr & node,
    const WorldStateConfig & config = WorldStateConfig{});

  void update(double now_sec);

  std::optional<std::string> getPredicate(const std::string & key) const;

  void setPredicate(const std::string & key, const std::string & value);

  void setExternalPredicate(const std::string & key, const std::string & value);

  std::unordered_map<std::string, std::string> snapshot() const;

  // Helpers exposed for unit testing / direct status publishing
  bool safetyP0Active() const;
  bool perceptionRuptureP1Active() const;
  bool socialRuptureP1Active() const;

private:
  void onWatchdogLock(const std_msgs::msg::Bool::SharedPtr msg);
  void onProximityLock(const std_msgs::msg::Bool::SharedPtr msg);
  void onDiagnostics(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg);
  void onPeople(const people_msgs::msg::People::SharedPtr msg);
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onExternalPredicates(const social_signs_msgs::msg::SocialPredicateArray::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  WorldStateConfig config_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr watchdog_lock_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr proximity_lock_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  rclcpp::Subscription<people_msgs::msg::People>::SharedPtr people_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<social_signs_msgs::msg::SocialPredicateArray>::SharedPtr predicates_sub_;

  mutable std::mutex mutex_;
  std::unordered_map<std::string, std::string> predicates_;
  std::unordered_map<std::string, std::string> external_overrides_;

  bool watchdog_lock_{false};
  bool proximity_lock_{false};
  bool sensor_failure_{false};
  double robot_speed_{0.0};
  double last_people_rx_sec_{-1.0};
  double min_pedestrian_dist_m_{-1.0};
  bool pedestrian_detected_{false};
};

}  // namespace social_interfaces::sim

#endif  // SOCIAL_INTERFACES__SIM__WORLD_STATE_BRIDGE_HPP_

