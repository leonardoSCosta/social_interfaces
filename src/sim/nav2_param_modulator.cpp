#include "social_interfaces/sim/nav2_param_modulator.hpp"

#include <chrono>

namespace social_interfaces::sim
{

Nav2ParamModulator::Nav2ParamModulator(
  const rclcpp::Node::SharedPtr & node,
  bool enabled,
  const std::string & local_costmap_node,
  const std::string & controller_node)
: node_(node),
  enabled_(enabled),
  local_costmap_node_(local_costmap_node),
  controller_node_(controller_node)
{
  if (node_ && enabled_) {
    costmap_client_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, local_costmap_node_);
    controller_client_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, controller_node_);
  }
}

void Nav2ParamModulator::sendIfReady(
  const std::shared_ptr<rclcpp::AsyncParametersClient> & client,
  const std::string & node_name,
  const std::vector<rclcpp::Parameter> & params)
{
  if (!client || params.empty()) {
    return;
  }
  if (!client->service_is_ready()) {
    RCLCPP_DEBUG(
      node_->get_logger(),
      "Nav2ParamModulator: parameter service for '%s' not ready; skipping dynamic update",
      node_name.c_str());
    return;
  }
  client->set_parameters(params);
}

void Nav2ParamModulator::applyPerlocEffect(const std::string & key, const std::string & value)
{
  if (!enabled_ || !node_) {
    return;
  }

  // Debounce identical updates to avoid spamming Nav2 parameter services at BT tick rate.
  const auto it = last_sent_.find(key);
  if (it != last_sent_.end() && it->second == value) {
    return;
  }
  last_sent_[key] = value;

  if (key == "infraction") {
    if (value == "grave") {
      sendIfReady(
        costmap_client_, local_costmap_node_,
        {
          rclcpp::Parameter("social_layer.context_scale_factor", 1.5),
          rclcpp::Parameter("social_layer.intimate_radius", 0.60),
        });
      sendIfReady(
        controller_client_, controller_node_,
        {
          rclcpp::Parameter("FollowPath.SocialPeopleCritic.enable_social_momentum", true),
          rclcpp::Parameter("FollowPath.SocialPeopleCritic.sm_cost_weight", 10.0),
        });
    } else if (value == "medio") {
      sendIfReady(
        costmap_client_, local_costmap_node_,
        {
          rclcpp::Parameter("social_layer.context_scale_factor", 1.25),
          rclcpp::Parameter("social_layer.intimate_radius", 0.50),
        });
      sendIfReady(
        controller_client_, controller_node_,
        {
          rclcpp::Parameter("FollowPath.SocialPeopleCritic.enable_social_momentum", true),
          rclcpp::Parameter("FollowPath.SocialPeopleCritic.sm_cost_weight", 8.0),
        });
    } else if (value == "leve") {
      sendIfReady(
        costmap_client_, local_costmap_node_,
        {
          rclcpp::Parameter("social_layer.context_scale_factor", 1.10),
          rclcpp::Parameter("social_layer.intimate_radius", 0.45),
        });
    } else {
      sendIfReady(
        costmap_client_, local_costmap_node_,
        {
          rclcpp::Parameter("social_layer.context_scale_factor", 1.0),
          rclcpp::Parameter("social_layer.intimate_radius", 0.45),
        });
      sendIfReady(
        controller_client_, controller_node_,
        {
          rclcpp::Parameter("FollowPath.SocialPeopleCritic.enable_social_momentum", true),
          rclcpp::Parameter("FollowPath.SocialPeopleCritic.sm_cost_weight", 6.0),
        });
    }
  } else if (key == "preference") {
    if (value == "robot") {
      sendIfReady(
        controller_client_, controller_node_,
        {rclcpp::Parameter("FollowPath.SocialPeopleCritic.sm_cost_weight", 4.0)});
    } else if (value == "human") {
      sendIfReady(
        controller_client_, controller_node_,
        {rclcpp::Parameter("FollowPath.SocialPeopleCritic.sm_cost_weight", 9.0)});
    }
  }
}

}  // namespace social_interfaces::sim

