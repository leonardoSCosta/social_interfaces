#ifndef SOCIAL_INTERFACES__SIM__NAV2_PARAM_MODULATOR_HPP_
#define SOCIAL_INTERFACES__SIM__NAV2_PARAM_MODULATOR_HPP_

#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"

namespace social_interfaces::sim
{

/**
 * @brief Non-blocking async parameter modulator for perloc effects on Nav2.
 *
 * Modulates:
 *   - local_costmap: social_layer.context_scale_factor, social_layer.intimate_radius
 *   - controller_server: FollowPath.SocialPeopleCritic.enable_social_momentum,
 *                        FollowPath.SocialPeopleCritic.sm_cost_weight
 */
class Nav2ParamModulator
{
public:
  explicit Nav2ParamModulator(
    const rclcpp::Node::SharedPtr & node,
    bool enabled = true,
    const std::string & local_costmap_node = "/local_costmap/local_costmap",
    const std::string & controller_node = "/controller_server");

  void applyPerlocEffect(const std::string & key, const std::string & value);

private:
  void sendIfReady(
    const std::shared_ptr<rclcpp::AsyncParametersClient> & client,
    const std::string & node_name,
    const std::vector<rclcpp::Parameter> & params);

  rclcpp::Node::SharedPtr node_;
  bool enabled_{true};
  std::string local_costmap_node_;
  std::string controller_node_;
  std::shared_ptr<rclcpp::AsyncParametersClient> costmap_client_;
  std::shared_ptr<rclcpp::AsyncParametersClient> controller_client_;
  std::unordered_map<std::string, std::string> last_sent_;
};

}  // namespace social_interfaces::sim

#endif  // SOCIAL_INTERFACES__SIM__NAV2_PARAM_MODULATOR_HPP_

