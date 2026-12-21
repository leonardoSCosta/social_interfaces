#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "social_interfaces/sim/social_interface_manager_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<social_interfaces::sim::SocialInterfaceManagerNode>();
  node->initialize();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

