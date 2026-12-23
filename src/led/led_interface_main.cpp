#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "social_interfaces/led/led_interface_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<social_interfaces::led::LedInterfaceNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

