#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mission_controller");

  RCLCPP_INFO(node->get_logger(), "Mission controller started");

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}
