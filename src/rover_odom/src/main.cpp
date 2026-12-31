#include "rover_odom/odom_node.hpp"
#include <rclcpp/executors.hpp>
#include <rclcpp/utilities.hpp>

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_odom::OdomNode>());
  rclcpp::shutdown();
  return 0;
}
