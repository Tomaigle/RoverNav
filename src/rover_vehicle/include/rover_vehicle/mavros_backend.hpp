#pragma once

#include <cstdint>

#include "rclcpp/publisher.hpp"
#include "rclcpp/rclcpp.hpp" // IWYU pragma: keep

#include "mavros_msgs/msg/position_target.hpp"

namespace rover_vehicle
{
using PosT = mavros_msgs::msg::PositionTarget;

class MavrosBackend {
public:
  explicit MavrosBackend(rclcpp::Node & node);

  void send_velocity(double speed, double yaw_rate);

private:
  static constexpr uint16_t kIgnoreMask =
    PosT::IGNORE_PX | PosT::IGNORE_PY | PosT::IGNORE_PZ | PosT::IGNORE_AFX |
    PosT::IGNORE_AFY | PosT::IGNORE_AFZ | PosT::IGNORE_YAW;

  rclcpp::Node & node_;
  rclcpp::Publisher<PosT>::SharedPtr sp_pub_;
};
} // namespace rover_vehicle
