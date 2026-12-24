#include <rclcpp/create_publisher.hpp>

#include "rover_vehicle/mavros_backend.hpp"

namespace rover_vehicle {
MavrosBackend::MavrosBackend(rclcpp::Node &node)
    : node_(node),
      sp_pub_(node_.create_publisher<PosT>("/mavros/setpoint_raw/local", 10)) {}

void MavrosBackend::send_velocity(double speed, double yaw_rate) {
  PosT msg{};
  msg.header.stamp = node_.now();
  msg.coordinate_frame = PosT::FRAME_BODY_NED;
  msg.type_mask = kIgnoreMask;
  msg.velocity.x = speed;
  msg.yaw_rate = yaw_rate;
  sp_pub_->publish(msg);
}
} // namespace rover_vehicle
