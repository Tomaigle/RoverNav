#pragma once

#include "rover_vehicle/ackermann_model.hpp"
#include "rover_vehicle/mavros_backend.hpp"
#include "rover_vehicle/timing.hpp"
#include "rover_vehicle/vehicle_state.hpp"

namespace rover_vehicle
{
struct CmdStatus
{
  bool active{false};
  bool limited{false};
  VehicleCmd sent{};
};

class CommandManager {
public:
  CommandManager(
    MavrosBackend & backend, VehicleStateCache & cache,
    AckermannParams params, double cmd_timeout_s, rclcpp::Logger logger,
    rclcpp::Clock::SharedPtr clock);

  void set_command(double speed, double yaw_rate);
  void update();
  const CmdStatus & status() const {return status_;}

private:
  MavrosBackend & backend_;
  VehicleStateCache & cache_;
  AckermannParams params_;
  double cmd_timeout_s_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;

  CmdStatus status_;
  Stamped<VehicleCmd> last_cmd_{};
};
} // namespace rover_vehicle
