#include "rclcpp/rclcpp.hpp"
#include <rclcpp/logging.hpp>
#include "rover_vehicle/command_manager.hpp"
#include "rover_vehicle/ackermann_model.hpp"
#include "rover_vehicle/timing.hpp"
#include "rover_vehicle/vehicle_state.hpp"

namespace rover_vehicle
{

CommandManager::CommandManager(
  MavrosBackend & backend, VehicleStateCache & cache,
  AckermannParams params, double cmd_timeout_s, rclcpp::Logger logger,
  rclcpp::Clock::SharedPtr clock)
: backend_(backend), cache_(cache), params_(params),
  cmd_timeout_s_(cmd_timeout_s), logger_(logger), clock_(clock) {}

void CommandManager::set_command(double speed, double yaw_rate)
{
  last_cmd_.set(VehicleCmd{speed, yaw_rate});
}

void CommandManager::update()
{
  const Snapshot s = cache_.snapshot();
  const bool fresh = last_cmd_.received && age_s(last_cmd_.time) <= cmd_timeout_s_;

  if (fresh) {

    if (!s.link_ok) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "cmd_vel ignored: no FC link");
    } else if (s.state.mode != "GUIDED") {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "cmd_vel ignored: mode is not GUIDED");
    } else if (!s.state.armed) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "cmd_vel ignored: not armed");
    }
  }

  if (!fresh || !s.ready()) {
    backend_.send_velocity(0.0, 0.0);
    return;
  }

  const auto c = limit_cmd(last_cmd_.msg.speed, last_cmd_.msg.yaw_rate, params_);
  backend_.send_velocity(c.speed, c.yaw_rate);
}
} // namespace rover_vehicle
