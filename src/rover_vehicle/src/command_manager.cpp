#include <tuple>

#include "rclcpp/rclcpp.hpp" // IWYU pragma: keep
#include <rclcpp/logging.hpp>
#include "rover_vehicle/command_manager.hpp"
#include "rover_interfaces/msg/vehicle_state.hpp"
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
  cmd_timeout_(cmd_timeout_s), logger_(logger), clock_(clock) {}

void CommandManager::set_command(double speed, double yaw_rate)
{
  last_cmd_.set(VehicleCmd{speed, yaw_rate});
}

void CommandManager::update()
{
  const Snapshot s = cache_.snapshot();
  status_ = CmdStatus{};
  status_.active = last_cmd_.received and age_s(last_cmd_.time) <= cmd_timeout_;

  if (status_.active and s.blocker() == rover_interfaces::msg::VehicleState::OK) {
    std::tie (status_.sent, status_.limited) = limit_cmd(last_cmd_.msg.speed,
        last_cmd_.msg.yaw_rate, params_);
  } else if (status_.active) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "cmd_vel ignored: blocker %s",
        blocker_name(s.blocker()));
  }
  backend_.send_velocity(status_.sent.speed, status_.sent.yaw_rate);
}
} // namespace rover_vehicle
