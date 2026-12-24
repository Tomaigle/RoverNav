#include "rover_vehicle/command_manager.hpp"
#include "rover_vehicle/ackermann_model.hpp"
#include "rover_vehicle/timing.hpp"
#include "rover_vehicle/vehicle_state.hpp"
#include <chrono>

namespace rover_vehicle {

CommandManager::CommandManager(MavrosBackend &backend, VehicleStateCache &cache,
                               AckermannParams params, double cmd_timeout_s)
    : backend_(backend), cache_(cache), params_(params),
      cmd_timeout_s_(cmd_timeout_s) {}

void CommandManager::set_command(double speed, double yaw_rate) {
  last_cmd_.set(VehicleCmd{speed, yaw_rate});
}

void CommandManager::update() {
  const Snapshot s = cache_.snapshot();
  if (s.state.mode != "GUIDED" or !s.link_ok) {
    return;
  } else if (!last_cmd_.received or !s.ready() or
             age_s(last_cmd_.time) > cmd_timeout_s_) {
    backend_.send_velocity(0.0, 0.0);
    return;
  } else {
    const auto c =
        limit_cmd(last_cmd_.msg.speed, last_cmd_.msg.yaw_rate, params_);
    backend_.send_velocity(c.speed, c.yaw_rate);
  }
}
} // namespace rover_vehicle
