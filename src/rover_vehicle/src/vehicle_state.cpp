#include "rover_vehicle/vehicle_state.hpp"

namespace {
template <typename T>
double age_of(const rover_vehicle::Stamped<T> &s,
              std::chrono::steady_clock::time_point now) {
  return s.received ? std::chrono::duration<double>(now - s.time).count()
                    : -1.0;
}

bool fresh(double age, double timeout) { return age >= 0.0 and age < timeout; }
} // namespace

namespace rover_vehicle {
VehicleStateCache::VehicleStateCache(Timeouts timeouts) : timeouts_(timeouts) {}

std::optional<MavState> VehicleStateCache::update_state(const MavState &msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::optional<MavState> prev;
  if (state_.received) {
    prev = state_.msg;
  }
  state_.set(msg);
  return prev;
}

void VehicleStateCache::update_odom(const NavOdom &msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  odom_.set(msg);
}

void VehicleStateCache::update_battery(const BatState &msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  battery_.set(msg);
}

Snapshot VehicleStateCache::snapshot() const {
  const auto now = std::chrono::steady_clock::now();
  Snapshot s;

  std::lock_guard<std::mutex> lock(mutex_);
  s.state = state_.msg;
  s.odom = odom_.msg;
  s.battery = battery_.msg;

  s.state_age = age_of(state_, now);
  s.odom_age = age_of(odom_, now);
  s.battery_age = age_of(battery_, now);

  s.link_ok = fresh(s.state_age, timeouts_.state) and s.state.connected;
  s.odom_ok = fresh(s.odom_age, timeouts_.odom);
  s.battery_ok = fresh(s.battery_age, timeouts_.battery);
  return s;
}
} // namespace rover_vehicle
