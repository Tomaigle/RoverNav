#pragma once

#include <chrono>

namespace rover_vehicle {
using SteadyTP = std::chrono::steady_clock::time_point;

template <typename T> struct Stamped {
  T msg{};
  SteadyTP time{};
  bool received{false};

  void set(const T &m) {
    msg = m;
    time = std::chrono::steady_clock::now();
    received = true;
  }
};

inline double age_s(rover_vehicle::SteadyTP t) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t)
      .count();
}
inline bool fresh(double age, double timeout) {
  return age >= 0.0 and age < timeout;
}

template <typename T> double age_of(const Stamped<T> &s, SteadyTP now) {
  return s.received ? std::chrono::duration<double>(now - s.time).count()
                    : -1.0;
}

} // namespace rover_vehicle
