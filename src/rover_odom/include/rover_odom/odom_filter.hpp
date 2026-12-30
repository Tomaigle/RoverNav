#pragma once
#include <optional>

namespace rover_odom
{

struct Sample
{
  double stamp_s{0.0};
  double x{0.0}, y{0.0}, z{0.0};
  double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};
  double vx{0.0}, vy{0.0}, vz{0.0};
  double wx{0.0}, wy{0.0}, wz{0.0};
};

enum class Reject { None, NotFinite, BadQuat, OldStamp, TooOld };

struct Config
{
  double max_age_s{0.5};
  double quat_tol{0.01};
  double restart_gap_s{1.0};
};

struct Result
{
  Reject reject{Reject::None};
  Sample sample{};
  bool ok() const {return reject == Reject::None;}
};

class OdomFilter {
public:
  explicit OdomFilter(const Config & config);
  Result update(const Sample & in, double now_s);

private:
  Config config_;
  std::optional<double> last_stamp_s_;
};

}  // namespace rover_odom
