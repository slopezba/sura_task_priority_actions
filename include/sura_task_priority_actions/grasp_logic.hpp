#ifndef SURA_TASK_PRIORITY_ACTIONS__GRASP_LOGIC_HPP_
#define SURA_TASK_PRIORITY_ACTIONS__GRASP_LOGIC_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <geometry_msgs/msg/pose.hpp>

namespace sura_task_priority_actions
{
inline bool positive_finite(double value) {return std::isfinite(value) && value > 0.0;}

inline bool normalize_pose(geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  auto & q = pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
  {return false;}
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-12) {return false;}
  q.x /= norm; q.y /= norm; q.z /= norm; q.w /= norm;
  return true;
}

struct PoseError
{
  double position;
  double orientation;
};

// Inputs must have finite positions and normalized quaternions.
inline PoseError pose_error(
  const geometry_msgs::msg::Pose & target, const geometry_msgs::msg::Pose & measured)
{
  const auto & a = target.orientation;
  const auto & b = measured.orientation;
  const double dot = std::clamp(std::abs(a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w), 0.0, 1.0);
  return {std::hypot(target.position.x - measured.position.x,
      target.position.y - measured.position.y, target.position.z - measured.position.z),
    2.0 * std::acos(dot)};
}

inline bool within(const PoseError & error, double position, double orientation)
{
  return std::isfinite(error.position) && std::isfinite(error.orientation) &&
         error.position <= position && error.orientation <= orientation;
}

class ConvergenceMonitor
{
public:
  void reset() {since_.reset();}
  bool update(
    const PoseError & error, double position, double orientation, bool acknowledged,
    double now, double settle_time)
  {
    if (!within(error, position, orientation)) {reset(); return false;}
    // A transient acknowledgement gap during tracking does not restart a stable
    // interval, but it can neither start one nor allow success.
    if (!acknowledged) {return false;}
    if (!since_) {since_ = now;}
    return now - *since_ >= settle_time;
  }
  bool settling() const {return since_.has_value();}
private:
  std::optional<double> since_;
};
}  // namespace sura_task_priority_actions
#endif
