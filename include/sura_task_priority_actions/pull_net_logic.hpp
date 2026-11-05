#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>

namespace sura_task_priority_actions::pull_net
{
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix64 = Eigen::Matrix<double, 6, 4>;

inline double smoothstep(double u)
{
  u = std::clamp(u, 0.0, 1.0);
  return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

inline Eigen::Vector3d destination(
  const Eigen::Vector3d & start, const Eigen::Quaterniond & rotation,
  const Eigen::Vector3d & body_displacement)
{return start + rotation * body_displacement;}

inline double advance_progress(
  const Eigen::Vector3d & start, const Eigen::Vector3d & end,
  const Eigen::Vector3d & measured, double progress, double next,
  double duration, double lead)
{
  const auto distance = [&](double t) {
      const Eigen::Vector3d reference = start + smoothstep(t / duration) * (end - start);
      return (reference - measured).norm();
    };
  if (distance(next) <= lead) {return next;}
  if (distance(progress) > lead) {return progress;}
  // Clip reference advancement rather than getting stuck when one nominal
  // interpolation step is larger than the entire permitted lead.
  double lo = progress, hi = next;
  for (int i = 0; i < 40; ++i) {
    const double mid = (lo + hi) / 2.0;
    if (distance(mid) <= lead) {lo = mid;} else {hi = mid;}
  }
  return lo;
}

// Base variables are WORLD vx, vy, vz, wz. Twist rows are linear then angular,
// at the wrench frame's origin and expressed in that frame's axes.
inline Matrix64 wrist_jacobian(
  const Eigen::Vector3d & wrist_from_base_world,
  const Eigen::Matrix3d & world_from_wrist)
{
  Matrix64 j = Matrix64::Zero();
  j.topLeftCorner<3, 3>() = world_from_wrist.transpose();
  j.topRightCorner<3, 1>() = world_from_wrist.transpose() *
    Eigen::Vector3d::UnitZ().cross(wrist_from_base_world);
  j.bottomRightCorner<3, 1>() = world_from_wrist.transpose() * Eigen::Vector3d::UnitZ();
  return j;
}

inline Eigen::Vector4d compensate(
  const Matrix64 & j, const Vector6 & wrench, const Vector6 & gains,
  double sign, double damping, double angular_length)
{
  Matrix64 weighted = j;
  weighted.bottomRows<3>() *= angular_length;
  Vector6 desired = -sign * gains.cwiseProduct(wrench);
  desired.tail<3>() *= angular_length;
  const Eigen::Matrix4d normal = weighted.transpose() * weighted +
    damping * damping * Eigen::Matrix4d::Identity();
  return normal.ldlt().solve(weighted.transpose() * desired);
}

inline Eigen::Vector4d limit_velocity(
  Eigen::Vector4d desired, const Eigen::Vector4d & previous, double dt,
  double linear_speed, double angular_speed, double linear_accel, double angular_accel)
{
  const double norm = desired.head<3>().norm();
  if (norm > linear_speed) {desired.head<3>() *= linear_speed / norm;}
  desired(3) = std::clamp(desired(3), -angular_speed, angular_speed);
  Eigen::Vector3d step = desired.head<3>() - previous.head<3>();
  if (step.norm() > linear_accel * dt) {step *= linear_accel * dt / step.norm();}
  desired.head<3>() = previous.head<3>() + step;
  desired(3) = previous(3) + std::clamp(
    desired(3) - previous(3), -angular_accel * dt, angular_accel * dt);
  return desired;
}
}  // namespace sura_task_priority_actions::pull_net
