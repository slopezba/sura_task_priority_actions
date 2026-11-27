#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Geometry>
#include "sura_task_priority_actions/pull_net_logic.hpp"

namespace sura_task_priority_actions::net_pull_admittance
{
using pull_net::Vector6;

// T_destination_source includes the source origin expressed in destination axes.
inline Vector6 transform_wrench(const Eigen::Isometry3d & destination_from_source,
  const Vector6 & wrench)
{
  Vector6 transformed;
  transformed.head<3>() = destination_from_source.linear() * wrench.head<3>();
  transformed.tail<3>() = destination_from_source.linear() * wrench.tail<3>() +
    destination_from_source.translation().cross(transformed.head<3>());
  return transformed;
}

inline Eigen::Vector4d controlled_error(const pull_net::Matrix64 & jacobian,
  const Vector6 & measured, const Vector6 & desired)
{return jacobian.transpose() * (measured - desired);}

inline Vector6 enabled_wrench_error(const Vector6 & error, const Vector6 & gains)
{
  Vector6 enabled = error;
  for (Eigen::Index i = 0; i < enabled.size(); ++i) {
    if (gains(i) == 0.0) {enabled(i) = 0.0;}
  }
  return enabled;
}

inline Eigen::Vector4d reference_velocity(const pull_net::Matrix64 & jacobian,
  const Vector6 & error, const Vector6 & gains)
{return jacobian.transpose() * gains.cwiseProduct(error);}

inline bool within_tolerance(const Eigen::Vector4d & error, const Eigen::Vector4d & tolerance)
{return error.allFinite() && (error.cwiseAbs().array() <= tolerance.array()).all();}

inline Eigen::Vector3d integrate_position(const Eigen::Vector3d & reference,
  const Eigen::Vector3d & measured, const Eigen::Vector3d & velocity, double dt, double lead)
{
  Eigen::Vector3d next = reference + dt * velocity;
  const Eigen::Vector3d error = next - measured;
  if (error.norm() > lead) {next = measured + error * (lead / error.norm());}
  return next;
}

inline double integrate_yaw(double reference, double measured, double velocity,
  double dt, double lead)
{
  const double next = reference + dt * velocity;
  const double error = std::remainder(next - measured, 2.0 * std::acos(-1.0));
  return measured + std::clamp(error, -lead, lead);
}
}  // namespace sura_task_priority_actions::net_pull_admittance
