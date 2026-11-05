#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <Eigen/Geometry>

namespace sura_task_priority_actions::net_wrench
{
// Reduced, tension-only network. Anchors remain fixed in world coordinates.
// Effective branches describe load paths through the mesh, NOT individual twines.
struct Branch
{
  Eigen::Vector3d anchor;
  double rest_length, stiffness, damping;
};

// Nominal intact lattice, using the discretization and mass conventions of
// net_stonefish/core/topology/lattice.cpp and core/net_topology.cpp.
struct Mesh
{
  double width{5}, height{3}, bar{0.015}, opening_deg{90};
  double diameter{0.0025}, density{1140}, modulus{1e9};
  double knot_diameter{0.006}, knot_stiffness{0.05};
  double frame_diameter{0.02}, frame_density{950};
  double lead_spacing{0.5}, lead_mass{1.10}, damping_time{1e-4};
  double load_fraction{1.0}, parallel_paths{1.0};
};

struct MeshProperties
{
  double width, height, mesh_width, mesh_height;
  double twine_length, mass, volume, lead_mass;
};

inline MeshProperties mesh_properties(const Mesh & m)
{
  for (double x : {m.width, m.height, m.bar, m.diameter, m.density, m.modulus,
      m.frame_diameter, m.frame_density, m.lead_spacing, m.parallel_paths})
  {
    if (!std::isfinite(x) || x <= 0) {throw std::invalid_argument("Invalid positive mesh property");}
  }
  for (double x : {m.knot_diameter, m.knot_stiffness, m.lead_mass, m.damping_time}) {
    if (!std::isfinite(x) || x < 0) {throw std::invalid_argument("Invalid nonnegative mesh property");}
  }
  if (!std::isfinite(m.load_fraction) || m.load_fraction < 0 || m.load_fraction > 1 ||
    !std::isfinite(m.opening_deg) || m.opening_deg <= 0 || m.opening_deg >= 180)
  {throw std::invalid_argument("Invalid load fraction or opening angle");}
  const double pi = std::acos(-1.0);
  const double hy = m.bar * std::sin(m.opening_deg * pi / 360);
  const double hz = m.bar * std::cos(m.opening_deg * pi / 360);
  // Bound before rounding so malformed configurations cannot overflow integer conversion.
  if (m.width / (2 * hy) > 1e6 || m.height / (2 * hz) > 1e6) {
    throw std::invalid_argument("Mesh discretization too large");
  }
  const double ni = std::max(2L, 2 * std::lround(m.width / (2 * hy)));
  const double nj = std::max(2L, 2 * std::lround(m.height / (2 * hz)));
  const double width = ni * hy, height = nj * hz;
  if (width / m.lead_spacing > 1e6) {throw std::invalid_argument("Too many lead candidates");}
  const double length = ni * nj * m.bar;
  const double knots = ((ni + 1) * (nj + 1) + 1) / 2;
  const double twine_volume = pi * m.diameter * m.diameter / 4 * length +
    knots * pi * std::pow(m.knot_diameter, 3) / 6;
  const double frame_volume = pi * m.frame_diameter * m.frame_diameter / 4 * 2 * (width + height);
  // Same edge placement tolerance as along_edge; do not count duplicate nodes.
  long previous = -1;
  double leads = 0;
  for (long k = 0; k * m.lead_spacing <= width + hy + 1e-9; ++k) {
    long i = std::lround(k * m.lead_spacing / hy);
    i = std::clamp(i - i % 2, 0L, static_cast<long>(ni));
    if (i + 2 <= ni && std::abs((i + 2) * hy - k * m.lead_spacing) <
      std::abs(i * hy - k * m.lead_spacing)) {i += 2;}
    if (i != previous) {++leads; previous = i;}
    // Spacing much smaller than a cell would only revisit the same nodes.
    if (leads >= ni / 2 + 1) {break;}
  }
  const double lead_mass = leads * m.lead_mass;
  return {width, height, 2 * hy, 2 * hz, length,
    twine_volume * m.density + frame_volume * m.frame_density + lead_mass,
    twine_volume + frame_volume + lead_mass / 11340.0, lead_mass};
}

// Homogenized load path: axial twine stretch and mesh-angle compliance in series.
// Mesh-angle compliance uses the same 8*knot_stiffness/other_diagonal^2 law
// as the simulator; this reduction is not the full network equilibrium.
inline double mesh_path_stiffness(const Mesh & m, double length)
{
  if (!std::isfinite(length) || length <= 0) {throw std::invalid_argument("Invalid load path length");}
  const double pi = std::acos(-1.0);
  const double diagonal = 2 * m.bar * std::sin(m.opening_deg * pi / 360);
  const double other = 2 * m.bar * std::cos(m.opening_deg * pi / 360);
  if (m.knot_stiffness == 0) {return 0;} // Free mesh-angle mechanism in this reduction.
  const double compliance = length / (m.modulus * pi * m.diameter * m.diameter / 4) +
    (length / diagonal) * other * other / (8 * m.knot_stiffness);
  return m.parallel_paths / compliance;
}

struct Parameters
{
  Eigen::Vector3d contact_offset{Eigen::Vector3d::Zero()}; // Tool axes, metres.
  Eigen::Vector3d gravity{0, 0, 9.81}; // world_ned default.
  Eigen::Vector3d current{Eigen::Vector3d::Zero()}; // World, m/s.
  Eigen::Vector3d hydro_axis{0, 1, 0}; // Equivalent twine direction, world axes.
  double mass{0}, volume{0}; // Effective portion supported by this gripper.
  double rho{1000}, cn{1.2}, ct{0.01}, viscosity{1e-6};
  double diameter{0.0025}, hydro_length{0}; // Equivalent exposed cylinder.
};

struct Prediction
{
  Eigen::Vector3d force, torque; // At the associated frame origin/axes; predictors return tool axes.
};

// Full wrench change of frame: translation is the source origin expressed in
// target axes. Moments refer to the TARGET origin after the transformation.
inline Prediction transform_wrench(const Eigen::Isometry3d & target_from_source, const Prediction & source)
{
  const Eigen::Vector3d force = target_from_source.linear() * source.force;
  Prediction result{force, target_from_source.linear() * source.torque +
    target_from_source.translation().cross(force)};
  if (!result.force.allFinite() || !result.torque.allFinite()) {
    throw std::runtime_error("Non-finite transformed wrench");
  }
  return result;
}

// Empirical whole-net pulling response. Distances are TOTAL displacement from
// grasp, not additional travel after the slack interval. Force is magnitude.
struct PullCurve
{
  std::vector<double> distance, force;
  bool extrapolate{true};
};

inline void validate(const PullCurve & curve)
{
  if (curve.distance.size() < 2 || curve.distance.size() != curve.force.size() ||
    curve.distance.front() != 0 || curve.force.front() != 0)
  {throw std::invalid_argument("Pull curve needs matching arrays starting at (0 m, 0 N)");}
  for (size_t i = 0; i < curve.distance.size(); ++i) {
    if (!std::isfinite(curve.distance[i]) || !std::isfinite(curve.force[i]) ||
      curve.distance[i] < 0 || curve.force[i] < 0 ||
      (i > 0 && (curve.distance[i] <= curve.distance[i - 1] || curve.force[i] < curve.force[i - 1])))
    {throw std::invalid_argument("Pull curve distances must increase and forces must not decrease");}
  }
}

// Requires a validated curve. Linear between samples; optional last-slope
// extrapolation is an assumption outside the measured interval.
inline double pulling_force(double distance, const PullCurve & curve)
{
  if (!std::isfinite(distance) || distance < 0) {throw std::invalid_argument("Invalid pull distance");}
  const auto end = curve.distance.size() - 1;
  if (distance >= curve.distance.back() && !curve.extrapolate) {return curve.force.back();}
  const auto next = std::upper_bound(curve.distance.begin(), curve.distance.end(), distance);
  const size_t right = next == curve.distance.end() ? end :
    static_cast<size_t>(next - curve.distance.begin());
  const size_t left = right - 1;
  const double slope = (curve.force[right] - curve.force[left]) /
    (curve.distance[right] - curve.distance[left]);
  const double force = curve.force[left] + slope * (distance - curve.distance[left]);
  if (!std::isfinite(force)) {throw std::runtime_error("Non-finite calibrated pull force");}
  return force;
}

inline Eigen::Vector3d contact(const Eigen::Isometry3d & tool, const Parameters & p)
{return tool * p.contact_offset;}

inline Prediction predict_pull(
  const Eigen::Isometry3d & tool, const Eigen::Vector3d & grasp_contact,
  const Parameters & p, const PullCurve & curve)
{
  const Eigen::Vector3d displacement = contact(tool, p) - grasp_contact;
  const double distance = displacement.norm();
  if (!std::isfinite(distance)) {throw std::runtime_error("Non-finite contact displacement");}
  Eigen::Vector3d world_force = Eigen::Vector3d::Zero();
  if (distance > 0) {world_force = -pulling_force(distance, curve) * (displacement / distance);}
  const Eigen::Vector3d force = tool.linear().transpose() * world_force;
  Prediction result{force, p.contact_offset.cross(force)};
  if (!result.force.allFinite() || !result.torque.allFinite()) {
    throw std::runtime_error("Non-finite calibrated pull wrench");
  }
  return result;
}

inline Eigen::Vector3d force_in_world(
  const Eigen::Isometry3d & tool, const Eigen::Vector3d & velocity,
  const std::vector<Branch> & branches, const Parameters & p)
{
  const Eigen::Vector3d point = contact(tool, p);
  Eigen::Vector3d force = (p.mass - p.rho * p.volume) * p.gravity;
  for (const auto & b : branches) {
    const Eigen::Vector3d delta = b.anchor - point;
    const double length = delta.norm();
    if (length < 1e-9 || length < b.rest_length) {continue;}
    const Eigen::Vector3d direction = delta / length;
    // d(length)/dt = -direction dot contact_velocity. No compressive forces.
    const double tension = std::max(
      0.0, b.stiffness * (length - b.rest_length) - b.damping * direction.dot(velocity));
    force += tension * direction;
  }
  // Same cylinder Morison law and Reynolds correction as
  // net_stonefish/include/stonefish_net/core/hydro.hpp (morison_force).
  // The exposed equivalent cylinder moves with the grasped patch. No fluid solver.
  const Eigen::Vector3d relative = p.current - velocity;
  const Eigen::Vector3d tangent = relative.dot(p.hydro_axis) * p.hydro_axis;
  const Eigen::Vector3d normal = relative - tangent;
  const double re = std::max(1.0, normal.norm() * p.diameter / std::max(p.viscosity, 1e-30));
  const double cn = p.viscosity > 0 ? 1.0 + 10.0 / std::cbrt(re * re) : p.cn;
  force += 0.5 * p.rho * p.diameter * p.hydro_length *
    (cn * normal.norm() * normal + p.ct * std::acos(-1.0) * tangent.norm() * tangent);
  if (!force.allFinite()) {throw std::runtime_error("Non-finite physical model force");}
  return force;
}

inline Prediction predict(
  const Eigen::Isometry3d & tool, const Eigen::Vector3d & velocity,
  const std::vector<Branch> & branches, const Parameters & p,
  const Eigen::Vector3d & reference_force_world = Eigen::Vector3d::Zero())
{
  // Compare contact forces in world axes BEFORE rotating into the current tool.
  // Constant weight/current at capture must not become an apparent pulling load
  // when the tool changes orientation. Both forces act at the contact, so the
  // incremental moment at the current tool origin is offset x incremental force.
  const Eigen::Vector3d force = force_in_world(tool, velocity, branches, p) - reference_force_world;
  const Eigen::Vector3d local_force = tool.linear().transpose() * force;
  Prediction result{local_force, p.contact_offset.cross(local_force)};
  if (!result.force.allFinite() || !result.torque.allFinite()) {
    throw std::runtime_error("Non-finite physical model output");
  }
  return result;
}
}  // namespace sura_task_priority_actions::net_wrench
