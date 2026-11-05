#include <gtest/gtest.h>
#include "sura_task_priority_actions/net_wrench_model.hpp"

namespace model = sura_task_priority_actions::net_wrench;

TEST(NetWrenchModel, ToolToEeBaseRotatesForceAndTransportsMoment)
{
  Eigen::Isometry3d ee_from_tool = Eigen::Isometry3d::Identity();
  ee_from_tool.linear() = Eigen::AngleAxisd(-std::acos(-1.0) / 2,
    Eigen::Vector3d::UnitY()).toRotationMatrix();
  ee_from_tool.translation() = Eigen::Vector3d(0, 0, 0.04);
  const model::Prediction at_tool{Eigen::Vector3d(2, 3, 0), Eigen::Vector3d::Zero()};
  const auto at_ee = model::transform_wrench(ee_from_tool, at_tool);
  EXPECT_NEAR(at_ee.force.x(), 0, 1e-12);
  EXPECT_NEAR(at_ee.force.y(), 3, 1e-12);
  EXPECT_NEAR(at_ee.force.z(), 2, 1e-12);
  EXPECT_NEAR(at_ee.torque.x(), -0.12, 1e-12);
  EXPECT_NEAR(at_ee.torque.y(), 0, 1e-12);
  EXPECT_NEAR(at_ee.torque.z(), 0, 1e-12);
  const auto restored = model::transform_wrench(ee_from_tool.inverse(), at_ee);
  EXPECT_TRUE(restored.force.isApprox(at_tool.force, 1e-12));
  EXPECT_NEAR(restored.torque.norm(), 0, 1e-12);
}

TEST(NetWrenchModel, MeasuredPullCurveIncludesSlackAndIncreasingStiffness)
{
  const model::PullCurve curve{{0, 0.055, 0.2, 0.4, 0.6}, {0, 0, 7, 17, 35}, true};
  model::validate(curve);
  EXPECT_EQ(model::pulling_force(0, curve), 0);
  EXPECT_EQ(model::pulling_force(0.05, curve), 0);
  EXPECT_EQ(model::pulling_force(0.055, curve), 0);
  EXPECT_NEAR(model::pulling_force(0.2, curve), 7, 1e-12);
  EXPECT_NEAR(model::pulling_force(0.3, curve), 12, 1e-12);
  EXPECT_NEAR(model::pulling_force(0.4, curve), 17, 1e-12);
  EXPECT_NEAR(model::pulling_force(0.5, curve), 26, 1e-12);
  EXPECT_NEAR(model::pulling_force(0.6, curve), 35, 1e-12);
  EXPECT_NEAR(model::pulling_force(0.8, curve), 53, 1e-12);
  auto clamped = curve; clamped.extrapolate = false;
  EXPECT_EQ(model::pulling_force(0.8, clamped), 35);
}

TEST(NetWrenchModel, CalibratedPullHasRestoringSignCorrectAxesAndOffsetMoment)
{
  const model::PullCurve curve{{0, 0.055, 0.2, 0.4, 0.6}, {0, 0, 7, 17, 35}, true};
  model::Parameters p;
  p.mass = 100; // No extra gravity: measurements already describe whole-net load.
  p.contact_offset = Eigen::Vector3d(0, 0.1, 0);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const Eigen::Vector3d grasp = model::contact(pose, p);
  EXPECT_TRUE(model::predict_pull(pose, grasp, p, curve).force.isZero());
  pose.translation().x() = 0.2;
  auto prediction = model::predict_pull(pose, grasp, p, curve);
  EXPECT_NEAR(prediction.force.x(), -7, 1e-12);
  EXPECT_NEAR(prediction.force.z(), 0, 1e-12);
  EXPECT_NEAR(prediction.torque.z(), 0.7, 1e-12);
  // Rotate the tool, preserving the world contact position.
  const Eigen::Vector3d point = model::contact(pose, p);
  pose.linear() = Eigen::AngleAxisd(std::acos(-1.0) / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  pose.translation() = point - pose.linear() * p.contact_offset;
  prediction = model::predict_pull(pose, grasp, p, curve);
  EXPECT_NEAR(prediction.force.y(), 7, 1e-12);
  EXPECT_NEAR(prediction.force.norm(), 7, 1e-12);
  EXPECT_TRUE(model::predict_pull(pose, point, p, curve).force.isZero()); // New grasp.
}

TEST(NetWrenchModel, InvalidCalibrationCannotProduceDecreasingOrUndefinedForce)
{
  EXPECT_THROW(model::validate(model::PullCurve{{0, 0.2}, {0}}), std::invalid_argument);
  EXPECT_THROW(model::validate(model::PullCurve{{0, 0.2, 0.2}, {0, 7, 17}}), std::invalid_argument);
  EXPECT_THROW(model::validate(model::PullCurve{{0, 0.2, 0.4}, {0, 7, 6}}), std::invalid_argument);
  EXPECT_THROW(model::validate(model::PullCurve{{0.1, 0.2}, {0, 7}}), std::invalid_argument);
}

TEST(NetWrenchModel, GraspReferenceRemovesWeightCurrentAndPreload)
{
  model::Parameters p;
  p.mass = 2; p.volume = 0.001;
  p.current = Eigen::Vector3d(0.2, 0.1, 0);
  p.hydro_length = 3;
  p.contact_offset = Eigen::Vector3d(0.1, 0.2, 0.3);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d point = model::contact(pose, p);
  const std::vector<model::Branch> branches{{point + Eigen::Vector3d(1, 0, 0), 0.9, 100, 2}};
  const Eigen::Vector3d reference = model::force_in_world(pose, {0, 0, 0}, branches, p);
  EXPECT_GT(reference.norm(), 0);
  const auto change = model::predict(pose, {0, 0, 0}, branches, p, reference);
  EXPECT_TRUE(change.force.isZero());
  EXPECT_TRUE(change.torque.isZero());
}

TEST(NetWrenchModel, RotatingToolWithoutMovingContactDoesNotCreatePullingForce)
{
  model::Parameters p;
  p.mass = 2;
  p.contact_offset = Eigen::Vector3d(0.1, 0, 0);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const Eigen::Vector3d point = model::contact(pose, p);
  const std::vector<model::Branch> branches{{point + Eigen::Vector3d(1, 0, 0), 0.9, 100, 2}};
  const Eigen::Vector3d reference = model::force_in_world(pose, {0, 0, 0}, branches, p);
  pose.linear() = Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
  pose.translation() = point - pose.linear() * p.contact_offset;
  const auto change = model::predict(pose, {0, 0, 0}, branches, p, reference);
  EXPECT_NEAR(change.force.norm(), 0, 1e-12);
  EXPECT_NEAR(change.torque.norm(), 0, 1e-12);
}

TEST(NetWrenchModel, IncrementalPullPreservesReactionSignAndContactMoment)
{
  model::Parameters p;
  p.mass = 2;
  p.contact_offset = Eigen::Vector3d(0, 0.1, 0);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const std::vector<model::Branch> branches{{{1, 0.1, 0}, 1, 100, 0}};
  const Eigen::Vector3d reference = model::force_in_world(pose, {0, 0, 0}, branches, p);
  pose.translation().x() = -0.1;
  const auto pull = model::predict(pose, {0, 0, 0}, branches, p, reference);
  EXPECT_NEAR(pull.force.x(), 10, 1e-12);
  EXPECT_NEAR(pull.force.z(), 0, 1e-12);
  EXPECT_NEAR(pull.torque.z(), -1, 1e-12);
  pose.translation().setZero();
  EXPECT_TRUE(model::predict(pose, {0, 0, 0}, branches, p, reference).force.isZero());
}

TEST(NetWrenchModel, SimulationMeshSizeMassAndLeadCount)
{
  model::Mesh mesh;
  const auto p = model::mesh_properties(mesh);
  EXPECT_NEAR(p.mesh_width, 0.0212132034355964, 1e-12);
  EXPECT_NEAR(p.mesh_height, p.mesh_width, 1e-12);
  EXPECT_NEAR(p.width, 236 * p.mesh_width, 1e-12);
  EXPECT_NEAR(p.height, 141 * p.mesh_height, 1e-12);
  EXPECT_NEAR(p.twine_length, 472 * 282 * 0.015, 1e-12);
  EXPECT_NEAR(p.lead_mass, 12.1, 1e-12);
  const double pi = std::acos(-1.0);
  const double knots = 66930;
  const double twine_volume = pi * 0.0025 * 0.0025 / 4 * p.twine_length +
    knots * pi * std::pow(0.006, 3) / 6;
  const double frame_volume = pi * 0.02 * 0.02 / 4 * 2 * (p.width + p.height);
  EXPECT_NEAR(p.mass, twine_volume * 1140 + frame_volume * 950 + 12.1, 1e-10);
  EXPECT_NEAR(p.volume, twine_volume + frame_volume + 12.1 / 11340, 1e-12);
}

TEST(NetWrenchModel, MeshLoadPathHasSeriesComplianceAndParallelScaling)
{
  model::Mesh mesh;
  const double k = model::mesh_path_stiffness(mesh, 1.0);
  EXPECT_GT(k, 0);
  EXPECT_LT(k, mesh.modulus * std::acos(-1.0) * mesh.diameter * mesh.diameter / 4);
  EXPECT_NEAR(model::mesh_path_stiffness(mesh, 2.0), k / 2, 1e-12);
  mesh.parallel_paths = 3;
  EXPECT_NEAR(model::mesh_path_stiffness(mesh, 1.0), 3 * k, 1e-12);
  mesh.knot_stiffness = 0;
  EXPECT_EQ(model::mesh_path_stiffness(mesh, 1.0), 0);
}

TEST(NetWrenchModel, InvalidMeshCannotOverflowLatticeRounding)
{
  model::Mesh mesh;
  mesh.bar = 0;
  EXPECT_THROW(model::mesh_properties(mesh), std::invalid_argument);
  mesh.bar = 1e-100;
  EXPECT_THROW(model::mesh_properties(mesh), std::invalid_argument);
  mesh = model::Mesh{};
  mesh.load_fraction = 1.1;
  EXPECT_THROW(model::mesh_properties(mesh), std::invalid_argument);
}

TEST(NetWrenchModel, UnloadedReferenceAndUnilateralElasticity)
{
  model::Parameters p;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const std::vector<model::Branch> branches{{{1, 0, 0}, 1, 100, 0}};
  EXPECT_TRUE(model::predict(pose, {0, 0, 0}, branches, p).force.isZero());
  pose.translation().x() = -0.1;
  const auto pull = model::predict(pose, {0, 0, 0}, branches, p);
  EXPECT_NEAR(pull.force.x(), 10, 1e-12);
  pose.translation().x() = 0.1;
  EXPECT_TRUE(model::predict(pose, {-10, 0, 0}, branches, p).force.isZero()); // Slack.
}

TEST(NetWrenchModel, AxialDampingOpposesStretchAndCannotPush)
{
  const auto pose = Eigen::Isometry3d::Identity();
  model::Parameters p;
  const std::vector<model::Branch> branches{{{1, 0, 0}, 0.9, 100, 2}};
  EXPECT_NEAR(model::predict(pose, {-1, 0, 0}, branches, p).force.x(), 12, 1e-12);
  EXPECT_NEAR(model::predict(pose, {1, 0, 0}, branches, p).force.x(), 8, 1e-12);
  EXPECT_TRUE(model::predict(pose, {10, 0, 0}, branches, p).force.isZero());
}

TEST(NetWrenchModel, SubmergedWeightAndBuoyancySignsInNed)
{
  model::Parameters p;
  p.mass = 2; p.volume = 0.001;
  EXPECT_NEAR(model::predict(Eigen::Isometry3d::Identity(), {0, 0, 0}, {}, p).force.z(), 9.81, 1e-12);
  p.volume = 0.003;
  EXPECT_NEAR(model::predict(Eigen::Isometry3d::Identity(), {0, 0, 0}, {}, p).force.z(), -9.81, 1e-12);
}

TEST(NetWrenchModel, MorisonNormalTangentialAndReynoldsCorrection)
{
  model::Parameters p;
  p.hydro_axis = Eigen::Vector3d::UnitY();
  p.hydro_length = 2; p.diameter = 0.01; p.viscosity = 0;
  p.current = Eigen::Vector3d(1, 0, 0);
  const auto pose = Eigen::Isometry3d::Identity();
  EXPECT_NEAR(model::predict(pose, {0, 0, 0}, {}, p).force.x(), 12, 1e-12);
  EXPECT_NEAR(model::predict(pose, {2, 0, 0}, {}, p).force.x(), -12, 1e-12);
  EXPECT_TRUE(model::predict(pose, {1, 0, 0}, {}, p).force.isZero());
  p.current = Eigen::Vector3d(0, 1, 0);
  EXPECT_NEAR(model::predict(pose, {0, 0, 0}, {}, p).force.y(), 0.1 * std::acos(-1.0), 1e-12);
  p.current = Eigen::Vector3d(1, 0, 0);
  p.viscosity = 1e-6;
  const double expected = 10 * (1 + 10 / std::pow(1e4, 2.0 / 3));
  EXPECT_NEAR(model::predict(pose, {0, 0, 0}, {}, p).force.x(), expected, 1e-12);
}

TEST(NetWrenchModel, RotationAndMomentAtToolOrigin)
{
  model::Parameters p;
  p.mass = 1;
  p.contact_offset = Eigen::Vector3d(1, 0, 0);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::AngleAxisd(std::acos(-1.0) / 2, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const auto predicted = model::predict(pose, {0, 0, 0}, {}, p);
  EXPECT_NEAR(predicted.force.y(), 9.81, 1e-12);
  EXPECT_NEAR(predicted.torque.z(), 9.81, 1e-12);
  EXPECT_NEAR(predicted.torque.x(), 0, 1e-12);
}

TEST(NetWrenchModel, SymmetricMeshRestoresOutOfPlanePull)
{
  model::Parameters p;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const double length = std::sqrt(2.0);
  const std::vector<model::Branch> branches{
    {{0, -1, -1}, length, 20, 1}, {{0, 1, -1}, length, 20, 1},
    {{0, -1, 1}, length, 20, 1}, {{0, 1, 1}, length, 20, 1}};
  EXPECT_TRUE(model::predict(pose, {0, 0, 0}, branches, p).force.isZero());
  pose.translation().x() = 0.5;
  const auto predicted = model::predict(pose, {0, 0, 0}, branches, p);
  EXPECT_LT(predicted.force.x(), 0);
  EXPECT_NEAR(predicted.force.y(), 0, 1e-12);
  EXPECT_NEAR(predicted.force.z(), 0, 1e-12);
}

TEST(NetWrenchModel, OffsetContactMovesWhenToolRotates)
{
  model::Parameters p;
  p.contact_offset = Eigen::Vector3d(0.1, 0, 0);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  EXPECT_TRUE(model::contact(pose, p).isApprox(Eigen::Vector3d(0.1, 0, 0)));
  pose.linear() = Eigen::AngleAxisd(std::acos(-1.0) / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_TRUE(model::contact(pose, p).isApprox(Eigen::Vector3d(0, 0.1, 0), 1e-12));
}
