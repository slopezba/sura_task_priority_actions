#include <gtest/gtest.h>
#include "sura_task_priority_actions/net_pull_admittance_logic.hpp"

namespace adm = sura_task_priority_actions::net_pull_admittance;
namespace pull = sura_task_priority_actions::pull_net;

TEST(NetPullAdmittance, WrenchRotationAndMomentOrigin)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(0, 1, 0);
  t.linear() = Eigen::AngleAxisd(std::acos(-1.0) / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  pull::Vector6 w = pull::Vector6::Zero(); w(0) = 2; w(5) = 3;
  auto transformed = adm::transform_wrench(t, w);
  EXPECT_NEAR(transformed(0), 0, 1e-12);
  EXPECT_NEAR(transformed(1), 2, 1e-12);
  EXPECT_NEAR(transformed(5), 3, 1e-12);
  t.linear().setIdentity();
  transformed = adm::transform_wrench(t, w);
  EXPECT_NEAR(transformed(5), 1, 1e-12);  // (0,1,0) x (2,0,0) = (0,0,-2).
  EXPECT_TRUE(adm::transform_wrench(t.inverse(), transformed).isApprox(w, 1e-12));
}

TEST(NetPullAdmittance, FrozenGoalFrameHasCorrectMomentAtMovingWrist)
{
  Eigen::Isometry3d world_from_goal = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d world_from_wrist = Eigen::Isometry3d::Identity();
  world_from_wrist.translation().y() = 1;
  pull::Vector6 target = pull::Vector6::Zero(); target(0) = 2;
  const auto at_wrist = adm::transform_wrench(world_from_wrist.inverse() * world_from_goal, target);
  EXPECT_NEAR(at_wrist(5), 2, 1e-12);
}

TEST(NetPullAdmittance, ProjectionIncludesWristLeverAndCorrectPullingSign)
{
  const auto j = pull::wrist_jacobian({1, 0, 0}, Eigen::Matrix3d::Identity());
  pull::Vector6 measured = pull::Vector6::Zero(), desired = pull::Vector6::Zero();
  desired(1) = 2;
  const auto error = adm::controlled_error(j, measured, desired);
  EXPECT_NEAR(error(1), -2, 1e-12);
  EXPECT_NEAR(error(3), -2, 1e-12);
  desired.setZero(); desired(3) = 10;  // World roll moment is not controllable.
  EXPECT_LT(adm::controlled_error(j, measured, desired).norm(), 1e-12);
  EXPECT_GT((measured - desired).norm(), 1);
}

TEST(NetPullAdmittance, WristZGainsIgnoreOtherWrenchComponents)
{
  const Eigen::Matrix3d rotation = Eigen::AngleAxisd(
    std::acos(-1.0) / 2, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const auto j = pull::wrist_jacobian(Eigen::Vector3d::Zero(), rotation);
  pull::Vector6 error; error << 100, -200, 5, 20, 30, 40;
  pull::Vector6 gains = pull::Vector6::Zero(); gains(2) = 0.002;
  const auto velocity = adm::reference_velocity(j, error, gains);
  EXPECT_NEAR(velocity(0), 0.01, 1e-12);
  EXPECT_NEAR(velocity(1), 0.0, 1e-12);
  EXPECT_NEAR(velocity(2), 0.0, 1e-12);
  EXPECT_NEAR(velocity(3), 0.0, 1e-12);
  const auto enabled = adm::enabled_wrench_error(error, gains);
  EXPECT_NEAR(enabled(2), 5.0, 1e-12);
  EXPECT_NEAR(enabled.norm(), 5.0, 1e-12);
}

TEST(NetPullAdmittance, ReferenceLeadAndYawWrap)
{
  const auto p = adm::integrate_position(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
    {10, 0, 0}, 1.0, 0.05);
  EXPECT_NEAR(p.x(), 0.05, 1e-12);
  const double pi = std::acos(-1.0);
  const double a = adm::integrate_yaw(pi - 0.01, -pi + 0.01, 1.0, 0.1, 0.05);
  EXPECT_LE(std::abs(std::remainder(a - (-pi + 0.01), 2*pi)), 0.05 + 1e-12);
  EXPECT_TRUE(adm::within_tolerance(Eigen::Vector4d::Zero(), Eigen::Vector4d::Ones()));
  EXPECT_FALSE(adm::within_tolerance(Eigen::Vector4d::Constant(2), Eigen::Vector4d::Ones()));
}

TEST(NetPullAdmittance, ElasticNetConvergesWithZeroCompensation)
{
  // Plant: wrist reaction = -100*x, position controller follows the reference.
  // Desired reaction +2 N must generate negative X motion (pull away from net).
  double measured_x = 0, target_x = 0;
  Eigen::Vector4d previous = Eigen::Vector4d::Zero();
  const auto j = pull::wrist_jacobian(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
  pull::Vector6 desired = pull::Vector6::Zero(); desired(0) = 2;
  const Eigen::Vector4d gains(0.01, 0, 0, 0);
  for (int i = 0; i < 4000; ++i) {
    pull::Vector6 force = pull::Vector6::Zero(); force(0) = -100 * measured_x;
    const auto e = adm::controlled_error(j, force, desired);
    const auto velocity = pull::limit_velocity(gains.cwiseProduct(e), previous,
      0.01, 0.02, 0.05, 0.02, 0.05);
    previous = velocity;
    target_x = adm::integrate_position({target_x, 0, 0}, {measured_x, 0, 0},
      velocity.head<3>(), 0.01, 0.05).x();
    measured_x += 0.01 * 5 * (target_x - measured_x);
    EXPECT_LE(std::abs(target_x - measured_x), 0.05 + 1e-12);
    ASSERT_LT(std::abs(measured_x), 0.1);
  }
  EXPECT_NEAR(-100 * measured_x, 2, 1e-5);
}

TEST(NetPullAdmittance, ZeroGainsAndSignConvention)
{
  const auto j = pull::wrist_jacobian(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
  pull::Vector6 measured = pull::Vector6::Zero(), desired = pull::Vector6::Zero();
  measured(0) = -2; desired(0) = 2;
  EXPECT_NEAR(adm::controlled_error(j, -measured, desired).norm(), 0, 1e-12);
  const Eigen::Vector4d velocity = Eigen::Vector4d::Zero().cwiseProduct(
    adm::controlled_error(j, measured, desired));
  EXPECT_TRUE(velocity.isZero(0.0));
  EXPECT_TRUE(pull::compensate(j, measured, pull::Vector6::Zero(), 1, 0.05, 0.2).isZero(0.0));
}

TEST(NetPullAdmittance, ReferenceVelocityAndAccelerationBounds)
{
  Eigen::Vector4d previous = Eigen::Vector4d::Zero();
  for (int i = 0; i < 100; ++i) {
    const auto velocity = pull::limit_velocity(Eigen::Vector4d::Constant(100), previous,
      0.01, 0.02, 0.05, 0.02, 0.05);
    EXPECT_LE(velocity.head<3>().norm(), 0.02 + 1e-12);
    EXPECT_LE(std::abs(velocity(3)), 0.05 + 1e-12);
    EXPECT_LE((velocity.head<3>() - previous.head<3>()).norm(), 0.0002 + 1e-12);
    EXPECT_LE(std::abs(velocity(3) - previous(3)), 0.0005 + 1e-12);
    previous = velocity;
  }
}
