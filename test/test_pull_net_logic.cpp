#include <gtest/gtest.h>
#include "sura_task_priority_actions/pull_net_logic.hpp"

using namespace sura_task_priority_actions::pull_net;

TEST(PullNet, DisplacementUsesInitialBodyAxes)
{
  const Eigen::Quaterniond q(Eigen::AngleAxisd(std::acos(-1.0) / 2.0, Eigen::Vector3d::UnitZ()));
  EXPECT_TRUE(destination({1, 2, 3}, q, {1, 0, -0.2}).isApprox(Eigen::Vector3d(1, 3, 2.8), 1e-12));
  EXPECT_DOUBLE_EQ(smoothstep(0.0), 0.0);
  EXPECT_DOUBLE_EQ(smoothstep(1.0), 1.0);
}

TEST(PullNet, WristLeverArmAndFrameRotation)
{
  const auto j = wrist_jacobian({1, 0, 0}, Eigen::Matrix3d::Identity());
  const Eigen::Vector4d base(0, 0, 0, 1);
  Vector6 expected = Vector6::Zero(); expected(1) = expected(5) = 1;
  EXPECT_TRUE((j * base).isApprox(expected));
  const Eigen::Matrix3d r = Eigen::AngleAxisd(
    std::acos(-1.0) / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto rotated = wrist_jacobian({1, 0, 0}, r);
  expected.setZero(); expected(0) = expected(5) = 1;
  EXPECT_TRUE((rotated * base).isApprox(expected, 1e-12));
}

TEST(PullNet, CompensatingSignAndUnsupportedRotation)
{
  const auto j = wrist_jacobian(Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
  Vector6 wrench;
  for (int i = 0; i < 6; ++i) {wrench(i) = i + 1.0;}
  wrench(1) = -2;
  const Eigen::Vector4d actual = compensate(j, wrench, Vector6::Ones(), 1.0, 1e-6, 1.0);
  EXPECT_TRUE(actual.isApprox(Eigen::Vector4d(-1, 2, -3, -6), 1e-10));
  EXPECT_TRUE(compensate(j, wrench, Vector6::Ones(), -1.0, 1e-6, 1.0).isApprox(-actual));
  wrench.setZero(); wrench(3) = wrench(4) = 1;
  EXPECT_LT(compensate(j, wrench, Vector6::Ones(), 1.0, 0.05, 0.2).norm(), 1e-12);
}

TEST(PullNet, CompensatingVelocityInWorldAxes)
{
  const auto r = Eigen::AngleAxisd(std::acos(-1.0) / 2.0,
    Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Vector6 wrench = Vector6::Zero(); wrench.x() = 1;
  const auto v = compensate(wrist_jacobian(Eigen::Vector3d::Zero(), r),
    wrench, Vector6::Ones(), 1.0, 1e-6, 1.0);
  EXPECT_NEAR(v.x(), 0.0, 1e-10);
  EXPECT_NEAR(v.y(), -1.0, 1e-10);
}

TEST(PullNet, SpeedAndAccelerationLimits)
{
  const Eigen::Vector4d desired(100, 100, 100, 100);
  const auto v = limit_velocity(desired, Eigen::Vector4d::Zero(), 0.1, 0.02, 0.05, 0.02, 0.05);
  EXPECT_LE(v.head<3>().norm(), 0.002 + 1e-12);
  EXPECT_NEAR(v(3), 0.005, 1e-12);
  Eigen::Vector4d current = Eigen::Vector4d::Zero();
  for (int i = 0; i < 100; ++i) {
    current = limit_velocity(desired, current, 0.1, 0.02, 0.05, 0.02, 0.05);
    EXPECT_LE(current.head<3>().norm(), 0.02 + 1e-12);
    EXPECT_LE(std::abs(current(3)), 0.05 + 1e-12);
  }
}

TEST(PullNet, ReferenceLeadClipsLargeStepsAndPauses)
{
  const Eigen::Vector3d start = Eigen::Vector3d::Zero(), end(1, 0, 0);
  const double progress = advance_progress(start, end, start, 0, 1, 1, 0.05);
  EXPECT_GT(progress, 0.0);
  EXPECT_NEAR(smoothstep(progress), 0.05, 1e-10);
  EXPECT_NEAR(advance_progress(start, end, start, progress, 1, 1, 0.05), progress, 1e-10);
  const auto moving = Eigen::Vector3d(0.05, 0, 0);
  EXPECT_GT(advance_progress(start, end, moving, progress, 1, 1, 0.05), progress);
}
