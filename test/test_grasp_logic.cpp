#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include "sura_task_priority_actions/grasp_logic.hpp"

namespace sta = sura_task_priority_actions;
geometry_msgs::msg::Pose identity()
{
  geometry_msgs::msg::Pose result;
  result.orientation.w = 1.0;
  return result;
}
TEST(GraspGeometry, PositionUsesEuclideanDistance)
{
  auto measured = identity();
  auto target = identity();
  target.position.x = 3.; target.position.y = 4.; target.position.z = 12.;
  EXPECT_NEAR(sta::pose_error(target, measured).position, 13., 1e-12);
}
TEST(GraspGeometry, QuaternionSignAndNormalization)
{
  auto a = identity();
  auto b = identity();
  b.orientation.w = -2.;
  ASSERT_TRUE(sta::normalize_pose(b));
  EXPECT_NEAR(sta::pose_error(a, b).orientation, 0., 1e-12);
  b.orientation.z = std::sin(0.25); b.orientation.w = std::cos(0.25);
  EXPECT_NEAR(sta::pose_error(a, b).orientation, 0.5, 1e-12);
}
TEST(GraspGeometry, InvalidDataCannotConverge)
{
  auto p = identity(); p.orientation.w = 0.;
  EXPECT_FALSE(sta::normalize_pose(p));
  p = identity(); p.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sta::normalize_pose(p));
  EXPECT_FALSE(sta::positive_finite(0.));
  EXPECT_FALSE(sta::positive_finite(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(sta::within({std::nan(""), 0.}, 1., 1.));
}
TEST(GraspConvergence, BothThresholdsAndStableIntervalRequired)
{
  sta::ConvergenceMonitor monitor;
  EXPECT_FALSE(monitor.update({0.01, 0.01}, .02, .1, true, 1., .5));
  EXPECT_FALSE(monitor.update({0.01, 0.2}, .02, .1, true, 1.4, .5));
  EXPECT_FALSE(monitor.settling());
  EXPECT_FALSE(monitor.update({0.01, 0.01}, .02, .1, true, 2., .5));
  EXPECT_FALSE(monitor.update({0.01, 0.01}, .02, .1, true, 2.49, .5));
  EXPECT_TRUE(monitor.update({0.01, 0.01}, .02, .1, true, 2.5, .5));
}
TEST(GraspConvergence, RejectedTargetNeverSucceeds)
{
  sta::ConvergenceMonitor monitor;
  EXPECT_FALSE(monitor.update({0., 0.}, .02, .1, false, 1., .5));
  EXPECT_FALSE(monitor.update({0., 0.}, .02, .1, false, 100., .5));
  EXPECT_FALSE(monitor.settling());
}
TEST(GraspConvergence, SmallTrackingUpdatesDoNotRestartDwell)
{
  sta::ConvergenceMonitor monitor;
  EXPECT_FALSE(monitor.update({0., 0.}, .02, .1, true, 1., .5));
  EXPECT_FALSE(monitor.update({.005, .02}, .02, .1, false, 1.3, .5));
  EXPECT_TRUE(monitor.update({.005, .02}, .02, .1, true, 1.5, .5));
  monitor.reset();
  EXPECT_FALSE(monitor.settling());
}
