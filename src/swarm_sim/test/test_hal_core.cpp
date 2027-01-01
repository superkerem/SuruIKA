#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "swarm_sim/hal_core.hpp"

namespace {

constexpr double kTolerance = 1e-9;
constexpr double kNotANumber = std::numeric_limits<double>::quiet_NaN();

swarm_sim::DriveGeometry robotGeometry() {
  return {0.0325, 0.128, 0.5, 2.0, 20.0};
}

double linearSpeed(const swarm_sim::WheelSpeeds &speeds) {
  return (speeds.left + speeds.right) * robotGeometry().wheel_radius / 2.0;
}

double angularSpeed(const swarm_sim::WheelSpeeds &speeds) {
  return (speeds.right - speeds.left) * robotGeometry().wheel_radius / robotGeometry().wheel_separation;
}

}  // namespace

TEST(WheelSpeeds, ReproduceCommandedMotion) {
  const auto speeds = swarm_sim::computeWheelSpeeds(robotGeometry(), 0.3, 0.8);
  EXPECT_NEAR(linearSpeed(speeds), 0.3, kTolerance);
  EXPECT_NEAR(angularSpeed(speeds), 0.8, kTolerance);
}

TEST(WheelSpeeds, PositiveRotationTurnsLeft) {
  const auto speeds = swarm_sim::computeWheelSpeeds(robotGeometry(), 0.0, 1.0);
  EXPECT_LT(speeds.left, 0.0);
  EXPECT_GT(speeds.right, 0.0);
}

TEST(WheelSpeeds, LimitLinearAndAngularSpeed) {
  EXPECT_NEAR(linearSpeed(swarm_sim::computeWheelSpeeds(robotGeometry(), 3.0, 0.0)), 0.5, kTolerance);
  EXPECT_NEAR(linearSpeed(swarm_sim::computeWheelSpeeds(robotGeometry(), -3.0, 0.0)), -0.5, kTolerance);
  EXPECT_NEAR(angularSpeed(swarm_sim::computeWheelSpeeds(robotGeometry(), 0.0, 9.0)), 2.0, kTolerance);
}

TEST(WheelSpeeds, MotorLimitKeepsCurvature) {
  auto geometry = robotGeometry();
  geometry.max_wheel_speed = 10.0;
  const auto speeds = swarm_sim::computeWheelSpeeds(geometry, 0.5, 1.5);
  EXPECT_NEAR(std::max(std::abs(speeds.left), std::abs(speeds.right)), 10.0, kTolerance);
  EXPECT_NEAR(angularSpeed(speeds) / linearSpeed(speeds), 3.0, kTolerance);
}

TEST(WheelSpeeds, InvalidCommandStopsRobot) {
  const auto speeds = swarm_sim::computeWheelSpeeds(robotGeometry(), kNotANumber, 1.0);
  EXPECT_EQ(speeds.left, 0.0);
  EXPECT_EQ(speeds.right, 0.0);
}

TEST(ScanRange, MissingEchoIsInfinite) {
  EXPECT_TRUE(std::isinf(swarm_sim::toScanRange(4.0, 4.0)));
  EXPECT_TRUE(std::isinf(swarm_sim::toScanRange(kNotANumber, 4.0)));
  EXPECT_DOUBLE_EQ(swarm_sim::toScanRange(1.25, 4.0), 1.25);
}

TEST(WheelOdometry, StraightMotion) {
  swarm_sim::WheelOdometry odometry(robotGeometry());
  odometry.update(5.0, 5.0, 0.0);
  const auto state = odometry.update(15.0, 15.0, 1.0);
  EXPECT_NEAR(state.x, 0.325, kTolerance);
  EXPECT_NEAR(state.y, 0.0, kTolerance);
  EXPECT_NEAR(state.linear_velocity, 0.325, kTolerance);
  EXPECT_NEAR(state.angular_velocity, 0.0, kTolerance);
}

TEST(WheelOdometry, FullCircleReturnsToStart) {
  const auto speeds = swarm_sim::computeWheelSpeeds(robotGeometry(), 0.4, 0.5);
  swarm_sim::WheelOdometry odometry(robotGeometry());
  const double duration = 2.0 * M_PI / 0.5;
  const int steps = 400;
  for (int step = 0; step <= steps; ++step) {
    const double time = duration * step / steps;
    odometry.update(speeds.left * time, speeds.right * time, time);
  }
  EXPECT_NEAR(odometry.state().x, 0.0, 1e-3);
  EXPECT_NEAR(odometry.state().y, 0.0, 1e-3);
  EXPECT_NEAR(odometry.state().yaw, 0.0, 1e-6);
}

TEST(WheelOdometry, IgnoresInvalidAndRepeatedSamples) {
  swarm_sim::WheelOdometry odometry(robotGeometry());
  odometry.update(kNotANumber, kNotANumber, 0.0);
  odometry.update(100.0, 100.0, 0.1);
  odometry.update(200.0, 200.0, 0.1);
  EXPECT_EQ(odometry.state().x, 0.0);
}

TEST(MeanFilter, AveragesSamplesAndRestarts) {
  swarm_sim::MeanFilter filter;
  filter.add(1.0);
  filter.add(kNotANumber);
  filter.add(2.0);
  EXPECT_DOUBLE_EQ(filter.takeMean(), 1.5);
  EXPECT_DOUBLE_EQ(filter.takeMean(), 0.0);
}

TEST(CommandWatchdog, ExpiresWithoutFreshCommand) {
  swarm_sim::CommandWatchdog watchdog(0.3);
  EXPECT_TRUE(watchdog.expired(0.0));
  watchdog.feed(1.0);
  EXPECT_FALSE(watchdog.expired(1.29));
  EXPECT_TRUE(watchdog.expired(1.31));
}
