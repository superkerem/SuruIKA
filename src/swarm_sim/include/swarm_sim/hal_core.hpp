#pragma once

#include <optional>

namespace swarm_sim {

struct DriveGeometry {
  double wheel_radius;
  double wheel_separation;
  double max_linear_speed;
  double max_angular_speed;
  double max_wheel_speed;
};

struct WheelSpeeds {
  double left;
  double right;
};

struct OdometryState {
  double x;
  double y;
  double yaw;
  double linear_velocity;
  double angular_velocity;
};

WheelSpeeds computeWheelSpeeds(const DriveGeometry &geometry, double linear, double angular);

double toScanRange(double measured, double range_max);

class WheelOdometry {
public:
  explicit WheelOdometry(const DriveGeometry &geometry);

  const OdometryState &update(double left_position, double right_position, double time);
  const OdometryState &state() const;

private:
  struct Sample {
    double left;
    double right;
    double time;
  };

  DriveGeometry geometry_;
  OdometryState state_;
  std::optional<Sample> previous_;
};

class MeanFilter {
public:
  void add(double value);
  double takeMean();

private:
  double sum_{};
  int count_{};
};

class CommandWatchdog {
public:
  explicit CommandWatchdog(double timeout);

  void feed(double time);
  bool expired(double time) const;

private:
  double timeout_;
  std::optional<double> last_command_time_;
};

}  // namespace swarm_sim
