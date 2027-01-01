#include "swarm_sim/hal_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace swarm_sim {

WheelSpeeds computeWheelSpeeds(const DriveGeometry &geometry, double linear, double angular) {
  if (!std::isfinite(linear) || !std::isfinite(angular))
    return {0.0, 0.0};

  const double limited_linear = std::clamp(linear, -geometry.max_linear_speed, geometry.max_linear_speed);
  const double limited_angular = std::clamp(angular, -geometry.max_angular_speed, geometry.max_angular_speed);
  const double half_track_speed = limited_angular * geometry.wheel_separation / 2.0;
  const double left = (limited_linear - half_track_speed) / geometry.wheel_radius;
  const double right = (limited_linear + half_track_speed) / geometry.wheel_radius;

  const double fastest = std::max(std::abs(left), std::abs(right));
  const double scale = fastest > geometry.max_wheel_speed ? geometry.max_wheel_speed / fastest : 1.0;
  return {left * scale, right * scale};
}

double toScanRange(double measured, double range_max) {
  if (!std::isfinite(measured) || measured >= range_max)
    return std::numeric_limits<double>::infinity();
  return std::max(measured, 0.0);
}

WheelOdometry::WheelOdometry(const DriveGeometry &geometry) : geometry_(geometry), state_{} {
}

const OdometryState &WheelOdometry::state() const {
  return state_;
}

const OdometryState &WheelOdometry::update(double left_position, double right_position, double time) {
  if (!std::isfinite(left_position) || !std::isfinite(right_position))
    return state_;

  if (!previous_) {
    previous_ = Sample{left_position, right_position, time};
    return state_;
  }

  const double elapsed = time - previous_->time;
  if (elapsed <= 0.0)
    return state_;

  const double left_distance = (left_position - previous_->left) * geometry_.wheel_radius;
  const double right_distance = (right_position - previous_->right) * geometry_.wheel_radius;
  const double distance = (left_distance + right_distance) / 2.0;
  const double rotation = (right_distance - left_distance) / geometry_.wheel_separation;
  const double middle_yaw = state_.yaw + rotation / 2.0;

  state_.x += distance * std::cos(middle_yaw);
  state_.y += distance * std::sin(middle_yaw);
  state_.yaw = std::remainder(state_.yaw + rotation, 2.0 * M_PI);
  state_.linear_velocity = distance / elapsed;
  state_.angular_velocity = rotation / elapsed;
  previous_ = Sample{left_position, right_position, time};
  return state_;
}

void MeanFilter::add(double value) {
  if (!std::isfinite(value))
    return;
  sum_ += value;
  ++count_;
}

double MeanFilter::takeMean() {
  const double mean = count_ > 0 ? sum_ / count_ : 0.0;
  sum_ = 0.0;
  count_ = 0;
  return mean;
}

CommandWatchdog::CommandWatchdog(double timeout) : timeout_(timeout) {
}

void CommandWatchdog::feed(double time) {
  last_command_time_ = time;
}

bool CommandWatchdog::expired(double time) const {
  return !last_command_time_ || time - *last_command_time_ > timeout_;
}

}  // namespace swarm_sim
