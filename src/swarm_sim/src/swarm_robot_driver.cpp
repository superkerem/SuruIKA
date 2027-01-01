#include "swarm_sim/swarm_robot_driver.hpp"

#include <webots/device.h>
#include <webots/distance_sensor.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>
#include <webots/touch_sensor.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <limits>
#include <pluginlib/class_list_macros.hpp>
#include <stdexcept>

namespace swarm_sim {

namespace {

constexpr int kTofSensorCount = 5;
constexpr double kTimeTolerance = 1e-6;

double requireNumber(const std::unordered_map<std::string, std::string> &parameters, const std::string &name) {
  const auto entry = parameters.find(name);
  if (entry == parameters.end())
    throw std::runtime_error("SwarmRobotDriver parameter is missing: " + name);
  return std::stod(entry->second);
}

WbDeviceTag requireDevice(const std::string &name) {
  const WbDeviceTag device = wb_robot_get_device(name.c_str());
  if (device == 0)
    throw std::runtime_error("SwarmRobotDriver device is missing: " + name);
  return device;
}

}  // namespace

void SwarmRobotDriver::init(webots_ros2_driver::WebotsNode *node,
                            std::unordered_map<std::string, std::string> &parameters) {
  geometry_.wheel_radius = requireNumber(parameters, "wheelRadius");
  geometry_.wheel_separation = requireNumber(parameters, "wheelSeparation");
  geometry_.max_linear_speed = requireNumber(parameters, "maxLinearSpeed");
  geometry_.max_angular_speed = requireNumber(parameters, "maxAngularSpeed");
  geometry_.max_wheel_speed = requireNumber(parameters, "maxWheelSpeed");
  field_of_view_ = requireNumber(parameters, "scanFieldOfView");
  range_min_ = requireNumber(parameters, "scanRangeMin");
  range_max_ = requireNumber(parameters, "scanRangeMax");
  battery_capacity_ = requireNumber(parameters, "batteryCapacity");
  sensor_period_ = requireNumber(parameters, "sensorPeriod");
  battery_period_ = requireNumber(parameters, "batteryPeriod");

  frame_prefix_ = std::string(wb_robot_get_name()) + "/";
  odometry_ = std::make_unique<WheelOdometry>(geometry_);
  watchdog_ = std::make_unique<CommandWatchdog>(requireNumber(parameters, "commandTimeout"));

  std::signal(SIGINT, SIG_IGN);
  initializeDevices();
  initializeTopics(node);
}

void SwarmRobotDriver::initializeDevices() {
  const int sensor_step = static_cast<int>(std::lround(sensor_period_ * 1000.0));
  const int basic_step = static_cast<int>(wb_robot_get_basic_time_step());
  if (sensor_step % basic_step != 0)
    throw std::runtime_error("SwarmRobotDriver sensor period must be a multiple of the simulation step");

  left_motor_ = requireDevice("left_wheel_motor");
  right_motor_ = requireDevice("right_wheel_motor");
  for (const WbDeviceTag motor : {left_motor_, right_motor_}) {
    wb_motor_set_position(motor, std::numeric_limits<double>::infinity());
    wb_motor_set_velocity(motor, 0.0);
  }

  left_encoder_ = requireDevice("left_wheel_encoder");
  right_encoder_ = requireDevice("right_wheel_encoder");
  wb_position_sensor_enable(left_encoder_, sensor_step);
  wb_position_sensor_enable(right_encoder_, sensor_step);

  inertial_unit_ = requireDevice("imu_orientation");
  gyro_ = requireDevice("imu_gyro");
  wb_inertial_unit_enable(inertial_unit_, sensor_step);
  wb_gyro_enable(gyro_, basic_step);

  bumper_ = requireDevice("front_bumper");
  wb_touch_sensor_enable(bumper_, basic_step);

  for (int index = 0; index < kTofSensorCount; ++index) {
    tof_sensors_.push_back(requireDevice("tof_" + std::to_string(index)));
    wb_distance_sensor_enable(tof_sensors_.back(), sensor_step);
  }

  wb_robot_battery_sensor_enable(static_cast<int>(std::lround(battery_period_ * 1000.0)));
}

void SwarmRobotDriver::initializeTopics(webots_ros2_driver::WebotsNode *node) {
  const rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort().durability_volatile();
  command_subscription_ = node->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", qos, [this](const geometry_msgs::msg::Twist::ConstSharedPtr message) {
      command_ = *message;
      command_pending_ = true;
    });
  odometry_publisher_ = node->create_publisher<nav_msgs::msg::Odometry>("wheel/odom", qos);
  scan_publisher_ = node->create_publisher<sensor_msgs::msg::LaserScan>("scan", qos);
  imu_publisher_ = node->create_publisher<sensor_msgs::msg::Imu>("imu", qos);
  contact_publisher_ = node->create_publisher<std_msgs::msg::Bool>("contact", qos);
  battery_publisher_ = node->create_publisher<sensor_msgs::msg::BatteryState>("battery", qos);
}

void SwarmRobotDriver::step() {
  const double time = wb_robot_get_time();
  const rclcpp::Time stamp(static_cast<int64_t>(std::llround(time * 1e9)), RCL_ROS_TIME);

  applyCommand(time);
  const double *rates = wb_gyro_get_values(gyro_);
  for (std::size_t axis = 0; axis < angular_rates_.size(); ++axis)
    angular_rates_[axis].add(rates[axis]);
  contact_seen_ = contact_seen_ || wb_touch_sensor_get_value(bumper_) > 0.0;

  if (time + kTimeTolerance >= next_sensor_time_) {
    if (next_sensor_time_ > 0.0) {
      publishImu(stamp);
      publishOdometry(stamp, time);
      publishScan(stamp);
      publishContact();
    }
    next_sensor_time_ = (std::floor((time + kTimeTolerance) / sensor_period_) + 1.0) * sensor_period_;
  }

  if (time + kTimeTolerance >= next_battery_time_) {
    if (next_battery_time_ > 0.0)
      publishBattery(stamp);
    next_battery_time_ = (std::floor((time + kTimeTolerance) / battery_period_) + 1.0) * battery_period_;
  }
}

void SwarmRobotDriver::applyCommand(double time) {
  if (command_pending_) {
    watchdog_->feed(time);
    command_pending_ = false;
  }
  if (watchdog_->expired(time))
    command_ = geometry_msgs::msg::Twist();

  const WheelSpeeds speeds = computeWheelSpeeds(geometry_, command_.linear.x, command_.angular.z);
  wb_motor_set_velocity(left_motor_, speeds.left);
  wb_motor_set_velocity(right_motor_, speeds.right);
}

void SwarmRobotDriver::publishOdometry(const rclcpp::Time &stamp, double time) {
  const OdometryState &state = odometry_->update(wb_position_sensor_get_value(left_encoder_),
                                                 wb_position_sensor_get_value(right_encoder_), time);
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_prefix_ + "wheel_odom";
  message.child_frame_id = frame_prefix_ + "base_link";
  message.pose.pose.position.x = state.x;
  message.pose.pose.position.y = state.y;
  message.pose.pose.orientation.z = std::sin(state.yaw / 2.0);
  message.pose.pose.orientation.w = std::cos(state.yaw / 2.0);
  message.twist.twist.linear.x = state.linear_velocity;
  message.twist.twist.angular.z = state.angular_velocity;
  odometry_publisher_->publish(message);
}

void SwarmRobotDriver::publishScan(const rclcpp::Time &stamp) {
  sensor_msgs::msg::LaserScan message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_prefix_ + "tof";
  message.angle_min = static_cast<float>(-field_of_view_ / 2.0);
  message.angle_max = static_cast<float>(field_of_view_ / 2.0);
  message.angle_increment = static_cast<float>(field_of_view_ / (kTofSensorCount - 1));
  message.scan_time = static_cast<float>(sensor_period_);
  message.range_min = static_cast<float>(range_min_);
  message.range_max = static_cast<float>(range_max_);
  for (const WbDeviceTag sensor : tof_sensors_)
    message.ranges.push_back(static_cast<float>(toScanRange(wb_distance_sensor_get_value(sensor), range_max_)));
  scan_publisher_->publish(message);
}

void SwarmRobotDriver::publishImu(const rclcpp::Time &stamp) {
  const double *quaternion = wb_inertial_unit_get_quaternion(inertial_unit_);
  sensor_msgs::msg::Imu message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_prefix_ + "imu";
  message.orientation.x = quaternion[0];
  message.orientation.y = quaternion[1];
  message.orientation.z = quaternion[2];
  message.orientation.w = quaternion[3];
  message.angular_velocity.x = angular_rates_[0].takeMean();
  message.angular_velocity.y = angular_rates_[1].takeMean();
  message.angular_velocity.z = angular_rates_[2].takeMean();
  message.linear_acceleration_covariance[0] = -1.0;
  imu_publisher_->publish(message);
}

void SwarmRobotDriver::publishContact() {
  std_msgs::msg::Bool message;
  message.data = contact_seen_;
  contact_publisher_->publish(message);
  contact_seen_ = false;
}

void SwarmRobotDriver::publishBattery(const rclcpp::Time &stamp) {
  const double energy = wb_robot_battery_sensor_get_value();
  if (!std::isfinite(energy))
    return;
  sensor_msgs::msg::BatteryState message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_prefix_ + "base_link";
  message.voltage = std::numeric_limits<float>::quiet_NaN();
  message.current = std::numeric_limits<float>::quiet_NaN();
  message.charge = std::numeric_limits<float>::quiet_NaN();
  message.capacity = std::numeric_limits<float>::quiet_NaN();
  message.design_capacity = std::numeric_limits<float>::quiet_NaN();
  message.percentage = static_cast<float>(std::clamp(energy / battery_capacity_, 0.0, 1.0));
  message.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
  message.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
  message.present = true;
  battery_publisher_->publish(message);
}

}  // namespace swarm_sim

PLUGINLIB_EXPORT_CLASS(swarm_sim::SwarmRobotDriver, webots_ros2_driver::PluginInterface)
