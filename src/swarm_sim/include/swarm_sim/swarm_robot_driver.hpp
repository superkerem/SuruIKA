#pragma once

#include <webots/types.h>

#include <array>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <webots_ros2_driver/PluginInterface.hpp>
#include <webots_ros2_driver/WebotsNode.hpp>

#include "swarm_sim/hal_core.hpp"

namespace swarm_sim {

class SwarmRobotDriver : public webots_ros2_driver::PluginInterface {
public:
  void init(webots_ros2_driver::WebotsNode *node, std::unordered_map<std::string, std::string> &parameters) override;
  void step() override;

private:
  void initializeDevices();
  void initializeTopics(webots_ros2_driver::WebotsNode *node);
  void applyCommand(double time);
  void publishOdometry(const rclcpp::Time &stamp, double time);
  void publishScan(const rclcpp::Time &stamp);
  void publishImu(const rclcpp::Time &stamp);
  void publishContact();
  void publishBattery(const rclcpp::Time &stamp);

  std::string frame_prefix_;
  DriveGeometry geometry_{};
  double range_max_{};
  double range_min_{};
  double field_of_view_{};
  double battery_capacity_{};
  double sensor_period_{};
  double battery_period_{};
  double next_sensor_time_{};
  double next_battery_time_{};
  bool contact_seen_{};
  std::array<MeanFilter, 3> angular_rates_;

  std::unique_ptr<WheelOdometry> odometry_;
  std::unique_ptr<CommandWatchdog> watchdog_;
  geometry_msgs::msg::Twist command_;
  bool command_pending_{};

  WbDeviceTag left_motor_{};
  WbDeviceTag right_motor_{};
  WbDeviceTag left_encoder_{};
  WbDeviceTag right_encoder_{};
  WbDeviceTag inertial_unit_{};
  WbDeviceTag gyro_{};
  WbDeviceTag bumper_{};
  std::vector<WbDeviceTag> tof_sensors_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr contact_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_publisher_;
};

}  // namespace swarm_sim
