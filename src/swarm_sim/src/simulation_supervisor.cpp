#include "swarm_sim/simulation_supervisor.hpp"

#include <webots/robot.h>
#include <webots/supervisor.h>

#include <cmath>
#include <csignal>
#include <pluginlib/class_list_macros.hpp>
#include <stdexcept>

namespace swarm_sim {

namespace {

volatile std::sig_atomic_t stop_requested = 0;

void requestStop(int) {
  stop_requested = 1;
}

}  // namespace

void SimulationSupervisor::init(webots_ros2_driver::WebotsNode *node, std::unordered_map<std::string, std::string> &) {
  if (!wb_robot_get_supervisor())
    throw std::runtime_error("SimulationSupervisor requires a supervisor robot");
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  clock_publisher_ = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(rclcpp::KeepLast(10)));
}

void SimulationSupervisor::step() {
  if (stop_requested && !quit_sent_) {
    wb_supervisor_simulation_quit(0);
    quit_sent_ = true;
    return;
  }
  rosgraph_msgs::msg::Clock message;
  message.clock = rclcpp::Time(static_cast<int64_t>(std::llround(wb_robot_get_time() * 1e9)), RCL_ROS_TIME);
  clock_publisher_->publish(message);
}

}  // namespace swarm_sim

PLUGINLIB_EXPORT_CLASS(swarm_sim::SimulationSupervisor, webots_ros2_driver::PluginInterface)
