#include "swarm_sim/simulation_supervisor.hpp"

#include <webots/robot.h>
#include <webots/supervisor.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <pluginlib/class_list_macros.hpp>
#include <stdexcept>

namespace swarm_sim {

namespace {

constexpr char kRobotPrefix[] = "robot_";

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
  reset_subscription_ = node->create_subscription<std_msgs::msg::Empty>(
    "/mission/reset", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
    [this](const std_msgs::msg::Empty::ConstSharedPtr) { reset_requested_ = true; });
  rememberStartPoses();
}

void SimulationSupervisor::rememberStartPoses() {
  const WbFieldRef children = wb_supervisor_node_get_field(wb_supervisor_node_get_root(), "children");
  for (int index = 0; index < wb_supervisor_field_get_count(children); ++index) {
    const WbNodeRef robot = wb_supervisor_field_get_mf_node(children, index);
    const WbFieldRef name_field = wb_supervisor_node_get_field(robot, "name");
    if (!name_field)
      continue;
    const std::string name = wb_supervisor_field_get_sf_string(name_field);
    if (name.rfind(kRobotPrefix, 0) != 0)
      continue;
    StartPose pose{robot, wb_supervisor_node_get_field(robot, "translation"),
                   wb_supervisor_node_get_field(robot, "rotation"), {}, {}};
    const double *translation = wb_supervisor_field_get_sf_vec3f(pose.translation_field);
    std::copy_n(translation, pose.translation.size(), pose.translation.begin());
    const double *rotation = wb_supervisor_field_get_sf_rotation(pose.rotation_field);
    std::copy_n(rotation, pose.rotation.size(), pose.rotation.begin());
    start_poses_.push_back(pose);
  }
}

void SimulationSupervisor::restoreStartPoses() {
  for (const StartPose &pose : start_poses_) {
    wb_supervisor_field_set_sf_vec3f(pose.translation_field, pose.translation.data());
    wb_supervisor_field_set_sf_rotation(pose.rotation_field, pose.rotation.data());
    wb_supervisor_node_reset_physics(pose.robot);
  }
}

void SimulationSupervisor::step() {
  if (stop_requested && !quit_sent_) {
    wb_supervisor_simulation_quit(0);
    quit_sent_ = true;
    return;
  }
  if (reset_requested_) {
    restoreStartPoses();
    reset_requested_ = false;
  }
  rosgraph_msgs::msg::Clock message;
  message.clock = rclcpp::Time(static_cast<int64_t>(std::llround(wb_robot_get_time() * 1e9)), RCL_ROS_TIME);
  clock_publisher_->publish(message);
}

}  // namespace swarm_sim

PLUGINLIB_EXPORT_CLASS(swarm_sim::SimulationSupervisor, webots_ros2_driver::PluginInterface)
