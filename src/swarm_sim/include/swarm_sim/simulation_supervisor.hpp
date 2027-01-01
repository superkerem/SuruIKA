#pragma once

#include <webots/types.h>

#include <array>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/empty.hpp>
#include <webots_ros2_driver/PluginInterface.hpp>
#include <webots_ros2_driver/WebotsNode.hpp>

namespace swarm_sim {

class SimulationSupervisor : public webots_ros2_driver::PluginInterface {
public:
  void init(webots_ros2_driver::WebotsNode *node, std::unordered_map<std::string, std::string> &parameters) override;
  void step() override;

private:
  struct StartPose {
    WbNodeRef robot;
    WbFieldRef translation_field;
    WbFieldRef rotation_field;
    std::array<double, 3> translation;
    std::array<double, 4> rotation;
  };

  void rememberStartPoses();
  void restoreStartPoses();

  bool quit_sent_{};
  bool reset_requested_{};
  std::vector<StartPose> start_poses_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_subscription_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
};

}  // namespace swarm_sim
