#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>

#include <QColor>
#include <QString>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <swarm_interfaces/msg/mission_status.hpp>
#include <swarm_interfaces/srv/start_mission.hpp>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;

namespace swarm_ground_station {

class MissionPanel : public rviz_common::Panel {
  Q_OBJECT

public:
  explicit MissionPanel(QWidget *parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void startMission();
  void toggleStop();
  void resetMission();
  void aimAtStation();
  void refreshTargetHint();
  void checkConnection();

private:
  using StartMission = swarm_interfaces::srv::StartMission;
  using SetBool = std_srvs::srv::SetBool;
  using Trigger = std_srvs::srv::Trigger;
  using MissionStatus = swarm_interfaces::msg::MissionStatus;

  void buildLayout();
  void connectTopics();
  void showStatus(const MissionStatus &status);
  void showDisconnected();
  void showReply(bool accepted, const std::string &message);
  void setTarget(const geometry_msgs::msg::Point &point);
  void runInGui(std::function<void()> action);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<StartMission>::SharedPtr start_client_;
  rclcpp::Client<SetBool>::SharedPtr stop_client_;
  rclcpp::Client<Trigger>::SharedPtr reset_client_;
  rclcpp::Subscription<MissionStatus>::SharedPtr status_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr station_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_subscription_;

  std::optional<geometry_msgs::msg::Point> station_;
  std::chrono::steady_clock::time_point last_status_;
  std::chrono::steady_clock::time_point last_reply_;
  bool connected_{};
  bool stopped_{};
  bool running_{};

  QLabel *phase_label_{};
  QLabel *summary_label_{};
  QLabel *target_hint_{};
  QLabel *message_label_{};
  QDoubleSpinBox *target_x_{};
  QDoubleSpinBox *target_y_{};
  QComboBox *algorithm_{};
  QPushButton *station_button_{};
  QPushButton *start_button_{};
  QPushButton *stop_button_{};
  QPushButton *reset_button_{};
};

}  // namespace swarm_ground_station
