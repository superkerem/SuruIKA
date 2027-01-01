#include "swarm_ground_station/mission_panel.hpp"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <utility>

namespace swarm_ground_station {

namespace {

using MissionState = swarm_interfaces::msg::MissionState;

constexpr double kStationTolerance = 0.5;
constexpr double kCoordinateLimit = 1000.0;
constexpr int kConnectionCheckPeriodMs = 500;
constexpr std::chrono::seconds kConnectionTimeout{3};
constexpr std::chrono::seconds kMessageLifetime{8};

struct PhaseStyle {
  QString text;
  QString colour;
};

PhaseStyle describePhase(uint8_t phase) {
  switch (phase) {
    case MissionState::IDLE:
      return {QStringLiteral("Hazır"), QStringLiteral("#5f6368")};
    case MissionState::LEADER_ELECTION:
      return {QStringLiteral("Lider seçiliyor"), QStringLiteral("#7e57c2")};
    case MissionState::NAVIGATING:
      return {QStringLiteral("İlerliyor"), QStringLiteral("#1f5fb4")};
    case MissionState::REPLANNING:
      return {QStringLiteral("Rota yenileniyor"), QStringLiteral("#1f5fb4")};
    case MissionState::FINAL_APPROACH:
      return {QStringLiteral("Panoya yanaşıyor"), QStringLiteral("#00838f")};
    case MissionState::COMPLETED:
      return {QStringLiteral("Görev bitti"), QStringLiteral("#1b7f3b")};
    case MissionState::EMERGENCY_STOP:
      return {QStringLiteral("Acil durduruldu"), QStringLiteral("#c62828")};
    default:
      return {QStringLiteral("Robotlar pasif"), QStringLiteral("#3c4043")};
  }
}

QDoubleSpinBox *createCoordinateBox() {
  auto *box = new QDoubleSpinBox;
  box->setRange(-kCoordinateLimit, kCoordinateLimit);
  box->setDecimals(2);
  box->setSingleStep(0.1);
  box->setSuffix(QStringLiteral(" m"));
  return box;
}

void paintPhase(QLabel *label, const PhaseStyle &style) {
  label->setText(style.text);
  label->setStyleSheet(
    QStringLiteral("background:%1;color:white;font-size:16px;font-weight:bold;padding:8px;border-radius:4px;")
      .arg(style.colour));
}

}  // namespace

MissionPanel::MissionPanel(QWidget *parent) : rviz_common::Panel(parent) {
  buildLayout();
  showDisconnected();
}

void MissionPanel::buildLayout() {
  phase_label_ = new QLabel;
  phase_label_->setAlignment(Qt::AlignCenter);
  summary_label_ = new QLabel;
  summary_label_->setAlignment(Qt::AlignCenter);

  target_x_ = createCoordinateBox();
  target_y_ = createCoordinateBox();
  auto *coordinates = new QHBoxLayout;
  coordinates->addWidget(new QLabel(QStringLiteral("x")));
  coordinates->addWidget(target_x_, 1);
  coordinates->addWidget(new QLabel(QStringLiteral("y")));
  coordinates->addWidget(target_y_, 1);

  station_button_ = new QPushButton(QStringLiteral("Panoyu hedefle"));
  target_hint_ = new QLabel;
  target_hint_->setWordWrap(true);

  algorithm_ = new QComboBox;
  algorithm_->addItem(QStringLiteral("A*"), QStringLiteral("astar"));
  algorithm_->addItem(QStringLiteral("D* Lite"), QStringLiteral("dstar_lite"));

  auto *form = new QFormLayout;
  form->addRow(QStringLiteral("Hedef"), coordinates);
  form->addRow(QString(), station_button_);
  form->addRow(QString(), target_hint_);
  form->addRow(QStringLiteral("Algoritma"), algorithm_);

  start_button_ = new QPushButton(QStringLiteral("Başlat"));
  start_button_->setMinimumHeight(36);
  stop_button_ = new QPushButton;
  stop_button_->setMinimumHeight(52);
  reset_button_ = new QPushButton(QStringLiteral("Sıfırla"));
  message_label_ = new QLabel;
  message_label_->setWordWrap(true);

  auto *layout = new QVBoxLayout;
  layout->addWidget(phase_label_);
  layout->addWidget(summary_label_);
  layout->addLayout(form);
  layout->addWidget(start_button_);
  layout->addWidget(stop_button_);
  layout->addWidget(reset_button_);
  layout->addWidget(message_label_);
  layout->addStretch();
  setLayout(layout);

  connect(start_button_, &QPushButton::clicked, this, &MissionPanel::startMission);
  connect(stop_button_, &QPushButton::clicked, this, &MissionPanel::toggleStop);
  connect(reset_button_, &QPushButton::clicked, this, &MissionPanel::resetMission);
  connect(station_button_, &QPushButton::clicked, this, &MissionPanel::aimAtStation);
  for (QDoubleSpinBox *box : {target_x_, target_y_})
    connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MissionPanel::refreshTargetHint);

  auto *timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &MissionPanel::checkConnection);
  timer->start(kConnectionCheckPeriodMs);
}

void MissionPanel::onInitialize() {
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  connectTopics();
}

void MissionPanel::connectTopics() {
  start_client_ = node_->create_client<StartMission>("/ground_station/start");
  stop_client_ = node_->create_client<SetBool>("/ground_station/stop");
  reset_client_ = node_->create_client<Trigger>("/ground_station/reset");
  status_subscription_ = node_->create_subscription<MissionStatus>(
    "/mission/status", rclcpp::QoS(10).reliable(), [this](const MissionStatus::ConstSharedPtr status) {
      runInGui([this, status]() { showStatus(*status); });
    });
  station_subscription_ = node_->create_subscription<geometry_msgs::msg::PointStamped>(
    "/ground_station/station", rclcpp::QoS(1).reliable().transient_local(),
    [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr message) {
      runInGui([this, message]() {
        station_ = message->point;
        aimAtStation();
      });
    });
  clicked_subscription_ = node_->create_subscription<geometry_msgs::msg::PointStamped>(
    "/clicked_point", rclcpp::QoS(5), [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr message) {
      runInGui([this, message]() { setTarget(message->point); });
    });
}

void MissionPanel::startMission() {
  if (!start_client_ || !start_client_->service_is_ready()) {
    showReply(false, "Yer istasyonu yanıt vermiyor.");
    return;
  }
  auto request = std::make_shared<StartMission::Request>();
  request->position.x = target_x_->value();
  request->position.y = target_y_->value();
  request->algorithm = algorithm_->currentData().toString().toStdString();
  start_client_->async_send_request(request, [this](rclcpp::Client<StartMission>::SharedFuture future) {
    const auto reply = future.get();
    runInGui([this, reply]() { showReply(reply->accepted, reply->message); });
  });
}

void MissionPanel::toggleStop() {
  if (!stop_client_ || !stop_client_->service_is_ready()) {
    showReply(false, "Yer istasyonu yanıt vermiyor. Sinyali kesilen robotlar 5 saniyede kendiliğinden durur.");
    return;
  }
  auto request = std::make_shared<SetBool::Request>();
  request->data = !stopped_;
  stop_client_->async_send_request(request, [this](rclcpp::Client<SetBool>::SharedFuture future) {
    const auto reply = future.get();
    runInGui([this, reply]() { showReply(reply->success, reply->message); });
  });
}

void MissionPanel::resetMission() {
  if (!reset_client_ || !reset_client_->service_is_ready()) {
    showReply(false, "Yer istasyonu yanıt vermiyor.");
    return;
  }
  if (running_) {
    const auto answer =
      QMessageBox::question(this, QStringLiteral("Görevi sıfırla"),
                            QStringLiteral("Görev sürüyor. Robotlar durdurulup başlangıca alınsın ve harita silinsin mi?"));
    if (answer != QMessageBox::Yes)
      return;
  }
  reset_client_->async_send_request(
    std::make_shared<Trigger::Request>(), [this](rclcpp::Client<Trigger>::SharedFuture future) {
      const auto reply = future.get();
      runInGui([this, reply]() { showReply(reply->success, reply->message); });
    });
}

void MissionPanel::aimAtStation() {
  if (station_)
    setTarget(*station_);
}

void MissionPanel::setTarget(const geometry_msgs::msg::Point &point) {
  target_x_->setValue(point.x);
  target_y_->setValue(point.y);
  refreshTargetHint();
}

void MissionPanel::refreshTargetHint() {
  if (!station_) {
    target_hint_->clear();
    return;
  }
  const double distance = std::hypot(target_x_->value() - station_->x, target_y_->value() - station_->y);
  const bool on_station = distance <= kStationTolerance;
  target_hint_->setText(on_station ? QStringLiteral("Hedef: varış panosu")
                                   : QStringLiteral("Uyarı: burada pano yok, varış onayı gelmez."));
  target_hint_->setStyleSheet(on_station ? QString() : QStringLiteral("color:#c62828;"));
}

void MissionPanel::showStatus(const MissionStatus &status) {
  last_status_ = std::chrono::steady_clock::now();
  connected_ = true;
  const uint8_t phase = status.phase.value;
  stopped_ = phase == MissionState::EMERGENCY_STOP;
  running_ = phase != MissionState::IDLE && phase != MissionState::COMPLETED && phase != MissionState::INACTIVE;

  paintPhase(phase_label_, describePhase(phase));
  const QString leader = status.leader_id ? QString::number(status.leader_id) : QStringLiteral("yok");
  summary_label_->setText(QStringLiteral("Lider: %1   Tamamlayan: %2/%3   Pasif: %4")
                            .arg(leader)
                            .arg(status.completed_robots)
                            .arg(status.total_robots)
                            .arg(status.inactive_robots));

  start_button_->setEnabled(phase == MissionState::IDLE && status.total_robots > 0);
  reset_button_->setEnabled(status.total_robots > 0);
  stop_button_->setEnabled(true);
  stop_button_->setText(stopped_ ? QStringLiteral("DEVAM ET") : QStringLiteral("ACİL DURDUR"));
  stop_button_->setStyleSheet(
    QStringLiteral("background:%1;color:white;font-size:16px;font-weight:bold;")
      .arg(stopped_ ? QStringLiteral("#1b7f3b") : QStringLiteral("#c62828")));
}

void MissionPanel::showDisconnected() {
  connected_ = false;
  paintPhase(phase_label_, {QStringLiteral("Yer istasyonu yok"), QStringLiteral("#3c4043")});
  summary_label_->setText(QStringLiteral("Bağlantı bekleniyor"));
  start_button_->setEnabled(false);
  reset_button_->setEnabled(false);
  stop_button_->setEnabled(false);
  stop_button_->setText(QStringLiteral("ACİL DURDUR"));
  stop_button_->setStyleSheet(QString());
}

void MissionPanel::checkConnection() {
  if (connected_ && std::chrono::steady_clock::now() - last_status_ > kConnectionTimeout)
    showDisconnected();
  if (std::chrono::steady_clock::now() - last_reply_ > kMessageLifetime)
    message_label_->clear();
}

void MissionPanel::showReply(bool accepted, const std::string &message) {
  last_reply_ = std::chrono::steady_clock::now();
  message_label_->setText(QString::fromStdString(message));
  message_label_->setStyleSheet(accepted ? QString() : QStringLiteral("color:#c62828;"));
}

void MissionPanel::runInGui(std::function<void()> action) {
  QMetaObject::invokeMethod(this, std::move(action), Qt::AutoConnection);
}

}  // namespace swarm_ground_station

PLUGINLIB_EXPORT_CLASS(swarm_ground_station::MissionPanel, rviz_common::Panel)
