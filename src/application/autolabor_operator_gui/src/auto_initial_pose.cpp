#include <autolabor_operator_gui/main_window.h>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QtConcurrent/QtConcurrentRun>
#include <std_srvs/Trigger.h>

namespace autolabor_operator_gui
{
void MainWindow::requestAutomaticInitialPose()
{
  if (auto_pose_request_pending_) return;
  auto_pose_request_pending_ = true;
  rviz_auto_pose_button_->setEnabled(false);
  rviz_auto_pose_status_->setText(QStringLiteral("正在提交本次匹配请求…"));
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this, [this, watcher]() {
    const QString result = watcher->result();
    auto_pose_request_pending_ = false;
    rviz_auto_pose_status_->setText(result.section('|', 1));
    appendEvent(QStringLiteral("自动匹配位姿：") + result.section('|', 1), result.startsWith("ERR|"));
    if (result.startsWith("OK|")) rviz_follow_after_initial_pose_ = true;
    watcher->deleteLater();
  });
  watcher->setFuture(QtConcurrent::run([]() {
    ros::NodeHandle node;
    auto client = node.serviceClient<std_srvs::Trigger>("/fast_lio/auto_initialize", false);
    if (!client.waitForExistence(ros::Duration(.5)))
      return QStringLiteral("ERR|自动匹配服务未连接");
    std_srvs::Trigger request;
    if (!client.call(request)) return QStringLiteral("ERR|自动匹配请求失败");
    return QString(request.response.success ? "OK|" : "ERR|") + QString::fromStdString(request.response.message);
  }));
}

void MainWindow::updateAutomaticInitialPose(const TelemetrySnapshot& data, bool map_ready)
{
  if (!rviz_auto_pose_button_ || !rviz_auto_pose_status_) return;
  const bool visible = static_map_mode_ && !online_mapping_;
  rviz_auto_pose_button_->setVisible(visible);
  rviz_auto_pose_status_->setVisible(visible);
  const auto status = QJsonDocument::fromJson(QByteArray::fromStdString(data.auto_pose_status)).object();
  const QString state = status["state"].toString();
  const auto details = status["details"].toObject();
  const bool busy = status["busy"].toBool();
  rviz_auto_pose_button_->setEnabled(map_ready && master_online_ && !auto_pose_request_pending_ && !busy);
  rviz_auto_pose_button_->setText(busy ? QStringLiteral("正在匹配…") : QStringLiteral("自动匹配位姿"));
  if (auto_pose_request_pending_) return;
  QString text = QStringLiteral("自动匹配待命：只在点击后搜索一次；失败不会自动重试。");
  if (state == "SEARCHING" || state == "REFINING")
    text = QStringLiteral("正在搜索旧地图中的位置与朝向…");
  else if (state == "CANDIDATE")
    text = QStringLiteral("正在核对三维候选位置 %1…").arg(details["rank"].toInt()+1);
  else if (state == "HANDED_TO_LOCALIZER")
    text = QStringLiteral("已找到候选位姿，等待三维定位器精对齐…");
  else if (state == "LOCALIZED")
    text = QStringLiteral("上次自动匹配成功；当前定位状态见 FAST-LIO / map 面板。");
  else if (state == "AMBIGUOUS_OR_NO_MATCH" || state == "FRESH_SCAN_REJECTED")
    text = QStringLiteral("未找到唯一可靠的位置：可能不在此地图内，或环境过于相似；未设置初值。");
  else if (state == "MANUAL_OVERRIDE")
    text = QStringLiteral("本次自动匹配已被手动初始位姿替代。");
  else if (state == "LOCALIZER_NOT_CONFIRMED")
    text = QStringLiteral("候选已提交，但定位器尚未确认成功；可查看实时定位状态。");
  else if (state == "ERROR")
    text = QStringLiteral("本次未完成匹配：") + details["reason"].toString();
  if ((state == "LOCALIZED" || state == "AMBIGUOUS_OR_NO_MATCH") &&
      details.contains("overlap") && details.contains("rmse"))
    text += QStringLiteral("  匹配重叠率 %1% · 残差 %2 m")
        .arg(details["overlap"].toDouble()*100., 0, 'f', 1)
        .arg(details["rmse"].toDouble(), 0, 'f', 3);
  rviz_auto_pose_status_->setText(text);
}
}  // namespace autolabor_operator_gui
