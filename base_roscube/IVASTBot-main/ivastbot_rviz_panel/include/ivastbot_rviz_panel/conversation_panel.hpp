#pragma once

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <thread>
#include <vector>

#include <QString>
#include <QLabel>
#include <QPushButton>
#include <QTextBrowser>

#include <conversation_msgs/msg/session_state.hpp>
#include <conversation_msgs/msg/stt_partial.hpp>
#include <conversation_msgs/msg/stt_final.hpp>
#include <conversation_msgs/msg/llm_token.hpp>
#include <conversation_msgs/msg/tts_status.hpp>
#include <conversation_msgs/srv/start_session.hpp>
#include <conversation_msgs/srv/stop_session.hpp>
#include <std_msgs/msg/bool.hpp>

namespace ivastbot_rviz_panel
{

class ConversationPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ConversationPanel(QWidget * parent = nullptr);
  ~ConversationPanel() override;

Q_SIGNALS:
  void sigServiceReady();
  void sigPipelineReady(bool ready);
  void sigSessionChanged(bool active, QString reason);
  void sigSttPartial(QString status_vi);
  void sigSttFinal(QString text);
  void sigLlmToken(QString delta, bool is_first, bool is_last);
  void sigTtsStatus(QString state);

private Q_SLOTS:
  void onServiceReady();
  void onPipelineReady(bool ready);
  void onSessionChanged(bool active, QString reason);
  void onSttPartial(QString status_vi);
  void onSttFinal(QString text);
  void onLlmToken(QString delta, bool is_first, bool is_last);
  void onTtsStatus(QString state);
  void onStartClicked();
  void onStopClicked();

private:
  void setupUi();
  void setupRos();
  void renderChat();
  void setIndicator(const QString & color_key, const QString & label);
  static QString indColor(const QString & key);
  static QString esc(const QString & s);
  static QString btnCss(const QString & color);

  // — UI ——————————————————————————————————————————————————————————
  QLabel *       _indicator{nullptr};
  QLabel *       _indLabel{nullptr};
  QTextBrowser * _chat{nullptr};
  QLabel *       _status{nullptr};
  QPushButton *  _btnStart{nullptr};
  QPushButton *  _btnStop{nullptr};

  // — Chat state ——————————————————————————————————————————————————
  struct Msg { bool is_user; QString text; };
  std::vector<Msg> _messages;
  bool _streaming{false};
  bool _sessionActive{false};
  bool _pipelineReady{false};

  // — ROS ————————————————————————————————————————————————————————
  rclcpp::Node::SharedPtr _node;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> _executor;
  std::thread _spinThread;

  using StartSession = conversation_msgs::srv::StartSession;
  using StopSession  = conversation_msgs::srv::StopSession;
  rclcpp::Client<StartSession>::SharedPtr _startCli;
  rclcpp::Client<StopSession>::SharedPtr  _stopCli;
  rclcpp::TimerBase::SharedPtr            _readyTimer;
  bool _servicesReady{false};
};

}  // namespace ivastbot_rviz_panel
