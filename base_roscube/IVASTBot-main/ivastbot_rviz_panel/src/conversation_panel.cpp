#include "ivastbot_rviz_panel/conversation_panel.hpp"

#include <QFrame>
#include <QFont>
#include <QHBoxLayout>
#include <QScrollBar>
#include <QSizePolicy>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>

// ── Color palette ─────────────────────────────────────────────────────────────
namespace
{
constexpr const char * BG          = "#0f0f1a";
constexpr const char * HEADER      = "#16213e";
constexpr const char * USER_BUBBLE = "#1565c0";
constexpr const char * BOT_BUBBLE  = "#1e1e2e";
constexpr const char * TEXT_COL    = "#e8e8f0";
constexpr const char * SUBTEXT     = "#7070a0";
constexpr const char * BORDER      = "#2a2a4a";
constexpr const char * BTN_START   = "#2e7d32";
constexpr const char * BTN_STOP    = "#b71c1c";
constexpr const char * BTN_DIS     = "#333333";
}  // namespace

namespace ivastbot_rviz_panel
{

// ── Constructor / Destructor ──────────────────────────────────────────────────

ConversationPanel::ConversationPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setupUi();
  setupRos();
}

ConversationPanel::~ConversationPanel()
{
  if (_executor) {
    _executor->cancel();
  }
  if (_spinThread.joinable()) {
    _spinThread.join();
  }
}

// ── UI setup ─────────────────────────────────────────────────────────────────

void ConversationPanel::setupUi()
{
  auto * root = new QVBoxLayout(this);
  root->setContentsMargins(0, 0, 0, 0);
  root->setSpacing(0);
  setStyleSheet(QString("background:%1;").arg(BG));

  // ── Status row: [●] [state label] ──────────────────────────────────────────
  auto * statusRow = new QFrame;
  statusRow->setFixedHeight(34);
  statusRow->setStyleSheet(
    QString("background:%1; border-bottom:1px solid %2;").arg(HEADER, BORDER));

  auto * srl = new QHBoxLayout(statusRow);
  srl->setContentsMargins(8, 0, 8, 0);
  srl->setSpacing(5);

  _indicator = new QLabel("●");
  _indicator->setStyleSheet(
    QString("color:#f9a825; font-size:13pt; background:transparent;"));

  _indLabel = new QLabel("Đang tải...");
  _indLabel->setStyleSheet(
    QString("color:%1; font-size:9pt; background:transparent;").arg(SUBTEXT));

  srl->addWidget(_indicator);
  srl->addWidget(_indLabel);
  srl->addStretch();
  root->addWidget(statusRow);

  // ── Chat area ───────────────────────────────────────────────────────────────
  _chat = new QTextBrowser;
  _chat->setReadOnly(true);
  _chat->setOpenLinks(false);
  _chat->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  _chat->setStyleSheet(
    QString(
      "QTextBrowser{"
      "  background:%1; border:none; padding:6px;"
      "}"
      "QScrollBar:vertical{"
      "  background:%2; width:5px; margin:0;"
      "}"
      "QScrollBar::handle:vertical{"
      "  background:#444; border-radius:2px; min-height:20px;"
      "}"
      "QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical{"
      "  height:0px;"
      "}")
    .arg(BG, HEADER));

  renderChat();
  root->addWidget(_chat, 1);

  // ── One-line status text ────────────────────────────────────────────────────
  _status = new QLabel("Đang kết nối...");
  _status->setAlignment(Qt::AlignCenter);
  _status->setFixedHeight(22);
  _status->setStyleSheet(
    QString(
      "color:%1; font-size:8pt;"
      " background:%2; border-top:1px solid %3;")
    .arg(SUBTEXT, HEADER, BORDER));
  root->addWidget(_status);

  // ── Button row ──────────────────────────────────────────────────────────────
  auto * btnBar = new QFrame;
  btnBar->setFixedHeight(46);
  btnBar->setStyleSheet(
    QString("background:%1; border-top:1px solid %2;").arg(HEADER, BORDER));

  auto * bbl = new QHBoxLayout(btnBar);
  bbl->setContentsMargins(8, 6, 8, 6);
  bbl->setSpacing(8);

  _btnStart = new QPushButton("▶  Bắt đầu");
  _btnStop  = new QPushButton("■  Kết thúc");

  for (auto * btn : {_btnStart, _btnStop}) {
    btn->setFixedHeight(32);
    btn->setFont(QFont("Arial", 9, QFont::Bold));
    btn->setCursor(Qt::PointingHandCursor);
  }
  _btnStart->setStyleSheet(btnCss(BTN_START));
  _btnStop->setStyleSheet(btnCss(BTN_STOP));
  _btnStart->setEnabled(false);
  _btnStop->setEnabled(false);

  connect(_btnStart, &QPushButton::clicked, this, &ConversationPanel::onStartClicked);
  connect(_btnStop,  &QPushButton::clicked, this, &ConversationPanel::onStopClicked);

  bbl->addWidget(_btnStart);
  bbl->addWidget(_btnStop);
  root->addWidget(btnBar);

  // ── Wire cross-thread signals → GUI slots ───────────────────────────────────
  connect(this, &ConversationPanel::sigServiceReady,   this, &ConversationPanel::onServiceReady);
  connect(this, &ConversationPanel::sigPipelineReady,  this, &ConversationPanel::onPipelineReady);
  connect(this, &ConversationPanel::sigSessionChanged, this, &ConversationPanel::onSessionChanged);
  connect(this, &ConversationPanel::sigSttPartial,     this, &ConversationPanel::onSttPartial);
  connect(this, &ConversationPanel::sigSttFinal,       this, &ConversationPanel::onSttFinal);
  connect(this, &ConversationPanel::sigLlmToken,       this, &ConversationPanel::onLlmToken);
  connect(this, &ConversationPanel::sigTtsStatus,      this, &ConversationPanel::onTtsStatus);
}

// ── ROS setup ─────────────────────────────────────────────────────────────────

void ConversationPanel::setupRos()
{
  // RViz2 already called rclcpp::init(); just create a new node in that context.
  _node = rclcpp::Node::make_shared("ivastbot_rviz_panel");

  auto transient_local = rclcpp::QoS(1).transient_local().reliable();

  _startCli = _node->create_client<StartSession>("/conversation/session/start");
  _stopCli  = _node->create_client<StopSession>("/conversation/session/stop");

  // Poll until session_node's services appear
  _readyTimer = _node->create_wall_timer(
    std::chrono::milliseconds(500),
    [this]() {
      if (!_servicesReady && _startCli->service_is_ready()) {
        _servicesReady = true;
        _readyTimer->cancel();
        Q_EMIT sigServiceReady();
      }
    });

  using SessionState = conversation_msgs::msg::SessionState;
  _node->create_subscription<SessionState>(
    "/conversation/session/state", transient_local,
    [this](SessionState::SharedPtr msg) {
      Q_EMIT sigSessionChanged(msg->active, QString::fromStdString(msg->reason));
    });

  using SttPartial = conversation_msgs::msg::SttPartial;
  _node->create_subscription<SttPartial>(
    "/conversation/stt/partial", 10,
    [this](SttPartial::SharedPtr msg) {
      Q_EMIT sigSttPartial(QString::fromStdString(msg->status_vi));
    });

  using SttFinal = conversation_msgs::msg::SttFinal;
  _node->create_subscription<SttFinal>(
    "/conversation/stt/final", 10,
    [this](SttFinal::SharedPtr msg) {
      Q_EMIT sigSttFinal(QString::fromStdString(msg->text));
    });

  using LlmToken = conversation_msgs::msg::LlmToken;
  _node->create_subscription<LlmToken>(
    "/conversation/llm/tokens", 100,
    [this](LlmToken::SharedPtr msg) {
      Q_EMIT sigLlmToken(
        QString::fromStdString(msg->delta), msg->is_first, msg->is_last);
    });

  using TtsStatus = conversation_msgs::msg::TtsStatus;
  _node->create_subscription<TtsStatus>(
    "/conversation/tts/status", 10,
    [this](TtsStatus::SharedPtr msg) {
      Q_EMIT sigTtsStatus(QString::fromStdString(msg->state));
    });

  using BoolMsg = std_msgs::msg::Bool;
  _node->create_subscription<BoolMsg>(
    "/conversation/pipeline/ready", transient_local,
    [this](BoolMsg::SharedPtr msg) {
      Q_EMIT sigPipelineReady(msg->data);
    });

  _executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  _executor->add_node(_node);
  _spinThread = std::thread([this]() { _executor->spin(); });
}

// ── Slot handlers (always on GUI thread via Qt queued connection) ─────────────

void ConversationPanel::onServiceReady()
{
  // Service found → session_node is up. Optimistically assume pipeline is
  // ready so the panel doesn't stay yellow when Fast-DDS skips TRANSIENT_LOCAL
  // cache delivery to in-process subscribers. If workers are still loading,
  // onPipelineReady(false) will downgrade back to yellow.
  _pipelineReady = true;
  _btnStart->setEnabled(true);
  setIndicator("green", "Sẵn sàng");
  _status->setText("Nhấn Bắt đầu để trò chuyện");
}

void ConversationPanel::onPipelineReady(bool ready)
{
  _pipelineReady = ready;
  if (_sessionActive) {
    return;  // session state takes priority
  }
  if (ready) {
    setIndicator("green", "Sẵn sàng");
    _status->setText("Nhấn Bắt đầu để trò chuyện");
  } else {
    setIndicator("yellow", "Xin chờ một xíu");
    _status->setText("Đang tải các thành phần...");
    _btnStart->setEnabled(false);
  }
}

void ConversationPanel::onSessionChanged(bool active, QString reason)
{
  _sessionActive = active;
  if (active) {
    setIndicator("green", "Đang lắng nghe");
    _status->setText("Đang lắng nghe...");
    _btnStart->setEnabled(false);
    _btnStop->setEnabled(true);
    return;
  }
  if (reason == "waiting_pipeline") {
    setIndicator("yellow", "Xin chờ một xíu");
    _status->setText("Đang tải...");
    _btnStart->setEnabled(false);
    _btnStop->setEnabled(false);
    return;
  }
  if (reason == "init" || reason == "heartbeat") {
    return;  // initial broadcast / periodic keep-alive — ignore
  }
  setIndicator("red", "Đã dừng");
  _status->setText("Phiên hội thoại đã kết thúc");
  _btnStart->setEnabled(true);
  _btnStop->setEnabled(false);
}

void ConversationPanel::onSttPartial(QString status_vi)
{
  if (_sessionActive) {
    _status->setText(status_vi);
  }
}

void ConversationPanel::onSttFinal(QString text)
{
  _messages.push_back({true, text});
  _streaming = false;
  _status->setText("Đang suy nghĩ...");
  renderChat();
}

void ConversationPanel::onLlmToken(QString delta, bool is_first, bool is_last)
{
  if (is_first) {
    _messages.push_back({false, QString()});
    _streaming = true;
    setIndicator("blue", "Đang suy nghĩ");
  }
  if (!delta.isEmpty() && !_messages.empty()) {
    _messages.back().text += delta;
  }
  if (is_last) {
    _streaming = false;
  }
  renderChat();
}

void ConversationPanel::onTtsStatus(QString state)
{
  if (state == "speaking") {
    setIndicator("magenta", "Đang nói");
    _status->setText("iVASTBot đang nói...");
  } else if (state == "idle" && _sessionActive) {
    setIndicator("green", "Đang lắng nghe");
    _status->setText("Đang lắng nghe...");
  }
}

void ConversationPanel::onStartClicked()
{
  _btnStart->setEnabled(false);
  _messages.clear();
  _streaming = false;
  renderChat();
  if (_startCli->service_is_ready()) {
    _startCli->async_send_request(std::make_shared<StartSession::Request>());
  }
}

void ConversationPanel::onStopClicked()
{
  _btnStop->setEnabled(false);
  if (_stopCli->service_is_ready()) {
    _stopCli->async_send_request(std::make_shared<StopSession::Request>());
  }
}

// ── Helpers ───────────────────────────────────────────────────────────────────

void ConversationPanel::renderChat()
{
  QString html = QString(
    "<html><body style=\""
    "background:%1; color:%2;"
    " font-family:Arial,sans-serif; font-size:9pt;"
    " margin:0; padding:4px;\">")
    .arg(BG, TEXT_COL);

  for (size_t i = 0; i < _messages.size(); ++i) {
    const auto & msg = _messages[i];
    const bool   last = (i == _messages.size() - 1);
    const QString text = esc(msg.text);

    if (msg.is_user) {
      html += QString(
        "<div style=\"text-align:right; margin:5px 0;\">"
        "<span style=\"display:inline-block;"
        " background:%1; color:#fff;"
        " padding:5px 9px; border-radius:12px 12px 3px 12px;"
        " max-width:82%; text-align:left; word-break:break-word;\">"
        "<span style=\"font-size:8pt; opacity:0.65;\">Bạn</span><br>%2"
        "</span></div>")
        .arg(USER_BUBBLE, text);
    } else {
      const QString cursor =
        (_streaming && last) ? "<span style=\"opacity:0.5;\">▌</span>" : "";
      html += QString(
        "<div style=\"text-align:left; margin:5px 0;\">"
        "<span style=\"display:inline-block;"
        " background:%1; color:%2;"
        " padding:5px 9px;"
        " border-radius:12px 12px 12px 3px; border:1px solid %3;"
        " max-width:82%; word-break:break-word;\">"
        "<span style=\"font-size:8pt; opacity:0.65;\">iVASTBot</span>"
        "<br>%4%5"
        "</span></div>")
        .arg(BOT_BUBBLE, TEXT_COL, BORDER, text, cursor);
    }
  }
  html += "</body></html>";

  auto * bar = _chat->verticalScrollBar();
  const bool atBottom = bar->value() >= bar->maximum() - 40;
  _chat->setHtml(html);
  if (atBottom || _streaming) {
    bar->setValue(bar->maximum());
  }
}

void ConversationPanel::setIndicator(const QString & color_key, const QString & label)
{
  _indicator->setStyleSheet(
    QString("color:%1; font-size:13pt; background:transparent;")
    .arg(indColor(color_key)));
  _indLabel->setText(label);
}

QString ConversationPanel::indColor(const QString & key)
{
  if (key == "yellow")  return "#f9a825";
  if (key == "green")   return "#43a047";
  if (key == "blue")    return "#1e88e5";
  if (key == "magenta") return "#ab47bc";
  if (key == "red")     return "#e53935";
  return "#888888";
}

QString ConversationPanel::esc(const QString & s)
{
  QString r = s;
  r.replace("&", "&amp;");
  r.replace("<", "&lt;");
  r.replace(">", "&gt;");
  r.replace("\n", "<br>");
  return r;
}

QString ConversationPanel::btnCss(const QString & color)
{
  // Qt5 stylesheets don't support 8-digit hex (#RRGGBBAA) — use rgba() instead
  bool ok = false;
  int r = color.mid(1, 2).toInt(&ok, 16);
  int g = color.mid(3, 2).toInt(&ok, 16);
  int b = color.mid(5, 2).toInt(&ok, 16);
  return QString(
    "QPushButton{"
    "  background:%1; color:white; border:none;"
    "  border-radius:6px; padding:0 10px; font-size:9pt;"
    "}"
    "QPushButton:hover{ background:rgba(%2,%3,%4,200); }"
    "QPushButton:pressed{ background:rgba(%2,%3,%4,160); }"
    "QPushButton:disabled{ background:%5; color:#666; }")
    .arg(color)
    .arg(r).arg(g).arg(b)
    .arg(BTN_DIS);
}

}  // namespace ivastbot_rviz_panel

PLUGINLIB_EXPORT_CLASS(ivastbot_rviz_panel::ConversationPanel, rviz_common::Panel)
