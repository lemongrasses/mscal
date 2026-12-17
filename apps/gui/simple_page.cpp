// The simple page (ADR-0008): choose a calibration, collect, see whether the data is enough, compute, use the result.

#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QDir>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPainter>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QRadioButton>
#include <QSpinBox>
#include <QStorageInfo>
#include <QVBoxLayout>

#include <chrono>
#include <future>

#include "gui.hpp"

namespace mscal::gui {

using engine::CollectKind;
using engine::CollectState;

namespace {

const char* const kGreen = "#188038";
const char* const kAmber = "#b06000";
const char* const kRed = "#c5221f";
const char* const kGray = "#5f6368";

QString name_of(CollectKind k) { return k == CollectKind::CameraImu ? "Camera + IMU" : "Camera"; }

QString how_to(CollectKind k) {
  if (k == CollectKind::CameraImu) {
    return "Fix the board in place, point the camera at it and turn the rig back and forth about every axis, "
           "keeping the whole board in view. Takes about a minute.\n\n"
           "Use a short, fixed exposure: automatic exposure blurs the pictures and shifts their time.";
  }
  return "Hold the board in front of the camera and show it in many places: the middle, every corner, near and far, "
         "and tilted. Hold it still for a moment at each place; pictures are taken by themselves.";
}

}  // namespace

// ================================================================ settings

CollectSettings CollectSettings::load(Engine& engine) {
  CollectSettings s;
  const auto ws = engine.store().workspace();
  try {
    if (ws.settings.is_object() && ws.settings.contains("collect")) {
      const Json& j = ws.settings["collect"];
      s.target = j.value("target", Json());
      s.live = j.value("live", true);
      s.recording = j.value("recording", std::string());
      s.ros.camera_topic = j.value("camera_topic", s.ros.camera_topic);
      s.ros.imu_topic = j.value("imu_topic", s.ros.imu_topic);
      s.ros.domain_id = j.value("ros_domain_id", s.ros.domain_id);
      s.ros.localhost_only = j.value("ros_localhost_only", s.ros.localhost_only);
    }
  } catch (const std::exception&) {
    s = CollectSettings{};  // not as this version writes it: ask again
  }
  return s;
}

Status CollectSettings::save(Engine& engine) const {
  auto ws = engine.store().workspace();
  if (!ws.settings.is_object()) ws.settings = Json::object();
  ws.settings["collect"] = {{"target", target},
                            {"live", live},
                            {"recording", recording},
                            {"camera_topic", ros.camera_topic},
                            {"imu_topic", ros.imu_topic},
                            {"ros_domain_id", ros.domain_id},
                            {"ros_localhost_only", ros.localhost_only}};
  return engine.store().save_workspace(ws);
}

CollectSettingsDialog::CollectSettingsDialog(const CollectSettings& s, QWidget* parent) : QDialog(parent), start_(s) {
  setWindowTitle("Settings");
  auto* lay = new QVBoxLayout(this);
  auto* board = new QGroupBox("Calibration board");
  auto* bl = new QVBoxLayout(board);
  target_ = new TargetEditor;
  if (!s.target.is_null()) target_->set_value(s.target);
  bl->addWidget(target_);
  lay->addWidget(board);

  auto* source = new QGroupBox("Collect from");
  auto* sl = new QVBoxLayout(source);
  live_ = new QRadioButton("Live sensors (the ROS 2 drivers that are running)");
  recorded_ = new QRadioButton("A recording");
  live_->setChecked(s.live), recorded_->setChecked(!s.live);
  auto* ros = new QWidget;
  auto* rf = new QFormLayout(ros);
  camera_topic_ = new QLineEdit(qs(s.ros.camera_topic));
  imu_topic_ = new QLineEdit(qs(s.ros.imu_topic));
  camera_topic_->setObjectName("camera_topic"), imu_topic_->setObjectName("imu_topic");
  domain_ = new QSpinBox;
  domain_->setRange(0, 232);
  domain_->setValue(s.ros.domain_id);
  localhost_ = new QCheckBox("drivers run on this computer");
  localhost_->setChecked(s.ros.localhost_only);
  rf->addRow("Camera topic", camera_topic_);
  rf->addRow("IMU topic", imu_topic_);
  const QByteArray env = qgetenv("ROS_DOMAIN_ID");
  if (!env.isEmpty()) {
    domain_->setEnabled(false);
    domain_->setToolTip("ROS_DOMAIN_ID is set where mscal was started: " + env);
    rf->addRow("ROS domain", new QLabel(QString::fromLocal8Bit(env) + " (from ROS_DOMAIN_ID)"));
    domain_->setParent(ros);
    domain_->hide();
  } else {
    rf->addRow("ROS domain", domain_);
  }
  rf->addRow("", localhost_);
  auto* rec = new QWidget;
  auto* rl = new QHBoxLayout(rec);
  folder_ = new QLineEdit(qs(s.recording));
  folder_->setObjectName("recording_folder");
  folder_->setPlaceholderText("folder of the recorded dataset");
  auto* browse = new QPushButton("Browse…");
  connect(browse, &QPushButton::clicked, this, [this] {
    const QString d = QFileDialog::getExistingDirectory(this, "Recorded dataset", folder_->text());
    if (!d.isEmpty()) folder_->setText(d);
  });
  rl->addWidget(folder_, 1), rl->addWidget(browse);
  sl->addWidget(live_), sl->addWidget(ros), sl->addWidget(recorded_), sl->addWidget(rec);
  ros->setEnabled(s.live), rec->setEnabled(!s.live);
  connect(live_, &QRadioButton::toggled, this, [ros, rec](bool on) { ros->setEnabled(on), rec->setEnabled(!on); });
  lay->addWidget(source);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  lay->addWidget(buttons);
}

CollectSettings CollectSettingsDialog::value() const {
  CollectSettings s = start_;
  s.target = target_->value();
  s.live = live_->isChecked();
  s.recording = ss(folder_->text().trimmed());
  s.ros.camera_topic = ss(camera_topic_->text().trimmed());
  s.ros.imu_topic = ss(imu_topic_->text().trimmed());
  s.ros.domain_id = domain_->value();
  s.ros.localhost_only = localhost_->isChecked();
  return s;
}

// ================================================================ view

CollectView::CollectView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(360, 240);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void CollectView::set_text(const QString& text) {
  text_ = text;
  image_ = {};
  badge_.clear();
  update();
}

void CollectView::set_preview(engine::CollectPreview p, const QString& badge, const QColor& color) {
  p_ = std::move(p);
  image_ = QImage(p_.gray.data(), p_.width, p_.height, p_.width, QImage::Format_Grayscale8).copy();
  badge_ = badge, color_ = color;
  update();
}

void CollectView::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), QColor("#202124"));
  QFont f = font();
  if (image_.isNull()) {
    f.setPointSizeF(f.pointSizeF() * 1.5);
    g.setFont(f);
    g.setPen(QColor("#e8eaed"));
    g.drawText(rect().adjusted(40, 20, -40, -20), Qt::AlignCenter | Qt::TextWordWrap, text_);
    return;
  }
  g.setRenderHint(QPainter::Antialiasing);
  g.setRenderHint(QPainter::SmoothPixmapTransform);
  const double k = std::min(static_cast<double>(width()) / p_.width, static_cast<double>(height()) / p_.height);
  const QRectF at((width() - k * p_.width) / 2, (height() - k * p_.height) / 2, k * p_.width, k * p_.height);
  g.drawImage(at, image_);
  g.setPen(QPen(QColor("#34a853"), 2));
  if (p_.detected) {
    for (const auto& c : p_.corners) g.drawEllipse(at.topLeft() + k * QPointF(c[0], c[1]), 3.5, 3.5);
  }
  if (!badge_.isEmpty()) {
    f.setBold(true);
    f.setPointSizeF(f.pointSizeF() * 1.4);
    g.setFont(f);
    const QRectF box = g.fontMetrics().boundingRect(badge_).adjusted(0, 0, 24, 12);
    const QRectF place(at.left() + 12, at.top() + 12, box.width(), box.height());
    g.setPen(Qt::NoPen);
    g.setBrush(color_);
    g.drawRoundedRect(place, 6, 6);
    g.setPen(Qt::white);
    g.drawText(place, Qt::AlignCenter, badge_);
  }
}

// ================================================================ page

struct SimplePage::Validating {
  std::future<Result<model::Validation>> done;
};

SimplePage::SimplePage(QWidget* parent) : Page(parent) {
  auto* lay = new QVBoxLayout(this);
  lay->setContentsMargins(16, 12, 16, 12);
  lay->setSpacing(12);
  const auto scaled = [](QWidget* w, double k, bool bold = false) {
    QFont f = w->font();
    f.setPointSizeF(f.pointSizeF() * k);
    f.setBold(bold);
    w->setFont(f);
  };

  auto* top = new QHBoxLayout;
  camera_ = new QPushButton, camera_imu_ = new QPushButton;
  camera_->setObjectName("simple_camera"), camera_imu_->setObjectName("simple_camera_imu");
  auto* group = new QButtonGroup(this);
  for (auto* b : {camera_, camera_imu_}) {
    b->setCheckable(true);
    b->setMinimumHeight(44);
    scaled(b, 1.2);
    group->addButton(b);
    top->addWidget(b);
  }
  connect(camera_, &QPushButton::clicked, this, [this] { choose(CollectKind::CameraIntrinsics); });
  connect(camera_imu_, &QPushButton::clicked, this, [this] { choose(CollectKind::CameraImu); });
  top->addStretch(1);
  source_label_ = new QLabel;
  source_label_->setStyleSheet(QString("color:%1").arg(kGray));
  top->addWidget(source_label_);
  lay->addLayout(top);

  auto* middle = new QHBoxLayout;
  middle->setSpacing(18);
  view_ = new CollectView;
  middle->addWidget(view_, 3);
  auto* side = new QWidget;
  side->setMinimumWidth(380);
  auto* sl = new QVBoxLayout(side);
  sl->setContentsMargins(0, 0, 0, 0);
  sl->setSpacing(12);
  headline_ = new QLabel;
  headline_->setObjectName("simple_headline");
  scaled(headline_, 2.4, true);
  headline_->setWordWrap(true);
  hint_ = new QLabel;
  hint_->setObjectName("simple_hint");
  scaled(hint_, 1.6);
  hint_->setWordWrap(true);
  bars_host_ = new QWidget;
  new QVBoxLayout(bars_host_);
  bars_host_->layout()->setContentsMargins(0, 0, 0, 0);
  notes_ = new QLabel;
  notes_->setObjectName("simple_notes");
  notes_->setWordWrap(true);
  notes_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  command_ = new QPlainTextEdit;
  command_->setObjectName("simple_command");
  command_->setReadOnly(true);
  command_->setMaximumHeight(110);
  command_->hide();
  sl->addWidget(headline_), sl->addWidget(hint_), sl->addWidget(command_), sl->addWidget(bars_host_), sl->addWidget(notes_);
  sl->addStretch(1);
  middle->addWidget(side, 2);
  lay->addLayout(middle, 1);

  auto* bottom = new QHBoxLayout;
  start_ = new QPushButton, compute_ = new QPushButton("Compute"), use_ = new QPushButton("Use this result"), save_ = new QPushButton("Save result…");
  review_ = new QPushButton("Review pictures…");
  review_->setObjectName("simple_review");
  review_->setToolTip("See which pictures are used and why, and change it. Nothing recorded is lost.");
  start_->setObjectName("simple_start"), compute_->setObjectName("simple_compute"), use_->setObjectName("simple_use"), save_->setObjectName("simple_save");
  check_ = new QPushButton("Check it"), leave_ = new QPushButton("Leave it");
  check_->setObjectName("simple_check"), leave_->setObjectName("simple_leave");
  leave_->setToolTip("Do not ask again. The files stay where they are.");
  for (auto* b : {start_, compute_, use_, save_, review_, check_, leave_}) {
    b->setMinimumHeight(52);
    b->setMinimumWidth(180);
    scaled(b, 1.4);
    bottom->addWidget(b);
  }
  connect(start_, &QPushButton::clicked, this, &SimplePage::start_or_stop);
  connect(compute_, &QPushButton::clicked, this, &SimplePage::compute);
  connect(use_, &QPushButton::clicked, this, &SimplePage::use_result);
  connect(save_, &QPushButton::clicked, this, &SimplePage::save_result);
  connect(review_, &QPushButton::clicked, this, &SimplePage::review);
  connect(check_, &QPushButton::clicked, this, &SimplePage::check_unfinished);
  connect(leave_, &QPushButton::clicked, this, &SimplePage::leave_unfinished);
  bottom->addStretch(1);
  settings_btn_ = new QPushButton("Settings…");
  settings_btn_->setObjectName("simple_settings");
  auto* more = new QPushButton("Advanced…");
  more->setObjectName("simple_advanced");
  more->setToolTip("LiDAR and IMU noise calibration, all recordings, runs and results");
  connect(settings_btn_, &QPushButton::clicked, this, &SimplePage::edit_settings);
  connect(more, &QPushButton::clicked, this, &SimplePage::advanced);
  bottom->addWidget(settings_btn_), bottom->addWidget(more);
  lay->addLayout(bottom);

  source_ = [this](CollectKind k) {
    return settings_.live ? engine::live_source(settings_.ros, k) : engine::replay_source(settings_.recording, k);
  };
  timer_.setInterval(80);
  connect(&timer_, &QTimer::timeout, this, &SimplePage::poll);
  refresh();
}

SimplePage::~SimplePage() { release(); }

void SimplePage::release() {
  timer_.stop();
  collector_.reset();
  if (run_) {
    run_->cancel();
    (void)run_->wait();
    run_.reset();
  }
  validating_.reset();  // waits for it
  engine_ = nullptr;
  slots_.clear();
  validation_id_.clear(), task_id_.clear();
  compute_next_ = false;
  stage_ = Stage::Idle;
}

void SimplePage::set_engine(Engine* e) {
  Page::set_engine(e);
  settings_ = e ? CollectSettings::load(*e) : CollectSettings{};
  if (e) {  // a collection that was cut off: open where it belongs
    slots_ = e->active_slots(false);
    unfinished_ = engine::unfinished_collections(*e);
    if (!unfinished_.empty() && (unfinished_.front().kind == CollectKind::CameraIntrinsics || slot(CollectKind::CameraIntrinsics))) kind_ = unfinished_.front().kind;
  }
}

const engine::SlotStatus* SimplePage::slot(CollectKind kind) const {
  if (!engine_) return nullptr;
  // For the sensors this page uses; with several of a role there is no answer (show_idle says so).
  const auto c = engine::find_collect_sensor(*engine_, model::SensorRole::Camera), i = engine::find_collect_sensor(*engine_, model::SensorRole::Imu);
  if (!c.ok() || (kind == CollectKind::CameraImu && !i.ok())) return nullptr;
  const std::string cam = c.value(), imu = i.ok() ? i.value() : std::string();
  const std::string key = kind == CollectKind::CameraImu ? model::slot_key("camera_imu", {cam, imu}) : model::slot_key("camera_intrinsics", {cam});
  for (const auto& s : slots_) {
    if (s.slot_key == key) return &s;
  }
  return nullptr;
}

void SimplePage::refresh() {
  slots_ = engine_ ? engine_->active_slots(false) : std::vector<engine::SlotStatus>{};
  unfinished_ = engine_ && !collector_ ? engine::unfinished_collections(*engine_) : std::vector<engine::UnfinishedCollection>{};
  int n = 0;
  for (auto* b : {camera_, camera_imu_}) {
    const CollectKind k = b == camera_ ? CollectKind::CameraIntrinsics : CollectKind::CameraImu;
    const auto* s = slot(k);
    b->setText(QString("  %1  %2%3  ").arg(++n).arg(name_of(k), !s ? "" : s->reasons.empty() ? "  ✓ done" : "  – out of date"));
    b->setChecked(k == kind_);
  }
  source_label_->setText(!engine_ ? "" : settings_.live ? "Live sensors" : "Recording: " + QDir(qs(settings_.recording)).dirName());
  if (stage_ == Stage::Idle || stage_ == Stage::InUse) show_idle();
}

void SimplePage::choose(CollectKind kind) {
  if (stage_ == Stage::Collecting || stage_ == Stage::Computing) return refresh();  // not in between
  kind_ = kind;
  collector_.reset();
  validation_id_.clear(), task_id_.clear();
  stage_ = Stage::Idle;
  refresh();
}

void SimplePage::say(const QString& headline, const QString& color, const QString& hint, const QStringList& notes) {
  headline_->setText(headline);
  headline_->setStyleSheet("color:" + color);
  hint_->setText(hint);
  notes_->setText(notes.join("\n\n"));
  command_->hide();
}

void SimplePage::set_stage(Stage s) {
  stage_ = s;
  const bool busy = s == Stage::Collecting || s == Stage::Computing;
  camera_->setEnabled(engine_ && (!busy || kind_ == CollectKind::CameraIntrinsics));
  camera_imu_->setEnabled(engine_ && (!busy || kind_ == CollectKind::CameraImu));
  settings_btn_->setEnabled(engine_ && !busy);
  const bool blocked = kind_ == CollectKind::CameraImu && !slot(CollectKind::CameraIntrinsics);
  start_->setEnabled(engine_ && s != Stage::Computing && !blocked);
  start_->setText(s == Stage::Collecting ? "Stop" : s == Stage::Idle ? "Start collecting" : "Collect again");
  compute_->setVisible(s != Stage::Passed && s != Stage::Failed && s != Stage::InUse);
  compute_->setEnabled(s == Stage::Collected);
  compute_->setText("Compute");
  use_->setVisible(s == Stage::Passed);
  save_->setVisible(s == Stage::InUse);
  const bool offer = !busy && !blocked && unfinished() && (s == Stage::Idle || s == Stage::InUse);
  check_->setVisible(offer), leave_->setVisible(offer);
  review_->setVisible(s == Stage::Collected ? kind_ == CollectKind::CameraIntrinsics : !busy && !task_to_review().empty());
}

void SimplePage::show_idle() {
  show_bars({});
  const auto* s = slot(kind_);
  set_stage(s ? Stage::InUse : Stage::Idle);
  if (!engine_) {
    say("No folder open", kGray, "Choose File › Open workspace… or New project…");
    view_->set_text("");
    return;
  }
  view_->set_text(how_to(kind_));
  for (const auto role : {model::SensorRole::Camera, model::SensorRole::Imu}) {
    if (role == model::SensorRole::Imu && kind_ != CollectKind::CameraImu) continue;
    if (const auto f = engine::find_collect_sensor(*engine_, role); !f.ok()) {
      start_->setEnabled(false);
      return say("Which sensor?", kAmber, qs(f.error().message));
    }
  }
  if (kind_ == CollectKind::CameraImu && !slot(CollectKind::CameraIntrinsics)) {
    say("Camera first", kAmber, "This step needs the camera's own calibration. Do step 1 and press “Use this result”.");
    return;
  }
  if (const auto* u = unfinished()) {
    return say("Not finished", kAmber,
               "The collection of " + qs(u->when) + (u->cut_off ? " was cut off." : " was closed before it was checked.") +
                   " Press “Check it” to see whether it is enough, or start a new one.",
               {"It is checked with the board in Settings."});
  }
  if (!s) return say("Not calibrated yet", kGray, "Press “Start collecting”.");
  const QString when = qs(s->active.at).left(10);
  if (s->reasons.empty()) return say("Calibrated", kGreen, "This result is in use" + (when.isEmpty() ? QString() : " since " + when) + ".");
  QStringList why;
  for (const auto& r : s->reasons) why << qs(r);
  say("Out of date", kAmber, "Collect and compute again.", why);
}

// Only the owner opens the gate (AGENTS.md): the page shows how and does not do it.
void SimplePage::show_gate(const engine::LiveGate& g) {
  if (!g.in_build) {
    return say("Live sensors not available", kAmber, "This mscal was built without them. Choose a recording in Settings.");
  }
  say("Live sensors are off", kAmber, "Run this once in a terminal to let mscal listen to the sensors, then press Start again:",
      {"mscal does not turn this on by itself. It only listens: it never changes a sensor's settings."});
  const QString file = qs(g.policy_file.string()), dir = qs(g.policy_file.parent_path().string());
  command_->setPlainText(QString("mkdir -p '%1' && echo '{\"schema\": \"mscal.hardware_policy/1\", \"hardware_enabled\": true}' > '%2'").arg(dir, file));
  command_->show();
}

void SimplePage::edit_settings() {
  if (!engine_) return;
  CollectSettingsDialog dlg(settings_, this);
  if (dlg.exec() != QDialog::Accepted) return;
  settings_ = dlg.value();
  if (auto s = settings_.save(*engine_); !s.ok()) show_error(this, s.error());
  refresh();
}

const engine::UnfinishedCollection* SimplePage::unfinished() const {
  const auto u = std::find_if(unfinished_.begin(), unfinished_.end(), [&](const auto& x) { return x.kind == kind_; });
  return u == unfinished_.end() ? nullptr : &*u;
}

// What a collection needs to know, asked for the first time; ends what was shown before.
bool SimplePage::make_request(engine::CollectRequest& req) {
  if (settings_.target.is_null()) {  // the first time: which board
    edit_settings();
    if (settings_.target.is_null()) return false;
  }
  req.kind = kind_;
  req.target = settings_.target;
  auto cam = engine::collect_sensor(*engine_, model::SensorRole::Camera);
  if (!cam.ok()) return show_error(this, cam.error()), false;
  req.camera_sensor = cam.value();
  if (kind_ == CollectKind::CameraImu) {
    auto imu = engine::collect_sensor(*engine_, model::SensorRole::Imu);
    if (!imu.ok()) return show_error(this, imu.error()), false;
    req.imu_sensor = imu.value();
  }
  collector_.reset();
  validation_id_.clear(), task_id_.clear();
  return true;
}

void SimplePage::check_unfinished() {
  if (!engine_ || !unfinished() || (stage_ != Stage::Idle && stage_ != Stage::InUse)) return;
  engine::CollectRequest req;
  const fs::path folder = unfinished()->folder;  // asking for the board refreshes the list
  if (!make_request(req)) return;
  req.out_dir = folder;
  show_bars({});
  auto c = engine::Collector::judge(*engine_, req);
  if (!c.ok()) return show_error(this, c.error());
  collector_ = std::move(c).value();
  shown_ = 0, compute_next_ = false, was_enough_ = false;
  set_stage(Stage::Collecting);
  start_->setEnabled(false);  // nothing to stop: it is being checked
  timer_.start();
  poll();
}

void SimplePage::leave_unfinished() {
  if (!engine_ || !unfinished()) return;
  if (auto s = engine::leave_collection(*engine_, unfinished()->folder); !s.ok()) return show_error(this, s.error());
  refresh();
}

void SimplePage::start_or_stop() {
  if (!engine_) return;
  if (stage_ == Stage::Collecting) {
    start_->setEnabled(false);
    collector_->stop();
    return;
  }
  if (stage_ == Stage::Computing) return;
  engine::CollectRequest req;
  if (!make_request(req)) return;
  show_bars({});
  auto device = source_(kind_);
  if (!device.ok()) {
    set_stage(Stage::Idle);
    if (device.error().code.rfind("device.gate", 0) == 0) return show_gate(engine::live_gate());
    return say("Cannot start", kRed, qs(device.error().message));
  }
  auto c = engine::Collector::start(*engine_, std::move(device).value(), req);
  if (!c.ok()) {
    set_stage(Stage::Idle);
    return say("Cannot start", kRed, qs(c.error().message));
  }
  collector_ = std::move(c).value();
  shown_ = 0, compute_next_ = false, was_enough_ = false;
  view_->set_text(how_to(kind_));
  set_stage(Stage::Collecting);
  timer_.start();
  poll();
}

void SimplePage::show_bars(const std::vector<engine::CollectBar>& bars) {
  bool same = bars.size() == bars_.size();
  for (std::size_t i = 0; same && i < bars.size(); ++i) same = bars[i].id == bars_[i].id;
  if (!same) {
    auto* lay = static_cast<QVBoxLayout*>(bars_host_->layout());
    while (auto* item = lay->takeAt(0)) {
      delete item->widget();
      delete item;
    }
    bars_.clear();
    for (const auto& b : bars) {
      auto* row = new QWidget;
      auto* r = new QHBoxLayout(row);
      r->setContentsMargins(0, 0, 0, 0);
      BarRow w{b.id, new QLabel, new QLabel, new QProgressBar};
      w.label->setText(qs(b.label));
      w.label->setMinimumWidth(155);
      w.text->setMinimumWidth(155);
      w.bar->setObjectName("bar_" + qs(b.id));
      w.bar->setRange(0, 1000);
      w.bar->setTextVisible(false);
      w.bar->setFixedHeight(14);
      r->addWidget(w.label), r->addWidget(w.bar, 1), r->addWidget(w.text);
      lay->addWidget(row);
      bars_.push_back(w);
    }
  }
  for (std::size_t i = 0; i < bars.size(); ++i) {
    const auto& b = bars[i];
    bars_[i].bar->setValue(static_cast<int>(1000 * std::clamp(b.progress, 0.0, 1.0)));
    // State also in the text, not by colour alone.
    bars_[i].bar->setStyleSheet(QString("QProgressBar{border:none;border-radius:7px;background:#e8eaed}"
                                        "QProgressBar::chunk{border-radius:7px;background:%1}")
                                    .arg(b.ok ? kGreen : b.required ? "#f29900" : "#9aa0a6"));
    bars_[i].text->setText((b.ok ? "✓ " : "") + qs(b.text));
    bars_[i].label->setToolTip(b.required ? "" : "Makes the result better; not required");
  }
}

void SimplePage::poll() {
  if (stage_ == Stage::Computing) return poll_compute();
  if (!collector_) return timer_.stop();
  const auto s = collector_->status();
  engine::CollectPreview p;
  if (collector_->preview(p, shown_)) {
    shown_ = p.serial;
    QString badge = p.taken ? "✓ taken" : !p.detected ? "no board" : s.moving_too_fast ? "hold still" : "board found";
    const QColor color(p.taken || (p.detected && !s.moving_too_fast) ? kGreen : kAmber);
    view_->set_preview(std::move(p), badge, color);
  }
  show_status(s);
  if (s.state == CollectState::Failed) {
    timer_.stop();
    collector_.reset();
    compute_next_ = false;
    stage_ = Stage::Idle;
    emit changed();  // redraws the page as it is without a recording; then why there is none
    if (s.kept) say("Stopped", kRed, qs(s.error) + " Collect again.", {"What was recorded until then is kept but not used: " + qs(s.folder.string())});
    else say("Nothing recorded", kRed, qs(s.error));
  } else if (s.state == CollectState::Ready) {
    timer_.stop();
    set_stage(Stage::Collected);
    compute_->setText(s.verdict.enough ? "Compute" : "Compute anyway");
    emit changed();  // the recording is in the workspace's datasets now
    if (std::exchange(compute_next_, false)) compute();
  }
}

void SimplePage::show_status(const engine::CollectStatus& s) {
  show_bars(s.verdict.bars);
  QStringList notes;
  for (const auto& w : s.warnings) notes << "⚠ " + qs(w);
  for (const auto& n : s.verdict.notes) notes << qs(n);
  if (s.state == CollectState::Connecting) return say("Connecting…", kGray, "Waiting for the first data.");
  if (s.state == CollectState::Checking) {
    return say("Checking…", kGray, QString("Checking the recording: %1 %").arg(static_cast<int>(100 * s.check_progress)), notes);
  }
  if (s.state == CollectState::Recording) {
    QString info = QString("%1 s · camera %2 Hz").arg(s.elapsed_s, 0, 'f', 0).arg(s.camera_hz, 0, 'f', 0);
    if (kind_ == CollectKind::CameraImu) info += QString(" · IMU %1 Hz").arg(s.imu_hz, 0, 'f', 0);
    info += QString(" · %1 GB free").arg(static_cast<double>(QStorageInfo(qs(engine_->store().root().string())).bytesAvailable()) * 1e-9, 0, 'f', 0);
    notes << info;
    compute_->setEnabled(s.verdict.enough && !compute_next_ && start_->isEnabled());
    if (s.verdict.enough && !was_enough_) QApplication::beep();  // the user may stand away from the screen
    was_enough_ = s.verdict.enough;
  }
  say(s.verdict.enough ? "ENOUGH" : "NOT ENOUGH YET", s.verdict.enough ? kGreen : kAmber, qs(s.verdict.next), notes);
  if (s.state == CollectState::Ready && !s.verdict.enough) headline_->setText("NOT ENOUGH");
}

void SimplePage::compute() {
  if (!engine_ || !collector_) return;
  if (stage_ == Stage::Collecting) {  // close and check the recording first; poll() comes back here
    compute_next_ = true;
    compute_->setEnabled(false);
    start_->setEnabled(false);
    collector_->stop();
    return;
  }
  if (stage_ == Stage::Collected && make_task()) run_task(task_id_);
}

bool SimplePage::make_task() {
  if (!task_id_.empty()) return true;
  auto spec = collector_->task();
  if (!spec.ok()) return show_error(this, spec.error()), false;
  auto task = engine_->create_task(spec.value());
  if (!task.ok()) return say("Cannot compute", kRed, qs(task.error().message)), false;
  task_id_ = task.value().id;
  return true;
}

std::string SimplePage::task_to_review() const {
  if (!engine_ || kind_ != CollectKind::CameraIntrinsics) return "";
  std::string id = task_id_;
  if (const auto* s = slot(kind_); id.empty() && s) id = s->run.task_id;
  if (id.empty()) return "";
  const auto t = engine_->store().task(id);  // an imported result has none; nor has one whose run picked the pictures
  return t.ok() && t.value().settings.contains("frames") && !t.value().settings["frames"].empty() ? id : "";
}

void SimplePage::review() {
  if (!engine_ || (stage_ == Stage::Collected && !make_task())) return;
  const std::string id = task_to_review();
  if (id.empty()) return;
  auto w = CaptureWindow::review(*engine_, id, Json::object(), this);
  if (!w || w->exec() != QDialog::Accepted || w->created_task().empty()) return;
  task_id_ = w->created_task();
  validation_id_.clear();
  run_task(task_id_);
}

void SimplePage::run_task(const std::string& id) {
  auto run = engine_->start_run(id);
  if (!run.ok()) return say("Cannot compute", kRed, qs(run.error().message));
  run_ = run.value();
  show_bars({});
  set_stage(Stage::Computing);
  say("Computing…", kGray, "");
  timer_.start();
}

void SimplePage::poll_compute() {
  const auto failed = [this](const QString& hint, const QStringList& notes) {
    timer_.stop();
    set_stage(Stage::Failed);
    say("Did not pass", kRed, hint, notes);
    emit changed();
  };
  if (run_) {
    if (!run_->finished()) {
      const auto p = run_->progress();
      say("Computing…", kGray, p.fraction < 0 ? qs(p.message) : QString("%1 %").arg(static_cast<int>(100 * p.fraction)), {qs(p.message)});
      return;
    }
    auto r = run_->wait();
    run_.reset();
    if (!r.ok()) return failed(qs(r.error().message), {});
    if (r.value().status != model::RunStatus::Succeeded) return failed("It could not be computed from this data. Collect again.", {qs(r.value().message)});
    say("Checking the result…", kGray, "", {qs(r.value().message)});
    validating_ = std::make_unique<Validating>();
    validating_->done = std::async(std::launch::async, [e = engine_, id = r.value().id] { return e->validate(id, model::ValidationMode::Acceptance); });
    return;
  }
  if (!validating_ || validating_->done.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
  auto v = validating_->done.get();
  validating_.reset();
  if (!v.ok()) return failed(qs(v.error().message), {});
  const auto& val = v.value();
  QStringList notes, advice;
  for (const auto& c : val.checks) {
    if (c.status == model::CheckStatus::Passed || c.check_class == model::CheckClass::Advisory || !c.enabled) continue;
    const QString a = qs(engine::collect_advice(kind_, c));
    if (!a.isEmpty() && !advice.contains(a)) advice << a;
    notes << qs(c.title.empty() ? c.id : c.title) + (c.reason.empty() ? "" : ": " + qs(c.reason));
  }
  auto run = engine_->store().run(val.run_id);
  QStringList more;
  if (run.ok()) for (const auto& n : engine::collect_result_notes(kind_, run.value(), val)) more << qs(n);
  if (val.outcome != model::Outcome::Passed) {
    return failed(advice.isEmpty() ? "Collect again." : advice.mid(0, 2).join("\n"), notes + more);
  }
  timer_.stop();
  validation_id_ = val.id;
  set_stage(Stage::Passed);
  notes.clear();  // of checks: nothing to mend
  if (run.ok()) notes << qs(run.value().message);
  say("Passed", kGreen, "The result passed its checks. Press “Use this result”.", notes + more);
  emit changed();
}

void SimplePage::use_result() {
  if (!engine_ || validation_id_.empty()) return;
  auto p = engine_->preview_adopt(validation_id_);
  if (!p.ok()) return show_error(this, p.error());
  // The plain case needs no second question; replacing a result, a blocked one or a caution is shown in full.
  std::string note = "simple page";
  if (!p.value().allowed || !p.value().caution.empty() || !p.value().current.is_null()) {
    AdoptDialog dlg(p.value(), this);
    if (dlg.exec() != QDialog::Accepted) return;
    if (!dlg.note().isEmpty()) note = ss(dlg.note());
  }
  const char* user = std::getenv("USER");
  auto e = engine_->adopt(validation_id_, user ? user : "unknown", note);
  if (!e.ok()) return show_error(this, e.error());
  validation_id_.clear(), task_id_.clear();
  collector_.reset();
  stage_ = Stage::Idle;
  emit status("This result is now in use");
  emit changed();  // shows it as in use
}

void SimplePage::save_result() {
  const auto* s = slot(kind_);
  if (!engine_ || !s) return;
  const std::string key = s->slot_key;
  const QString dir = QFileDialog::getExistingDirectory(this, "Save the result in folder");
  if (dir.isEmpty()) return;
  engine::ExportOptions o;
  o.out_dir = ss(dir);
  auto r = engine_->export_slot(key, o);
  if (!r.ok()) return show_error(this, r.error());
  QString msg = export_heading(r.value()) + qs(r.value().dir.string());
  for (const auto& reason : r.value().reasons) msg += "\n• " + qs(reason);
  QMessageBox::information(this, "Saved", msg);
}

}  // namespace mscal::gui
