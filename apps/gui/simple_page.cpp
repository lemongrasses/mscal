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
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStorageInfo>
#include <QVBoxLayout>

#include <chrono>
#include <future>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {

using engine::CollectKind;
using engine::CollectState;

namespace {

// Of what is written on the picture; the colours of the page are in look.cpp.
const char* const kGreen = "#188038";
const char* const kAmber = "#b06000";
const char* const kGray = "#5f6368";

QString name_of(CollectKind k) {
  switch (k) {
    case CollectKind::CameraIntrinsics: return "Camera";
    case CollectKind::CameraImu: return "Camera + IMU";
    case CollectKind::LidarImu: return "LiDAR + IMU";
  }
  return {};
}

// The camera's own calibration in use first (camera + IMU uses it).
bool needs_camera_first(CollectKind k) {
  switch (k) {
    case CollectKind::CameraImu: return true;
    case CollectKind::CameraIntrinsics:
    case CollectKind::LidarImu: return false;
  }
  return false;
}

// The calibration a slot holds: by its step on this page where it has one, else in words.
QString calibration_of(const std::string& slot) {
  const std::string kind = slot.substr(0, slot.find(':'));
  if (kind == "camera_intrinsics") return "step 1 (" + name_of(CollectKind::CameraIntrinsics) + ")";
  if (kind == "camera_imu") return "step 2 (" + name_of(CollectKind::CameraImu) + ")";
  if (kind == "lidar_imu") return "step 3 (" + name_of(CollectKind::LidarImu) + ")";
  if (kind == "lidar_camera") return "the LiDAR + camera calibration";
  if (kind == "imu_noise") return "the IMU noise calibration";
  if (kind == "camera_imu_rotation") return "the camera + IMU turning calibration";
  return "another calibration that this one uses";
}

bool unusable(const engine::SlotStatus& s) {
  return std::any_of(s.issues.begin(), s.issues.end(), [](engine::SlotIssue i) { return not_valid(i, {}).unusable; });
}

// `place`: where to stand in step 2, for the camera and the board in use; none: not known.
QString how_to(CollectKind k, const std::optional<engine::GuidePlace>& place) {
  using namespace engine::recipe;
  const auto n = [](double x) { return QString::number(x); };
  switch (k) {
    case CollectKind::CameraIntrinsics:
      return "Hold the board in front of the camera and show it in many places: the middle, every corner, near and far, "
             "and tilted. Hold it still for a moment at each place; pictures are taken by themselves.";
    case CollectKind::CameraImu:
      return "Fix the board and stand " + (place ? metres(place->distance_m) + " from it" : QString("in front of it")) + ". Stay there and let the camera's view draw a circle " +
             (place ? "on the board, " + n(std::round(100 * place->circle_m)) + " cm from the middle" : QString("as big as the board")) + ": once round in " + n(kRoundS) + " seconds, " +
             n(kSlowestRoundS) + " at most, for " + n(kCircleForS) + " seconds. Then tilt the rig like a steering wheel, " + n(kTiltDeg) + " degrees to each side, there and back in " +
             n(kTiltS) + " seconds, for " + n(kTiltForS) + " seconds, and push it " + n(100 * kPushM) + " cm forward and back meanwhile. Go on for " + n(kMinutes) +
             " minutes, the circle the other way round each time. Keep the whole board in view.\n\n"
             "Use a short, fixed exposure: automatic exposure blurs the pictures and shifts their time.";
    case CollectKind::LidarImu:
      return "Stand where walls and corners are around the LiDAR. Turn the rig back and forth about every axis, starting and "
             "stopping the turns, for half a minute or more. The picture shows the newest scan from above.\n\n"
             "Its result is a candidate: the checks can pass, its accuracy is not formally accepted.";
  }
  return {};
}

// What stays in sight under the moving picture of the same: numbers, settings outside mscal and warnings have no picture.
QString how_to_in_short(CollectKind k, const std::optional<engine::GuidePlace>& place) {
  switch (k) {
    case CollectKind::CameraIntrinsics: return "Show the board like this. Hold it still each time: pictures are taken by themselves.";
    case CollectKind::CameraImu:
      return "Fix the board" + (place ? ", stand " + metres(place->distance_m) + " from it" : QString()) + " and turn the rig like this, for " +
             QString::number(engine::recipe::kMinutes) + " minutes. Keep the whole board in view.";
    case CollectKind::LidarImu:
      return "Stand between walls and corners and turn the rig like this, for half a minute or more.\n"
             "Its result is a candidate: the checks can pass, its accuracy is not formally accepted.";
  }
  return {};
}

constexpr const char* kLightToSpare =
    "Light to spare: the board's white is as bright as a picture can hold. A shorter exposure blurs the turns less: good is white at about "
    "200 to 230 of 255, the mark in the frame. Press Stop before you change it in the camera's driver, and start again after: the time of the pictures depends on it.";

// Beside a sharp and a blurred board.
QString exposure_in_short(CollectKind k) {
  return k == CollectKind::CameraImu ? "Use a short, fixed exposure: automatic exposure blurs the pictures and shifts their time." : QString();
}

}  // namespace

NotValid not_valid(engine::SlotIssue issue, const std::string& upstream_slot) {
  using engine::SlotIssue;
  const QString again = "Collect and compute again.", other = calibration_of(upstream_slot);
  switch (issue) {
    case SlotIssue::Unreadable: return {"The stored result cannot be read. Do not use this result.", again, true};
    case SlotIssue::Changed:
      return {"The stored files of this result are not as they were saved, or cannot be read. Do not use this result.", again, true};
    case SlotIssue::NotReevaluated:
      return {"This result has not been checked with the limits that now apply to it.",
              "Check it again: Advanced, History, “Validate (acceptance)”."};
    case SlotIssue::FailedReevaluation: return {"This result did not pass with the limits that now apply to it.", again};
    case SlotIssue::StaleUpstream: return {"The result of " + other + " changed after this was computed.", again};
    case SlotIssue::BlockedByUpstream:
      return {"The result of " + other + " is itself out of date.",
              other.startsWith("step ") ? "Do " + other.left(6) + " again first, then this step." : QString("Do that calibration again first (Advanced), then this step.")};
    case SlotIssue::DatasetMissing: return {"The recording it was computed from is missing.", again};
    case SlotIssue::DatasetChanged: return {"The recording it was computed from was changed.", again};
  }
  return {"This result is not valid any more.", again};
}

PictureSaid said_of(const engine::CollectPreview& p, const engine::CollectStatus& s, CollectKind kind, const QString& wanted) {
  using Sign = CollectView::Sign;
  using Edges = CollectView::Edges;
  if (engine::uses_lidar(kind)) return {"newest scan, from above", QColor(kGray), Sign::None, Edges::Unmarked};
  // Step 1 asks for parts of an AprilGrid, in the corners of the picture. A checkerboard that is cut is of no use in any step.
  const bool minds = engine::uses_imu(kind) || p.board.needed >= 1;
  const Edges edges = !minds || !p.board.over_an_edge() ? Edges::Unmarked : p.board.cut() ? Edges::Over : Edges::Near;
  if (p.taken) return {"✓ taken", QColor(kGreen), Sign::None, edges};
  // What cuts the board, and is told before it does. The page asks for it in no other place, and not once there is enough.
  if (s.too_near && !s.verdict.enough && (p.detected || p.board.in_view > 0)) return {"too near: step back", QColor(kAmber), Sign::TooNear, edges};
  if (edges == Edges::Over && p.board.in_view > 0) return {"only part of the board", QColor(kAmber), Sign::PartOfBoard, edges};
  if (!p.detected) return {wanted.isEmpty() ? QString("no board") : "no board with " + wanted, QColor(kAmber), Sign::NoBoard, edges};
  if (s.moving_too_fast) return {"hold still", QColor(kAmber), Sign::HoldStill, edges};
  if (s.too_similar) return {"tilt differently", QColor(kAmber), Sign::TiltDifferently, edges};
  if (minds && p.board.found < p.board.needed) return {"only part of the board read", QColor(kAmber), Sign::PartOfBoard, edges};
  return {"board found", QColor(kGreen), Sign::Board, edges};
}

// ================================================================ settings

CollectSettings CollectSettings::load(Engine& engine) {
  CollectSettings s;
  const auto ws = engine.store().workspace();
  try {
    if (ws.settings.is_object() && ws.settings.contains("collect")) {
      const Json& j = ws.settings["collect"];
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
  s.ask = engine::page_board(engine.store());
  s.target = s.ask.target;
  return s;
}

Status CollectSettings::save(Engine& engine) const {
  return engine::save_page_settings(engine.store(), {{"target", target},
                            {"live", live},
                            {"recording", recording},
                            {"camera_topic", ros.camera_topic},
                            {"imu_topic", ros.imu_topic},
                            {"ros_domain_id", ros.domain_id},
                            {"ros_localhost_only", ros.localhost_only}});
}

CollectSettingsDialog::CollectSettingsDialog(const CollectSettings& s, QWidget* parent) : QDialog(parent), start_(s) {
  setWindowTitle("Settings");
  auto* all = new QVBoxLayout(this);
  auto* beside = new QHBoxLayout;
  auto* lay = new QVBoxLayout;
  all->addLayout(beside), beside->addLayout(lay, 1);
  auto* board = new QGroupBox("Calibration board");
  auto* bl = new QVBoxLayout(board);
  target_ = new TargetEditor;
  if (!s.target.is_null()) target_->set_value(s.target);
  bl->addWidget(target_);
  lay->addWidget(board);
  // As it is typed, so that a wrong count or size is seen before anything is collected with it.
  auto* look = new QGroupBox;
  auto* pl = new QVBoxLayout(look);
  picture_ = new TargetPicture;
  picture_->setObjectName("target_picture");
  pl->addWidget(picture_);
  beside->addWidget(look);
  const auto draw = [this, look] { picture_->set_target(target_->value(), target_->by_distances()), look->setTitle(picture_->question()); };
  connect(target_, &TargetEditor::changed, this, draw);
  draw();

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
  lay->addStretch(1);  // the window stays as high as the longest form that was chosen: a shorter one is not pulled apart
  // The fields of both groups begin on one line; what belongs to "Live sensors" stays set in below it.
  std::vector<std::pair<QWidget*, int>> labels;  // and how far each is set in
  int widest = 0;
  for (auto* form : findChildren<QFormLayout*>()) {
    const int in = form == rf ? rf->contentsMargins().left() : 0;
    for (int i = 0; i < form->rowCount(); ++i) {
      auto* item = form->itemAt(i, QFormLayout::LabelRole);
      if (!item || !item->widget()) continue;
      labels.emplace_back(item->widget(), in);
      widest = std::max(widest, item->widget()->sizeHint().width() + in);
    }
  }
  for (const auto& [label, in] : labels) label->setMinimumWidth(widest - in);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  all->addWidget(buttons);
  const auto can_be_used = [this, ok = buttons->button(QDialogButtonBox::Ok)] { ok->setEnabled(target_->refused().isEmpty()); };
  connect(target_, &TargetEditor::changed, this, can_be_used);
  can_be_used();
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

// ================================================================ page

struct SimplePage::Validating {
  std::future<Result<model::Validation>> done;
};

SimplePage::SimplePage(QWidget* parent) : Page(parent) {
  auto* lay = new QVBoxLayout(this);
  lay->setContentsMargins(16, 16, 16, 16);
  lay->setSpacing(16);
  const auto scaled = [](QWidget* w, double k, bool bold = false) {
    QFont f = w->font();
    f.setPointSizeF(f.pointSizeF() * k);
    f.setBold(bold);
    w->setFont(f);
  };

  auto* top = new QHBoxLayout;
  top->setSpacing(0);  // one bar of three steps
  camera_ = new QPushButton, camera_imu_ = new QPushButton, lidar_imu_ = new QPushButton;
  camera_->setObjectName("simple_camera"), camera_imu_->setObjectName("simple_camera_imu"), lidar_imu_->setObjectName("simple_lidar_imu");
  auto* group = new QButtonGroup(this);
  for (auto* b : {camera_, camera_imu_, lidar_imu_}) {
    b->setCheckable(true);
    b->setMinimumHeight(48);
    scaled(b, 1.2);
    set_role(b, "step");
    group->addButton(b);
    top->addWidget(b);
  }
  set_role(camera_, "first", "end"), set_role(lidar_imu_, "last", "end");
  connect(camera_, &QPushButton::clicked, this, [this] { choose(CollectKind::CameraIntrinsics); });
  connect(camera_imu_, &QPushButton::clicked, this, [this] { choose(CollectKind::CameraImu); });
  connect(lidar_imu_, &QPushButton::clicked, this, [this] { choose(CollectKind::LidarImu); });
  together_ = new QPushButton("  All three  ");  // no step: it calibrates nothing
  together_->setObjectName("simple_all_three");
  together_->setToolTip("Whether camera + IMU, LiDAR + IMU and LiDAR + camera agree with each other");
  together_->setCheckable(true), together_->setMinimumHeight(48), scaled(together_, 1.2);
  set_role(together_, "step"), set_role(together_, "alone", "end");
  group->addButton(together_);
  connect(together_, &QPushButton::clicked, this, &SimplePage::choose_all_three);
  top->addSpacing(16), top->addWidget(together_);
  top->addStretch(1);
  source_label_ = new QLabel;
  set_role(source_label_, "yes", "quiet");
  top->addWidget(source_label_);
  lay->addLayout(top);

  auto* middle = new QHBoxLayout;
  middle->setSpacing(16);
  view_ = new CollectView;
  pose_ = new PoseView;
  pose_->setObjectName("simple_pose");
  picture_ = new QStackedWidget;
  loop_ = new LoopView;
  loop_->setObjectName("simple_loop");
  picture_->addWidget(view_), picture_->addWidget(pose_), picture_->addWidget(loop_);
  pose_text_ = new QLabel;
  pose_text_->setObjectName("simple_pose_text");
  pose_text_->setWordWrap(true);
  pose_text_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  scaled(pose_text_, 1.2);
  pose_switch_ = new QPushButton;
  pose_switch_->setObjectName("simple_pose_switch");
  pose_switch_->setFlat(true);
  pose_switch_->setCheckable(true);
  set_role(pose_switch_, "fold");
  connect(pose_switch_, &QPushButton::toggled, this, [this](bool covered) {
    fit_pose();
    pose_switch_->setText(covered ? "◂ Show where the sensors are" : view_->has_picture() ? "▸ Show the last picture" : "▸ How to collect");
  });
  pose_->setMinimumHeight(0);  // where it has no room it is not shown; the window need not be higher for it
  pose_low_ = new QLabel("The drawing needs a higher window.");
  pose_low_->setObjectName("simple_pose_low");
  set_role(pose_low_, "yes", "quiet");
  left_ = new QVBoxLayout;
  left_->addWidget(picture_, 1), left_->addWidget(pose_text_), left_->addWidget(pose_low_), left_->addWidget(pose_switch_);
  middle->addLayout(left_, 3);
  show_pose(std::nullopt);
  auto* side = new QWidget;
  side->setMinimumWidth(380);
  headline_ = new QLabel;
  headline_->setObjectName("simple_headline");
  headline_->setWordWrap(true);
  hint_ = new QLabel;
  hint_->setObjectName("simple_hint");
  hint_->setWordWrap(true);
  panel_ = new StatePanel(headline_, hint_);
  picture_of_hint_ = new BoardPicture;
  picture_of_hint_->setObjectName("simple_hint_picture");
  panel_->set_picture(picture_of_hint_);
  clock_sign_ = new ClockSign;
  clock_sign_->setObjectName("simple_clock_sign");
  panel_->add_sign(clock_sign_);
  steps_sign_ = new StepsSign;
  steps_sign_->setObjectName("simple_steps_sign");
  panel_->add_sign(steps_sign_);
  missing_ = new MissingPicture;
  missing_->setObjectName("simple_missing");
  panel_->add_sign(missing_);
  side->setObjectName("simple_side");
  auto* around = new QVBoxLayout(side);  // the panel ends where its text ends; below it is the page
  around->setContentsMargins(0, 0, 0, 0);
  around->addWidget(panel_), around->addStretch(1);
  auto* sl = panel_->layout();
  result_bars_ = new CollectBars("The result", "result_", true);
  bars_ = new CollectBars("", "bar_", false);
  bars_->set_foldable(true);
  details_btn_ = new QPushButton;
  details_btn_->setObjectName("simple_details");
  details_btn_->setCheckable(true);
  details_btn_->setFlat(true);
  set_role(details_btn_, "fold");
  details_ = new QLabel;
  details_->setObjectName("simple_details_text");
  details_->setWordWrap(true);
  details_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  set_role(details_, "yes", "quiet");
  connect(details_btn_, &QPushButton::toggled, this, [this](bool on) {
    details_btn_->setText(on ? "▾ Details" : "▸ Details");
    details_->setVisible(on);
  });
  notes_ = new QLabel;
  notes_->setObjectName("simple_notes");
  notes_->setWordWrap(true);
  notes_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  also_row_ = new QWidget;
  also_missing_ = new MissingPicture;
  also_missing_->setObjectName("simple_also_missing");
  also_missing_->set_small(true);
  also_ = new QLabel;
  also_->setObjectName("simple_also");
  also_->setWordWrap(true);
  also_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  auto* also_line = new QHBoxLayout(also_row_);
  also_line->setContentsMargins(0, 0, 0, 0), also_line->setSpacing(12);
  also_line->addWidget(also_missing_, 0, Qt::AlignTop), also_line->addWidget(also_, 1);
  also_row_->hide();
  cautions_ = new Cautions;
  focal_ = new FocalRow;
  command_ = new QPlainTextEdit;
  command_->setObjectName("simple_command");
  command_->setReadOnly(true);
  command_->setMaximumHeight(110);
  command_->hide();
  panel_->also_large(cautions_), panel_->also_large(focal_), panel_->also_large(result_bars_), panel_->also_large(bars_), panel_->also_large(also_row_), panel_->also_large(notes_), panel_->also_large(details_btn_);
  sl->addWidget(cautions_), sl->addWidget(focal_), sl->addWidget(command_), sl->addWidget(result_bars_), sl->addWidget(bars_), sl->addWidget(also_row_), sl->addWidget(notes_);
  sl->addWidget(details_btn_), sl->addWidget(details_);
  set_details({});
  // Everything stays readable on a small screen: the side scrolls, it is never squeezed.
  auto* scroll = new QScrollArea;
  scroll->setObjectName("simple_scroll");
  scroll->setWidget(side);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setMinimumWidth(400);
  middle->addWidget(scroll, 2);
  side_ = scroll;
  scroll->viewport()->installEventFilter(this), picture_->installEventFilter(this);
  lay->addLayout(middle, 1);

  auto* bottom = new QHBoxLayout;
  bottom->setSpacing(8);
  start_ = new QPushButton, compute_ = new QPushButton("Compute"), use_ = new QPushButton("Use this result"), save_ = new QPushButton("Save result…");
  review_ = new QPushButton("Review pictures…");
  review_->setObjectName("simple_review");
  review_->setToolTip("See which pictures are used and why, and change it. Nothing recorded is lost.");
  start_->setObjectName("simple_start"), compute_->setObjectName("simple_compute"), use_->setObjectName("simple_use"), save_->setObjectName("simple_save");
  check_ = new QPushButton("Check it"), leave_ = new QPushButton("Leave it");
  check_->setObjectName("simple_check"), leave_->setObjectName("simple_leave");
  leave_->setToolTip("Do not ask again. The files stay where they are.");
  for (auto* b : {start_, compute_, use_, save_, review_, check_, leave_}) {
    b->setMinimumHeight(48);
    b->setMinimumWidth(176);
    scaled(b, 1.2);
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
  for (auto* b : {settings_btn_, more}) b->setMinimumHeight(48), scaled(b, 1.2);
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
    if (!unfinished_.empty() && (!needs_camera_first(unfinished_.front().kind) || slot(CollectKind::CameraIntrinsics))) kind_ = unfinished_.front().kind;
  }
}

const engine::SlotStatus* SimplePage::slot(CollectKind kind) const {
  if (!engine_) return nullptr;
  // For the sensors this page uses; with several of a role there is no answer (show_idle says so).
  const auto c = engine::find_collect_sensor(*engine_, model::SensorRole::Camera), i = engine::find_collect_sensor(*engine_, model::SensorRole::Imu),
             l = engine::find_collect_sensor(*engine_, model::SensorRole::Lidar);
  if ((engine::uses_camera(kind) && !c.ok()) || (engine::uses_imu(kind) && !i.ok()) || (engine::uses_lidar(kind) && !l.ok())) return nullptr;
  const std::string cam = c.ok() ? c.value() : std::string(), imu = i.ok() ? i.value() : std::string(), lidar = l.ok() ? l.value() : std::string();
  std::string key;
  switch (kind) {
    case CollectKind::CameraIntrinsics: key = model::slot_key("camera_intrinsics", {cam}); break;
    case CollectKind::CameraImu: key = model::slot_key("camera_imu", {cam, imu}); break;
    case CollectKind::LidarImu: key = model::slot_key("lidar_imu", {lidar, imu}); break;
  }
  for (const auto& s : slots_) {
    if (s.slot_key == key) return &s;
  }
  return nullptr;
}

bool SimplePage::camera_missing() const {
  if (!needs_camera_first(kind_)) return false;
  const auto* camera = slot(CollectKind::CameraIntrinsics);
  return !camera || !engine::usable_as_input(*camera);
}

// The one question for every kind and method, the same as the export's (KI-46): has the result a caution?
bool SimplePage::is_candidate(const engine::SlotStatus& s) const {
  return !engine::result_standing(*engine_, s.run, &s.validation).caution.empty();
}

void SimplePage::refresh() {
  slots_ = engine_ ? engine_->active_slots(false) : std::vector<engine::SlotStatus>{};
  unfinished_ = engine_ && !collector_ ? engine::unfinished_collections(*engine_) : std::vector<engine::UnfinishedCollection>{};
  int n = 0;
  for (auto* b : {camera_, camera_imu_, lidar_imu_}) {
    const CollectKind k = b == camera_ ? CollectKind::CameraIntrinsics : b == camera_imu_ ? CollectKind::CameraImu : CollectKind::LidarImu;
    const auto* s = slot(k);
    const QString done = s && is_candidate(*s) ? "  ✓ candidate" : "  ✓ done";  // never reads as final (docs/direction.md)
    b->setText(QString("  %1  %2%3  ").arg(++n).arg(name_of(k), !s ? "" : s->reasons.empty() ? done : unusable(*s) ? "  ✗ do not use" : "  – out of date"));
    b->setChecked(k == kind_ && !all_three_);
  }
  int kinds = 0;
  for (const char* kind : {"camera_imu:", "lidar_imu:", "lidar_camera:"}) {
    kinds += std::any_of(slots_.begin(), slots_.end(), [&](const auto& s) { return s.slot_key.rfind(kind, 0) == 0; });
  }
  const bool offered = kinds >= 2;
  all_three_ = all_three_ && offered;
  together_->setVisible(offered), together_->setChecked(all_three_);
  source_label_->setText(!engine_ ? "" : settings_.live ? "Live sensors" : "Recording: " + QDir(qs(settings_.recording)).dirName());
  const BoardLook board = BoardLook::of(settings_.target);  // what moves in the pictures is the board that is set
  view_->set_board(board), picture_of_hint_->set_board(board);
  const auto* lens = slot(CollectKind::CameraIntrinsics);
  place_ = lens ? engine::guide_place(lens->run.result, settings_.target) : std::nullopt;
  view_->set_place(place_);
  if (all_three_) show_all_three();
  else if (stage_ == Stage::Idle || stage_ == Stage::InUse) show_idle();
}

void SimplePage::choose_all_three() {
  if (stage_ == Stage::Collecting || stage_ == Stage::Computing) return refresh();
  choose(kind_);
  all_three_ = true;
  refresh();
}

// A cross-check: numbers and what they mean, with no limit, so with no sign of good or bad.
void SimplePage::show_all_three() {
  show_bars({});
  show_pose(std::nullopt);
  set_stage(Stage::Idle);
  const auto all = engine::loop_closures(*engine_, slots_);
  const auto best = std::find_if(all.begin(), all.end(), [](const auto& c) { return c.state == engine::LoopState::Compared; });
  if (all.empty()) {
    view_->set_text("Camera, IMU and LiDAR are drawn here\nonce their three results can be compared");
    return say("Not compared", Tone::Attention, "This needs a camera + IMU, a LiDAR + IMU and a LiDAR + camera result in use.");
  }
  const auto& c = best != all.end() ? *best : all.front();
  QStringList notes, details;
  // Of which sensors, where the folder has several of a role.
  const auto several = [&](model::SensorRole role) { return !engine::find_collect_sensor(*engine_, role).ok(); };
  const bool name_them = several(model::SensorRole::Camera) || several(model::SensorRole::Imu) || several(model::SensorRole::Lidar);
  for (const auto& r : c.results) {
    const QString of = name_them && r.sensors.size() == 2 ? " (" + qs(r.sensors[0]) + ", " + qs(r.sensors[1]) + ")" : "";
    notes << qs(r.name) + of + ": " + qs(r.standing) + (r.computed.empty() ? "" : ", computed " + qs(r.computed)) + (r.own_figure.empty() ? "" : "\n" + qs(r.own_figure));
  }
  if (all.size() > 1) notes << QString("There are more sensors in this folder: “mscal status” in a terminal says it for each.");
  for (const auto& n : c.numbers) details << "• " + qs(n);
  for (const auto& l : c.limits) details << "• " + qs(l);
  if (c.gap) {
    loop_->set_loop(c), picture_->setCurrentWidget(loop_);
    say(qs(c.gap_text) + " apart", Tone::Figure, engine::kLoopMeaning, notes);
  } else if (c.worked_out) {
    loop_->set_loop(c), picture_->setCurrentWidget(loop_);
    say("Two of three", Tone::Figure, qs(c.missing) + " The dashed part is worked out from the other two, not measured. With all three, this page compares them.", notes);
  } else {
    view_->set_text("Camera, IMU and LiDAR are drawn here\nonce their three results can be compared");
    say("Not compared", Tone::Attention, qs(c.sentence), notes);
  }
  set_details(details);
}

void SimplePage::choose(CollectKind kind) {
  if (stage_ == Stage::Collecting || stage_ == Stage::Computing) return refresh();  // not in between
  all_three_ = false;
  kind_ = kind;
  collector_.reset();
  validation_id_.clear(), task_id_.clear();
  stage_ = Stage::Idle;
  refresh();
}

void SimplePage::say(const QString& headline, Tone tone, const QString& hint, const QStringList& notes, const engine::Instruction& ask,
                     const QStringList& details, engine::Missing missing) {
  headline_->setText(headline);
  panel_->set_tone(tone);
  clock_sign_->show_for(ask.ask), steps_sign_->show_for(ask.ask);
  missing_->show_for(BoardPicture::draws(ask) ? engine::Missing::Nothing : missing, ask.axis, engine::uses_lidar(kind_));
  panel_->set_hint(hint);
  hint_->setToolTip({});
  picture_of_hint_->show_instruction(ask);
  panel_->show_picture(BoardPicture::draws(ask));
  notes_->setText(notes.join("\n\n"));
  notes_->setVisible(!notes.isEmpty());
  also_row_->hide(), also_missing_->show_for(engine::Missing::Nothing);
  cautions_->show_lines({}), focal_->show_for({});
  command_->hide();
  asked_ = ask.ask;
  // The full sentence a picture stands for: also under Details. One that is open stays open while the sentence changes.
  QStringList behind = details;
  if (BoardPicture::draws(ask)) behind.prepend(hint);
  if (!behind.isEmpty() && details_btn_->isChecked()) details_->setText(behind.join("\n"));
  else if (behind.isEmpty() || details_->text() != behind.join("\n") || details_btn_->isHidden()) set_details(behind);
  mark_next();
  fit_picture(), free_side();
}

void SimplePage::warn(const model::Run& run, const model::Validation& validation, QStringList& details) {
  QStringList brief;
  for (const auto& n : engine::result_notes(engine_->store(), run, &validation)) {
    brief << qs(n.brief);
    if (!details.join("\n").contains(qs(n.full))) details << "• " + qs(n.full);
  }
  cautions_->show_lines(brief);
}

// Beside a camera calibration that passed: advice, whatever it says the buttons stay as they are.
void SimplePage::compare_focal(const model::Run& run, const model::Validation& validation, QStringList& details) {
  const auto f = engine::focal_twice(*engine_, run, validation);
  focal_->show_for(f);
  if (!f) return;
  const QString stored = qs(f->other_finished_at);
  for (const auto& d : f->details) {  // the time as it stands in the row, not as it is stored
    details << "• " + (stored.isEmpty() ? qs(d) : qs(d).replace(stored, local_time(f->other_finished_at)));
  }
}

// One button at most is the next step, and only when it can be pressed. What the page does not advise is never marked.
void SimplePage::mark_next() {
  const auto as = [](QPushButton* b, bool next, const char* role = "main") { set_role(b, next && b->isEnabled() ? role : ""); };
  const bool enough = compute_->text() == "Compute", check = !check_->isHidden();
  as(check_, check);
  const bool outdated = stage_ == Stage::InUse && (panel_->tone() == Tone::Attention || panel_->tone() == Tone::Failed);
  as(start_, !check && (outdated || stage_ == Stage::Idle || stage_ == Stage::Failed || (stage_ == Stage::Collected && !enough)));
  // "Compute anyway" is not advised; nor is Compute while a clock is checked: it can be pressed, and the instruction says to wait.
  as(compute_, enough && asked_ != engine::Ask::CameraClockCheckedStill && asked_ != engine::Ask::ImuClockCheckedStill);
  as(use_, true, use_->text() == "Use this result" ? "main" : "careful");
}

void SimplePage::set_stage(Stage s) {
  stage_ = s;
  if (s != Stage::Passed && s != Stage::Failed && s != Stage::InUse) show_pose(std::nullopt);
  const bool busy = s == Stage::Collecting || s == Stage::Computing;
  camera_->setEnabled(engine_ && (!busy || kind_ == CollectKind::CameraIntrinsics));
  camera_imu_->setEnabled(engine_ && (!busy || kind_ == CollectKind::CameraImu));
  lidar_imu_->setEnabled(engine_ && (!busy || kind_ == CollectKind::LidarImu));
  settings_btn_->setEnabled(engine_ && !busy);
  const bool blocked = camera_missing() || (engine::uses_lidar(kind_) && settings_.live);
  start_->setEnabled(engine_ && s != Stage::Computing && !blocked);
  start_->setText(s == Stage::Collecting ? "Stop" : s == Stage::Idle ? "Start collecting" : "Collect again");
  start_->setVisible(!all_three_);
  compute_->setVisible(!all_three_ && s != Stage::Passed && s != Stage::Failed && s != Stage::InUse);
  compute_->setEnabled(s == Stage::Collected);
  compute_->setText("Compute");
  use_->setVisible(s == Stage::Passed);
  save_->setVisible(s == Stage::InUse), save_->setEnabled(true), save_->setToolTip({});
  const bool offer = !all_three_ && !busy && !blocked && unfinished() && (s == Stage::Idle || s == Stage::InUse);
  check_->setVisible(offer), leave_->setVisible(offer);
  review_->setVisible(!all_three_ && (s == Stage::Collected ? kind_ == CollectKind::CameraIntrinsics : !busy && !task_to_review().empty()));
}

void SimplePage::show_idle() {
  collected_.clear(), too_short_ = false;
  show_bars({});
  show_pose(std::nullopt);
  const auto* s = slot(kind_);
  set_stage(s ? Stage::InUse : Stage::Idle);
  if (!engine_) {
    say("No folder open", Tone::Waiting, "Choose File › Open workspace… or New project…");
    view_->set_text("");
    return;
  }
  view_->set_text(how_to(kind_, place_));
  for (const auto role : {model::SensorRole::Camera, model::SensorRole::Imu, model::SensorRole::Lidar}) {
    if (role == model::SensorRole::Camera && !engine::uses_camera(kind_)) continue;
    if (role == model::SensorRole::Imu && !engine::uses_imu(kind_)) continue;
    if (role == model::SensorRole::Lidar && !engine::uses_lidar(kind_)) continue;
    if (const auto f = engine::find_collect_sensor(*engine_, role); !f.ok()) {
      start_->setEnabled(false);
      return say("Which sensor?", Tone::Attention, qs(f.error().message));
    }
  }
  if (stage_ == Stage::Idle && start_->isEnabled()) view_->show_tour(kind_, how_to_in_short(kind_, place_), exposure_in_short(kind_));  // else something comes before it
  if (!s && camera_missing()) {
    const bool none = !slot(CollectKind::CameraIntrinsics);
    say("Camera first", Tone::Attention,
        none ? "Do step 1 and press “Use this result”." : "The camera's calibration is out of date. Do step 1 again and press “Use this result”.", {}, {engine::Ask::CameraFirst});
    if (none) hint_->setToolTip("This step needs the camera's own calibration.");  // what the sign stands for
    return;
  }
  // After what is said of a result in use: its warnings, where its sensors are, and behind "Details" what stood there right after the check.
  const auto drawn = [&] {
    QStringList numbers;
    if (const std::string shape = engine::board_shape_text(&s->validation); !shape.empty()) numbers << "• Board shape: " + qs(shape);
    warn(s->run, s->validation, numbers);
    compare_focal(s->run, s->validation, numbers);
    const auto pose = engine::sensor_pose(*engine_, s->run, &s->validation);
    if (pose) {
      show_pose(pose);
      for (const auto& n : pose->numbers) numbers << "• " + qs(n);
    }
    if (!numbers.isEmpty()) set_details(numbers);
    if (!pose || pose->note.empty()) return;
    notes_->setText(notes_->text() + (notes_->text().isEmpty() ? "" : "\n\n") + qs(pose->note));
    notes_->show();
  };
  // The words the moving picture stands for.
  const auto in_words = [&] {
    if (view_->touring()) set_details({how_to(kind_, place_)});
  };
  const bool valid = s && s->reasons.empty();  // one that is not is spoken of first, below: whatever else there is to say is a note to it
  const auto cut_off = [](const engine::UnfinishedCollection& u) -> QString { return "The collection of " + qs(u.when) + (u.cut_off ? " was cut off." : " was closed before it was checked."); };
  if (engine::uses_lidar(kind_) && settings_.live && (!s || valid)) {
    const QString why = "LiDAR from live sensors is not available yet. Choose a recording in Settings.";
    if (valid) {  // what is in use stays said; collecting again needs a recording
      say("Candidate in use", Tone::Candidate, qs(engine::describe_slot(*engine_, *s).label) + ".", {"To collect again: " + why});
      return drawn();
    }
    return say("Choose a recording", Tone::Attention, why);
  }
  if (const auto* u = unfinished(); u && (!s || valid)) {
    QStringList notes{"It is checked with the board in Settings."};
    if (valid) notes << "The result in use stays in use.";
    say("Not finished", Tone::Attention, cut_off(*u) + " Press “Check it” to see whether it is enough, or start a new one.", notes);
    return in_words();
  }
  if (!s) return say("Not calibrated yet", Tone::Waiting, "Press “Start collecting”."), in_words();
  const QString when = local_time(s->active.at).left(10);
  // A newer program checks more, or otherwise. That changes nothing about what is in use.
  QStringList newer;
  if (!s->notices.empty()) {
    newer << "Checked by an older program. It stays in use. To apply the newer checks: check it again (Advanced) or collect again.";
  }
  if (s->reasons.empty() && is_candidate(*s)) {  // the engine's own words for a candidate
    say("Candidate in use", Tone::Candidate, qs(engine::describe_slot(*engine_, *s).label) + (when.isEmpty() ? QString() : ", since " + when) + ".", newer);
    hint_->setToolTip(qs(s->active.at));  // as it is stored
    return drawn();
  }
  if (s->reasons.empty()) {
    say("Calibrated", Tone::Passed, "This result is in use" + (when.isEmpty() ? QString() : " since " + when) + ".", newer);
    hint_->setToolTip(qs(s->active.at));  // as it is stored
    return drawn();
  }
  // Every reason in this page's words, the gravest first; that one says what to do.
  std::vector<std::pair<int, NotValid>> all;
  for (std::size_t i = 0; i < s->issues.size(); ++i) {
    const auto issue = s->issues[i];
    const auto words = not_valid(issue, i < s->upstream.size() ? s->upstream[i] : std::string());
    all.emplace_back(words.unusable ? 0 : issue == engine::SlotIssue::BlockedByUpstream ? 1 : 2, words);
  }
  std::stable_sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  QStringList why, said;
  for (const auto& x : all) {
    if (!why.contains(x.second.why)) why << x.second.why;
  }
  for (const auto& r : s->reasons) said << qs(r);
  const auto* waiting = unfinished();
  const bool offered = waiting && !check_->isHidden();
  if (waiting) why << cut_off(*waiting) + (offered ? " It is checked with the board in Settings." : " It can be checked after that.");
  const bool never = unusable(*s);
  if (never) save_->setEnabled(false), save_->setToolTip("The stored files of this result are not as they were saved, or cannot be read: it is not handed on.");
  const QString again = "Collect and compute again.";
  QString to_do = all.empty() ? again : all.front().second.to_do;
  if (camera_missing()) to_do = not_valid(engine::SlotIssue::BlockedByUpstream, "camera_intrinsics").to_do;  // Start is off: nothing else can be done first
  if (engine::uses_lidar(kind_) && settings_.live) {  // "Collect again" is off: what can be done now comes first
    const QString none = "LiDAR from live sensors is not available yet.";
    why << (to_do == again ? none : "To collect again: " + none + " Choose a recording in Settings.");
    if (to_do == again) to_do = "Choose a recording in Settings, then collect and compute again.";
  }
  if (offered) {  // the blue button is "Check it", so that is what is said; what else would help is not lost
    if (to_do != again) why << to_do;
    to_do = "Press “Check it” to see whether the collection of " + qs(waiting->when) + " is enough, or collect again.";
  }
  say(never ? "Do not use this result" : "Out of date", never ? Tone::Failed : Tone::Attention, to_do, why);
  if (!never) {
    drawn();
    if (!details_->text().isEmpty()) said.prepend(details_->text());
  }  // else not drawn: what is stored is not what was computed
  set_details(said);
}

// Only the owner opens the gate (AGENTS.md): the page shows how and does not do it.
void SimplePage::show_gate(const engine::LiveGate& g) {
  if (!g.in_build) {
    return say("Live sensors not available", Tone::Attention, "This mscal was built without them. Choose a recording in Settings.");
  }
  say("Live sensors are off", Tone::Attention, "Run this once in a terminal to let mscal listen to the sensors, then press Start again:",
      {"mscal does not turn this on by itself. It only listens: it never changes a sensor's settings."});
  const QString file = qs(g.policy_file.string()), dir = qs(g.policy_file.parent_path().string());
  command_->setPlainText(QString("mkdir -p '%1' && echo '{\"schema\": \"mscal.hardware_policy/1\", \"hardware_enabled\": true}' > '%2'").arg(dir, file));
  command_->show();
}

// Whether it is said now which board is on the rig, where what is stored does not say it. Nothing is written before the answer.
bool SimplePage::ask_for_board() {
  if (!settings_.ask.unreadable.empty()) {
    return QMessageBox::warning(this, "Which board is on the rig?",
                                "The board that was set cannot be read:\n" + qs(settings_.ask.unreadable) + "\n\nSet the board again? OK in the settings replaces it.",
                                QMessageBox::Ok | QMessageBox::Cancel, QMessageBox::Cancel) == QMessageBox::Ok;
  }
  if (settings_.ask.both.empty()) return true;
  // Both are drawn and measured the same way, between the corners: often they differ in nothing else.
  QDialog q(this);
  q.setObjectName("which_board");
  q.setWindowTitle("Which board is on the rig?");
  auto* all = new QVBoxLayout(&q);
  all->addWidget(new QLabel("Two boards are stored. Which one is on the rig?"));
  auto* both = new QHBoxLayout;
  all->addLayout(both, 1);
  int chosen = -1;
  for (int i = 0; i < 2; ++i) {
    const Json& board = settings_.ask.both[static_cast<std::size_t>(i)];
    auto* one = new QVBoxLayout;
    auto* picture = new TargetPicture;
    picture->set_target(board, true);
    picture->setToolTip(BoardLook::words(board));
    auto* press = new QPushButton(i == 0 ? "The first" : "The second");
    press->setAutoDefault(false);
    connect(press, &QPushButton::clicked, &q, [&q, &chosen, i] { chosen = i, q.accept(); });
    one->addWidget(picture, 1), one->addWidget(press);
    both->addLayout(one, 1);
  }
  auto* none = new QDialogButtonBox(QDialogButtonBox::Cancel);
  none->button(QDialogButtonBox::Cancel)->setDefault(true);
  connect(none, &QDialogButtonBox::rejected, &q, &QDialog::reject);
  all->addWidget(none);
  none->button(QDialogButtonBox::Cancel)->setFocus();  // neither board is suggested
  if (q.exec() != QDialog::Accepted || chosen < 0) return false;
  settings_.target = settings_.ask.both[static_cast<std::size_t>(chosen)];
  settings_.ask = {};
  if (auto s = settings_.save(*engine_); !s.ok()) {
    show_error(this, s.error());
    settings_ = CollectSettings::load(*engine_);
    return false;
  }
  return true;
}

void SimplePage::edit_settings() {
  if (!engine_ || !ask_for_board()) return;
  CollectSettingsDialog dlg(settings_, this);
  if (dlg.exec() != QDialog::Accepted) return;
  settings_ = dlg.value();
  settings_.ask = {};
  if (auto s = settings_.save(*engine_); !s.ok()) show_error(this, s.error());
  refresh();
}

const engine::UnfinishedCollection* SimplePage::unfinished() const {
  const auto u = std::find_if(unfinished_.begin(), unfinished_.end(), [&](const auto& x) { return x.kind == kind_; });
  return u == unfinished_.end() ? nullptr : &*u;
}

// What a collection needs to know, asked for the first time; ends what was shown before.
bool SimplePage::make_request(engine::CollectRequest& req) {
  if (engine::uses_camera(kind_) && !settings_.ask.both.empty() && !ask_for_board()) return false;
  if (engine::uses_camera(kind_) && settings_.target.is_null()) {  // the first time: which board
    edit_settings();
    if (settings_.target.is_null()) return false;
  }
  req.kind = kind_;
  req.target = settings_.target;
  if (engine::uses_camera(kind_)) {
    auto cam = engine::collect_sensor(*engine_, model::SensorRole::Camera);
    if (!cam.ok()) return show_error(this, cam.error()), false;
    req.camera_sensor = cam.value();
  }
  if (engine::uses_lidar(kind_)) {
    auto lidar = engine::collect_sensor(*engine_, model::SensorRole::Lidar);
    if (!lidar.ok()) return show_error(this, lidar.error()), false;
    req.lidar_sensor = lidar.value();
  }
  if (engine::uses_imu(kind_)) {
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
  shown_ = 0, compute_next_ = false, was_enough_ = false, light_watch_ = {};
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
    return say("Cannot start", Tone::Failed, qs(device.error().message));
  }
  auto c = engine::Collector::start(*engine_, std::move(device).value(), req);
  if (!c.ok()) {
    set_stage(Stage::Idle);
    return say("Cannot start", Tone::Failed, qs(c.error().message));
  }
  collector_ = std::move(c).value();
  shown_ = 0, compute_next_ = false, was_enough_ = false, light_watch_ = {};
  view_->set_text(how_to(kind_, place_));
  // The rig's movement goes on until the first picture is there. For the camera the band has a moving picture by then: one at a time.
  if (engine::uses_imu(kind_)) view_->show_tour(kind_, how_to_in_short(kind_, place_), exposure_in_short(kind_));
  set_stage(Stage::Collecting);
  timer_.start();
  poll();
}

void SimplePage::show_bars(const std::vector<engine::CollectBar>& collected, const std::vector<engine::CollectBar>& result) {
  result_bars_->show_bars(result);
  // What the result measures again is shown once, as the result has it.
  std::vector<engine::CollectBar> rest;
  for (const auto& b : collected) {
    if (std::none_of(result.begin(), result.end(), [&](const engine::CollectBar& r) { return r.same_as == b.id; })) rest.push_back(b);
  }
  const bool met = std::all_of(rest.begin(), rest.end(), [](const engine::CollectBar& b) { return b.ok || !b.required; });
  const bool moved = rest.size() < collected.size();
  bars_->set_title(result.empty() ? "" : !met ? "The recording" : moved ? "The rest of the recording: met" : "The recording: everything met");
  bars_->show_bars(rest);
  bars_->set_folded(!result.empty() && met);
  fit_side();
}

bool SimplePage::eventFilter(QObject* o, QEvent* e) {
  if (o == side_->viewport() && e->type() == QEvent::Resize) fit_side();  // the window, or a scroll bar that came or went
  if (o == picture_ && e->type() == QEvent::Resize) fit_pose();
  return Page::eventFilter(o, e);
}

void SimplePage::fit_side() {
  // By the width with the scroll bar: larger type can bring the bar, and must not go again because of it.
  panel_->set_large(side_->width() >= 620);
  const auto m = panel_->layout()->contentsMargins();
  CollectBars::line_up({result_bars_, bars_}, side_->viewport()->width() - m.left() - m.right() - (panel_->width() - panel_->contentsRect().width()));
  if (side_->size() == side_was_) return;  // a scroll bar came or went: what the user unfolds never takes a drawing away
  side_was_ = side_->size();
  fit_missing(), fit_picture();
  QTimer::singleShot(0, this, &SimplePage::free_side);  // when the new size has reached all of it
}

// How much longer than the window the panel is, by the width without a scroll bar and without what the user unfolded.
int SimplePage::too_long() const {
  QWidget* all = side_->widget();
  auto inside = all->findChildren<QWidget*>();  // a parent comes before what is in it
  std::reverse(inside.begin(), inside.end());
  for (auto* w : inside) {
    if (w->layout()) w->layout()->activate();
  }
  all->layout()->activate();
  const int unfolded = details_->isHidden() ? 0 : details_->heightForWidth(details_->width()) + panel_->layout()->spacing();
  return all->heightForWidth(side_->width()) - unfolded - side_->height();
}

// Qt judges by the width beside a scroll bar that is still there from what was shown before, and may keep one that nothing needs.
void SimplePage::free_side() {
  if (side_->verticalScrollBar()->maximum() == 0 || !details_->isHidden() || too_long() > 0) return;
  side_->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff), side_->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
}

// A drawing that alone would make the panel longer than the window is drawn small, and gives way to the sentence, which says it all, where
// that is still too much.
void SimplePage::fit_missing() {
  // The one of the second advice gives way first.
  if (also_missing_->shown() != engine::Missing::Nothing) {
    also_missing_->show();
    if (missing_->shown() != engine::Missing::Nothing) missing_->set_small(false), missing_->show(), panel_->set_hint(hint_->text());
    if (too_long() <= 0) return free_side();
    also_missing_->hide();
  }
  if (missing_->shown() == engine::Missing::Nothing) return;
  const auto fits = [&](bool drawn, bool small = false) {
    missing_->set_small(small), missing_->setVisible(drawn), panel_->set_hint(hint_->text());
    return too_long() <= 0;
  };
  if (!fits(true) && !fits(true, true) && !fits(false, true)) return void(fits(true));  // it is longer in any case
  free_side();
}

// The moving picture is as high as the window leaves room for. Looked at once for each size of the window and each part of the work, not
// while pictures are collected: it does not jump when a line comes or goes.
void SimplePage::fit_picture() {
  const auto now = std::pair(side_->size(), stage_);
  if (!panel_->picture_asked() || picture_fits_ == now) return;
  picture_fits_ = now;
  panel_->set_picture_room(panel_->full_picture());
  if (const int more = too_long(); more > 0) {
    const int high = panel_->full_picture() - more, m = panel_->width() - picture_of_hint_->width();
    panel_->set_picture_room(BoardPicture::all_words_fit({side_->width() - m, high}, picture_of_hint_->font()) ? high : 0);
  }
}

void SimplePage::show_pose(const std::optional<engine::SensorPose>& pose) {
  pose_->set_pose(pose);
  pose_text_->setText(pose ? qs(pose->sentence) : QString());
  pose_text_->setVisible(pose.has_value());
  pose_switch_->setChecked(true);  // so that the next line always says what the button does
  pose_switch_->setChecked(false);
  fit_pose();
}

// The room is reckoned as with the drawing on show, whatever is on show now: so it does not go back and forth.
void SimplePage::fit_pose() {
  if (all_three_ && picture_->currentWidget() == loop_) return;
  const bool any = pose_->pose().has_value();
  const int width = picture_->width();
  pose_text_->setMinimumHeight(0);  // or it would be measured with it
  const int sentence = pose_text_->heightForWidth(width);
  const int room = left_->geometry().height() - sentence - pose_switch_->sizeHint().height() - 2 * left_->spacing();
  const bool whole = any && pose_->whole_at({width, room});
  picture_->setCurrentWidget(whole && !pose_switch_->isChecked() ? static_cast<QWidget*>(pose_) : view_);
  pose_low_->setVisible(any && !whole), pose_switch_->setVisible(whole);
  // The sentence keeps the lines it has here. A window counts it with fewer, and would take the rest from the picture above, which is then cut off.
  pose_text_->setMinimumHeight(any ? sentence : 0);
  view_->setMinimumHeight(any ? 170 : CollectView::kLeastHeight);  // in a low window only its text is there, which gets smaller where it has to
}

void SimplePage::set_details(const QStringList& lines) {
  // Closed without being opened first: a part that is shown for a moment is laid out at once, and the panel would jump with every status.
  details_btn_->setChecked(false);
  details_btn_->setText("▸ Details");
  details_->hide();
  details_->setText(lines.join("\n"));
  details_btn_->setVisible(!lines.isEmpty());
}

void SimplePage::poll() {
  if (stage_ == Stage::Computing) return poll_compute();
  if (!collector_) return timer_.stop();
  const auto s = collector_->status();
  engine::CollectPreview p;
  if (collector_->preview(p, shown_)) {
    shown_ = p.serial;
    // While it is rarely found, another board than the one that is set may be in view: which one is looked for is said here, beside the picture.
    // One find does not settle it: in the rig's pictures of 2026-12-24 a checkerboard counted one row too small was found in up to 17 %, with
    // the right count in 60 and 75 %.
    const auto said = said_of(p, s, kind_, 3 * s.with_target > s.analysed ? QString() : picture_of_hint_->board().count());
    if (kind_ == CollectKind::CameraImu) light_watch_.look(p);  // there the rig turns, and a shorter exposure blurs less
    view_->set_preview(std::move(p), said.badge, said.color, said.sign, said.edges);
    view_->set_light(light_watch_.to_spare());
  }
  show_status(s);
  if (s.state == CollectState::Failed) {
    timer_.stop();
    collector_.reset();
    compute_next_ = false;
    stage_ = Stage::Idle;
    emit changed();  // redraws the page as it is without a recording; then why there is none
    if (s.kept) say("Stopped", Tone::Failed, qs(s.error) + " Collect again.", {"What was recorded until then is kept but not used: " + qs(s.folder.string())});
    else say("Nothing recorded", Tone::Failed, qs(s.error));
  } else if (s.state == CollectState::Ready) {
    timer_.stop();
    set_stage(Stage::Collected);
    view_->settle(s.verdict.map);
    compute_->setText(s.verdict.enough ? "Compute" : "Compute anyway");
    mark_next();
    emit changed();  // the recording is in the workspace's datasets now
    // Not by itself when the recording as a whole is not enough: the page says so, and "Compute anyway" is a step of the user's.
    if (std::exchange(compute_next_, false) && s.verdict.enough) compute();
  }
}

void SimplePage::show_status(const engine::CollectStatus& s) {
  collected_ = s.verdict.bars, too_short_ = s.verdict.too_short;
  show_bars(collected_);
  if (view_->touring() && s.state != CollectState::Connecting && s.state != CollectState::Recording) view_->set_text(how_to(kind_, place_));  // over, without a picture
  view_->set_map(s.verdict.map);
  const bool now = s.state == CollectState::Recording;  // nothing to do any more after Stop
  view_->set_turns(s.verdict.turns, now ? s.verdict.ask.ask : engine::Ask::Other, kind_, now ? s.verdict.short_of : engine::Missing::Nothing);
  QStringList notes;
  for (const auto& w : s.warnings) notes << "⚠ " + qs(w);
  for (const auto& n : s.verdict.notes) notes << qs(n);
  if (s.state == CollectState::Connecting) return say("Connecting…", Tone::Busy, "Waiting for the first data.");
  if (s.state == CollectState::Checking) {
    return say("Checking…", Tone::Busy, QString("Checking the recording: %1 %").arg(static_cast<int>(100 * s.check_progress)), notes);
  }
  if (s.state == CollectState::Recording) {
    QString info = engine::uses_lidar(kind_) ? QString("%1 s · LiDAR %2 Hz").arg(s.elapsed_s, 0, 'f', 0).arg(s.lidar_hz, 0, 'f', 0)
                                             : QString("%1 s · camera %2 Hz").arg(s.elapsed_s, 0, 'f', 0).arg(s.camera_hz, 0, 'f', 0);
    if (engine::uses_imu(kind_)) info += QString(" · IMU %1 Hz").arg(s.imu_hz, 0, 'f', 0);
    if (s.away_m) info += " · board " + metres(*s.away_m) + " away";
    info += QString(" · %1 GB free").arg(static_cast<double>(QStorageInfo(qs(engine_->store().root().string())).bytesAvailable()) * 1e-9, 0, 'f', 0);
    notes << info;
    compute_->setEnabled(s.verdict.enough && !compute_next_ && start_->isEnabled());
    if (s.verdict.enough && !was_enough_) QApplication::beep();  // the user may stand away from the screen
    was_enough_ = s.verdict.enough;
  }
  QStringList timed;
  if (now && s.too_near && !s.verdict.enough && s.room_deg) {
    timed << QString("• Too near: beside the board the picture has room for %1°, and the circle has %2° to every side.").arg(*s.room_deg, 0, 'f', 1).arg(engine::recipe::kCircleDeg) +
                 (place_ ? " Stand " + metres(place_->distance_m) + " from the board." : QString());
  }
  for (const auto& t : s.timed) timed << "• " + qs(t);
  if (s.state == CollectState::Recording && light_watch_.to_spare()) timed << QString("• ") + kLightToSpare;  // what the scale under the picture stands for
  // While it is collected only what moving on does not mend; the rest is asked for by a moving picture, or in words.
  engine::Missing missing = engine::missing_of(s.verdict.ask.ask);
  if (s.state != CollectState::Ready && missing != engine::Missing::ImuWithoutGaps && missing != engine::Missing::CommonTime && missing != engine::Missing::BoardThatFits) missing = engine::Missing::Nothing;
  if (s.verdict.enough) return say("ENOUGH", Tone::Enough, qs(s.verdict.next), notes, s.verdict.ask, timed);
  if (s.state == CollectState::Ready) say("NOT ENOUGH", Tone::Attention, qs(s.verdict.next), notes, s.verdict.ask, timed, missing);
  else say("NOT ENOUGH YET", Tone::Open, qs(s.verdict.next), notes, s.verdict.ask, timed, missing);
  fit_missing();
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
  if (stage_ == Stage::Collected && make_task()) {
    view_->set_turns(std::nullopt);  // the turning guide is for collecting; a result says its own advice
    run_task(task_id_);
  }
}

bool SimplePage::make_task() {
  if (!task_id_.empty()) return true;
  auto spec = collector_->task();
  if (!spec.ok()) return show_error(this, spec.error()), false;
  auto task = engine_->create_task(spec.value());
  if (!task.ok()) return say("Cannot compute", Tone::Failed, qs(task.error().message)), false;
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
  if (!run.ok()) return say("Cannot compute", Tone::Failed, qs(run.error().message));
  run_ = run.value();
  // The bars of the recording stay beside the result; a result calculated from the review has none of this session.
  if (!collector_) collected_.clear(), too_short_ = false;
  show_bars(collected_);
  set_stage(Stage::Computing);
  say("Computing…", Tone::Busy, "");
  timer_.start();
}

void SimplePage::failed(const QString& hint, const QStringList& notes, engine::Missing missing, const QString& also, engine::Missing also_missing) {
  timer_.stop();
  set_stage(Stage::Failed);
  say("Did not pass", Tone::Failed, hint, notes, {}, {}, missing);
  also_->setText(also);
  also_missing_->show_for(also_missing != missing ? also_missing : engine::Missing::Nothing, {}, engine::uses_lidar(kind_));  // the same one says nothing more
  also_row_->setVisible(!also.isEmpty());
  emit changed();
}

void SimplePage::poll_compute() {
  if (run_) {
    if (!run_->finished()) {
      const auto p = run_->progress();
      say("Computing…", Tone::Busy, p.fraction < 0 ? qs(p.message) : QString("%1 %").arg(static_cast<int>(100 * p.fraction)), {breakable(qs(p.message))});
      return;
    }
    auto r = run_->wait();
    run_.reset();
    if (!r.ok()) return failed(qs(r.error().message), {});
    if (r.value().status != model::RunStatus::Succeeded) return failed("It could not be computed from this data. Collect again.", {}), set_details({"• " + qs(r.value().message)});
    say("Checking the result…", Tone::Busy, "", {qs(r.value().message)});
    validating_ = std::make_unique<Validating>();
    validating_->done = std::async(std::launch::async, [e = engine_, id = r.value().id] { return e->validate(id, model::ValidationMode::Acceptance); });
    return;
  }
  if (!validating_ || validating_->done.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
  auto v = validating_->done.get();
  validating_.reset();
  if (!v.ok()) return failed(qs(v.error().message), {});
  const auto& val = v.value();
  auto run = engine_->store().run(val.run_id);
  if (!run.ok()) return failed(qs(run.error().message), {});
  show_result(run.value(), val);
}

void SimplePage::show_result(const model::Run& run, const model::Validation& val) {
  const auto result = engine::collect_result(kind_, run, val, too_short_);
  show_bars(collected_, result.bars);
  view_->settle(result.map);
  view_->set_turns(std::nullopt);
  QStringList notes, advice, details;
  for (const auto& n : result.notes) notes << qs(n);
  for (const auto& a : result.advice) advice << qs(a);
  for (const auto& d : result.details) details << "• " + qs(d);
  if (!run.message.empty()) details << "• " + qs(run.message);
  const auto pose = engine::sensor_pose(*engine_, run, &val);
  if (pose) {
    for (const auto& n : pose->numbers) details << "• " + qs(n);
    if (const QString n = qs(pose->note); !n.isEmpty() && !notes.contains(n)) notes << n;
  }
  if (!result.passed) {
    // One thing to do; what else there is follows smaller.
    failed(advice.isEmpty() ? "Collect again." : advice.front(), notes, result.missing, advice.size() > 1 ? "Also: " + advice.mid(1, 2).join(" ") : QString(), result.also);
    show_pose(pose);
    warn(run, val, details);
    set_details(details);
    return fit_missing();
  }
  timer_.stop();
  validation_id_ = val.id;
  set_stage(Stage::Passed);
  if (const auto caution = engine::describe_run(*engine_, run).caution; !caution.empty()) {  // a candidate, in the engine's words
    say("Passed, as a candidate", Tone::Candidate, "Its checks passed, but it is a " + QString(engine::kCheckedNotAccepted) + ". Press “Use as a candidate”.",
        QStringList{qs(caution)} + notes);
    use_->setText("Use as a candidate");
    mark_next();
  } else {
    say("Passed", Tone::Passed, "The result passed its checks. Press “Use this result”.", notes);
    use_->setText("Use this result");
    mark_next();
  }
  show_pose(pose);
  warn(run, val, details);
  compare_focal(run, val, details);
  set_details(details);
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
