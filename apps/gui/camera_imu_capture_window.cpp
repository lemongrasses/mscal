// Camera-IMU capture window: replay of a camera + IMU recording with its own indicators (target in view,
// rotation per IMU axis and in the weakest direction against the excitation check, translation, clock
// overlap). engine::CameraImuCaptureSession holds the logic; this window only draws and forwards.

#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPushButton>
#include <QSignalBlocker>
#include <QScrollArea>
#include <QSlider>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {

CameraImuCaptureWindow::CameraImuCaptureWindow(Engine& engine, std::unique_ptr<engine::CameraImuCaptureSession> session,
                                               std::vector<std::string> sensors, Json base, Json thresholds,
                                               std::map<std::string, std::string> inputs, QWidget* parent)
    : QDialog(parent), engine_(engine), session_(std::move(session)), sensors_(std::move(sensors)), base_(std::move(base)),
      thresholds_(std::move(thresholds)), inputs_(std::move(inputs)) {
  setWindowTitle("Camera–IMU — review the recording");
  resize(1300, 860);
  auto* lay = new QHBoxLayout(this);
  auto* left = new QVBoxLayout;
  image_ = new QLabel;
  image_->setMinimumSize(640, 480);
  image_->setAlignment(Qt::AlignCenter);
  image_->setStyleSheet("background:#202124");
  left->addWidget(image_, 1);
  auto* srow = new QHBoxLayout;
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, static_cast<int>(session_->frame_count()) - 1);
  frame_label_ = new QLabel;
  frame_label_->setMinimumWidth(110);
  srow->addWidget(slider_, 1);
  srow->addWidget(frame_label_);
  left->addLayout(srow);
  lay->addLayout(left, 3);

  auto* right = new QVBoxLayout;
  right->addWidget(new QLabel("<b>Rotation while the target is in view</b>"));
  auto* grid = new QGridLayout;
  const QString names[4] = {"x", "y", "z", "Weakest"};
  for (int i = 0; i < 4; ++i) {
    bars_[i] = new Bar;
    grid->addWidget(new QLabel(names[i]), i, 0);
    grid->addWidget(bars_[i], i, 1);
  }
  visible_ = new Bar;
  grid->addWidget(new QLabel("Target in view"), 4, 0);
  grid->addWidget(visible_, 4, 1);
  right->addLayout(grid);
  turns_ = new CollectView;
  turns_->setObjectName("camera_imu_turns");
  turns_->show_turns_only();
  turns_->setMinimumSize(0, 0), turns_->setFixedHeight(CollectView::turns_height());
  turns_->hide();
  right->addWidget(turns_);
  summary_ = new QLabel;
  summary_->setWordWrap(true);
  summary_->setTextFormat(Qt::RichText);
  right->addWidget(summary_);
  hints_ = new QLabel;
  hints_->setObjectName("camera_imu_hints");
  hints_->setWordWrap(true);
  hints_->setTextFormat(Qt::RichText);
  hints_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  auto* scroll = new QScrollArea;  // in a low window the last hints are scrolled to, not cut off
  scroll->setObjectName("camera_imu_hints_scroll");
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setWidgetResizable(true);
  scroll->setWidget(hints_);
  right->addWidget(scroll, 1);
  auto* preflight = new QLabel("Preflight guidance: a full bar means the recording meets what that check needs as input, "
                               "not that the calibration will pass or is accurate.");
  preflight->setObjectName("preflight_note");
  preflight->setWordWrap(true);
  preflight->setStyleSheet(QString("color:") + ink::kQuiet);
  right->addWidget(preflight);
  right->addWidget(new QLabel("Keep the target in view; rotate about every axis and move along every axis."));
  play_ = new QPushButton("Play");
  auto* step = new QPushButton("Step");
  auto* row = new QHBoxLayout;
  row->addWidget(play_);
  row->addWidget(step);
  right->addLayout(row);
  auto* name_row = new QHBoxLayout;
  name_row->addWidget(new QLabel("Task name"));
  name_ = new QLineEdit("camera-IMU (reviewed)");
  name_row->addWidget(name_);
  right->addLayout(name_row);
  calibrate_ = new QPushButton("Calibrate");
  auto* close = new QPushButton("Close");
  right->addWidget(calibrate_);
  right->addWidget(close);
  lay->addLayout(right, 1);

  connect(slider_, &QSlider::valueChanged, this, [this](int v) { show_frame(static_cast<std::size_t>(v)); });
  connect(play_, &QPushButton::clicked, this, [this] {
    if (timer_.isActive()) timer_.stop(), play_->setText("Play");
    else timer_.start(), play_->setText("Pause");
  });
  connect(step, &QPushButton::clicked, this, [this] { show_frame(std::min(current_ + 1, session_->frame_count() - 1)); });
  connect(&timer_, &QTimer::timeout, this, [this] {
    if (current_ + 1 >= session_->frame_count()) {
      timer_.stop();
      play_->setText("Play");
      return;
    }
    show_frame(current_ + 1);
  });
  timer_.setInterval(30);
  connect(calibrate_, &QPushButton::clicked, this, &CameraImuCaptureWindow::calibrate);
  connect(close, &QPushButton::clicked, this, &QDialog::reject);
  show_frame(0);
}

CameraImuCaptureWindow::~CameraImuCaptureWindow() = default;

void CameraImuCaptureWindow::show_frame(std::size_t index) {
  current_ = index;
  auto f = session_->frame(index);
  {
    const QSignalBlocker block(slider_);
    slider_->setValue(static_cast<int>(index));
  }
  frame_label_->setText(QString("%1 / %2").arg(index + 1).arg(session_->frame_count()));
  if (f.ok()) {
    QImage canvas = load_dataset_image(f.value().path).convertToFormat(QImage::Format_RGB32);
    if (!canvas.isNull()) {
      QPainter p(&canvas);
      p.setRenderHint(QPainter::Antialiasing);
      const QColor colour = f.value().detected ? QColor(60, 220, 90) : QColor(230, 70, 60);
      const double r = std::max(3.0, canvas.width() / 160.0);
      p.setPen(QPen(Qt::black, 1));
      p.setBrush(colour);
      for (const auto& c : f.value().corners) p.drawEllipse(QPointF(c[0], c[1]), r, r);
      p.setPen(colour);
      QFont font = p.font();
      font.setPixelSize(std::max(12, canvas.height() / 25));
      p.setFont(font);
      p.drawText(QPointF(12, 12 + font.pixelSize()), f.value().detected ? "target in view" : "no target");
      p.end();
      image_->setPixmap(QPixmap::fromImage(canvas).scaled(image_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }
  } else {
    image_->setText(qs(f.error().to_string()));
  }
  const auto st = session_->status();
  auto set = [&](Bar* b, double v, double need) {
    b->show_need(v, need, QString("%1 rad/s (needs %2)").arg(v, 0, 'f', 2).arg(need, 0, 'f', 2));
  };
  for (int a = 0; a < 3; ++a) set(bars_[a], st.rate_rms[static_cast<std::size_t>(a)], st.required_rad_s);
  set(bars_[3], st.excitation[0], st.required_rad_s);
  const double vis = st.frames_seen ? static_cast<double>(st.frames_detected) / static_cast<double>(st.frames_seen) : 0;
  visible_->setValue(static_cast<int>(vis * 1000));
  visible_->setFormat(QString("%1 of %2 frames").arg(st.frames_detected).arg(st.frames_seen));
  QString area;
  if (st.area_source == "none") {
    area = st.intrinsics_external ? "external intrinsics: no validated area of use (result will be Inconclusive)"
           : st.intrinsics_adopted ? "intrinsics without a validated area of use"
                                   : "no intrinsics adopted yet";
  } else {
    area = QString("intrinsics area of use r ≤ %1 px (%2%3): %4 of %5 frames with the target usable")
               .arg(st.area_radius_px, 0, 'f', 0)
               .arg(qs(st.area_source))
               .arg(st.area_source == "declared" ? ", not validated" : "")
               .arg(st.frames_in_area)
               .arg(st.frames_detected);
  }
  summary_->setText(QString("Translation (accelerometer change) %1 m/s² · camera/IMU overlap %2 s<br>%3")
                        .arg(st.accel_dynamic_rms, 0, 'f', 2)
                        .arg(st.overlap_s, 0, 'f', 1)
                        .arg(area.toHtmlEscaped()));
  // Turning that is missing is drawn, with the axis the engine asks for; its numbers stand in the bars above, its words behind the picture.
  const auto turns = engine::judge_camera_imu(st, st.overlap_s).turns;
  const bool drawn = turns && (turns->next >= 0 || turns->one_at_a_time);
  QString h, behind;
  for (std::size_t i = 0; i < st.hints.size(); ++i) {
    const auto ask = i < st.asks.size() ? st.asks[i].ask : engine::Ask::Other;
    const bool turning = ask == engine::Ask::TurnMore || ask == engine::Ask::OneAxisAtATime;
    if (drawn && turning) behind += (behind.isEmpty() ? "" : "\n") + qs(st.hints[i]);
    else h += "• " + qs(st.hints[i]).toHtmlEscaped() + "<br>";
  }
  if (drawn) turns_->set_turns(turns);
  turns_->setToolTip(behind), turns_->setVisible(drawn);
  hints_->setText(h);
  calibrate_->setEnabled(st.enough);
  set_role(calibrate_, calibrate_->isEnabled() ? "main" : "");
  calibrate_->setToolTip(st.enough ? "Create the camera-IMU task over this recording"
                                   : "The weakest rotation direction must meet the excitation check with the target in view");
}

void CameraImuCaptureWindow::calibrate() {
  timer_.stop();
  engine::TaskSpec spec;
  spec.kind = "camera_imu";
  spec.name = ss(name_->text());
  spec.sensors = sensors_;
  spec.dataset_ids = {session_->camera().dataset_id()};
  spec.settings = session_->task_settings(base_);
  spec.thresholds = thresholds_;
  spec.input_sources = inputs_;
  auto t = engine_.create_task(spec);
  if (!t.ok()) return show_error(this, t.error());
  created_task_ = t.value().id;
  accept();
}

}  // namespace mscal::gui
