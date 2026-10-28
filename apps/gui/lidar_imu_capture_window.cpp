// LiDAR-IMU capture window: replay of a LiDAR + IMU recording with its own indicators (each scan from
// above, rotation between scans per IMU axis and in the weakest direction, angular acceleration, scan
// pairs, the kind's caution). engine::LidarImuCaptureSession holds the logic; this window only draws and
// forwards.

#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QProgressBar>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "gui.hpp"

namespace mscal::gui {
namespace {

constexpr const char* kAlgorithm = "lidar_imu.odometry_alignment";
constexpr int kView = 640;

// Scan from above (LiDAR x right, y up), coloured by height, with 5 m rings.
QImage top_view(const engine::LidarScanView& scan, double extent_m) {
  QImage img(kView, kView, QImage::Format_RGB32);
  img.fill(QColor(32, 33, 36));
  const double scale = (kView / 2.0) / extent_m;
  {
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QColor(80, 82, 88));
    for (double r = 5; r <= extent_m; r += 5) p.drawEllipse(QPointF(kView / 2.0, kView / 2.0), r * scale, r * scale);
  }
  for (const auto& pt : scan.points) {
    const int x = static_cast<int>(kView / 2.0 + pt[0] * scale), y = static_cast<int>(kView / 2.0 - pt[1] * scale);
    if (x < 0 || y < 0 || x >= kView || y >= kView) continue;
    const double h = std::clamp((pt[2] + 2.0) / 5.0, 0.0, 1.0);  // -2 m .. 3 m
    img.setPixel(x, y, QColor::fromHsvF(0.66 * (1.0 - h), 0.8, 1.0).rgb());
  }
  QPainter p(&img);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(255, 255, 255));
  p.drawEllipse(QPointF(kView / 2.0, kView / 2.0), 3, 3);
  p.setPen(QColor(200, 200, 200));
  p.drawText(QPointF(10, kView - 10), QString("from above, %1 m rings, colour = height").arg(5));
  return img;
}

}  // namespace

LidarImuCaptureWindow::LidarImuCaptureWindow(Engine& engine, std::unique_ptr<engine::LidarImuCaptureSession> session,
                                             std::vector<std::string> sensors, Json base, Json thresholds, QWidget* parent)
    : QDialog(parent), engine_(engine), session_(std::move(session)), sensors_(std::move(sensors)), base_(std::move(base)),
      thresholds_(std::move(thresholds)) {
  setWindowTitle("LiDAR–IMU — review the recording");
  resize(1300, 760);
  auto* lay = new QHBoxLayout(this);
  auto* left = new QVBoxLayout;
  view_ = new QLabel;
  view_->setMinimumSize(kView, kView);
  view_->setAlignment(Qt::AlignCenter);
  view_->setStyleSheet("background:#202124");
  left->addWidget(view_, 1);
  auto* srow = new QHBoxLayout;
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, static_cast<int>(session_->scan_count()) - 1);
  scan_label_ = new QLabel;
  scan_label_->setMinimumWidth(160);
  srow->addWidget(slider_, 1);
  srow->addWidget(scan_label_);
  left->addLayout(srow);
  lay->addLayout(left, 3);

  auto* right = new QVBoxLayout;
  right->addWidget(new QLabel("<b>Rotation between scans</b>"));
  auto* grid = new QGridLayout;
  const QString names[4] = {"x", "y", "z", "Weakest"};
  for (int i = 0; i < 4; ++i) {
    bars_[i] = new QProgressBar;
    bars_[i]->setRange(0, 1000);
    grid->addWidget(new QLabel(names[i]), i, 0);
    grid->addWidget(bars_[i], i, 1);
  }
  angular_ = new QProgressBar;
  angular_->setRange(0, 1000);
  grid->addWidget(new QLabel("Angular acceleration"), 4, 0);
  grid->addWidget(angular_, 4, 1);
  pairs_ = new QProgressBar;
  pairs_->setRange(0, 1000);
  grid->addWidget(new QLabel("Scan pairs"), 5, 0);
  grid->addWidget(pairs_, 5, 1);
  right->addLayout(grid);
  summary_ = new QLabel;
  summary_->setWordWrap(true);
  right->addWidget(summary_);
  hints_ = new QLabel;
  hints_->setObjectName("lidar_imu_hints");
  hints_->setWordWrap(true);
  hints_->setTextFormat(Qt::RichText);
  right->addWidget(hints_);
  auto* preflight = new QLabel("Preflight guidance: a full bar means the recording meets what that check needs as input, "
                               "not that the calibration will pass or is accurate.");
  preflight->setObjectName("preflight_note");
  preflight->setWordWrap(true);
  preflight->setStyleSheet("color:#5f6368");
  right->addWidget(preflight);
  if (auto algo = engine_.registry().algorithm(kAlgorithm); algo && !algo->info().caution.empty()) {
    auto* caution = new QLabel("<p style='background:#fef7e0;border:1px solid #f9ab00;padding:4px'><b>Caution:</b> " +
                               qs(algo->info().caution).toHtmlEscaped() + "</p>");
    caution->setObjectName("lidar_imu_caution");
    caution->setWordWrap(true);
    right->addWidget(caution);
  }
  right->addWidget(new QLabel("Rotate about every axis, change speed and direction, move along every axis; keep walls in view."));
  play_ = new QPushButton("Play");
  auto* step = new QPushButton("Step");
  auto* row = new QHBoxLayout;
  row->addWidget(play_);
  row->addWidget(step);
  right->addLayout(row);
  right->addStretch(1);
  auto* name_row = new QHBoxLayout;
  name_row->addWidget(new QLabel("Task name"));
  name_ = new QLineEdit("LiDAR-IMU (reviewed)");
  name_row->addWidget(name_);
  right->addLayout(name_row);
  calibrate_ = new QPushButton("Calibrate");
  calibrate_->setStyleSheet("QPushButton:enabled{background:#5ef3c0;font-weight:bold}");
  auto* close = new QPushButton("Close");
  right->addWidget(calibrate_);
  right->addWidget(close);
  lay->addLayout(right, 1);

  connect(slider_, &QSlider::valueChanged, this, [this](int v) { show_scan(static_cast<std::size_t>(v)); });
  connect(play_, &QPushButton::clicked, this, [this] {
    if (timer_.isActive()) timer_.stop(), play_->setText("Play");
    else timer_.start(), play_->setText("Pause");
  });
  connect(step, &QPushButton::clicked, this, [this] { show_scan(std::min(current_ + 1, session_->scan_count() - 1)); });
  connect(&timer_, &QTimer::timeout, this, [this] {
    if (current_ + 1 >= session_->scan_count()) {
      timer_.stop();
      play_->setText("Play");
      return;
    }
    show_scan(current_ + 1);
  });
  timer_.setInterval(50);
  connect(calibrate_, &QPushButton::clicked, this, &LidarImuCaptureWindow::calibrate);
  connect(close, &QPushButton::clicked, this, &QDialog::reject);
  show_scan(0);
}

LidarImuCaptureWindow::~LidarImuCaptureWindow() = default;

void LidarImuCaptureWindow::show_scan(std::size_t index) {
  current_ = index;
  {
    const QSignalBlocker block(slider_);
    slider_->setValue(static_cast<int>(index));
  }
  const auto st = session_->status(index);
  scan_label_->setText(QString("scan %1 / %2 · %3 s").arg(index + 1).arg(session_->scan_count()).arg(st.position_s, 0, 'f', 1));
  QString in_range;
  if (auto s = session_->scan(index); s.ok()) {
    view_->setPixmap(QPixmap::fromImage(top_view(s.value(), 20.0)).scaled(view_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    in_range = QString(" · %1 of %2 points in range").arg(s.value().points.size()).arg(s.value().points_total);
  } else {
    view_->setText(qs(s.error().to_string()));
  }
  auto set = [](QProgressBar* b, double v, double need, const QString& unit) {
    b->setValue(static_cast<int>(std::clamp(need > 0 ? v / need : 0.0, 0.0, 1.0) * 1000));
    b->setFormat(QString("%1 %2 (needs %3)").arg(v, 0, 'f', 2).arg(unit).arg(need, 0, 'f', 2));
    b->setStyleSheet(v >= need ? "QProgressBar::chunk{background:#188038}" : "QProgressBar::chunk{background:#1a73e8}");
  };
  for (int a = 0; a < 3; ++a) set(bars_[a], st.rate_rms[static_cast<std::size_t>(a)], st.required_rad_s, "rad/s");
  set(bars_[3], st.excitation[0], st.required_rad_s, "rad/s");
  set(angular_, st.angular_acceleration[0], st.required_rad_s2, "rad/s²");
  pairs_->setValue(static_cast<int>(std::clamp(static_cast<double>(st.pairs) / static_cast<double>(st.required_pairs), 0.0, 1.0) * 1000));
  pairs_->setFormat(QString("%1 (needs %2 registered)").arg(st.pairs).arg(st.required_pairs));
  pairs_->setStyleSheet(st.pairs >= st.required_pairs ? "QProgressBar::chunk{background:#188038}" : "QProgressBar::chunk{background:#1a73e8}");
  summary_->setText(QString("%1 Hz scans · %2 s recorded · LiDAR/IMU overlap %3 s%4")
                        .arg(st.scan_rate_hz, 0, 'f', 1)
                        .arg(st.length_s, 0, 'f', 1)
                        .arg(st.overlap_s, 0, 'f', 1)
                        .arg(in_range));
  QString h;
  for (const auto& line : st.hints) h += "• " + qs(line).toHtmlEscaped() + "<br>";
  hints_->setText(h);
  const bool at_end = index + 1 >= session_->scan_count();
  calibrate_->setEnabled(st.enough && at_end);
  calibrate_->setToolTip(calibrate_->isEnabled() ? "Create the LiDAR-IMU task over the whole recording"
                                                 : "Replay to the end; both excitations and the scan pairs must meet their checks");
}

void LidarImuCaptureWindow::calibrate() {
  timer_.stop();
  engine::TaskSpec spec;
  spec.kind = "lidar_imu";
  spec.name = ss(name_->text());
  spec.sensors = sensors_;
  spec.dataset_ids = {session_->dataset_id()};
  spec.settings = base_;
  spec.thresholds = thresholds_;
  auto t = engine_.create_task(spec);
  if (!t.ok()) return show_error(this, t.error());
  created_task_ = t.value().id;
  accept();
}

}  // namespace mscal::gui
