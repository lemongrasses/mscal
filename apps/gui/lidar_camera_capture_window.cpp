// LiDAR-camera capture window: replay of a static multi-board scene with its own indicators (boards posed
// in the frame the run would pick, their camera normal diversity, the frames the run searches, the nearest
// LiDAR scan under the coarse prior, the kind's caution). engine::LidarCameraCaptureSession holds the
// logic; this window only draws and forwards.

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

constexpr const char* kAlgorithm = "lidar_camera.target_planes";

void set_bar(QProgressBar* b, double v, double need, const QString& text) {
  b->setValue(static_cast<int>(std::clamp(need > 0 ? v / need : 0.0, 0.0, 1.0) * 1000));
  b->setFormat(text);
  b->setStyleSheet(v >= need ? "QProgressBar::chunk{background:#188038}" : "QProgressBar::chunk{background:#1a73e8}");
}

}  // namespace

LidarCameraCaptureWindow::LidarCameraCaptureWindow(Engine& engine, std::unique_ptr<engine::LidarCameraCaptureSession> session,
                                                   std::vector<std::string> sensors, Json base, Json thresholds,
                                                   std::map<std::string, std::string> inputs, QWidget* parent)
    : QDialog(parent), engine_(engine), session_(std::move(session)), sensors_(std::move(sensors)), base_(std::move(base)),
      thresholds_(std::move(thresholds)), inputs_(std::move(inputs)) {
  setWindowTitle("LiDAR–camera — review the recording");
  resize(1400, 760);
  auto* lay = new QHBoxLayout(this);
  auto* left = new QVBoxLayout;
  image_ = new QLabel;
  image_->setMinimumSize(760, 480);
  image_->setAlignment(Qt::AlignCenter);
  image_->setStyleSheet("background:#202124");
  left->addWidget(image_, 1);
  auto* srow = new QHBoxLayout;
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, static_cast<int>(session_->frame_count()) - 1);
  frame_label_ = new QLabel;
  frame_label_->setMinimumWidth(220);
  srow->addWidget(slider_, 1);
  srow->addWidget(frame_label_);
  left->addLayout(srow);
  lay->addLayout(left, 3);

  auto* right = new QVBoxLayout;
  right->addWidget(new QLabel("<b>Boards in the frame the run would use</b>"));
  auto* grid = new QGridLayout;
  boards_ = new QProgressBar;
  diversity_ = new QProgressBar;
  searched_ = new QProgressBar;
  for (auto* b : {boards_, diversity_, searched_}) b->setRange(0, 1000);
  grid->addWidget(new QLabel("Boards posed"), 0, 0);
  grid->addWidget(boards_, 0, 1);
  grid->addWidget(new QLabel("Normal diversity"), 1, 0);
  grid->addWidget(diversity_, 1, 1);
  grid->addWidget(new QLabel("Searched frames"), 2, 0);
  grid->addWidget(searched_, 2, 1);
  right->addLayout(grid);
  summary_ = new QLabel;
  summary_->setWordWrap(true);
  right->addWidget(summary_);
  hints_ = new QLabel;
  hints_->setObjectName("lidar_camera_hints");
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
    caution->setObjectName("lidar_camera_caution");
    caution->setWordWrap(true);
    right->addWidget(caution);
  }
  right->addWidget(new QLabel("Static scene: boards at different distances and orientations, fully in view of camera and LiDAR."));
  play_ = new QPushButton("Play");
  auto* step = new QPushButton("Step");
  auto* next_searched = new QPushButton("Next searched frame");
  auto* row = new QHBoxLayout;
  row->addWidget(play_);
  row->addWidget(step);
  row->addWidget(next_searched);
  right->addLayout(row);
  right->addStretch(1);
  auto* name_row = new QHBoxLayout;
  name_row->addWidget(new QLabel("Task name"));
  name_ = new QLineEdit("LiDAR-camera (reviewed)");
  name_row->addWidget(name_);
  right->addLayout(name_row);
  calibrate_ = new QPushButton("Calibrate");
  calibrate_->setStyleSheet("QPushButton:enabled{background:#5ef3c0;font-weight:bold}");
  auto* close = new QPushButton("Close");
  right->addWidget(calibrate_);
  right->addWidget(close);
  lay->addLayout(right, 2);

  connect(slider_, &QSlider::valueChanged, this, [this](int v) { show_frame(static_cast<std::size_t>(v)); });
  connect(play_, &QPushButton::clicked, this, [this] {
    if (timer_.isActive()) timer_.stop(), play_->setText("Play");
    else timer_.start(), play_->setText("Pause");
  });
  connect(step, &QPushButton::clicked, this, [this] { show_frame(std::min(current_ + 1, session_->frame_count() - 1)); });
  connect(next_searched, &QPushButton::clicked, this, [this] {
    for (std::size_t i = 1; i <= session_->frame_count(); ++i) {
      const std::size_t k = (current_ + i) % session_->frame_count();
      auto f = session_->frame(k);
      if (f.ok() && f.value().searched) return show_frame(k);
    }
  });
  connect(&timer_, &QTimer::timeout, this, [this] {
    if (current_ + 1 >= session_->frame_count()) {
      timer_.stop();
      play_->setText("Play");
      return;
    }
    show_frame(current_ + 1);
  });
  timer_.setInterval(100);
  connect(calibrate_, &QPushButton::clicked, this, &LidarCameraCaptureWindow::calibrate);
  connect(close, &QPushButton::clicked, this, &QDialog::reject);
  show_frame(0);
}

LidarCameraCaptureWindow::~LidarCameraCaptureWindow() = default;

void LidarCameraCaptureWindow::show_frame(std::size_t index) {
  current_ = index;
  {
    const QSignalBlocker block(slider_);
    slider_->setValue(static_cast<int>(index));
  }
  auto f = session_->frame(index);
  if (f.ok()) {
    const auto& fr = f.value();
    frame_label_->setText(QString("%1 / %2%3").arg(index + 1).arg(session_->frame_count()).arg(fr.searched ? " · searched by the run" : ""));
    QImage canvas = load_dataset_image(fr.path).convertToFormat(QImage::Format_RGB32);
    if (!canvas.isNull()) {
      QPainter p(&canvas);
      p.setRenderHint(QPainter::Antialiasing);
      p.setPen(Qt::NoPen);
      for (const auto& l : fr.lidar_px) {  // LiDAR under the coarse prior, near = red, far = blue
        const double h = std::clamp((static_cast<double>(l[2]) - 2.0) / 28.0, 0.0, 1.0);
        p.setBrush(QColor::fromHsvF(0.66 * h, 0.9, 1.0));
        p.drawEllipse(QPointF(l[0], l[1]), 2.0, 2.0);
      }
      const double r = std::max(2.5, canvas.width() / 300.0);
      int n = 0, posed = 0;
      double near = 1e9, far = 0, worst_px = 0;
      for (const auto& b : fr.boards) {
        const QColor colour = b.posed ? QColor(60, 220, 90) : QColor(249, 171, 0);
        p.setPen(QPen(Qt::black, 1));
        p.setBrush(colour);
        double cx = 0, cy = 0;
        for (const auto& c : b.corners) p.drawEllipse(QPointF(c[0], c[1]), r, r), cx += c[0], cy += c[1];
        const double n_corners = static_cast<double>(std::max<std::size_t>(1, b.corners.size()));
        cx /= n_corners, cy /= n_corners;
        QFont font = p.font();
        font.setPixelSize(std::max(12, canvas.height() / 22));
        font.setBold(true);
        p.setFont(font);
        p.setPen(colour);
        p.drawText(QPointF(cx, cy), QString::number(++n));
        if (b.posed) ++posed, near = std::min(near, b.distance_m), far = std::max(far, b.distance_m), worst_px = std::max(worst_px, b.rms_px);
      }
      p.end();
      image_->setPixmap(QPixmap::fromImage(canvas).scaled(image_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
      summary_->setText(QString("This frame: %1 boards, %2 posed%3. LiDAR scan %4 (%5 s away): %6 points in view under the "
                                "initial extrinsic.")
                            .arg(fr.boards.size())
                            .arg(posed)
                            .arg(posed ? QString(" at %1–%2 m, PnP error up to %3 px").arg(near, 0, 'f', 1).arg(far, 0, 'f', 1).arg(worst_px, 0, 'f', 2)
                                       : QString())
                            .arg(fr.scan + 1)
                            .arg(fr.scan_dt_s, 0, 'f', 2)
                            .arg(fr.lidar_px.size()));
    }
  } else {
    image_->setText(qs(f.error().to_string()));
  }
  const auto st = session_->status();
  set_bar(boards_, static_cast<double>(st.boards), static_cast<double>(st.required_boards),
          QString("%1 (needs %2 with LiDAR points)").arg(st.boards).arg(st.required_boards));
  set_bar(diversity_, st.diversity, st.required_diversity, QString("%1 (needs %2)").arg(st.diversity, 0, 'f', 2).arg(st.required_diversity, 0, 'f', 2));
  set_bar(searched_, static_cast<double>(st.searched_seen), static_cast<double>(st.searched),
          QString("%1 of %2 looked at").arg(st.searched_seen).arg(st.searched));
  QString h;
  if (st.intrinsics_known) {  // the corners the run will use (benchmark_plan.md addendum 5)
    h += (st.area_source == "none"
              ? QString("Intrinsics area of use: none validated%1").arg(st.intrinsics_external ? " (external intrinsics)" : "")
              : QString("Intrinsics area of use: r ≤ %1 px (%2%3)")
                    .arg(st.area_radius_px, 0, 'f', 0)
                    .arg(qs(st.area_source))
                    .arg(st.area_source == "declared" ? ", not validated" : ""))
             .toHtmlEscaped() +
         "<br>";
  }
  for (const auto& line : st.hints) h += "• " + qs(line).toHtmlEscaped() + "<br>";
  hints_->setText(h);
  calibrate_->setEnabled(st.enough);
  calibrate_->setToolTip(st.enough ? "Create the LiDAR-camera task over this recording"
                                   : "Look at every searched frame; boards and their diversity must meet their checks");
}

void LidarCameraCaptureWindow::calibrate() {
  timer_.stop();
  engine::TaskSpec spec;
  spec.kind = "lidar_camera";
  spec.name = ss(name_->text());
  spec.sensors = sensors_;
  spec.dataset_ids = {session_->dataset_id()};
  spec.settings = session_->task_settings(base_);
  spec.thresholds = thresholds_;
  spec.input_sources = inputs_;
  auto t = engine_.create_task(spec);
  if (!t.ok()) return show_error(this, t.error());
  created_task_ = t.value().id;
  accept();
}

}  // namespace mscal::gui
