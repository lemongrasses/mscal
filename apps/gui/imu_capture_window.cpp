// IMU noise capture window: replay of an IMU recording with its own indicators (length at rest against
// the duration check, share at rest, sample timing). engine::ImuCaptureSession holds the logic.

#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "gui.hpp"

namespace mscal::gui {
namespace {

QString human(double s) {
  if (s < 600) return QString("%1 s").arg(s, 0, 'f', 0);
  if (s < 7200) return QString("%1 min").arg(s / 60, 0, 'f', 0);
  return QString("%1 h").arg(s / 3600, 0, 'f', 1);
}

// Windows as points over time (minutes), at rest green, moving red, with samples missing amber; at most ~3000 points (max per bucket).
engine::Plot window_plot(const std::vector<engine::ImuWindow>& w, bool gyro, double position_s) {
  engine::Plot p;
  p.title = gyro ? "Gyro spread per second" : "Accelerometer |a| offset per second";
  p.x_label = "time [min]";
  p.y_label = gyro ? "rad/s" : "m/s²";
  p.log_y = true;
  engine::PlotSeries still{engine::PlotSeries::Style::Points, "at rest", {}, {}, "#188038"};
  engine::PlotSeries moving{engine::PlotSeries::Style::Points, "moving", {}, {}, "#d93025"};
  engine::PlotSeries lossy{engine::PlotSeries::Style::Points, "samples missing", {}, {}, "#f9ab00"};
  const std::size_t step = std::max<std::size_t>(1, w.size() / 3000);
  for (std::size_t i = 0; i < w.size(); i += step) {
    double v = 0;
    bool any_moving = false, any_lossy = false;
    for (std::size_t k = i; k < std::min(w.size(), i + step); ++k) {
      v = std::max(v, gyro ? w[k].gyro_spread : std::max(w[k].accel_offset, w[k].accel_spread));
      any_moving = any_moving || !w[k].still;
      any_lossy = any_lossy || w[k].lossy;
    }
    auto& s = any_lossy ? lossy : any_moving ? moving : still;
    s.x.push_back(w[i].t0_s / 60.0);
    s.y.push_back(std::max(v, 1e-6));
  }
  p.series = {still, moving};
  if (!lossy.x.empty()) p.series.push_back(lossy);
  p.lines = {{true, position_s / 60.0, "replay"}};
  return p;
}

}  // namespace

ImuCaptureWindow::ImuCaptureWindow(Engine& engine, std::unique_ptr<engine::ImuCaptureSession> session, std::string sensor_id,
                                   Json thresholds, QWidget* parent)
    : QDialog(parent), engine_(engine), session_(std::move(session)), sensor_id_(std::move(sensor_id)), thresholds_(std::move(thresholds)) {
  setWindowTitle("IMU noise — review the recording");
  resize(1200, 720);
  auto* lay = new QHBoxLayout(this);
  auto* left = new QVBoxLayout;
  gyro_plot_ = new PlotWidget(window_plot(session_->windows(), true, 0));
  accel_plot_ = new PlotWidget(window_plot(session_->windows(), false, 0));
  left->addWidget(gyro_plot_);
  left->addWidget(accel_plot_);
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, 1000);
  left->addWidget(slider_);
  lay->addLayout(left, 3);

  auto* right = new QVBoxLayout;
  right->addWidget(new QLabel("<b>What the recording offers</b>"));
  auto* grid = new QGridLayout;
  auto bar = [&](const QString& label, int row) {
    auto* b = new QProgressBar;
    b->setRange(0, 1000);
    b->setTextVisible(true);
    grid->addWidget(new QLabel(label), row, 0);
    grid->addWidget(b, row, 1);
    return b;
  };
  bar_length_ = bar("Longest at rest", 0);
  bar_rest_ = bar("At rest", 1);
  bar_timing_ = bar("Timing", 2);
  right->addLayout(grid);
  summary_ = new QLabel;
  summary_->setWordWrap(true);
  right->addWidget(summary_);
  hints_ = new QLabel;
  hints_->setObjectName("imu_hints");
  hints_->setWordWrap(true);
  hints_->setTextFormat(Qt::RichText);
  right->addWidget(hints_);
  auto* preflight = new QLabel("Preflight guidance: a full bar means the recording meets what that check needs as input, "
                               "not that the calibration will pass or is accurate.");
  preflight->setObjectName("preflight_note");
  preflight->setWordWrap(true);
  preflight->setStyleSheet("color:#5f6368");
  right->addWidget(preflight);
  right->addWidget(new QLabel("Allan variance needs the IMU at rest. Calibrate uses the longest segment at rest."));
  play_ = new QPushButton("Play");
  auto* to_end = new QPushButton("To the end");
  auto* row = new QHBoxLayout;
  row->addWidget(play_);
  row->addWidget(to_end);
  right->addLayout(row);
  right->addStretch(1);
  auto* name_row = new QHBoxLayout;
  name_row->addWidget(new QLabel("Task name"));
  name_ = new QLineEdit("IMU noise (reviewed)");
  name_row->addWidget(name_);
  right->addLayout(name_row);
  calibrate_ = new QPushButton("Calibrate");
  calibrate_->setStyleSheet("QPushButton:enabled{background:#5ef3c0;font-weight:bold}");
  auto* close = new QPushButton("Close");
  right->addWidget(calibrate_);
  right->addWidget(close);
  lay->addLayout(right, 1);

  connect(slider_, &QSlider::valueChanged, this, [this](int v) { show_position(session_->length_s() * v / 1000.0); });
  connect(play_, &QPushButton::clicked, this, [this] {
    if (timer_.isActive()) timer_.stop(), play_->setText("Play");
    else timer_.start(), play_->setText("Pause");
  });
  connect(to_end, &QPushButton::clicked, this, [this] { slider_->setValue(1000); });
  connect(&timer_, &QTimer::timeout, this, [this] {  // the whole recording in about 20 s
    const int v = std::min(1000, slider_->value() + 5);
    slider_->setValue(v);
    if (v >= 1000) timer_.stop(), play_->setText("Play");
  });
  timer_.setInterval(100);
  connect(calibrate_, &QPushButton::clicked, this, &ImuCaptureWindow::calibrate);
  connect(close, &QPushButton::clicked, this, &QDialog::reject);
  show_position(0);
}

ImuCaptureWindow::~ImuCaptureWindow() = default;

void ImuCaptureWindow::show_position(double t_s) {
  position_ = std::clamp(t_s, 0.0, session_->length_s());
  slider_->blockSignals(true);  // follow a position set directly (tests, "To the end")
  slider_->setValue(session_->length_s() > 0 ? static_cast<int>(std::round(1000 * position_ / session_->length_s())) : 0);
  slider_->blockSignals(false);
  const auto st = session_->status(position_);
  gyro_plot_->set_plot(window_plot(session_->windows(), true, position_));
  accel_plot_->set_plot(window_plot(session_->windows(), false, position_));
  auto set = [](QProgressBar* b, double fraction, const QString& text, bool ok) {
    b->setValue(static_cast<int>(std::clamp(fraction, 0.0, 1.0) * 1000));
    b->setFormat(text);
    b->setStyleSheet(ok ? "QProgressBar::chunk{background:#188038}" : "QProgressBar::chunk{background:#1a73e8}");
  };
  set(bar_length_, st.longest_still_s / st.required_s, human(st.longest_still_s) + " of " + human(st.required_s), st.enough);
  set(bar_rest_, st.position_s > 0 ? st.still_s / st.position_s : 0, human(st.still_s) + " of " + human(st.position_s), true);
  const bool timing_ok = st.jitter_ratio <= st.jitter_limit;
  set(bar_timing_, timing_ok ? 1.0 : st.jitter_limit / std::max(st.jitter_ratio, 1e-9),
      QString("jitter %1 (limit %2)").arg(st.jitter_ratio, 0, 'f', 2).arg(st.jitter_limit, 0, 'f', 2), timing_ok);
  summary_->setText(QString("%1 of %2 replayed · %3 Hz · |a| at rest %4 m/s²")
                        .arg(human(st.position_s), human(st.length_s))
                        .arg(st.rate_hz, 0, 'f', 1)
                        .arg(st.gravity_m_s2, 0, 'f', 3));
  QString h;
  for (const auto& line : st.hints) h += "• " + qs(line).toHtmlEscaped() + "<br>";
  hints_->setText(h);
  // Calibrate over the whole recording's longest segment at rest, once it meets the duration check.
  calibrate_->setEnabled(session_->status().enough && position_ >= session_->length_s() - 1e-9);
  calibrate_->setToolTip(calibrate_->isEnabled() ? "Create the IMU noise task over the longest segment at rest"
                                                 : "Replay to the end; the longest segment at rest must meet the duration check");
}

void ImuCaptureWindow::calibrate() {
  timer_.stop();
  engine::TaskSpec spec;
  spec.kind = "imu_noise";
  spec.name = ss(name_->text());
  spec.sensors = {sensor_id_};
  spec.dataset_ids = {session_->dataset_id()};
  spec.settings = session_->task_settings();
  spec.thresholds = thresholds_;  // the acceptance settings the review was made against
  auto t = engine_.create_task(spec);
  if (!t.ok()) return show_error(this, t.error());
  created_task_ = t.value().id;
  accept();
}

}  // namespace mscal::gui
