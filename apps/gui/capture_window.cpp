#include <cmath>

#include <QCheckBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPixmap>
#include <QProgressBar>
#include <QPushButton>
#include <QPainterPath>
#include <QSlider>
#include <QSpinBox>
#include <QVBoxLayout>

#include "gui.hpp"

namespace mscal::gui {

namespace {
QProgressBar* bar() {
  auto* b = new QProgressBar;
  b->setRange(0, 100);
  b->setTextVisible(true);
  return b;
}
}  // namespace

CaptureWindow::CaptureWindow(Engine& engine, std::unique_ptr<engine::CaptureSession> session, std::string sensor_id,
                             Json base_settings, QWidget* parent)
    : QDialog(parent), engine_(engine), session_(std::move(session)), sensor_id_(std::move(sensor_id)),
      base_(std::move(base_settings)) {
  setWindowTitle("Capture frames — camera intrinsics");
  resize(1100, 760);
  auto* lay = new QHBoxLayout(this);

  auto* left = new QVBoxLayout;
  image_ = new QLabel;
  image_->setMinimumSize(640, 420);
  image_->setAlignment(Qt::AlignCenter);
  image_->setStyleSheet("background: #202020;");
  left->addWidget(image_, 1);
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setRange(0, static_cast<int>(session_->frame_count()) - 1);
  frame_label_ = new QLabel;
  frame_label_->setMinimumWidth(frame_label_->fontMetrics().horizontalAdvance("00000 / 00000"));
  frame_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  auto* srow = new QHBoxLayout;
  srow->addWidget(slider_, 1);
  srow->addWidget(frame_label_);
  left->addLayout(srow);
  lay->addLayout(left, 3);

  auto* right = new QVBoxLayout;
  right->addWidget(new QLabel("<b>Coverage of the accepted frames</b>"));
  auto* form = new QFormLayout;
  bar_x_ = bar(), bar_y_ = bar(), bar_size_ = bar(), bar_skew_ = bar();
  form->addRow("X", bar_x_);
  form->addRow("Y", bar_y_);
  form->addRow("Size", bar_size_);
  form->addRow("Skew", bar_skew_);
  right->addLayout(form);
  accepted_label_ = new QLabel;
  right->addWidget(accepted_label_);
  // Radial reach (KI-7, validator 1.2 radial_coverage): how far toward the image edge the data reaches.
  right->addWidget(new QLabel("<b>Radial reach toward the image edge</b>"));
  bar_reach_ = bar();
  bar_reach_->setObjectName("radial_reach");
  right->addWidget(bar_reach_);
  reach_label_ = new QLabel;
  reach_label_->setObjectName("radial_reach_text");
  reach_label_->setWordWrap(true);
  reach_label_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  reach_label_->setMinimumHeight(reach_label_->fontMetrics().lineSpacing() * 8 + 6);  // word-wrapped: no height-for-width
  right->addWidget(reach_label_);
  area_ = new QSpinBox;
  area_->setObjectName("area_of_use");
  area_->setRange(0, static_cast<int>(std::ceil(std::hypot(session_->width(), session_->height()) / 2.0)));
  area_->setSpecialValueText("whole lit image");
  area_->setSuffix(" px");
  area_->setToolTip("Radius around the principal point the intrinsics are to be validated for (the task's radial_coverage "
                    "threshold). Leave at 'whole lit image' unless only the centre of the image is used: the result is "
                    "then validated only within this radius, and downstream calibrations use only corners inside it.");
  auto* aform = new QFormLayout;
  aform->addRow("Area of use", area_);
  right->addLayout(aform);
  hint_ = new QLabel("Move through the recording; frames whose board position, size or tilt is new are accepted "
                     "automatically (ROS rule). Fill every bar, then Calibrate.");
  hint_->setWordWrap(true);
  right->addWidget(hint_);
  auto_ = new QCheckBox("Auto-accept new board poses");
  auto_->setChecked(true);
  right->addWidget(auto_);
  auto* nav = new QHBoxLayout;
  play_ = new QPushButton("Play");
  auto* step_btn = new QPushButton("Step");
  nav->addWidget(play_);
  nav->addWidget(step_btn);
  right->addLayout(nav);
  auto* decide = new QHBoxLayout;
  auto* acc = new QPushButton("Accept frame");
  auto* rej = new QPushButton("Reject frame");
  decide->addWidget(acc);
  decide->addWidget(rej);
  right->addLayout(decide);
  right->addStretch(1);
  name_ = new QLineEdit("intrinsics (captured)");
  auto* nform = new QFormLayout;
  nform->addRow("Task name", name_);
  right->addLayout(nform);
  calibrate_ = new QPushButton("Calibrate");
  right->addWidget(calibrate_);
  auto* close = new QPushButton("Close");
  right->addWidget(close);
  lay->addLayout(right, 1);

  connect(slider_, &QSlider::valueChanged, this, [this](int v) {
    if (static_cast<std::size_t>(v) != current_) show_frame(static_cast<std::size_t>(v));
  });
  connect(step_btn, &QPushButton::clicked, this, &CaptureWindow::step);
  connect(acc, &QPushButton::clicked, this, &CaptureWindow::accept_current);
  connect(rej, &QPushButton::clicked, this, &CaptureWindow::reject_current);
  connect(auto_, &QCheckBox::toggled, this, &CaptureWindow::set_auto_accept);
  connect(calibrate_, &QPushButton::clicked, this, &CaptureWindow::calibrate);
  connect(area_, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int v) {
    session_->set_declared_area(v);
    show_frame(current_);
  });
  connect(close, &QPushButton::clicked, this, &QDialog::reject);
  connect(play_, &QPushButton::clicked, this, [this] {
    if (timer_.isActive()) {
      timer_.stop();
      play_->setText("Play");
    } else {
      timer_.start();
      play_->setText("Pause");
    }
  });
  timer_.setInterval(60);
  connect(&timer_, &QTimer::timeout, this, [this] {
    if (current_ + 1 >= session_->frame_count()) {
      timer_.stop();
      play_->setText("Play");
      return;
    }
    step();
  });
  show_frame(0);
}

CaptureWindow::~CaptureWindow() = default;

void CaptureWindow::set_auto_accept(bool on) {
  if (auto_->isChecked() != on) auto_->setChecked(on);
}

void CaptureWindow::step() {
  if (current_ + 1 < session_->frame_count()) show_frame(current_ + 1);
}

void CaptureWindow::show_frame(std::size_t index) {
  current_ = index;
  if (auto_->isChecked()) (void)session_->offer(index);
  auto f = session_->frame(index);
  if (slider_->value() != static_cast<int>(index)) {
    const QSignalBlocker block(slider_);
    slider_->setValue(static_cast<int>(index));
  }
  frame_label_->setText(QString("%1 / %2").arg(index + 1).arg(session_->frame_count()));
  if (!f.ok()) {
    image_->setText(qs(f.error().to_string()));
    return;
  }
  const auto& fr = f.value();
  QImage img = load_dataset_image(fr.path);
  if (img.isNull()) {
    image_->setText("cannot read " + qs(fr.path));
    return;
  }
  QImage canvas = img.convertToFormat(QImage::Format_RGB32);
  const auto reach = session_->radial_reach();
  {
    QPainter p(&canvas);
    p.setRenderHint(QPainter::Antialiasing);
    // Radial reach: the band between the data and the edge of the area of use is extrapolated (amber within
    // the tolerated grid cell, red beyond it); green circle = reached by two frames, dashed = area of use.
    const QPointF centre(reach.centre_x, reach.centre_y);
    auto annulus = [&](double r0, double r1, const QColor& c) {
      if (r1 <= r0) return;
      QPainterPath path;
      path.setFillRule(Qt::OddEvenFill);
      path.addEllipse(centre, r1, r1);
      path.addEllipse(centre, r0, r0);
      p.fillPath(path, c);
    };
    if (reach.state != engine::RadialReach::State::NoData) {
      const double tol = std::min(reach.supported_px + reach.cell_px, reach.area_px);
      annulus(reach.supported_px, tol, QColor(255, 190, 40, 95));
      annulus(tol, reach.area_px, QColor(230, 60, 50, 110));
      p.setPen(QPen(QColor(60, 220, 90), 2));
      p.drawEllipse(centre, reach.supported_px, reach.supported_px);
    }
    p.setPen(QPen(QColor(240, 240, 240), 2, Qt::DashLine));
    p.drawEllipse(centre, reach.area_px, reach.area_px);
    const QColor colour = fr.accepted ? QColor(60, 220, 90) : (fr.detected ? QColor(255, 190, 40) : QColor(230, 70, 60));
    const double r = std::max(3.0, canvas.width() / 160.0);
    p.setPen(QPen(Qt::black, 1));
    p.setBrush(colour);
    for (const auto& c : fr.corners) p.drawEllipse(QPointF(c[0], c[1]), r, r);
    p.setBrush(Qt::NoBrush);
    if (fr.detected) {
      QPolygonF poly;
      for (const auto& q : fr.outline) poly << QPointF(q[0], q[1]);
      p.setPen(QPen(colour, std::max(2.0, r)));
      p.drawPolygon(poly);
    }
    p.setPen(colour);
    QFont font = p.font();
    font.setPixelSize(std::max(12, canvas.height() / 25));
    p.setFont(font);
    QString state = "no board";
    if (fr.accepted) {
      state = "accepted";
    } else if (fr.detected) {
      state = fr.novelty > 1e8 ? QString("detected")
                               : QString("detected - similar to an accepted frame (novelty %1, needs > 0.20)").arg(fr.novelty, 0, 'f', 2);
    }
    p.drawText(QPointF(10, font.pixelSize() + 6), state);
    if (reach.state != engine::RadialReach::State::NoData) {
      p.setPen(QColor(240, 240, 240));
      p.drawText(QPointF(10, canvas.height() - 8),
                 QString("data reaches %1 px · area of use %2 px").arg(reach.supported_px, 0, 'f', 0).arg(reach.area_px, 0, 'f', 0));
    }
  }
  image_->setPixmap(QPixmap::fromImage(canvas).scaled(image_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
  refresh_bars();
}

void CaptureWindow::accept_current() {
  if (auto st = session_->accept(current_); !st.ok()) {
    hint_->setText(qs(st.error().message));
    return;
  }
  show_frame(current_);
}

void CaptureWindow::reject_current() {
  session_->reject(current_);
  const bool was = auto_->isChecked();
  auto_->setChecked(false);  // do not re-accept it immediately
  show_frame(current_);
  auto_->setChecked(was);
}

void CaptureWindow::refresh_bars() {
  const auto c = session_->coverage();
  bar_x_->setValue(static_cast<int>(c.x * 100));
  bar_y_->setValue(static_cast<int>(c.y * 100));
  bar_size_->setValue(static_cast<int>(c.size * 100));
  bar_skew_->setValue(static_cast<int>(c.skew * 100));
  accepted_label_->setText(QString("%1 frames accepted%2").arg(c.accepted).arg(c.good_enough ? " — coverage good" : ""));
  const auto r = session_->radial_reach();
  using State = engine::RadialReach::State;
  const QString area = r.declared ? QString("the declared area of use (r ≤ %1 px)").arg(r.area_px, 0, 'f', 0)
                                  : QString("the lit image (r ≤ %1 px)").arg(r.area_px, 0, 'f', 0);
  const QString estimate = "<br><small><i>Estimate before calibration (radii from the image centre).</i></small>";
  QString colour, text;
  if (r.state == State::NoData) {
    bar_reach_->setValue(0);
    bar_reach_->setFormat("no data");
    text = "Accept at least two frames to see how far the target reaches toward the image edge.";
  } else {
    bar_reach_->setValue(static_cast<int>(std::min(1.0, r.supported_px / std::max(1.0, r.area_px)) * 100));
    bar_reach_->setFormat(QString("%1 of %2 px").arg(r.supported_px, 0, 'f', 0).arg(r.area_px, 0, 'f', 0));
    if (r.state == State::Reached) {
      colour = "#3c9";
      text = QString("The data reaches the edge of %1: no extrapolation.").arg(area);
    } else if (r.state == State::Tolerated) {
      colour = "#e6a817";
      text = QString("<b>radial_coverage will pass</b> (one %1 px grid cell is tolerated), <b>but the outer %2 px of %3 "
                     "are extrapolated</b>: errors of several px are possible there (KI-7). Views nearer the edges and "
                     "corners shrink the band.")
                 .arg(r.cell_px, 0, 'f', 0).arg(r.extrapolated_px, 0, 'f', 0).arg(area);
    } else {
      colour = "#d44";
      text = QString("<b>radial_coverage will fail</b>: the outer %1 px of %2 are not determined by the data. Move the "
                     "target nearer the edges and corners, or declare a smaller area of use (validated only within it).")
                 .arg(r.extrapolated_px, 0, 'f', 0).arg(area);
    }
  }
  bar_reach_->setStyleSheet(colour.isEmpty() ? "" : "QProgressBar::chunk { background: " + colour + "; }");
  reach_label_->setText(text + estimate);
  calibrate_->setEnabled(c.accepted >= 10);
  calibrate_->setStyleSheet(c.good_enough ? "background: #3c9; font-weight: bold;" : "");
}

void CaptureWindow::calibrate() {
  timer_.stop();
  engine::TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.name = ss(name_->text());
  spec.sensors = {sensor_id_};
  spec.dataset_ids = {session_->dataset_id()};
  spec.settings = session_->task_settings(base_);
  spec.thresholds = session_->task_thresholds();
  auto t = engine_.create_task(spec);
  if (!t.ok()) return show_error(this, t.error());
  created_task_ = t.value().id;
  accept();
}

}  // namespace mscal::gui
