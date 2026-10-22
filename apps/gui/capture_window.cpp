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
#include <QSlider>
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
  resize(1100, 640);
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
  QImage img(qs(fr.path));
  if (img.isNull()) {
    image_->setText("cannot read " + qs(fr.path));
    return;
  }
  QImage canvas = img.convertToFormat(QImage::Format_RGB32);
  {
    QPainter p(&canvas);
    p.setRenderHint(QPainter::Antialiasing);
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
  auto t = engine_.create_task(spec);
  if (!t.ok()) return show_error(this, t.error());
  created_task_ = t.value().id;
  accept();
}

}  // namespace mscal::gui
