#include <atomic>
#include <chrono>
#include <cmath>
#include <future>

#include <QCheckBox>
#include <QComboBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPixmap>
#include <QProgressDialog>
#include <QPushButton>
#include <QPainterPath>
#include <QSlider>
#include <QSpinBox>
#include <QVBoxLayout>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {

namespace {
// Why a picture is used or not, and what the last calculation did with it.
QString state_text(const engine::CaptureFrame& f) {
  if (f.status == "used") {
    QString s = f.reason == "by_hand" ? "used (your choice)" : "used";
    if (f.in_run == "held_out") s += " - last time kept aside to check the result";
    else if (f.in_run == "dropped") s += " - but dropped by the last calculation: it did not fit the others";
    return s;
  }
  if (!f.detected) return "no board found";
  if (f.reason == "duplicate") return "left out - like a picture already used";
  if (f.reason == "moving") return "left out - the board was moving";
  if (f.reason == "by_hand") return "left out (your choice)";
  return "not looked at before";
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
  if (reviewing()) {
    show_ = new QComboBox;
    show_->setObjectName("review_show");
    show_->addItem("Used pictures", "used");
    show_->addItem("Dropped by the last calculation", "dropped");
    show_->addItem("Left out, with the board", "left_out");
    show_->addItem("Every picture", "all");
  } else {
    show_ = nullptr;
  }
  bar_x_ = new Bar(100), bar_y_ = new Bar(100), bar_size_ = new Bar(100), bar_skew_ = new Bar(100);
  form->addRow("X", bar_x_);
  form->addRow("Y", bar_y_);
  form->addRow("Size", bar_size_);
  form->addRow("Skew", bar_skew_);
  right->addLayout(form);
  accepted_label_ = new QLabel;
  right->addWidget(accepted_label_);
  // Radial reach (KI-7, validator 1.2 radial_coverage): how far toward the image edge the data reaches.
  right->addWidget(new QLabel("<b>Radial reach toward the image edge</b>"));
  bar_reach_ = new Bar(100);
  bar_reach_->setObjectName("radial_reach");
  right->addWidget(bar_reach_);
  reach_label_ = new QLabel;
  reach_label_->setObjectName("radial_reach_text");
  reach_label_->setWordWrap(true);
  auto* reach_row = new QHBoxLayout;
  reach_sign_ = new StateSign(28);
  reach_label_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  reach_label_->setMinimumHeight(reach_label_->fontMetrics().lineSpacing() * 10 + 6);  // word-wrapped: no height-for-width
  reach_row->addWidget(reach_sign_, 0, Qt::AlignTop), reach_row->addWidget(reach_label_, 1);
  right->addLayout(reach_row);
  area_ = new QSpinBox;
  area_->setObjectName("area_of_use");
  area_->setRange(0, static_cast<int>(std::ceil(std::hypot(session_->width(), session_->height()) / 2.0)));
  area_->setSpecialValueText("whole lit image");
  if (const auto r = session_->radial_reach(); r.declared) area_->setValue(static_cast<int>(std::lround(r.area_px)));  // the opened task's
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
  auto_->setChecked(!reviewing());
  right->addWidget(auto_);
  auto* nav = new QHBoxLayout;
  play_ = new QPushButton("Play");
  auto* step_btn = new QPushButton("Step");
  nav->addWidget(play_);
  nav->addWidget(step_btn);
  if (reviewing()) {
    play_->hide(), step_btn->hide(), auto_->hide();
    auto* sform = new QFormLayout;
    sform->addRow("Show", show_);
    right->addLayout(sform);
    auto *previous = new QPushButton("Previous"), *next = new QPushButton("Next");
    previous->setObjectName("review_previous"), next->setObjectName("review_next");
    nav->addWidget(previous), nav->addWidget(next);
    connect(previous, &QPushButton::clicked, this, [this] { step_shown(-1); });
    connect(next, &QPushButton::clicked, this, [this] { step_shown(1); });
  }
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
  if (reviewing()) {
    setWindowTitle("Review pictures — camera");
    QString hint = "These pictures were chosen for the calibration. Leave out what looks wrong, or use others, then press "
                   "“Calculate again”. The recording and the earlier result stay as they are.";
    if (const std::size_t n = session_->lost_on_opening(); n > 0) {
      hint = QString("<b>%1 of the earlier choice show%2 no board now and cannot be used.</b><br>").arg(n == 1 ? QString("1 picture") : QString("%1 pictures").arg(n)).arg(n == 1 ? "s" : "") + hint;
    }
    hint_->setText(hint);
    hint_->setObjectName("review_hint");
    hint_->setMinimumHeight(hint_->fontMetrics().lineSpacing() * (session_->lost_on_opening() > 0 ? 8 : 6));  // word-wrapped
    reach_label_->hide();  // the long text: a tooltip of its bar, and the sign beside it
    reach_row->insertWidget(0, bar_reach_, 1);
    acc->setText("Use this picture"), rej->setText("Leave out");
    calibrate_->setText("Calculate again");
    if (auto t = engine_.store().task(session_->based_on()); t.ok()) {
      const QString name = qs(t.value().name), changed = " (changed)";
      name_->setText(name.endsWith(changed) ? name : name + changed);
    }
  }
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
  const auto used = session_->accepted();
  show_frame(reviewing() && !used.empty() ? used.front() : 0);
}

CaptureWindow::~CaptureWindow() = default;

std::unique_ptr<CaptureWindow> CaptureWindow::review(Engine& engine, const std::string& task_id, Json base_settings, QWidget* parent) {
  QProgressDialog wait("Opening the pictures…", "Stop", 0, 0, parent);
  wait.setWindowModality(Qt::WindowModal);
  wait.setMinimumDuration(300);
  std::atomic<std::size_t> searched{0};
  std::atomic<bool> stop{false};
  auto opening = std::async(std::launch::async, [&] {
    return engine::CaptureSession::open_task(engine, task_id, [&](std::size_t n) { return searched = n, !stop; });
  });
  while (opening.wait_for(std::chrono::milliseconds(30)) != std::future_status::ready) {
    wait.setLabelText(QString("Opening the pictures… %1").arg(searched.load()));
    wait.setValue(0);  // also handles events
    if (wait.wasCanceled()) stop = true;
  }
  wait.reset();
  auto session = opening.get();
  if (!session.ok()) {
    if (!stop) show_error(parent, session.error());
    return nullptr;
  }
  std::string sensor;
  if (auto t = engine.store().task(task_id); t.ok() && !t.value().sensors.empty()) sensor = t.value().sensors.front();
  return std::make_unique<CaptureWindow>(engine, std::move(session).value(), sensor, std::move(base_settings), parent);
}

void CaptureWindow::step_shown(int direction) {
  const std::string what = ss(show_->currentData().toString());
  const auto wanted = [&](std::size_t i) {
    if (what == "all") return true;
    const auto f = session_->frame(i);
    if (!f.ok()) return false;
    if (what == "used") return f.value().accepted;
    if (what == "dropped") return f.value().in_run == "dropped";
    return f.value().detected && !f.value().accepted;
  };
  // Only among the pictures somebody looked at: searching the others one by one would take minutes.
  std::vector<std::size_t> among;
  if (what == "all") {
    for (std::size_t i = 0; i < session_->frame_count(); ++i) among.push_back(i);
  } else {
    among = session_->decided();
  }
  if (direction < 0) std::reverse(among.begin(), among.end());
  for (const std::size_t i : among) {
    if ((direction > 0 ? i > current_ : i < current_) && wanted(i)) return show_frame(i);
  }
}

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
    if (reviewing()) {
      state = state_text(fr);
    } else if (fr.accepted) {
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
  const auto show = [](Bar* b, double part) {  // each by itself is advice: Calibrate asks for ten pictures
    b->setValue(static_cast<int>(part * 100));
    b->show_state(part >= 1 ? Bar::State::Met : Bar::State::Advisory);
  };
  show(bar_x_, c.x);
  show(bar_y_, c.y);
  show(bar_size_, c.size);
  show(bar_skew_, c.skew);
  accepted_label_->setText(QString("%1 frames accepted%2").arg(c.accepted).arg(c.good_enough ? " — coverage good" : ""));
  if (reviewing()) {
    QString text = QString("%1 pictures used").arg(c.accepted);
    if (auto use = session_->run_use(); !use.empty()) {
      text += QString("<br>Last calculation: %1 in the result, %2 kept aside to check it, %3 dropped because they did not fit")
                  .arg(use["solved"]).arg(use["held_out"]).arg(use["dropped"]);
    }
    accepted_label_->setObjectName("review_counts");
    accepted_label_->setWordWrap(true);
    accepted_label_->setText(text);
  }
  const auto r = session_->radial_reach();
  using State = engine::RadialReach::State;
  const QString area = r.declared ? QString("the declared area of use (r ≤ %1 px)").arg(r.area_px, 0, 'f', 0)
                                  : QString("the lit image (r ≤ %1 px)").arg(r.area_px, 0, 'f', 0);
  const QString estimate = "<br><small><i>Estimate before calibration (radii from the image centre).</i></small>";
  // The sign tells the three apart without colour. The mark is where the check's limit is: one grid cell short of the edge.
  Tone tone = Tone::Waiting;
  Bar::State state = Bar::State::Open;
  QString text;
  if (r.state == State::NoData) {
    bar_reach_->setValue(0);
    bar_reach_->setFormat("no data");
    text = "Accept at least two frames, not of the same hold of the target, to see how far the target reaches toward the image edge.";
  } else {
    bar_reach_->setValue(static_cast<int>(std::min(1.0, r.supported_px / std::max(1.0, r.area_px)) * 100));
    bar_reach_->setFormat(QString("%1 of %2 px").arg(r.supported_px, 0, 'f', 0).arg(r.area_px, 0, 'f', 0));
    if (r.state == State::Reached) {
      tone = Tone::Enough, state = Bar::State::Met;
      text = QString("The data reaches the edge of %1: no extrapolation.").arg(area);
    } else if (r.state == State::Tolerated) {
      tone = Tone::Attention, state = Bar::State::Caution;
      text = QString("<b>radial_coverage will pass</b> (one %1 px grid cell is tolerated), <b>but the outer %2 px of %3 "
                     "are extrapolated</b>: errors of several px are possible there (KI-7). Views nearer the edges and "
                     "corners shrink the band.")
                 .arg(r.cell_px, 0, 'f', 0).arg(r.extrapolated_px, 0, 'f', 0).arg(area);
    } else {
      tone = Tone::Open;  // nothing has failed yet
      text = QString("<b>radial_coverage will fail</b>: the outer %1 px of %2 are not determined by the data. Move the "
                     "target nearer the edges and corners, or declare a smaller area of use (validated only within it).")
                 .arg(r.extrapolated_px, 0, 'f', 0).arg(area);
    }
  }
  bar_reach_->show_state(state, r.state == State::NoData || r.area_px <= 0 ? 1 : (r.area_px - r.cell_px) / r.area_px);
  reach_sign_->set_tone(tone);
  reach_label_->setText(text + estimate);
  if (reviewing()) bar_reach_->setToolTip(text + estimate);
  calibrate_->setEnabled(c.accepted >= 10);
  set_role(calibrate_, c.good_enough && calibrate_->isEnabled() ? "main" : "");
}

void CaptureWindow::calibrate() {
  timer_.stop();
  if (reviewing()) {
    auto changed = session_->changed_task(engine_, base_);
    if (!changed.ok()) return show_error(this, changed.error());
    changed.value().name = ss(name_->text());
    auto t = engine_.create_task(changed.value());
    if (!t.ok()) return show_error(this, t.error());
    created_task_ = t.value().id;
    return accept();
  }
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
