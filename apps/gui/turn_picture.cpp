// The small moving picture of the turn that is asked for (docs/direction.md, screen 3). It draws what the engine named and decides
// nothing.

#include <QFontMetricsF>
#include <QHideEvent>
#include <QPainter>
#include <QPainterPath>
#include <QShowEvent>

#include <algorithm>
#include <array>
#include <cmath>

#include "gui.hpp"

namespace mscal::gui {

namespace {
constexpr int kFrameMs = 80;             // 12 pictures a second
constexpr double kToAndFro = 2.0;        // seconds; a calm example, not the speed to copy
constexpr double kSwing = 20;            // degrees to each side

using V = std::array<double, 3>;  // the camera's axes: x right, y down, z the way it looks
double dot(const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
V turned(const V& p, int axis, double angle) {
  const int b = (axis + 1) % 3, c = (axis + 2) % 3;
  V q = p;
  q[b] = std::cos(angle) * p[b] - std::sin(angle) * p[c];
  q[c] = std::sin(angle) * p[b] + std::cos(angle) * p[c];
  return q;
}
V cross(const V& a, const V& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
int axis_of(engine::RigTurn t) { return t == engine::RigTurn::Nod ? 0 : t == engine::RigTurn::LeftRight ? 1 : 2; }
}  // namespace

QString TurnPicture::name(engine::RigTurn t) {
  switch (t) {
    case engine::RigTurn::Nod: return "nod up and down";
    case engine::RigTurn::LeftRight: return "turn left and right";
    case engine::RigTurn::SidewaysTilt: return "tilt sideways";
    case engine::RigTurn::Unknown: break;
  }
  return {};
}

int TurnPicture::width_for(const QFont& f) {
  QFont bold = f;
  bold.setBold(true);
  double w = 150;
  for (const auto t : {engine::RigTurn::Nod, engine::RigTurn::LeftRight, engine::RigTurn::SidewaysTilt}) {
    w = std::max(w, QFontMetricsF(bold).horizontalAdvance(name(t)) + 12);
  }
  return static_cast<int>(std::ceil(w));
}

TurnPicture::TurnPicture(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_OpaquePaintEvent);  // what lies under it is not painted again
  setAttribute(Qt::WA_TransparentForMouseEvents);
  timer_.setInterval(kFrameMs);
  connect(&timer_, &QTimer::timeout, this, [this] { show_at(phase_ + kFrameMs / (1000 * kToAndFro)); });
}

void TurnPicture::set_turn(engine::RigTurn turn, int axis) {
  if (turn == turn_ && axis == axis_) return;  // the movement goes on
  turn_ = turn, axis_ = axis;
  update();
}

void TurnPicture::show_at(double phase) {
  phase_ = phase - std::floor(phase);
  update();
}

void TurnPicture::showEvent(QShowEvent* e) {
  QWidget::showEvent(e);
  timer_.start();
}

void TurnPicture::hideEvent(QHideEvent* e) {
  QWidget::hideEvent(e);
  timer_.stop();
}

void TurnPicture::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), QColor("#2d2e31"));
  if (turn_ == engine::RigTurn::Unknown) return;
  g.setRenderHint(QPainter::Antialiasing);
  const QColor orange("#f29900"), quiet("#9aa0a6");
  QFont f = font();
  f.setBold(true);
  const double line = QFontMetricsF(f).height();
  g.setFont(f);
  g.setPen(orange);
  g.drawText(QRectF(0, height() - line - 1, width(), line), Qt::AlignCenter, name(turn_));

  // Seen from its front and a little from above, where the lens shows what it is. To and fro is the same from both sides.
  const double az = 32 * M_PI / 180, el = 20 * M_PI / 180;
  const V into{std::sin(az) * std::cos(el), std::sin(el), -std::cos(az) * std::cos(el)};
  const V down{-std::tan(el) * into[0], (1 - into[1] * into[1]) / std::cos(el), -std::tan(el) * into[2]};
  const V right = cross(down, into);
  const double scale = 0.48 * (height() - line);
  const QPointF centre(width() / 2.0, (height() - line) / 2.0 + (axis_of(turn_) == 1 ? -6 : 7));
  const auto on = [&](const V& p) { return centre + scale * QPointF(dot(p, right), dot(p, down)); };
  const int axis = axis_of(turn_);
  const double angle = kSwing * M_PI / 180 * std::sin(2 * M_PI * phase_);
  const auto at = [&](double x, double y, double z) { return turned({x, y, z}, axis, angle); };

  // The IMU's axis, through the camera, with its letter.
  V tip{};
  tip[axis] = axis == 0 ? -1.6 : axis == 1 ? -0.95 : -2.0;  // away from the lens
  const V tail{-0.8 * tip[0], -0.8 * tip[1], -0.6 * tip[2]};
  g.setPen(QPen(quiet, 1.5, Qt::DashLine));
  g.drawLine(on(tail), on(tip));
  QFont small = font();
  g.setFont(small);
  g.setPen(QColor("#e8eaed"));
  const QPointF letter = on(tip);  // left and right: clear of the camera's top, which would hide the tail of a y
  g.drawText(QRectF(letter.x() + (axis == 1 ? 20 : -7), letter.y() - (axis == 1 ? 7 : line), 14, line), Qt::AlignCenter, QString(QChar("xyz"[axis_])));

  // The camera: a box, and nearer to us its lens.
  const QPen edge(QColor("#202124"), 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  g.setPen(edge);
  const auto ring = [&](double radius, double z) {
    QPolygonF p;
    for (int i = 0; i < 28; ++i) p << on(at(radius * std::cos(2 * M_PI * i / 28), radius * std::sin(2 * M_PI * i / 28), z));
    return p;
  };
  QPainterPath lens;
  lens.setFillRule(Qt::WindingFill);
  const QPolygonF near = ring(0.36, 0.4), far = ring(0.40, 1.0);
  for (int i = 0; i < 28; ++i) {
    QPolygonF side;
    side << near[i] << near[(i + 1) % 28] << far[(i + 1) % 28] << far[i];
    lens.addPolygon(side), lens.closeSubpath();
  }
  const double w = 0.78, h = 0.5, d = 0.4;
  const auto face = [&](const V& n, const std::array<V, 4>& c, const QColor& colour) {
    if (dot(turned(n, axis, angle), into) >= 0) return;  // its back
    QPolygonF p;
    for (const V& v : c) p << on(turned(v, axis, angle));
    g.setBrush(colour);
    g.drawPolygon(p);
  };
  face({0, -1, 0}, {V{-w, -h, -d}, V{w, -h, -d}, V{w, -h, d}, V{-w, -h, d}}, QColor("#f1f3f4"));
  face({0, 1, 0}, {V{-w, h, -d}, V{w, h, -d}, V{w, h, d}, V{-w, h, d}}, QColor("#80868b"));
  face({1, 0, 0}, {V{w, -h, -d}, V{w, h, -d}, V{w, h, d}, V{w, -h, d}}, QColor("#9aa0a6"));
  face({-1, 0, 0}, {V{-w, -h, -d}, V{-w, h, -d}, V{-w, h, d}, V{-w, -h, d}}, QColor("#9aa0a6"));
  face({0, 0, 1}, {V{-w, -h, d}, V{w, -h, d}, V{w, h, d}, V{-w, h, d}}, QColor("#dadce0"));
  g.fillPath(lens, QColor("#5f6368"));
  g.setBrush(QColor("#80868b"));
  g.drawPolygon(far);
  g.setBrush(QColor("#202124"));
  g.drawPolygon(ring(0.24, 1.0));

  // One arrow around the axis, with a head at both ends: to and fro.
  const double middle = axis == 0 ? M_PI : axis == 1 ? 0 : -M_PI / 2, half = 42 * M_PI / 180, radius = axis == 1 ? 1.15 : 0.95;
  const double along = axis == 0 ? 1.0 : axis == 1 ? 0.72 : -0.4;
  const int b = (axis + 1) % 3, c = (axis + 2) % 3;
  const auto arc = [&](double u) {
    V p{};
    p[axis] = along, p[b] = radius * std::cos(middle + u), p[c] = radius * std::sin(middle + u);
    return on(p);
  };
  QPainterPath path;
  path.moveTo(arc(-half));
  for (int i = 1; i <= 24; ++i) path.lineTo(arc(-half + 2 * half * i / 24));
  g.setBrush(Qt::NoBrush);
  g.setPen(QPen(orange, 3.5, Qt::SolidLine, Qt::FlatCap));
  g.drawPath(path);
  g.setPen(Qt::NoPen);
  g.setBrush(orange);
  for (const double s : {-1.0, 1.0}) {
    const QPointF end = arc(s * half);
    QPointF way = end - arc(s * (half - 0.12));
    way /= std::max(1e-6, std::hypot(way.x(), way.y()));
    const QPointF side(-way.y(), way.x());
    g.drawPolygon(QPolygonF(QVector<QPointF>{end + 10 * way, end + 6 * side, end - 6 * side}));
  }
}

}  // namespace mscal::gui
