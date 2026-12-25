#include "rig_drawing.hpp"

#include <QPainterPath>
#include <QPolygonF>

#include <algorithm>
#include <cmath>

namespace mscal::gui::rig {

namespace {
V cross(const V& a, const V& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
Eye eye(const V& into, double above) {
  const V down{-std::tan(above) * into[0], (1 - into[1] * into[1]) / std::cos(above), -std::tan(above) * into[2]};
  return {into, cross(down, into), down};
}
}  // namespace

double dot(const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

V turned(const V& p, int axis, double angle) {
  const auto a = static_cast<std::size_t>(axis);
  const std::size_t b = (a + 1) % 3, c = (a + 2) % 3;
  V q = p;
  q[b] = std::cos(angle) * p[b] - std::sin(angle) * p[c];
  q[c] = std::sin(angle) * p[b] + std::cos(angle) * p[c];
  return q;
}

Turn about(int axis, double angle) {
  return [=](const V& p) { return turned(p, axis, angle); };
}

Turn looking_at(double x, double y, double far) {
  const double nod = -std::atan2(y, std::hypot(x, far)), left_right = std::atan2(x, far);
  return [=](const V& p) { return turned(turned(p, 0, nod), 1, left_right); };
}

GuideMove GuideMove::at(double seconds, int rounds, int tilts, int sense) {
  using namespace engine::recipe;
  GuideMove m;
  const double circling = rounds * kRoundS, all = GuideMove::seconds(rounds, tilts), t = std::clamp(seconds, 0.0, all);
  // From the middle, and back to it: the next part begins there.
  const auto from_middle = [](double since, double left) {
    const double u = std::clamp(std::min(since, left) / 0.3, 0.0, 1.0);
    return u * u * (3 - 2 * u);
  };
  m.circling = t < circling, m.sense = sense;
  if (m.circling) m.out = from_middle(t, circling - t), m.way = sense * 2 * M_PI * t / kRoundS;
  else m.tilt = std::sin(2 * M_PI * (t - circling) / kTiltS), m.push = from_middle(t - circling, all - t) * std::sin(2 * M_PI * (t - circling) / kPushS);
  return m;
}

Stand::Stand(const engine::GuidePlace& p, double half_wide, double half_high) {
  const double metre = std::sqrt(half_wide * half_high / (p.board_m[0] / 2 * p.board_m[1] / 2));
  far = metre * p.distance_m, circle = metre * p.circle_m, push = metre * engine::recipe::kPushM / 2;
  sees_x = metre * p.shown_m[0] / 2, sees_y = metre * p.shown_m[1] / 2;
}

Eye from_behind(double around, double above) {
  return eye({-std::sin(around) * std::cos(above), std::sin(above), std::cos(around) * std::cos(above)}, above);
}

QPointF from_above(const V& p) { return {0.866 * (p[1] - p[0]), 0.5 * (p[0] + p[1]) - p[2]}; }

void draw_camera(QPainter& g, const Place& on, const Eye& eye, const Turn& turn) {
  const auto ring = [&](double radius, double z) {
    QPolygonF p;
    for (int i = 0; i < 28; ++i) p << on(turn({radius * std::cos(2 * M_PI * i / 28), radius * std::sin(2 * M_PI * i / 28), z}));
    return p;
  };
  // The lens, and the box in front of it.
  QPainterPath tube;
  tube.setFillRule(Qt::WindingFill);
  const QPolygonF near = ring(0.36, 0.4), far = ring(0.40, 1.0);
  for (int i = 0; i < 28; ++i) {
    QPolygonF side;
    side << near[i] << near[(i + 1) % 28] << far[(i + 1) % 28] << far[i];
    tube.addPolygon(side), tube.closeSubpath();
  }
  g.fillPath(tube, QColor("#5f6368"));
  g.setPen(QPen(QColor("#202124"), 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  const double w = 0.78, h = 0.5, d = 0.4;
  const auto face = [&](const V& n, const std::array<V, 4>& c, const QColor& colour) {
    if (dot(turn(n), eye.into) >= 0) return;  // its back
    QPolygonF p;
    for (const V& v : c) p << on(turn(v));
    g.setBrush(colour);
    g.drawPolygon(p);
  };
  face({0, -1, 0}, {V{-w, -h, -d}, V{w, -h, -d}, V{w, -h, d}, V{-w, -h, d}}, QColor("#f1f3f4"));
  face({0, 1, 0}, {V{-w, h, -d}, V{w, h, -d}, V{w, h, d}, V{-w, h, d}}, QColor("#80868b"));
  face({1, 0, 0}, {V{w, -h, -d}, V{w, h, -d}, V{w, h, d}, V{w, -h, d}}, QColor("#9aa0a6"));
  face({-1, 0, 0}, {V{-w, -h, -d}, V{-w, h, -d}, V{-w, h, d}, V{-w, -h, d}}, QColor("#9aa0a6"));
  face({0, 0, -1}, {V{-w, -h, -d}, V{w, -h, -d}, V{w, h, -d}, V{-w, h, -d}}, QColor("#dadce0"));
}

void draw_circle(QPainter& g, const std::function<QPointF(double, double)>& on, const GuideMove& now, double pen) {
  const auto arc = [&](double from, double to) {
    QPolygonF p;
    for (int i = 0; i <= 48; ++i) {
      const double w = from + (to - from) * i / 48;
      p << on(std::cos(w), std::sin(w));
    }
    return p;
  };
  g.setBrush(Qt::NoBrush);
  g.setPen(QPen(QColor(242, 153, 0, 150), pen, Qt::SolidLine, Qt::FlatCap));
  g.drawPolyline(arc(0, 2 * M_PI));
  if (now.out < 0.99) return;
  g.setPen(QPen(QColor("#f29900"), 2 * pen, Qt::SolidLine, Qt::FlatCap));
  g.drawPolyline(arc(now.way - now.sense * M_PI / 2, now.way));
}

}  // namespace mscal::gui::rig
