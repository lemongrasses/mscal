#include "rig_drawing.hpp"

#include <QPainterPath>
#include <QPolygonF>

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

Eye from_front(double around, double above) {
  return eye({std::sin(around) * std::cos(above), std::sin(above), -std::cos(around) * std::cos(above)}, above);
}
Eye from_behind(double around, double above) {
  return eye({-std::sin(around) * std::cos(above), std::sin(above), std::cos(around) * std::cos(above)}, above);
}

QPointF from_above(const V& p) { return {0.866 * (p[1] - p[0]), 0.5 * (p[0] + p[1]) - p[2]}; }

void draw_camera(QPainter& g, const Place& on, const Eye& eye, int axis, double angle) {
  const QPen edge(QColor("#202124"), 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  const auto at = [&](double x, double y, double z) { return turned({x, y, z}, axis, angle); };
  const auto ring = [&](double radius, double z) {
    QPolygonF p;
    for (int i = 0; i < 28; ++i) p << on(at(radius * std::cos(2 * M_PI * i / 28), radius * std::sin(2 * M_PI * i / 28), z));
    return p;
  };
  const bool lens_near = dot(turned({0, 0, 1}, axis, angle), eye.into) < 0;
  const auto lens = [&] {
    QPainterPath tube;
    tube.setFillRule(Qt::WindingFill);
    const QPolygonF near = ring(0.36, 0.4), far = ring(0.40, 1.0);
    for (int i = 0; i < 28; ++i) {
      QPolygonF side;
      side << near[i] << near[(i + 1) % 28] << far[(i + 1) % 28] << far[i];
      tube.addPolygon(side), tube.closeSubpath();
    }
    g.fillPath(tube, QColor("#5f6368"));
    if (!lens_near) return;
    g.setBrush(QColor("#80868b"));
    g.drawPolygon(far);
    g.setBrush(QColor("#202124"));
    g.drawPolygon(ring(0.24, 1.0));
  };
  g.setPen(edge);
  if (!lens_near) lens();  // the box is in front of it
  const double w = 0.78, h = 0.5, d = 0.4;
  const auto face = [&](const V& n, const std::array<V, 4>& c, const QColor& colour) {
    if (dot(turned(n, axis, angle), eye.into) >= 0) return;  // its back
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
  face({0, 0, -1}, {V{-w, -h, -d}, V{w, -h, -d}, V{w, h, -d}, V{-w, h, -d}}, QColor("#dadce0"));
  if (lens_near) lens();
}

}  // namespace mscal::gui::rig
