// Is the white of the board too bright for the picture? A hint while it is collected; no check reads it.

#include <QFontMetricsF>
#include <QPainter>

#include <algorithm>
#include <array>
#include <cmath>

#include "gui.hpp"

namespace mscal::gui {

std::optional<BoardLight> BoardLight::of(const engine::CollectPreview& p) {
  if (!p.detected || p.corners.size() < 4 || p.gray.size() < static_cast<std::size_t>(p.width) * static_cast<std::size_t>(p.height)) return std::nullopt;
  // The hull, as far as it is needed here: from where to where in each row.
  auto c = p.corners;
  std::sort(c.begin(), c.end());
  std::vector<std::array<float, 2>> hull;
  for (const bool back : {false, true}) {
    if (back) std::reverse(c.begin(), c.end());
    const std::size_t from = hull.size();
    for (const auto& x : c) {
      const auto turns = [&] {
        const auto &a = hull[hull.size() - 2], &b = hull.back();
        return (b[0] - a[0]) * (x[1] - a[1]) - (b[1] - a[1]) * (x[0] - a[0]);
      };
      while (hull.size() >= from + 2 && turns() <= 0) hull.pop_back();
      hull.push_back(x);
    }
    hull.pop_back();
  }
  if (hull.size() < 3) return std::nullopt;
  std::array<std::size_t, 256> n{};
  std::size_t all = 0;
  const auto [top, bottom] = std::minmax_element(hull.begin(), hull.end(), [](const auto& a, const auto& b) { return a[1] < b[1]; });
  for (int y = std::max(0, static_cast<int>(std::ceil((*top)[1]))); y <= std::min(p.height - 1, static_cast<int>((*bottom)[1])); ++y) {
    double left = p.width, right = -1;
    for (std::size_t k = 0; k < hull.size(); ++k) {
      const auto &a = hull[k], &b = hull[(k + 1) % hull.size()];
      if ((a[1] <= static_cast<float>(y)) == (b[1] <= static_cast<float>(y))) continue;
      const double x = a[0] + (static_cast<double>(y) - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
      left = std::min(left, x), right = std::max(right, x);
    }
    const auto* row = p.gray.data() + static_cast<std::ptrdiff_t>(y) * p.width;
    for (int x = std::max(0, static_cast<int>(std::ceil(left))); x <= std::min(p.width - 1, static_cast<int>(right)); ++x) ++n[row[x]], ++all;
  }
  // The value below which `share` of those from `from` on lie.
  const auto value = [&](int from, double share) {
    std::size_t these = 0, below = 0;
    for (int v = from; v < 256; ++v) these += n[static_cast<std::size_t>(v)];
    for (int v = from; v < 256; ++v) {
      if (static_cast<double>(below += n[static_cast<std::size_t>(v)]) >= share * static_cast<double>(these)) return v;
    }
    return 255;
  };
  if (all < 100) return std::nullopt;
  const int dark = value(0, 0.05), light = value(0, 0.95);
  if (light - dark < 40) return std::nullopt;
  const int middle = (dark + light) / 2 + 1;
  std::size_t white = 0, limit = 0;
  for (int v = middle; v < 256; ++v) white += n[static_cast<std::size_t>(v)], limit += v >= 250 ? n[static_cast<std::size_t>(v)] : 0;
  return BoardLight{static_cast<double>(value(middle, 0.5)), static_cast<double>(limit) / static_cast<double>(white)};
}

void LightWatch::look(const engine::CollectPreview& p) {
  const auto now = BoardLight::of(p);
  if (!now) return;
  newest_ = now;
  at_limit_.push_back(now->at_limit >= 0.5);
  if (at_limit_.size() > 50) at_limit_.pop_front();
  const auto n = static_cast<std::size_t>(std::count(at_limit_.begin(), at_limit_.end(), true));
  said_ = said_ ? 4 * n >= at_limit_.size() : at_limit_.size() >= 10 && 2 * n > at_limit_.size();
}

// The sun, the scale with a mark at the board's white now, and an arrow from there into the frame where it should be: 200 to 230 of 255.
double CollectView::draw_light(QPainter& g, double left, double right, double middle) const {
  if (!light_) return left;
  const QColor light("#e8eaed"), dark("#202124"), orange("#f29900");
  const QString words = "light to spare";
  const double m = QFontMetricsF(font()).height(), sun = 1.3 * m, wide = 7 * m, high = 0.5 * m, drawn = sun + 0.5 * m + wide + 0.3 * m;
  if (left + drawn > right) return left;
  const bool written = left + drawn + 0.3 * m + QFontMetricsF(font()).horizontalAdvance(words) + 2 <= right;
  g.save();
  g.setPen(QPen(light, 2, Qt::SolidLine, Qt::RoundCap)), g.setBrush(light);
  const QPointF c(left + sun / 2, middle);
  g.drawEllipse(c, 0.2 * sun, 0.2 * sun);
  for (int i = 0; i < 8; ++i) {
    const QPointF way(std::cos(i * M_PI / 4), std::sin(i * M_PI / 4));
    g.drawLine(c + 0.33 * sun * way, c + 0.47 * sun * way);
  }
  const QRectF scale(left + sun + 0.5 * m, middle - 0.72 * high, wide, high);
  const auto at = [&](double grey) { return scale.left() + grey / 255 * scale.width(); };
  QLinearGradient ramp(scale.topLeft(), scale.topRight());
  ramp.setColorAt(0, Qt::black), ramp.setColorAt(1, Qt::white);
  g.setPen(QPen(QColor("#9aa0a6"), 1)), g.setBrush(ramp), g.drawRect(scale);
  const QRectF wanted(QPointF(at(200), scale.top() - 0.2 * m), QPointF(at(230), scale.bottom() + 0.2 * m));  // seen on the dark ground and on the white
  g.setBrush(Qt::NoBrush);
  for (const auto& [ink, pen] : {std::pair(dark, 5.0), std::pair(light, 2.0)}) g.setPen(QPen(ink, pen, Qt::SolidLine, Qt::SquareCap, Qt::MiterJoin)), g.drawRect(wanted);
  const double x = at(light_->white), y = scale.bottom() + 0.42 * m, tip = at(215), head = 0.2 * m;
  g.setPen(QPen(orange, 3, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
  g.drawLine(QPointF(x, scale.top() - 0.2 * m), QPointF(x, y + 1.5));
  if (const double s = x > tip ? 1 : -1; std::abs(x - tip) > 1.5 * head) {
    g.drawLine(QPointF(x, y), QPointF(tip + s * head, y));
    g.setPen(Qt::NoPen), g.setBrush(orange);
    g.drawPolygon(QPolygonF(QVector<QPointF>{{tip, y}, {tip + 1.6 * s * head, y - head}, {tip + 1.6 * s * head, y + head}}));
  }
  if (written) g.setPen(light), g.setFont(font()), g.drawText(QRectF(left + drawn + 0.3 * m, middle - m, right - left - drawn, 2 * m), Qt::AlignVCenter | Qt::AlignLeft, words);
  g.restore();
  return written ? left + drawn + 0.3 * m + QFontMetricsF(font()).horizontalAdvance(words) : left + drawn;
}

}  // namespace mscal::gui
