// The sign beside a sentence about a sensor's clock (docs/direction.md, rule 2): the sensor's outline with a clock. It draws what the
// engine named and decides nothing; these are serious, so the sentence always stands beside it.

#include <QEvent>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>

#include <cmath>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {

using engine::Ask;

std::optional<ClockSign::What> ClockSign::what(Ask a) {
  switch (a) {
    case Ask::CameraClockFailed: return What{true, true};
    case Ask::ImuClockFailed: return What{false, true};
    case Ask::CameraClockChecked:
    case Ask::CameraClockCheckedStill: return What{true, false};
    case Ask::ImuClockChecked:
    case Ask::ImuClockCheckedStill: return What{false, false};
    default: return std::nullopt;
  }
}

ClockSign::ClockSign(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_TransparentForMouseEvents);
  hide();
}

void ClockSign::show_for(Ask a) {
  const auto now = what(a);
  if (now != what_) what_ = now, fit(), update();
  setVisible(what_.has_value());
}

// As high as nearly three lines of the sentence. While the clock is checked the arrows of "keep turning" stand beside it.
void ClockSign::fit() {
  if (!what_) return;
  unit_ = 2.3 * QFontMetricsF(font()).height();
  setFixedSize(static_cast<int>(std::ceil((what_->failed ? 1.52 : 2.42) * unit_)), static_cast<int>(std::ceil(1.24 * unit_)));
}

void ClockSign::changeEvent(QEvent* e) {
  QWidget::changeEvent(e);
  if (e->type() == QEvent::FontChange) fit();
}

void ClockSign::paintEvent(QPaintEvent*) {
  if (!what_) return;
  // On a sheet of its own: the clock is cut out of the sensor, and the stroke out of the clock, whatever the ground is.
  QPixmap sheet(size() * devicePixelRatioF());
  sheet.setDevicePixelRatio(devicePixelRatioF());
  sheet.fill(Qt::transparent);
  QPainter g(&sheet);
  g.setRenderHint(QPainter::Antialiasing);
  g.scale(unit_, unit_);  // from here on the sensor is about 1 x 1
  const QColor plain(ink::kPlain), quiet(ink::kQuiet), careful(ink::kCareful);
  const auto stroke = [&](const QColor& c, double w) { g.setPen(QPen(c, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)), g.setBrush(Qt::NoBrush); };
  const auto cut = [&](const auto& draw) {
    g.setCompositionMode(QPainter::CompositionMode_Clear);
    draw();
    g.setCompositionMode(QPainter::CompositionMode_SourceOver);
  };
  // An open head at `tip`, for a line that comes from direction `way`.
  const auto head = [&](const QPointF& tip, const QPointF& way, double size) {
    const double a = std::atan2(way.y(), way.x());
    QPolygonF p;
    for (const double s : {2.55, 0.0, -2.55}) p << (s == 0.0 ? tip : tip + size * QPointF(std::cos(a + s), std::sin(a + s)));
    g.drawPolyline(p);
  };

  constexpr double kLine = 0.055;
  stroke(plain, kLine);
  if (what_->camera) {
    g.drawRoundedRect(QRectF(0.03, 0.2, 0.86, 0.6), 0.08, 0.08);
    g.drawRect(QRectF(0.17, 0.09, 0.22, 0.11));
    g.drawEllipse(QPointF(0.46, 0.5), 0.19, 0.19);
  } else {  // a box with its axes
    g.drawRoundedRect(QRectF(0.08, 0.16, 0.72, 0.66), 0.06, 0.06);
    const QPointF o(0.22, 0.66);  // the clock covers the box from 0.54 on
    g.drawLine(o, o + QPointF(0.26, 0)), g.drawLine(o, o + QPointF(0, -0.36));
    head(o + QPointF(0.26, 0), {1, 0}, 0.11), head(o + QPointF(0, -0.36), {0, -1}, 0.11);
    g.setBrush(plain), g.drawEllipse(o, 0.03, 0.03);
  }

  const QPointF c(1.0, 0.72);
  constexpr double r = 0.375, thick = 0.06;
  cut([&] { g.setPen(Qt::NoPen), g.setBrush(Qt::black), g.drawEllipse(c, r * 1.22, r * 1.22); });
  const QColor hand = what_->failed ? careful : quiet;
  if (what_->failed) {
    stroke(hand, thick), g.drawEllipse(c, r, r);
  } else {  // eight dashes: it is not decided yet
    g.setBrush(Qt::NoBrush), g.setPen(QPen(hand, thick, Qt::SolidLine, Qt::FlatCap));
    for (int k = 0; k < 8; ++k) g.drawArc(QRectF(c.x() - r, c.y() - r, 2 * r, 2 * r), static_cast<int>((k * 45 + 9) * 16), 27 * 16);
  }
  stroke(hand, thick);
  g.drawPolyline(QPolygonF(QVector<QPointF>{c + QPointF(0, -0.58 * r), c, c + QPointF(0.42 * r, 0.17 * r)}));
  if (what_->failed) {  // struck through beyond its ring, and still a clock
    const double k = 1.28 * r * M_SQRT1_2;
    const QPointF a = c + QPointF(-k, k), b = c + QPointF(k, -k);
    cut([&] { g.setPen(QPen(Qt::black, 0.13, Qt::SolidLine, Qt::FlatCap)), g.drawLine(a, b); });
    stroke(hand, 0.065), g.drawLine(a, b);
  } else {  // to and fro: keep turning
    const QPointF m(1.96, 0.72);
    constexpr double R = 0.38, from = 20 * M_PI / 180;
    stroke(quiet, thick);
    g.drawArc(QRectF(m.x() - R, m.y() - R, 2 * R, 2 * R), 20 * 16, 140 * 16);
    for (const double s : {-1.0, 1.0}) {
      const QPointF tip = m + R * QPointF(s * std::cos(from), -std::sin(from));
      head(tip, {s * std::sin(from), std::cos(from)}, 0.17);
    }
  }
  g.end();
  QPainter(this).drawPixmap(0, 0, sheet);
}

}  // namespace mscal::gui
