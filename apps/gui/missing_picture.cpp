// The still drawing beside a sentence that says what a recording or a result is short of (docs/direction.md, rule 2): what is missing is
// orange and dashed, what is there is plain. It draws the engine's name for it and decides nothing; the sentence always stays.

#include <QEvent>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>
#include <functional>

#include "gui.hpp"
#include "rig_drawing.hpp"

namespace mscal::gui {

namespace {
using engine::Missing;
using rig::V;
const QColor kOrange("#f29900"), kField("#5f6368"), kQuiet("#9aa0a6"), kWords("#e8eaed"), kDark("#202124");
constexpr double kWide = 4, kHigh = 3;  // the drawing's own measure
const QRectF kFrame(0.3, 0.375, 3.4, 2.25);  // the camera's picture in it

QPen plain(const QColor& c, double w) { return {c, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin}; }
// The dashes are in lengths of the pen's width.
QPen missing(double w = 0.055) {
  QPen p(kOrange, w, Qt::DashLine, Qt::FlatCap, Qt::MiterJoin);
  p.setDashPattern({3, 2});
  return p;
}

using Shape = std::function<QPointF(double, double)>;  // where a point of the board is, across and down, each -1 to 1
QPolygonF part(const Shape& at, double x0, double y0, double x1, double y1) {
  QPolygonF p;
  constexpr int kSteps = 8;  // a bent edge is not one line
  for (int i = 0; i <= kSteps; ++i) p << at(x0 + (x1 - x0) * i / kSteps, y0);
  for (int i = kSteps; i >= 0; --i) p << at(x0 + (x1 - x0) * i / kSteps, y1);
  return p;
}
void draw_board(QPainter& g, const Shape& at) {
  g.setPen(plain(kDark, 0.03)), g.setBrush(Qt::white);
  g.drawPolygon(part(at, -1, -1, 1, 1));
  g.setPen(Qt::NoPen), g.setBrush(kDark);
  constexpr int kAcross = 6, kDown = 4;
  constexpr double w = 1.7 / kAcross, h = 1.64 / kDown;
  for (int r = 0; r < kDown; ++r) {
    for (int c = r % 2; c < kAcross; c += 2) g.drawPolygon(part(at, -0.85 + c * w, -0.82 + r * h, -0.85 + (c + 1) * w, -0.82 + (r + 1) * h));
  }
}
Shape flat(const QPointF& middle, double half) {
  return [=](double x, double y) { return middle + QPointF(half * x, 0.75 * half * y); };
}
Shape bent(const QPointF& middle, double half) {
  return [=](double x, double y) { return middle + QPointF(half * x, 0.75 * half * y + 0.42 * half * (x * x - 0.5)); };
}
Shape tilted(const QPointF& middle, double half) {
  return [=](double x, double y) {
    const double k = 1 / (1 - 0.28 * x);  // its right side is nearer
    return middle + QPointF(0.78 * half * x * k, 0.75 * half * y * k);
  };
}

void draw_field(QPainter& g) { g.setPen(plain(kQuiet, 0.03)), g.setBrush(kField), g.drawRect(kFrame); }

void draw_tilt(QPainter& g) {
  draw_field(g);
  draw_board(g, flat({1.2, 1.5}, 0.68));
  g.setPen(missing()), g.setBrush(Qt::NoBrush);
  g.drawPolygon(part(tilted({2.78, 1.5}, 0.72), -1, -1, 1, 1));
}

void draw_corners(QPainter& g) {
  draw_field(g);
  draw_board(g, flat(kFrame.center(), 0.55));
  g.setPen(missing()), g.setBrush(Qt::NoBrush);
  const double w = 0.95, h = 0.7, in = 0.07;
  for (const double x : {kFrame.left() + in, kFrame.right() - in - w}) {
    for (const double y : {kFrame.top() + in, kFrame.bottom() - in - h}) g.drawRect(QRectF(x, y, w, h));
  }
}

// As over the picture while collecting: hatched is where the board has not been.
void draw_area(QPainter& g) {
  draw_field(g);
  const QRectF seen(kFrame.left(), kFrame.top(), kFrame.width() * 0.5, kFrame.height() * 0.62);
  QPainterPath rest;
  rest.addRect(kFrame);
  QPainterPath there;
  there.addRect(seen);
  rest = rest.subtracted(there);
  g.save();
  g.setClipPath(rest);
  g.setPen(plain(kOrange, 0.035));
  for (double x = -kHigh; x < kWide; x += 0.24) g.drawLine(QPointF(x, kHigh), QPointF(x + kHigh, 0));
  g.restore();
  g.setPen(missing()), g.setBrush(Qt::NoBrush), g.drawPath(rest);
  draw_board(g, flat(seen.center(), 0.55));
}

void cross(QPainter& g, const QPointF& c, double r) {
  for (const double w : {0.2, 0.1}) {  // on a dark edge: it lies on the board's squares
    g.setPen(plain(w > 0.15 ? kDark : kOrange, w));
    g.drawLine(c + QPointF(-r, -r), c + QPointF(r, r)), g.drawLine(c + QPointF(-r, r), c + QPointF(r, -r));
  }
}

void draw_that_fits(QPainter& g, const QFont& f, double unit) {
  draw_board(g, flat({1.1, 1.3}, 0.82));
  // Its size: is it the one in Settings?
  g.setPen(plain(kOrange, 0.05));
  g.drawLine(QPointF(0.28, 2.2), QPointF(1.92, 2.2));
  for (const double x : {0.28, 1.92}) g.drawLine(QPointF(x, 2.07), QPointF(x, 2.33));
  draw_board(g, bent({3.0, 1.3}, 0.74));
  cross(g, {3.0, 2.3}, 0.2);
  g.save();
  g.resetTransform();
  QFont b = f;
  b.setBold(true);
  g.setFont(b), g.setPen(kOrange);
  g.drawText(QRectF(0.6 * unit, 2.25 * unit, unit, 0.75 * unit), Qt::AlignCenter, "?");
  g.restore();
}

void draw_not_flat(QPainter& g) {
  draw_board(g, bent({1.9, 1.55}, 1.25));
  cross(g, {3.45, 2.5}, 0.24);
}

// The board goes over the edge of the picture: what is outside is not seen.
void draw_whole_board(QPainter& g) {
  const QRectF seen(0.3, 0.45, 2.5, 2.1);
  const Shape board = flat({2.75, 1.5}, 0.95);
  g.setPen(plain(kQuiet, 0.03)), g.setBrush(kField), g.drawRect(seen);
  g.save();
  g.setClipRect(seen);
  draw_board(g, board);
  g.restore();
  const double cut = (seen.right() - 2.75) / 0.95;  // where the edge crosses the board
  const QPolygonF outside = part(board, cut, -1, 1, 1);
  g.save();
  QPainterPath clip;
  clip.addPolygon(outside);
  g.setClipPath(clip);
  g.setPen(plain(kOrange, 0.035));
  for (double x = -kHigh; x < kWide; x += 0.24) g.drawLine(QPointF(x, kHigh), QPointF(x + kHigh, 0));
  g.restore();
  g.setPen(missing()), g.setBrush(Qt::NoBrush), g.drawPolygon(outside);
}

// The IMU with its axes. `marked`: draws what is missing about or along one of them.
void draw_imu(QPainter& g, const QFont& f, double unit, double length, const std::function<void(std::size_t, const rig::Place&)>& marked) {
  const QPointF o(2.0, 1.78);
  constexpr double kScale = 1.18;
  const rig::Place on = [&](const V& p) { return o + kScale * rig::from_above(p); };
  std::array<QPointF, 3> ends;
  for (std::size_t a = 0; a < 3; ++a) {
    V tip{}, end{};
    tip[a] = length, end[a] = length + 0.17;
    g.setPen(plain(kQuiet, 0.04)), g.drawLine(o, on(tip));
    ends[a] = on(end);
  }
  const V half{0.3, 0.3, 0.15};
  const std::array<QColor, 3> colour{QColor("#9aa0a6"), QColor("#80868b"), QColor("#f1f3f4")};
  for (std::size_t k = 0; k < 3; ++k) {
    QPolygonF face;
    for (const auto& [u, v] : {std::pair(-1, -1), std::pair(1, -1), std::pair(1, 1), std::pair(-1, 1)}) {
      V p{};
      p[k] = half[k], p[(k + 1) % 3] = u * half[(k + 1) % 3], p[(k + 2) % 3] = v * half[(k + 2) % 3];
      face << on(p);
    }
    g.setPen(plain(kDark, 0.025)), g.setBrush(colour[k]), g.drawPolygon(face);
  }
  for (std::size_t a = 0; a < 3; ++a) marked(a, on);
  g.save();
  g.resetTransform();
  g.setFont(f), g.setPen(kWords);
  for (std::size_t a = 0; a < 3; ++a) g.drawText(QRectF(ends[a].x() * unit - 20, ends[a].y() * unit - 20, 40, 40), Qt::AlignCenter, QString(QChar("xyz"[a])));
  g.restore();
}

void head(QPainter& g, const QPointF& tip, QPointF way) {
  way /= std::max(1e-6, std::hypot(way.x(), way.y()));
  const QPointF side(-way.y(), way.x());
  g.setPen(Qt::NoPen), g.setBrush(kOrange);
  g.drawPolygon(QPolygonF(QVector<QPointF>{tip, tip - 0.2 * way + 0.12 * side, tip - 0.2 * way - 0.12 * side}));
}

void draw_turning(QPainter& g, const QFont& f, double unit, const std::optional<int>& axis) {
  draw_imu(g, f, unit, 1.02, [&](std::size_t a, const rig::Place& on) {
    if (axis && static_cast<std::size_t>(*axis) != a) return;
    const auto at = [&](double u) {  // round the axis, open where the arrows end
      V p{};
      p[a] = 0.68, p[(a + 1) % 3] = 0.4 * std::cos(u), p[(a + 2) % 3] = 0.4 * std::sin(u);
      return on(p);
    };
    const double from = M_PI / 4 - 2.3, to = M_PI / 4 + 2.3;
    QPainterPath arc;
    arc.moveTo(at(from));
    for (int i = 1; i <= 32; ++i) arc.lineTo(at(from + (to - from) * i / 32));
    g.setBrush(Qt::NoBrush), g.setPen(missing()), g.drawPath(arc);
    head(g, at(from - 0.35), at(from - 0.35) - at(from)), head(g, at(to + 0.35), at(to + 0.35) - at(to));
  });
}

void draw_pushing(QPainter& g, const QFont& f, double unit) {
  draw_imu(g, f, unit, 1.02, [&](std::size_t a, const rig::Place& on) {
    V near{}, far{};
    near[a] = 0.45, far[a] = 0.95;
    // Beside the axis, so that the axis is seen too.
    const QPointF way = on(far) - on(near), side = 0.2 * QPointF(-way.y(), way.x()) / std::hypot(way.x(), way.y());
    const QPointF p = on(near) + side, q = on(far) + side;
    g.setPen(missing()), g.drawLine(p, q);
    head(g, q + 0.12 * way, way), head(g, p - 0.12 * way, -way);
  });
}

// Samples on a line of time; where they are missing there is a gap.
void draw_gaps(QPainter& g, const QFont& f, double unit) {
  const double y = 1.75, up = 0.42;
  g.setPen(plain(kQuiet, 0.04)), g.drawLine(QPointF(0.25, y + up), QPointF(3.75, y + up));
  const auto gap = [](double x) { return (x > 1.02 && x < 1.72) || (x > 2.62 && x < 3.12); };
  g.setPen(plain(kWords, 0.05));
  for (int i = 0; i < 25; ++i) {
    const double x = 0.35 + i * 0.1375;
    if (!gap(x)) g.drawLine(QPointF(x, y + up), QPointF(x, y - 0.1));
  }
  g.setPen(missing()), g.setBrush(Qt::NoBrush);
  g.drawRect(QRectF(1.03, y - 0.3, 0.68, up + 0.3)), g.drawRect(QRectF(2.63, y - 0.3, 0.48, up + 0.3));
  g.save();
  g.resetTransform();
  g.setFont(f), g.setPen(kWords);
  g.drawText(QRectF(0, 0.25 * unit, kWide * unit, 0.8 * unit), Qt::AlignCenter, "IMU");
  g.restore();
}

// Two recordings on one line of time that have no moment in common. Which was first is not known here: an example.
void draw_times_apart(QPainter& g, const QFont& f, double unit, bool lidar, bool named) {
  g.setPen(Qt::NoPen);
  g.setBrush(kWords), g.drawRect(QRectF(0.3, 1.0, 1.35, 0.3));
  g.setBrush(kWords), g.drawRect(QRectF(2.35, 1.75, 1.35, 0.3));
  g.setPen(missing()), g.setBrush(Qt::NoBrush);
  g.drawLine(QPointF(1.65, 0.8), QPointF(1.65, 2.35)), g.drawLine(QPointF(2.35, 0.8), QPointF(2.35, 2.35));
  g.setPen(plain(kQuiet, 0.04)), g.drawLine(QPointF(0.25, 2.45), QPointF(3.75, 2.45));
  if (!named) return;  // no room for the names: the sentence has them
  g.save();
  g.resetTransform();
  g.setFont(f), g.setPen(kWords);
  g.drawText(QRectF(0.3 * unit, 0.2 * unit, 2.2 * unit, 0.75 * unit), Qt::AlignLeft | Qt::AlignVCenter, lidar ? "LiDAR" : "camera");
  g.drawText(QRectF(1.5 * unit, 0.98 * unit, 2.2 * unit, 0.75 * unit), Qt::AlignRight | Qt::AlignVCenter, "IMU");
  g.restore();
}
}  // namespace

MissingPicture::MissingPicture(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_TransparentForMouseEvents);
  hide();
}

void MissingPicture::show_for(Missing m, std::optional<int> axis, bool lidar) {
  if (m != what_ || axis != axis_ || lidar != lidar_) what_ = m, axis_ = axis, lidar_ = lidar, fit(), update();
  setVisible(what_ != Missing::Nothing);
}

// As high as nearly five lines of the sentence beside it; small, as nearly three.
void MissingPicture::fit() {
  const double unit = (small_ ? 2.8 : 4.8) * QFontMetricsF(font()).height() / kHigh;
  setFixedSize(static_cast<int>(std::ceil(kWide * unit)), static_cast<int>(std::ceil(kHigh * unit)));
}

void MissingPicture::changeEvent(QEvent* e) {
  QWidget::changeEvent(e);
  if (e->type() == QEvent::FontChange) fit();
}

void MissingPicture::paintEvent(QPaintEvent*) {
  if (what_ == Missing::Nothing) return;
  QPainter g(this);
  g.setRenderHint(QPainter::Antialiasing);
  g.setPen(Qt::NoPen), g.setBrush(kDark);
  g.drawRoundedRect(rect(), 6, 6);
  const double unit = width() / kWide;
  QFont f = font();
  f.setPointSizeF(0.85 * f.pointSizeF());
  g.scale(unit, unit);
  switch (what_) {
    case Missing::Nothing: break;
    case Missing::Tilt: return draw_tilt(g);
    case Missing::Corners: return draw_corners(g);
    case Missing::Area: return draw_area(g);
    case Missing::BoardThatFits: return draw_that_fits(g, f, unit);
    case Missing::FlatBoard: return draw_not_flat(g);
    case Missing::WholeBoard: return draw_whole_board(g);
    case Missing::Turning: return draw_turning(g, f, unit, axis_);
    case Missing::Pushing: return draw_pushing(g, f, unit);
    case Missing::ImuWithoutGaps: return draw_gaps(g, f, unit);
    case Missing::CommonTime: return draw_times_apart(g, f, unit, lidar_, !small_);
  }
}

}  // namespace mscal::gui
