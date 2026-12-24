// Camera, IMU and LiDAR together (docs/direction.md, rule 2): engine::LoopClosure as it is, in the IMU's axes. Nothing is worked out here:
// a view shows two of the three numbers the engine gives, `right` and `up` of kPoseSides.

#include <QFontMetricsF>
#include <QPainter>

#include <algorithm>
#include <cmath>

#include "gui.hpp"

namespace mscal::gui {

namespace {
using V = std::array<double, 3>;
const QColor kBack("#202124"), kWords("#e8eaed"), kQuiet("#9aa0a6"), kCamera("#8ab4f8"), kLidar("#78d9ec"), kThrough("#fbbc04");
constexpr double kLeastExtent = 0.02;  // [m] as PoseView

QColor ink(const engine::LoopSensor& s) { return s.through_lidar ? kThrough : s.name == "camera" ? kCamera : kLidar; }

// The camera as what it sees, from the lens, with a mark at the top of its picture last; the LiDAR as the two ends of a drum around its z.
std::vector<QPolygonF> body(const engine::LoopSensor& s, std::size_t side, const QPointF& at, double size) {
  const auto& view = engine::kPoseSides.at(side);
  const auto on = [&](double x, double y, double z) {
    V d{};
    for (std::size_t i = 0; i < 3; ++i) d[i] = x * s.axes[0][i] + y * s.axes[1][i] + z * s.axes[2][i];
    return at + size * QPointF(d[static_cast<std::size_t>(view.right)], -d[static_cast<std::size_t>(view.up)]);
  };
  if (s.name == "camera") {
    const QPointF a = on(-0.8, -0.6, 1.2), b = on(0.8, -0.6, 1.2), c = on(0.8, 0.6, 1.2), d = on(-0.8, 0.6, 1.2);
    const auto shape = [](std::initializer_list<QPointF> q) { return QPolygonF(QVector<QPointF>(q)); };
    return {shape({a, b, c, d}), shape({at, a}), shape({at, b}), shape({at, c}), shape({at, d}), shape({on(-0.45, -0.7, 1.2), on(0.45, -0.7, 1.2), on(0, -1.15, 1.2)})};
  }
  QPolygonF low, high;
  for (int i = 0; i < 40; ++i) {
    const double u = 2 * M_PI * i / 40;
    low << on(0.75 * std::cos(u), 0.75 * std::sin(u), -0.5), high << on(0.75 * std::cos(u), 0.75 * std::sin(u), 0.5);
  }
  return {low, high};
}
void draw_gap(QPainter& g, const QPointF& a, const QPointF& b) {
  g.setPen(QPen(kBack, 6, Qt::SolidLine, Qt::RoundCap)), g.drawLine(a, b);
  g.setPen(QPen(kWords, 3, Qt::SolidLine, Qt::RoundCap)), g.drawLine(a, b);
  g.setPen(Qt::NoPen), g.setBrush(kWords);
  g.drawEllipse(a, 3.5, 3.5), g.drawEllipse(b, 3.5, 3.5);
}
}  // namespace

LoopView::LoopView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(360, 240);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QRectF LoopView::cell(std::size_t side) const {  // the last one holds the words
  const double w = width() / 2.0, h = height() / 2.0;
  return {side == 0 || side == 1 ? 0 : w, side == 1 || side == 2 ? h : 0, w, h};
}

double LoopView::symbol() const { return std::clamp(height() / 24.0, 11.0, 24.0); }

// The IMU and all the sensors in every view, at one scale.
double LoopView::scale() const {
  const double edge = 2.6 * symbol();
  const double w = std::max(20.0, width() / 2.0 - 2 * edge), h = std::max(20.0, height() / 2.0 - 2 * edge - QFontMetricsF(font()).height());
  double k = std::min(w, h) / kLeastExtent;
  for (std::size_t i = 0; i < 3; ++i) {
    double low = 0, high = 0;
    for (const auto& s : loop_.sensors) low = std::min(low, s.place[i]), high = std::max(high, s.place[i]);
    for (const auto& v : engine::kPoseSides) {
      if (static_cast<std::size_t>(v.right) == i) k = std::min(k, w / std::max(1e-9, high - low));
      if (static_cast<std::size_t>(v.up) == i) k = std::min(k, h / std::max(1e-9, high - low));
    }
  }
  return k;
}

QPointF LoopView::place(std::size_t side, const V& m) const {
  const auto& v = engine::kPoseSides.at(side);
  const auto r = static_cast<std::size_t>(v.right), u = static_cast<std::size_t>(v.up);
  V low{}, high{};
  for (const auto& s : loop_.sensors) {
    for (std::size_t i = 0; i < 3; ++i) low[i] = std::min(low[i], s.place[i]), high[i] = std::max(high[i], s.place[i]);
  }
  const QPointF middle = cell(side).center() + QPointF(0, QFontMetricsF(font()).height() / 2);  // below the title
  return middle + scale() * QPointF(m[r] - (low[r] + high[r]) / 2, -(m[u] - (low[u] + high[u]) / 2));
}

std::vector<std::pair<QRectF, QString>> LoopView::names(std::size_t side) const {
  const QFontMetricsF type(font());
  const QRectF inside = cell(side).adjusted(8, 8 + type.height() + 4, -8, -8);
  const double z = symbol();
  std::vector<QRectF> taken;
  const QPointF imu = place(side, {});
  taken.push_back(QRectF(imu.x() - 0.6 * z, imu.y() - 2.4 * z, 3.0 * z, 3.0 * z));
  std::vector<std::tuple<QPointF, QString>> all{{imu, "IMU"}};
  for (const auto& s : loop_.sensors) {
    const QPointF at = place(side, s.place);
    QRectF r(at.x() - 3, at.y() - 3, 6, 6);
    for (const auto& p : body(s, side, at, z)) r = r.united(p.boundingRect());
    taken.push_back(r);
    if (!s.through_lidar) all.emplace_back(r.center(), qs(s.name));
  }
  std::vector<QPointF> lines;  // points along the ways between the sensors, all that draw_side() draws
  const auto line = [&](const QPointF& p, const QPointF& q) {
    for (int i = 0; i <= 100; ++i) lines.push_back(p + i / 100.0 * (q - p));
  };
  const auto lidar = std::find_if(loop_.sensors.begin(), loop_.sensors.end(), [](const auto& s) { return s.name == "LiDAR"; });
  for (const auto& s : loop_.sensors) {
    const QPointF at = place(side, s.place);
    if (!s.through_lidar) line(imu, at);
    if (lidar != loop_.sensors.end() && (s.through_lidar || loop_.state == engine::LoopState::TwoOfThree)) line(place(side, lidar->place), at);
  }
  std::vector<std::pair<QRectF, QString>> out;
  for (const auto& [at, name] : all) {
    const double w = type.horizontalAdvance(name) + 4, h = type.height();
    // Clear of the lines where there is such a place, on one before it is left out.
    for (const auto& [away, clear] : {std::pair{1.6, true}, {2.1, true}, {2.7, true}, {3.4, true}, {1.6, false}, {2.1, false}, {2.7, false}, {3.4, false}}) {
      bool found = false;
      for (const QPointF& d : {QPointF(0, 1), QPointF(-1, 0), QPointF(1, 0), QPointF(0, -1), QPointF(-0.8, 0.8), QPointF(0.8, 0.8), QPointF(-0.8, -0.8), QPointF(0.8, -0.8)}) {
        const QPointF c = at + QPointF(d.x() * (away * z + w / 2 - 0.5 * z), d.y() * (away * z + h / 2 - 0.5 * z));
        const QRectF r(c.x() - w / 2, c.y() - h / 2, w, h);
        if (!inside.contains(r) || std::any_of(taken.begin(), taken.end(), [&](const QRectF& t) { return t.intersects(r); })) continue;
        if (clear && std::any_of(lines.begin(), lines.end(), [&](const QPointF& p) { return r.contains(p); })) continue;
        out.emplace_back(r, name), taken.push_back(r), found = true;
        break;
      }
      if (found) break;
    }
  }
  return out;
}

void LoopView::draw_side(QPainter& g, std::size_t side) const {
  const auto& v = engine::kPoseSides.at(side);
  const QRectF c = cell(side);
  const double z = symbol();
  g.save();
  g.setClipRect(c);
  g.setPen(QPen(QColor("#3c4043"), 1)), g.setBrush(Qt::NoBrush);
  g.drawRect(c.adjusted(4, 4, -4, -4));
  g.setPen(kQuiet);
  g.drawText(c.adjusted(14, 8, -8, 0), Qt::AlignLeft | Qt::AlignTop, QString("Seen from the IMU's %1 side").arg(v.seen_from));
  const QPointF imu = place(side, {});
  // The two ways to the camera: its own result, and by way of the LiDAR.
  const engine::LoopSensor *lidar = nullptr, *own = nullptr, *through = nullptr;
  for (const auto& s : loop_.sensors) (s.name == "LiDAR" ? lidar : s.through_lidar ? through : own) = &s;
  const auto way = [&](const QPointF& a, const QPointF& b, QColor colour, bool dashed) {
    g.setPen(QPen(colour, 1.5, dashed ? Qt::DashLine : Qt::SolidLine, Qt::FlatCap)), g.drawLine(a, b);
  };
  const bool two = loop_.state == engine::LoopState::TwoOfThree;
  if (own) way(imu, place(side, own->place), kCamera, own->worked_out);
  if (lidar) way(imu, place(side, lidar->place), kLidar, lidar->worked_out);
  if (lidar && through) way(place(side, lidar->place), place(side, through->place), kThrough, false);
  if (two && lidar && own) way(place(side, lidar->place), place(side, own->place), kQuiet, loop_.missing_kind == "lidar_camera");

  // The farthest first. The outline of the camera through the LiDAR lies over the filled one, or it could not be seen.
  std::vector<const engine::LoopSensor*> order;
  for (const auto& s : loop_.sensors) order.push_back(&s);
  const auto near = [&](const engine::LoopSensor* s) { return v.sign * s->place[static_cast<std::size_t>(v.toward)]; };
  std::stable_sort(order.begin(), order.end(), [&](auto* a, auto* b) { return a->through_lidar != b->through_lidar ? b->through_lidar : near(a) < near(b); });
  for (const auto* s : order) {
    const QPointF at = place(side, s->place);
    const auto parts = body(*s, side, at, z);
    QColor fill = ink(*s);
    fill.setAlpha(90);
    g.setPen(s->worked_out ? QPen(ink(*s), 2, Qt::CustomDashLine, Qt::FlatCap, Qt::RoundJoin) : QPen(ink(*s), 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    if (s->worked_out) {
      QPen p = g.pen();
      p.setDashPattern({2.5, 1.5}), g.setPen(p);
    }
    g.setBrush(s->through_lidar || s->worked_out ? QBrush(Qt::NoBrush) : QBrush(fill));
    if (s->name == "camera") {
      g.drawPolygon(parts.front());
      for (std::size_t i = 1; i + 1 < parts.size(); ++i) g.drawLine(parts[i][0], parts[i][1]);
      if (!s->through_lidar && !s->worked_out) g.setBrush(ink(*s));
      g.drawPolygon(parts.back());
    } else {
      g.drawPolygon(parts[0]), g.drawPolygon(parts[1]);
      for (const int i : {0, 10, 20, 30}) g.drawLine(parts[0][i], parts[1][i]);
    }
  }
  // The IMU, with its two axes of this view.
  g.setPen(QPen(kWords, 2)), g.setBrush(QColor("#5f6368"));
  g.drawRoundedRect(QRectF(imu.x() - 0.45 * z, imu.y() - 0.45 * z, 0.9 * z, 0.9 * z), 3, 3);
  QFont small = font();
  small.setBold(true);
  g.setFont(small);
  for (const bool up : {false, true}) {
    const QPointF u = up ? QPointF(0, -1) : QPointF(1, 0), n(-u.y(), u.x()), tip = imu + 1.6 * z * u;
    g.setPen(QPen(kWords, 2)), g.drawLine(imu, tip);
    g.setPen(Qt::NoPen), g.setBrush(kWords);
    g.drawPolygon(QPolygonF(QVector<QPointF>{tip + 3 * u, tip - 6 * u + 3.5 * n, tip - 6 * u - 3.5 * n}));
    g.setPen(kWords);
    const QPointF l = tip + 0.55 * z * u;
    g.drawText(QRectF(l.x() - 12, l.y() - 12, 24, 24), Qt::AlignCenter, QString(QChar("xyz"[up ? v.up : v.right])));
  }
  // The gap itself, from lens to lens, on top; none where the two dots would be one.
  if (own && through) {
    const QPointF a = place(side, own->place), b = place(side, through->place);
    if (std::hypot(a.x() - b.x(), a.y() - b.y()) >= 6) draw_gap(g, a, b);
  }
  g.setFont(font()), g.setPen(kWords);
  for (const auto& [r, name] : names(side)) g.drawText(r, Qt::AlignCenter | Qt::TextDontClip, name);
  g.restore();
}

// What the signs mean, and the line the distances are measured by.
void LoopView::draw_words(QPainter& g) const {
  const QRectF at = cell(3).adjusted(18, 12, -12, -6);
  const QFontMetricsF type(font());
  const double line = std::min(type.height() + 9, at.height() / 9);
  double y = at.top();
  const auto text = [&](const QString& t, const QColor& c, double in = 0, bool bold = false) {
    QFont f = font();
    f.setBold(bold);
    g.setFont(f), g.setPen(c);
    g.drawText(QRectF(at.left() + in, y, at.width() - in, line), Qt::AlignLeft | Qt::AlignVCenter, t);
    y += line;
  };
  const bool two = loop_.state == engine::LoopState::TwoOfThree;
  text(two ? "The rig, from two results" : "The camera, placed twice", kWords, 0, true);
  const auto patch = [&](const QColor& c, bool filled) {
    QColor fill = c;
    fill.setAlpha(filled ? 90 : 0);
    const double h = std::min(12.0, line - 4);
    g.setPen(QPen(c, 2)), g.setBrush(fill), g.drawRect(QRectF(at.left() + 1, y + (line - h) / 2, 18, h));
  };
  if (two) {
    const auto stroke = [&](Qt::PenStyle style) { g.setPen(QPen(kWords, 2, style, Qt::FlatCap)), g.drawLine(QPointF(at.left() + 1, y + line / 2), QPointF(at.left() + 23, y + line / 2)); };
    stroke(Qt::SolidLine), text("from a result", kWords, 32);
    stroke(Qt::DashLine), text("worked out from the other two,", kWords, 32), text("not measured", kWords, 32);
  } else {
    patch(kCamera, true), text("from camera + IMU", kWords, 28);
    patch(kThrough, false), text("through the LiDAR", kWords, 28);
    draw_gap(g, {at.left() + 3, y + line / 2}, {at.left() + 17, y + line / 2}), text("the gap, where it is wide enough", kWords, 28);
  }
  y += line / 2;
  text("Distances are to scale,", kQuiet), text("the sensors' size is not.", kQuiet);
  // The largest of 1, 2 or 5 times a power of ten that fits.
  const double fits = 0.5 * at.width() / scale();
  double unit = std::pow(10.0, std::floor(std::log10(fits)));
  for (const double k : {5.0, 2.0}) {
    if (k * unit <= fits) {
      unit *= k;
      break;
    }
  }
  const double x = at.left() + 1, end = x + unit * scale(), m = y + line / 2;
  g.setPen(QPen(kWords, 2)), g.drawLine(QPointF(x, m), QPointF(end, m));
  for (const double e : {x, end}) g.drawLine(QPointF(e, m - 5), QPointF(e, m + 5));
  text(unit >= 0.999 ? QString("%1 m").arg(qRound(unit)) : unit < 0.0099 ? QString("%1 mm").arg(1000 * unit) : QString("%1 cm").arg(qRound(100 * unit)), kWords, end - at.left() + 8);
}

void LoopView::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), kBack);
  if (loop_.sensors.empty()) return;
  g.setRenderHint(QPainter::Antialiasing);
  for (std::size_t side = 0; side < engine::kPoseSides.size(); ++side) draw_side(g, side);
  draw_words(g);
}

}  // namespace mscal::gui
