// The drawing of a result (docs/direction.md): where one sensor sits and how it is turned, from engine::SensorPose as it is.
// Nothing is turned around here: a view shows two of the three numbers the engine gives, `right` and `up` of kPoseSides.

#include <QFontMetricsF>
#include <QPainter>

#include <algorithm>
#include <cmath>

#include "gui.hpp"

namespace mscal::gui {

namespace {

using Vec3 = std::array<double, 3>;
using engine::PoseStanding;

const QColor kBack("#202124"), kWords("#e8eaed"), kQuiet("#9aa0a6"), kImu("#e8eaed"), kUnsure("#80868b"), kOffset("#fbbc04");
constexpr double kRight = 56;        // of a view, beside the two sensors: for the letters
constexpr double kSeen = 0.35;       // an axis pointing more at the viewer than this is not drawn
constexpr double kLeastExtent = 0.02;  // [m] sensors closer than this are drawn close, not blown up to fill the view

QColor sensor_ink(const engine::SensorPose& p) {
  if (p.standing != PoseStanding::Passed && p.standing != PoseStanding::Candidate) return kUnsure;
  return QColor(p.sensor == "camera" ? "#8ab4f8" : "#78d9ec");
}

Vec3 sum(const Vec3& a, double k, const Vec3& b) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }

}  // namespace

PoseView::PoseView(QWidget* parent) : QWidget(parent) {
  setMinimumSize(360, 240);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void PoseView::set_pose(const std::optional<engine::SensorPose>& pose) {
  pose_ = pose;
  update();
}

// As on an engineering drawing: the first two views share x and stand above each other, the last two share z and stand
// side by side.
QRectF PoseView::cell(std::size_t side) const {
  const double w = width() / 2.0, h = height() / 2.0;
  switch (side) {
    case 0: return {0, 0, w, h};
    case 1: return {0, h, w, h};
    case 2: return {w, h, w, h};
    default: return {w, 0, w, h};
  }
}

// The symbols and the margins, from a view that is just high enough for them (150) to one with plenty (225, and all higher ones). The words
// keep their size: what gets smaller leaves its room to the distances.
PoseView::Sizes PoseView::sizes() const {
  const double t = std::clamp((height() / 2.0 - 150) / 75, 0.0, 1.0);
  const auto between = [&](double low, double high) { return low + t * (high - low); };
  Sizes z;
  z.symbol = between(14, 20), z.title = between(6, 9), z.top = between(68, 82), z.bottom = between(53, 74);
  z.measure = between(24, 42), z.words = between(3, 4);
  return z;
}

// Room for the measure at the left, as wide as it is in this font.
double PoseView::left() const {
  QFont heavy = font();
  heavy.setBold(true);
  double w = 0;
  for (const auto& s : engine::kPoseSides) {
    if (pose_ && pose_->has_position) w = std::max(w, QFontMetricsF(heavy).horizontalAdvance("z " + qs(engine::signed_length_text(pose_->offset_m[s.up]))));
  }
  return w + sizes().symbol + 38;  // the symbol, 20 to the line, 6 to the measure, and the edge
}

double PoseView::scale() const {
  const Vec3 o = pose_ && pose_->has_position ? pose_->offset_m : Vec3{};
  const double w = std::max(20.0, width() / 2.0 - left() - kRight), h = std::max(20.0, height() / 2.0 - sizes().top - sizes().bottom);
  double k = std::min(w, h) / kLeastExtent;
  for (const auto& s : engine::kPoseSides) {
    k = std::min({k, w / std::max(1e-9, std::abs(o[s.right])), h / std::max(1e-9, std::abs(o[s.up]))});
  }
  return k;
}

QPointF PoseView::place(std::size_t side, const Vec3& m) const {
  const auto& s = engine::kPoseSides.at(side);
  const QRectF c = cell(side).adjusted(left(), sizes().top, -kRight, -sizes().bottom);
  const Vec3 o = pose_ && pose_->has_position ? pose_->offset_m : Vec3{};
  // The middle between the two sensors in the middle of the view; up on the screen is less y.
  return c.center() + scale() * QPointF(m[s.right] - o[s.right] / 2, -(m[s.up] - o[s.up] / 2));
}

// A sensor whose place is not known is drawn beside the other, only for how it is turned; the words say so.
std::array<QPointF, 2> PoseView::origins(std::size_t side) const {
  const QPointF at = place(side, {});
  if (pose_->has_position) return {at, place(side, pose_->offset_m)};
  return {at - QPointF(45, 0), at + QPointF(65, 0)};
}

// The outline of the sensor's symbol. Camera: what it sees, as a pyramid from the lens (picture first, then its sides), with a
// mark at the top of its picture last. LiDAR: the two ends of a drum around its z axis.
std::vector<QPolygonF> PoseView::body(std::size_t side, const QPointF& at) const {
  const auto& s = engine::kPoseSides.at(side);
  const Vec3 &X = pose_->axes[0].direction, &Y = pose_->axes[1].direction, &Z = pose_->axes[2].direction;
  const double symbol = sizes().symbol;
  const auto on = [&](double x, double y, double z) {
    const Vec3 d = sum(sum(sum({}, x, X), y, Y), z, Z);
    return at + symbol * QPointF(d[s.right], -d[s.up]);
  };
  const auto shape = [](std::initializer_list<QPointF> q) { return QPolygonF(QVector<QPointF>(q)); };
  if (pose_->sensor == "camera") {
    const std::array<QPointF, 4> f{on(-0.8, -0.6, 1.2), on(0.8, -0.6, 1.2), on(0.8, 0.6, 1.2), on(-0.8, 0.6, 1.2)};
    return {shape({f[0], f[1], f[2], f[3]}), shape({at, f[0]}), shape({at, f[1]}), shape({at, f[2]}), shape({at, f[3]}),
            shape({on(-0.45, -0.7, 1.2), on(0.45, -0.7, 1.2), on(0, -1.15, 1.2)})};
  }
  QPolygonF low, high;
  for (int i = 0; i < 40; ++i) {
    const double u = 2 * M_PI * i / 40;
    low << on(0.75 * std::cos(u), 0.75 * std::sin(u), -0.5), high << on(0.75 * std::cos(u), 0.75 * std::sin(u), 0.5);
  }
  return {low, high};
}

std::vector<PoseView::Written> PoseView::written(std::size_t side) const {
  std::vector<Written> out;
  if (!pose_) return out;
  const auto& p = *pose_;
  const auto& s = engine::kPoseSides.at(side);
  const char* const names[3] = {"x", "y", "z"};
  const QRectF c = cell(side);
  const bool trusted = p.standing == PoseStanding::Passed || p.standing == PoseStanding::Candidate;
  const auto [ref, at] = origins(side);
  const Sizes z = sizes();
  QFont heavy = font();
  heavy.setBold(true);
  const QFontMetricsF thin(font()), bold(heavy);
  const QString title = QString("Seen from the %1's %2 side").arg(qs(p.reference), s.seen_from);
  out.push_back({QRectF(c.left() + 14, c.top() + z.title, thin.horizontalAdvance(title) + 2, thin.height()), title, kQuiet, false});
  if (p.has_position) {
    const double y = std::max(ref.y(), at.y()) + z.measure, x = std::min(ref.x(), at.x()) - z.symbol - 20;
    const auto measure = [&](int axis) { return QString("%1 %2").arg(names[axis], qs(engine::signed_length_text(p.offset_m[static_cast<std::size_t>(axis)]))); };
    const QColor ink = trusted ? kOffset : kUnsure;
    const QString across = measure(s.right), upwards = measure(s.up);
    const double wa = bold.horizontalAdvance(across) + 2, wu = bold.horizontalAdvance(upwards) + 2, h = bold.height();
    out.push_back({QRectF((ref.x() + at.x() - wa) / 2, y + z.words, wa, h), across, ink, true});
    out.push_back({QRectF(x - 6 - wu, (ref.y() + at.y() - h) / 2, wu, h), upwards, ink, true});
  }
  // Everything drawn that a letter should not lie on; the thin lines of the measures matter least.
  struct Line {
    QPointF from, to;
    double cost;
  };
  std::vector<Line> lines;
  const auto look = [&](const Vec3& d) { return QPointF(d[s.right], -d[s.up]); };
  lines.push_back({ref, ref + QPointF(1.75 * z.symbol, 0), 60});
  lines.push_back({ref, ref - QPointF(0, 1.75 * z.symbol), 60});
  for (const auto& a : p.axes) lines.push_back({at, at + 1.6 * z.symbol * look(a.direction), 60});
  for (const auto& part : body(side, at)) {
    for (int i = 0; i < part.size(); ++i) lines.push_back({part[i], part[(i + 1) % part.size()], 60});
  }
  if (p.has_position) {
    const double y = std::max(ref.y(), at.y()) + z.measure, x = std::min(ref.x(), at.x()) - z.symbol - 20;
    lines.push_back({ref, at, 60});
    lines.push_back({{ref.x(), y}, {at.x(), y}, 60});
    lines.push_back({{x, ref.y()}, {x, at.y()}, 60});
    for (const auto& o : {ref, at}) lines.push_back({o, {o.x(), y + z.words}, 25}), lines.push_back({o, {x - 4, o.y()}, 25});
  }
  // The letters: at the tip of their arrow, or as near to it as leaves them clear.
  const double core = 0.55 * z.symbol;
  const std::array<QRectF, 2> symbols{QRectF(ref.x() - core, ref.y() - core, 2 * core, 2 * core), QRectF(at.x() - core, at.y() - core, 2 * core, 2 * core)};
  const auto letter = [&](const QPointF& from, const QPointF& along, double reach, const char* text, const QColor& colour, bool strong) {
    const QPointF u = along / std::hypot(along.x(), along.y()), n(-u.y(), u.x());
    const QFontMetricsF& m = strong ? bold : thin;
    const double w = m.horizontalAdvance(text) + 2, h = 0.8 * m.height();
    const double clear = 5 + (std::abs(u.x()) * w + std::abs(u.y()) * h) / 2;  // just past the tip
    const auto cost = [&](const QRectF& b) {
      double sum = c.adjusted(5, 5, -5, -5).contains(b) ? 0 : 1000;
      for (const auto& o : out) sum += o.at.intersects(b) ? 1000 : 0;
      for (const auto& o : symbols) sum += o.intersects(b) ? 200 : 0;
      for (const auto& l : lines) {
        const QPointF d = l.to - l.from;
        const int steps = 1 + static_cast<int>(std::hypot(d.x(), d.y()) / 2);
        for (int i = 0; i <= steps; ++i) {
          if (b.contains(l.from + d * i / steps)) {
            sum += l.cost;
            break;
          }
        }
      }
      return sum;
    };
    QRectF best;
    double least = 1e9;
    for (const double further : {0.0, -9.0, -17.0, -25.0, 9.0, 18.0}) {
      for (const double aside : {0.0, 12.0, -12.0, 18.0, -18.0, 26.0, -26.0}) {
        const QPointF q = from + (reach + clear + further) * u + aside * n;
        const QRectF b(q.x() - w / 2, q.y() - h / 2, w, h);
        if (const double k = cost(b) + std::hypot(further, aside); k < least) least = k, best = b;
      }
    }
    out.push_back({best, text, colour, strong});
  };
  const QColor imu_ink = trusted ? kImu : kUnsure;
  letter(ref, {1, 0}, 1.75 * z.symbol, names[s.right], imu_ink, true);
  letter(ref, {0, -1}, 1.75 * z.symbol, names[s.up], imu_ink, true);
  for (std::size_t a = 0; a < 3; ++a) {
    const auto& d = p.axes[a].direction;
    const QPointF v(d[s.right], -d[s.up]);
    if (const double l = std::hypot(v.x(), v.y()); l >= kSeen) letter(at, v, 1.6 * z.symbol * l, names[a], sensor_ink(p), false);
  }
  return out;
}

void PoseView::draw_side(QPainter& g, std::size_t side) const {
  const auto& p = *pose_;
  const auto& s = engine::kPoseSides.at(side);
  const QRectF c = cell(side);
  const bool trusted = p.standing == PoseStanding::Passed || p.standing == PoseStanding::Candidate;
  const QColor ink = sensor_ink(p), imu_ink = trusted ? kImu : kUnsure;
  const Sizes z = sizes();
  const auto [imu, at] = origins(side);
  // A direction as it looks in this view, on a symbol [px].
  const auto look = [&](const Vec3& d) { return QPointF(d[s.right], -d[s.up]); };
  g.save();
  g.setClipRect(c);
  g.setPen(QPen(QColor("#3c4043"), 1));
  g.drawRect(c.adjusted(4, 4, -4, -4));
  const auto arrow = [&](const QPointF& from, const QPointF& to, const QPen& pen) {
    const QPointF d = to - from;
    const double l = std::hypot(d.x(), d.y());
    if (l < 1) return;
    const QPointF u = d / l, n(-u.y(), u.x());
    g.setPen(pen);
    g.drawLine(from, to);
    g.setPen(Qt::NoPen), g.setBrush(pen.color());
    g.drawPolygon(QPolygonF(QVector<QPointF>{to + 2.0 * u, to - 7.0 * u + 3.5 * n, to - 7.0 * u - 3.5 * n}));
    g.setBrush(Qt::NoBrush);
  };

  if (p.has_position) {  // the measures, away from the symbols, and the way from one to the other
    const QPen thin(QColor(255, 255, 255, 60), 1), way(trusted ? kOffset : kUnsure, 2.5, p.position_supported || !trusted ? Qt::SolidLine : Qt::DashLine);
    const double y = std::max(imu.y(), at.y()) + z.measure, x = std::min(imu.x(), at.x()) - z.symbol - 20;
    g.setPen(thin);
    g.drawLine(imu, QPointF(imu.x(), y + z.words)), g.drawLine(at, QPointF(at.x(), y + z.words));
    g.drawLine(imu, QPointF(x - 4, imu.y())), g.drawLine(at, QPointF(x - 4, at.y()));
    g.setPen(way);
    g.drawLine(imu, at);
    g.drawLine(QPointF(imu.x(), y), QPointF(at.x(), y)), g.drawLine(QPointF(x, imu.y()), QPointF(x, at.y()));
  }

  // The reference: the IMU a box, a LiDAR a drum around its z axis; its axes, and the one that points to or away from the viewer.
  const auto draw_imu = [&] {
    const double b = 0.5 * z.symbol;
    g.setPen(QPen(imu_ink, 2));
    g.setBrush(QColor(232, 234, 237, 40));
    if (p.reference == "IMU") g.drawRoundedRect(QRectF(imu.x() - b, imu.y() - b, 2 * b, 2 * b), 3, 3);
    else if (s.toward == 2) g.drawEllipse(imu, 1.5 * b, 1.5 * b);
    else g.drawRect(QRectF(imu.x() - 1.5 * b, imu.y() - b, 3 * b, 2 * b));
    g.setBrush(Qt::NoBrush);
    arrow(imu, imu + QPointF(1.75 * z.symbol, 0), QPen(imu_ink, 2)), arrow(imu, imu - QPointF(0, 1.75 * z.symbol), QPen(imu_ink, 2));
    g.setPen(QPen(imu_ink, 1.5)), g.setBrush(kBack);
    const double ring = 0.25 * z.symbol, in = 0.7 * ring;
    g.drawEllipse(imu, ring, ring);
    if (s.sign > 0) g.setBrush(imu_ink), g.drawEllipse(imu, 1.5, 1.5);
    else g.drawLine(imu + QPointF(-in, -in), imu + QPointF(in, in)), g.drawLine(imu + QPointF(-in, in), imu + QPointF(in, -in));
    g.setBrush(Qt::NoBrush);
  };

  const auto draw_sensor = [&] {
    QColor fill = ink;
    fill.setAlpha(70);
    const QPen line(ink, 2, p.turning_supported || !trusted ? Qt::SolidLine : Qt::DashLine, Qt::RoundCap, Qt::RoundJoin);
    g.setPen(line), g.setBrush(fill);
    const auto parts = body(side, at);
    if (p.sensor == "camera") {
      g.drawPolygon(parts.front());
      for (std::size_t i = 1; i + 1 < parts.size(); ++i) g.drawLine(parts[i][0], parts[i][1]);
      g.setBrush(ink);
      g.drawPolygon(parts.back());
    } else {
      g.drawPolygon(parts[0]), g.drawPolygon(parts[1]);
      for (const int i : {0, 10, 20, 30}) g.drawLine(parts[0][i], parts[1][i]);
    }
    g.setBrush(ink);
    g.setPen(Qt::NoPen);
    g.drawEllipse(at, 3.5, 3.5);
    g.setBrush(Qt::NoBrush);
    for (std::size_t a = 0; a < 3; ++a) {  // its own axes, where they are not (nearly) towards the viewer
      const QPointF d = look(p.axes[a].direction);
      if (std::hypot(d.x(), d.y()) < kSeen) continue;
      arrow(at, at + 1.6 * z.symbol * d, QPen(ink, 1.5));
    }
  };

  // The nearer one last, so that it is in front.
  const double nearer = s.sign * p.offset_m[static_cast<std::size_t>(s.toward)];
  if (nearer >= 0 || !p.has_position) draw_imu(), draw_sensor();
  else draw_sensor(), draw_imu();
  for (const auto& w : written(side)) {
    QFont f = font();
    f.setBold(w.bold);
    g.setFont(f);
    g.setPen(w.colour);
    g.drawText(w.at, Qt::AlignCenter | Qt::TextDontClip, w.text);
  }
  g.restore();
}

// The line the distances are measured by, and what it stands for: the smallest of 1, 2 or 5 times a power of ten that is not smaller than
// the largest distance drawn and long enough to be read; where that does not fit, the largest that does.
std::pair<double, QString> PoseView::scale_line() const {
  constexpr double kReadable = 30;  // [px]
  const double fits = (words_at().width() - 80) / scale();  // beside what it stands for
  double wanted = kReadable / scale();
  if (pose_ && pose_->has_position) for (const double o : pose_->offset_m) wanted = std::max(wanted, std::abs(o));
  const double ten = std::pow(10.0, std::floor(std::log10(std::min(wanted, fits))));
  double unit = ten;
  for (const double k : {2.0, 5.0, 10.0, 20.0}) {
    if (unit >= wanted * (1 - 1e-9) || k * ten > fits) break;
    unit = k * ten;
  }
  return {unit * scale(), unit < 0.01 || unit >= 1 ? qs(engine::length_text(unit)) : QString("%1 cm").arg(qRound(100 * unit))};
}

QRectF PoseView::words_at() const { return cell(3).adjusted(18, 12, -12, -4); }

// Below each other, the scale line last. In a low view the lines move together. None is left out and none gets smaller.
std::vector<PoseView::Written> PoseView::words(bool most) const {
  const auto& p = *pose_;
  const QRectF at = words_at();
  std::vector<Written> all;
  const auto add = [&](const QString& t, const QColor& colour, bool bold, double size = 1) { all.push_back({{}, t, colour, bold, size}); };
  {  // how far to trust it: with a sign and in words, not by colour alone
    const char* sign = p.standing == PoseStanding::Passed ? "✓ " : p.standing == PoseStanding::NotPassed ? "✗ " : "⚠ ";
    const QColor colour(p.standing == PoseStanding::Passed ? "#81c995" : p.standing == PoseStanding::NotPassed ? "#f28b82" : "#fdd663");
    add(sign + qs(p.standing_text), colour, true, 1.15);
  }
  add(QString("The %1 in the %2's own axes").arg(qs(p.sensor), qs(p.reference)), kWords, true);
  if (!p.has_position) add("Where it sits is not known: it is drawn beside the other only to show how it is turned.", kWords, false);
  else if (most || !p.note.empty()) add("- - -  dashed: trust the distance less", kWords, false);
  add("axes:  ⊙ towards you   ⊗ away", kQuiet, false);
  if (p.sensor == "camera") add("▲ the top of its picture", kQuiet, false);
  if (p.has_position) add("Distances are to scale, the sensors' size is not.", kQuiet, false), add(scale_line().second, kWords, false);
  std::vector<Written> out;
  for (const double gap : {7.0, 4.0, 1.0, 0.0}) {
    out = all;
    double y = at.top();
    for (std::size_t i = 0; i < out.size(); ++i) {
      auto& w = out[i];
      const QFontMetricsF type(type_of(w));
      if (p.has_position && i + 1 == out.size()) w.at = {at.left(), y, scale_line().first + 8 + type.horizontalAdvance(w.text) + 2, std::max(12.0, type.height())};
      else w.at = type.boundingRect(QRectF(at.left(), y, at.width(), 1000), Qt::TextWordWrap, w.text);
      y = w.at.bottom() + gap;
    }
    if (out.back().at.bottom() <= at.bottom()) break;
  }
  return out;
}

bool PoseView::whole_at(const QSize& size) const {
  if (!pose_) return true;
  PoseView other;
  other.setMinimumSize(0, 0), other.setFont(font());
  other.pose_ = pose_;
  other.resize(size);
  return other.whole();
}

bool PoseView::whole() const {
  for (std::size_t side = 0; side < engine::kPoseSides.size(); ++side) {
    const auto all = written(side);  // the title first
    const QRectF inside = cell(side).adjusted(5, 5, -5, -5);
    for (std::size_t a = 0; a < all.size(); ++a) {
      if (!inside.contains(all[a].at)) return false;
      for (std::size_t b = 0; b < a; ++b) if (all[a].at.intersects(all[b].at)) return false;
    }
    const auto [ref, at] = origins(side);
    const auto drawn = [&](const QRectF& r) { return inside.contains(r) && !r.intersects(all.front().at); };
    const double symbol = sizes().symbol, arm = 1.75 * symbol;
    if (!drawn(QRectF(ref.x() - 0.75 * symbol, ref.y() - arm, 0.75 * symbol + arm, arm + 0.75 * symbol))) return false;
    for (const auto& part : body(side, at)) if (!drawn(part.boundingRect())) return false;
    const auto& s = engine::kPoseSides.at(side);
    for (const auto& a : pose_->axes) {
      if (const QPointF d(a.direction[s.right], -a.direction[s.up]); std::hypot(d.x(), d.y()) >= kSeen && !drawn(QRectF(at, at + 1.6 * symbol * d).normalized().adjusted(-1, -1, 1, 1))) return false;
    }
  }
  return words(true).back().at.bottom() <= words_at().bottom();
}

QFont PoseView::type_of(const Written& w) const {
  QFont f = font();
  f.setBold(w.bold), f.setPointSizeF(font().pointSizeF() * w.size);
  return f;
}

void PoseView::draw_words(QPainter& g) const {
  const auto all = words();
  for (std::size_t i = 0; i < all.size(); ++i) {
    const auto& w = all[i];
    g.setFont(type_of(w));
    if (pose_->has_position && i + 1 == all.size()) {
      const double x = w.at.left(), end = x + scale_line().first, y = w.at.center().y();
      g.setPen(QPen(w.colour, 2));
      g.drawLine(QPointF(x, y), QPointF(end, y));
      for (const double k : {x, end}) g.drawLine(QPointF(k, y - 5), QPointF(k, y + 5));
      g.drawText(w.at.adjusted(end - x + 8, -2, 4, 2), Qt::AlignVCenter | Qt::AlignLeft, w.text);
    } else {
      g.setPen(w.colour);
      g.drawText(w.at.adjusted(0, 0, 2, 2), Qt::TextWordWrap, w.text);
    }
  }
}

void PoseView::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), kBack);
  if (!pose_) return;
  g.setRenderHint(QPainter::Antialiasing);
  for (std::size_t side = 0; side < engine::kPoseSides.size(); ++side) draw_side(g, side);
  draw_words(g);
}

}  // namespace mscal::gui
