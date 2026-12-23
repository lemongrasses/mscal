// The small moving picture of what to do with the rig (docs/direction.md, screen 3). It draws what the engine named and decides nothing.

#include <QFontMetricsF>
#include <QHideEvent>
#include <QPainter>
#include <QPainterPath>
#include <QShowEvent>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>

#include "gui.hpp"
#include "rig_drawing.hpp"

namespace mscal::gui {

namespace {
constexpr int kFrameMs = 80;             // 12 pictures a second
constexpr double kSwing = 20;            // degrees to each side
constexpr double kToAndFro = 2.0;        // seconds; a calm example, not the speed to copy ...
constexpr double kSlower = 5.0, kFaster = 1.1;  // ... and beside it what is slower and faster
constexpr double kRest = 0.9;            // between one axis and the next
constexpr double kWithStops = 3.6;       // one axis, now fast, now slow
constexpr double kPushRest = 0.3;        // between a push and the turn after it
constexpr double kPush = 0.55;           // to each side, in the camera's lengths (rig::draw_camera)
const QColor kOrange("#f29900"), kQuiet("#9aa0a6"), kWords("#e8eaed"), kDark("#202124");

using rig::V;
using Does = TurnPicture::Does;
int axis_of(engine::RigTurn t) { return t == engine::RigTurn::Nod ? 0 : t == engine::RigTurn::LeftRight ? 1 : 2; }
constexpr std::array<engine::RigTurn, 3> kTurnOf{engine::RigTurn::Nod, engine::RigTurn::LeftRight, engine::RigTurn::SidewaysTilt};

double eased(double u) { return u = std::clamp(u, 0.0, 1.0), u * u * (3 - 2 * u); }

double each_axis(Does d) {
  return d == Does::OneByOne ? kToAndFro + kRest : d == Does::Push ? kToAndFro + kPushRest : d == Does::StopsAndTurns ? kWithStops : kToAndFro;
}

struct Moment {
  int axis = 0;          // which of the three, where all have their turn
  double angle = 0;      // share of the swing, or of the push, -1 to 1
  bool turning = true;
  bool push = false;  // along `axis`, not about it
};

Moment moment(Does d, double phase) {
  if (d == Does::Turn || d == Does::Slower || d == Does::Faster) return {0, std::sin(2 * M_PI * phase), true};
  if (d == Does::Push) {  // a push, a turn, the next push: pushing alone would lower what the turning has reached
    const int k = std::min(5, static_cast<int>(6 * phase));
    const double t = (6 * phase - k) * each_axis(d);
    const bool push = k % 2 == 0;
    return {push ? (k / 2 + 2) % 3 : k / 2, t < kToAndFro ? std::sin(2 * M_PI * t / kToAndFro) : 0, true, push};  // towards the board first
  }
  const int n = std::min(2, static_cast<int>(3 * phase));
  const double t = (3 * phase - n) * each_axis(d);
  if (d != Does::StopsAndTurns) return {n, t < kToAndFro ? std::sin(2 * M_PI * t / kToAndFro) : 0, t < kToAndFro};
  if (t < 0.35) return {n, eased(t / 0.35), true};
  if (t < 0.85) return {n, 1, false};
  if (t < 2.05) return {n, 1 - 2 * eased((t - 0.85) / 1.2), true};
  if (t < 2.55) return {n, -1, false};
  if (t < 3.0) return {n, -1 + eased((t - 2.55) / 0.45), true};
  return {n, 0, false};
}

// An arrow along `arc`, u from -1 to 1, with a head at both ends: to and fro.
void draw_to_and_fro(QPainter& g, const std::function<QPointF(double)>& arc) {
  QPainterPath path;
  path.moveTo(arc(-1));
  for (int i = 1; i <= 24; ++i) path.lineTo(arc(-1 + 2.0 * i / 24));
  g.setBrush(Qt::NoBrush);
  g.setPen(QPen(kOrange, 3.5, Qt::SolidLine, Qt::FlatCap));
  g.drawPath(path);
  g.setPen(Qt::NoPen);
  g.setBrush(kOrange);
  for (const double s : {-1.0, 1.0}) {
    const QPointF end = arc(s);
    QPointF way = end - arc(s * 0.836);
    way /= std::max(1e-6, std::hypot(way.x(), way.y()));
    const QPointF side(-way.y(), way.x());
    g.drawPolygon(QPolygonF(QVector<QPointF>{end + 10 * way, end + 6 * side, end - 6 * side}));
  }
}

// The camera, seen from its front and a little from above, where the lens shows what it is. To and fro is the same from both sides.
// letter: of the IMU's axis it turns about; -1: not known, none is written.
void draw_camera_turn(QPainter& g, const QRectF& room, const QFont& font, int axis, int letter, const Moment& m) {
  const rig::Eye eye = rig::from_front(32 * M_PI / 180, 20 * M_PI / 180);
  const double scale = 0.48 * room.height(), line = QFontMetricsF(font).height();
  const QPointF centre(room.width() / 2, room.height() / 2 + (axis == 1 ? -6 : 7));
  const auto on = [&](const V& p) { return centre + scale * QPointF(rig::dot(p, eye.right), rig::dot(p, eye.down)); };
  const auto a = static_cast<std::size_t>(axis);
  // The axis, through the camera, with its letter.
  V tip{};
  tip[a] = axis == 0 ? -1.6 : axis == 1 ? -0.95 : -2.0;  // away from the lens
  const V tail{-0.8 * tip[0], -0.8 * tip[1], -0.6 * tip[2]};
  g.setPen(QPen(kQuiet, 1.5, Qt::DashLine));
  g.drawLine(on(tail), on(tip));
  if (letter >= 0) {
    g.setFont(font);
    g.setPen(kWords);
    const QPointF at = on(tip);  // left and right: clear of the camera's top, which would hide the tail of a y
    g.drawText(QRectF(at.x() + (axis == 1 ? 20 : -7), std::max(0.0, at.y() - (axis == 1 ? 7 : line)), 14, line), Qt::AlignCenter, QString(QChar("xyz"[letter])));
  }
  rig::draw_camera(g, on, eye, axis, kSwing * M_PI / 180 * m.angle);
  if (!m.turning) return;
  const double middle = axis == 0 ? M_PI : axis == 1 ? 0 : -M_PI / 2, half = 42 * M_PI / 180, radius = axis == 1 ? 1.15 : 0.95;
  const double along = axis == 0 ? 1.0 : axis == 1 ? 0.72 : -0.4;
  const std::size_t b = (a + 1) % 3, c = (a + 2) % 3;
  draw_to_and_fro(g, [&](double u) {
    V p{};
    p[a] = along, p[b] = radius * std::cos(middle + half * u), p[c] = radius * std::sin(middle + half * u);
    return on(p);
  });
}

// The IMU's axes as the drawing on the left has them, turned as one piece about one of them. How far each has come stands there, not here.
void draw_axes_turn(QPainter& g, const QRectF& room, const QFont& font, int axis, const Moment& m) {
  const double L = 0.30 * room.height(), line = QFontMetricsF(font).height();
  const QPointF o(room.width() / 2, 0.57 * room.height());
  const auto on = [&](const V& p) { return o + L * rig::from_above(p); };
  const auto near = [](const V& p) { return p[0] + p[1] + p[2]; };
  const auto a = static_cast<std::size_t>(axis);
  const double angle = kSwing * M_PI / 180 * m.angle;
  const auto draw_axis = [&](std::size_t k) {
    V tip{}, end{};
    tip[k] = 1.15, end[k] = 1.45;
    const bool this_one = k == a;
    g.setPen(QPen(this_one ? kOrange : kQuiet, this_one ? 4 : 2));
    g.drawLine(o, on(rig::turned(tip, axis, angle)));
    QFont f = font;
    f.setBold(this_one);
    g.setFont(f), g.setPen(this_one ? kOrange : kWords);
    const QPointF at = on(rig::turned(end, axis, angle));
    g.drawText(QRectF(at.x() - 10, at.y() - line / 2, 20, line), Qt::AlignCenter, QString(QChar("xyz"[k])));
  };
  for (std::size_t k = 0; k < 3; ++k) draw_axis(k);
  // The IMU: a flat box in the middle.
  const V half{0.46, 0.46, 0.22};
  g.setPen(QPen(kDark, 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  const std::array<const char*, 3> colour{"#9aa0a6", "#80868b", "#f1f3f4"};
  for (std::size_t k = 0; k < 3; ++k) {
    for (const double s : {-1.0, 1.0}) {
      V n{};
      n[k] = s;
      if (near(rig::turned(n, axis, angle)) <= 0) continue;  // its back
      const std::size_t b = (k + 1) % 3, c = (k + 2) % 3;
      QPolygonF face;
      for (const auto& [u, v] : {std::pair(-1, -1), std::pair(1, -1), std::pair(1, 1), std::pair(-1, 1)}) {
        V p{};
        p[k] = s * half[k], p[b] = u * half[b], p[c] = v * half[c];
        face << on(rig::turned(p, axis, angle));
      }
      g.setBrush(QColor(colour[k]));
      g.drawPolygon(face);
    }
  }
  if (!m.turning) return;
  const std::size_t b = (a + 1) % 3, c = (a + 2) % 3;
  draw_to_and_fro(g, [&](double u) {  // on the side towards us
    const double w = M_PI / 4 + 65 * M_PI / 180 * u;
    V p{};
    p[a] = 0.8, p[b] = 0.42 * std::cos(w), p[c] = 0.42 * std::sin(w);
    return on(p);
  });
}

// The board stands; the edge of what the camera sees goes to and fro around it, and never over it.
void draw_board_in_middle(QPainter& g, const QRectF& room, const Moment& m) {
  const double h = 0.66 * room.height(), w = 1.5 * h;
  const QPointF c = room.center();
  g.save();
  g.translate(c);
  if (m.axis == 0) g.translate(0, 0.09 * h * m.angle);
  if (m.axis == 1) g.translate(0.1 * w * m.angle, 0);
  if (m.axis == 2) g.rotate(12 * m.angle);
  const QRectF seen(-w / 2, -h / 2, w, h);
  g.setPen(Qt::NoPen), g.setBrush(QColor("#5f6368"));
  g.drawRect(seen);
  g.restore();
  const double cell = 0.105 * h;
  const QRectF board(c.x() - 3 * cell - 4, c.y() - 2 * cell - 4, 6 * cell + 8, 4 * cell + 8);
  g.setPen(QPen(kDark, 1)), g.setBrush(Qt::white);
  g.drawRect(board);
  g.setPen(Qt::NoPen), g.setBrush(kDark);
  for (int r = 0; r < 4; ++r) {
    for (int k = r % 2; k < 6; k += 2) g.drawRect(QRectF(c.x() + (k - 3) * cell, c.y() + (r - 2) * cell, cell, cell));
  }
  g.save();
  g.translate(c);
  if (m.axis == 0) g.translate(0, 0.09 * h * m.angle);
  if (m.axis == 1) g.translate(0.1 * w * m.angle, 0);
  if (m.axis == 2) g.rotate(12 * m.angle);
  g.setPen(QPen(kOrange, 3)), g.setBrush(Qt::NoBrush);
  g.drawRect(seen);
  g.restore();
}

// Past the camera at the board, which stands; the camera is pushed along its own axes, one after the other, and turned in between.
void draw_push(QPainter& g, const QRectF& room, const Moment& m) {
  constexpr double kFar = 3.3, kWide = 1.15, kHigh = 0.8, kFoot = 1.25, kUnder = 0.95, kBeside = -1.2;
  const rig::Eye eye = rig::from_behind(48 * M_PI / 180, 16 * M_PI / 180);
  const auto flat = [&](const V& p) { return QPointF(rig::dot(p, eye.right), rig::dot(p, eye.down)); };
  // All that is ever drawn, so that nothing jumps from one push to the next.
  QPolygonF all;
  for (const double s : {-1.0, 1.0}) {
    all << flat({s * kWide, -kHigh, kFar}) << flat({s * kWide, kFoot, kFar});
    for (const double y : {-0.5 - kPush, 0.5 + kPush}) all << flat({s * 0.78, y, -0.4}) << flat({s * 0.78, y, 0.4});
    for (const double x : {-0.78 - kPush, 0.78 + kPush}) all << flat({x, s * 0.5, -0.4});
    all << flat({0, kUnder, s * 1.1}) << flat({s * 0.95, kUnder, -0.4}) << flat({kBeside, s * 0.95, -0.4});
  }
  all << flat({-0.78, -0.5, -0.4 - kPush}) << flat({-0.78, 0.5, -0.4 - kPush});
  const auto along = [&](double u) {  // the arrows stand: the camera moves along them
    V p = m.axis == 1 ? V{kBeside, 0, -0.4} : V{0, kUnder, m.axis == 0 ? -0.4 : 0.0};
    return p[static_cast<std::size_t>(m.axis)] = 0.75 * u, p;
  };
  const auto around = [](int axis, double u) {  // on the side towards us
    const double w = (axis == 0 ? -M_PI / 2 : axis == 1 ? M_PI : -M_PI / 2) + 42 * M_PI / 180 * u;
    const auto a = static_cast<std::size_t>(axis);
    V p{};
    p[a] = axis == 0 ? 1.0 : axis == 1 ? 0.8 : -0.6, p[(a + 1) % 3] = 0.95 * std::cos(w), p[(a + 2) % 3] = 0.95 * std::sin(w);
    return p;
  };
  for (int axis = 0; axis < 3; ++axis) {
    for (const double u : {-1.0, -0.5, 0.0, 0.5, 1.0}) all << flat(around(axis, u));
  }
  const QRectF box = all.boundingRect(), in = room.adjusted(6, 4, -6, -4);
  const double scale = std::min(in.width() / box.width(), in.height() / box.height());
  const auto on = [&](const V& p) { return in.center() + scale * (flat(p) - box.center()); };
  const auto quad = [&](double xa, double ya, double xb, double yb) {
    return QPolygonF(QVector<QPointF>{on({xa, ya, kFar}), on({xb, ya, kFar}), on({xb, yb, kFar}), on({xa, yb, kFar})});
  };
  g.setPen(QPen(kQuiet, 3, Qt::SolidLine, Qt::FlatCap));  // what holds the board
  g.drawLine(on({0, kHigh, kFar}), on({0, kFoot, kFar}));
  g.drawLine(on({-0.6, kFoot, kFar}), on({0.6, kFoot, kFar}));
  g.setPen(QPen(kDark, 1)), g.setBrush(Qt::white);
  g.drawPolygon(quad(-kWide, -kHigh, kWide, kHigh));
  g.setPen(Qt::NoPen), g.setBrush(kDark);
  constexpr double cell = 0.33;
  for (int r = 0; r < 4; ++r) {
    for (int c = r % 2; c < 6; c += 2) g.drawPolygon(quad((c - 3) * cell, (r - 2) * cell, (c - 2) * cell, (r - 1) * cell));
  }
  V moved{};
  if (m.push) moved[static_cast<std::size_t>(m.axis)] = kPush * m.angle;
  rig::draw_camera(g, [&](const V& p) { return on({p[0] + moved[0], p[1] + moved[1], p[2] + moved[2]}); }, eye, m.axis, m.push ? 0 : kSwing * M_PI / 180 * m.angle);
  draw_to_and_fro(g, [&](double u) { return on(m.push ? along(u) : around(m.axis, u)); });
}
const QString kInMiddle = "board in the middle", kNext = "then the next", kKeepTurning = "keep turning";
constexpr std::array<const char*, 3> kPushed{"push left and right", "push up and down", "push forward and back"};  // along the camera's x, y, z
QString about(int axis) { return QString("turn about %1").arg(QChar("xyz"[axis])); }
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

TurnPicture::What TurnPicture::what(const engine::CollectTurns& t, engine::Ask ask, engine::CollectKind kind, engine::Missing short_of) {
  using engine::Ask;
  What w;
  w.axes_only = !engine::uses_camera(kind);
  for (std::size_t a = 0; a < 3; ++a) {
    if (t.turn[a] != engine::RigTurn::Unknown) w.letter[static_cast<std::size_t>(axis_of(t.turn[a]))] = static_cast<int>(a);
  }
  if (t.next >= 0) {
    w.axis = t.next;
    if (w.axes_only) w.does = ask == Ask::TurnFaster ? Does::Faster : Does::Nothing;
    else if (w.turn = t.turn[static_cast<std::size_t>(t.next)]; w.turn != engine::RigTurn::Unknown) w.does = ask == Ask::TurnSlower ? Does::Slower : Does::Turn;
  } else if (ask == Ask::OneAxisAtATime) {
    w.does = Does::OneByOne;
  } else if (ask == Ask::KeepTurning || ask == Ask::KeepTurningForScans || (ask == Ask::KeepMoving && w.axes_only)) {
    w.does = Does::EveryAxis;
  } else if (ask == Ask::ChangeSpeed) {
    w.does = Does::StopsAndTurns;
  } else if (ask == Ask::KeepBoardInMiddle || (ask == Ask::SeeBoardMore && !w.axes_only)) {
    w.does = Does::BoardInMiddle;
  } else if (ask == Ask::PressCompute && short_of == engine::Missing::Pushing && !w.axes_only) {
    w.does = Does::Push;  // while a clock is checked the page asks to keep turning: then the words of the note only
    w.letter = {-1, -1, -1};
  }
  return w.does == Does::Nothing ? What{} : w;
}

int TurnPicture::width_for(const QFont& f) {
  QFont bold = f;
  bold.setBold(true);
  double w = 150;
  for (const QString& words : {name(engine::RigTurn::Nod), name(engine::RigTurn::LeftRight), name(engine::RigTurn::SidewaysTilt), kInMiddle, kNext, kKeepTurning, about(1),
                               QString(kPushed[0]), QString(kPushed[1]), QString(kPushed[2])}) {
    w = std::max(w, QFontMetricsF(bold).horizontalAdvance(words) + 12);
  }
  return static_cast<int>(std::ceil(w));
}

TurnPicture::TurnPicture(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_OpaquePaintEvent);  // what lies under it is not painted again
  setAttribute(Qt::WA_TransparentForMouseEvents);
  timer_.setInterval(kFrameMs);
  connect(&timer_, &QTimer::timeout, this, [this] { show_at(phase_ + kFrameMs / (1000 * seconds())); });
}

void TurnPicture::show_what(const What& w) {
  if (w == what_) return;  // the movement goes on
  if (w.does != what_.does || w.axes_only != what_.axes_only) phase_ = 0;
  what_ = w;
  update();
}

double TurnPicture::seconds() const {
  switch (what_.does) {
    case Does::Slower: return kSlower;
    case Does::Faster: return kFaster;
    case Does::OneByOne:
    case Does::EveryAxis:
    case Does::StopsAndTurns:
    case Does::BoardInMiddle: return 3 * each_axis(what_.does);
    case Does::Push: return 6 * each_axis(what_.does);
    case Does::Nothing:
    case Does::Turn: break;
  }
  return kToAndFro;
}

void TurnPicture::show_at(double phase) {
  phase_ = phase - std::floor(phase);
  update();
}

QString TurnPicture::now() const {
  const Moment m = moment(what_.does, phase_);
  switch (what_.does) {
    case Does::Nothing: return {};
    case Does::Turn:
    case Does::Slower: return name(what_.turn);
    case Does::Faster: return about(what_.axis);
    case Does::BoardInMiddle: return kInMiddle;
    case Does::Push: return m.push ? QString(kPushed[static_cast<std::size_t>(m.axis)]) : kKeepTurning;
    case Does::StopsAndTurns: return m.turning ? "turn" : "stop";
    case Does::OneByOne:
      if (!m.turning) return kNext;
      break;
    case Does::EveryAxis: break;
  }
  return what_.axes_only ? about(m.axis) : name(kTurnOf[static_cast<std::size_t>(m.axis)]);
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
  if (what_.does == Does::Nothing) return;
  g.setRenderHint(QPainter::Antialiasing);
  const Moment m = moment(what_.does, phase_);
  QFont bold = font();
  bold.setBold(true);
  const double line = QFontMetricsF(bold).height();
  g.setFont(bold);
  g.setPen(m.turning ? kOrange : kWords);
  g.drawText(QRectF(0, height() - line - 1, width(), line), Qt::AlignCenter, now());
  g.setPen(kOrange);  // a pace alone is not understood
  const bool left = what_.turn != engine::RigTurn::Nod;  // where neither the arrow nor the letter is
  if (what_.does == Does::Slower) g.drawText(QRectF(4, 0, width() - 8, line), (left ? Qt::AlignLeft : Qt::AlignRight) | Qt::AlignVCenter, "slower");
  if (what_.does == Does::Faster) g.drawText(QRectF(0, 0, width() - 4, line), Qt::AlignRight | Qt::AlignVCenter, "faster");
  const QRectF room(0, 0, width(), height() - line);
  if (what_.does == Does::BoardInMiddle) return draw_board_in_middle(g, room, m);
  if (what_.does == Does::Push) return draw_push(g, room, m);
  const bool one = what_.does == Does::Turn || what_.does == Does::Slower || what_.does == Does::Faster;
  if (what_.axes_only) return draw_axes_turn(g, room, font(), one ? what_.axis : m.axis, m);
  const int axis = one ? axis_of(what_.turn) : m.axis;
  draw_camera_turn(g, room, font(), axis, what_.letter[static_cast<std::size_t>(axis)], m);
}

}  // namespace mscal::gui
