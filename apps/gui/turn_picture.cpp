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
#include <vector>

#include "gui.hpp"
#include "rig_drawing.hpp"

namespace mscal::gui {

namespace {
namespace recipe = engine::recipe;
constexpr int kFrameMs = 80;     // 12 pictures a second
constexpr double kRest = 0.9;    // [s] between one axis and the next
constexpr double kBreath = 0.3;  // between a push and the turn after it
// The IMU's axes alone: a calm example, not the speed to copy, and beside it what is faster.
constexpr double kSwing = 20;  // degrees to each side
constexpr double kToAndFro = 2.0, kFaster = 1.1, kWithStops = 3.6;  // [s] about one axis; the last now fast, now slow
const QColor kOrange("#f29900"), kQuiet("#9aa0a6"), kWords("#e8eaed"), kDark("#202124");

using rig::V;
using Does = TurnPicture::Does;
int axis_of(engine::RigTurn t) { return t == engine::RigTurn::Nod ? 0 : t == engine::RigTurn::LeftRight ? 1 : 2; }
constexpr std::array<engine::RigTurn, 3> kTurnOf{engine::RigTurn::Nod, engine::RigTurn::LeftRight, engine::RigTurn::SidewaysTilt};

double eased(double u) { return u = std::clamp(u, 0.0, 1.0), u * u * (3 - 2 * u); }

// What a movement consists of, one after the other.
struct Part {
  enum class Is { Turn, WithStops, Push, Rest };
  Is is = Is::Turn;
  int axis = 0;         // which of the three it turns about, or is pushed along
  double seconds = 0;   // to one side, to the other and back
  int times = 1;
  double after = 0;     // [s] at the middle, before the next begins
  double all() const { return times * seconds + after; }
};

std::vector<Part> parts_of(const TurnPicture::What& w) {
  using Is = Part::Is;
  std::vector<Part> parts;
  // The camera's turns are the guide's: a nod and a left-right turn as its circle has them, twice, a sideways tilt as its tilt.
  const auto turn = [&](int axis, int times = 1) {
    return w.axes_only ? Part{Is::Turn, axis, w.does == Does::Faster ? kFaster : kToAndFro} : Part{Is::Turn, axis, axis == 2 ? recipe::kTiltS : recipe::kRoundS, axis == 2 ? 1 : times};
  };
  if (w.does == Does::Turn || w.does == Does::LessFar || w.does == Does::Faster) return {turn(w.axes_only ? w.axis : axis_of(w.turn))};
  for (int a = 0; a < 3; ++a) {
    switch (w.does) {
      case Does::StopsAndTurns: parts.push_back({Is::WithStops, a, kWithStops}); break;
      case Does::Push:  // a push, a turn, the next push: pushing alone would lower what the turning has reached. Towards the board first
        parts.push_back({Is::Push, (a + 2) % 3, recipe::kPushS, 1, kBreath});
        parts.push_back(turn(a, 2)), parts.back().after = kBreath;
        break;
      case Does::OneByOne:
        parts.push_back(turn(a, 2)), parts.push_back({Is::Rest, a, kRest});
        break;
      default: parts.push_back(turn(a, 2)); break;
    }
  }
  return parts;
}

struct Moment {
  int axis = 0;          // which of the three
  double share = 0;      // of the swing, or of the push, -1 to 1
  bool turning = true;
  bool push = false;  // along `axis`, not about it
};

Moment moment(const TurnPicture::What& w, double phase) {
  const auto parts = parts_of(w);
  double t = 0;
  for (const Part& p : parts) t += p.all();
  t *= phase;
  std::size_t k = 0;
  while (k + 1 < parts.size() && t >= parts[k].all()) t -= parts[k++].all();
  const Part& p = parts[k];
  if (p.is == Part::Is::Rest) return {p.axis, 0, false};
  if (p.is != Part::Is::WithStops) return {p.axis, t < p.times * p.seconds ? std::sin(2 * M_PI * t / p.seconds) : 0, true, p.is == Part::Is::Push};
  if (t < 0.35) return {p.axis, eased(t / 0.35), true};
  if (t < 0.85) return {p.axis, 1, false};
  if (t < 2.05) return {p.axis, 1 - 2 * eased((t - 0.85) / 1.2), true};
  if (t < 2.55) return {p.axis, -1, false};
  if (t < 3.0) return {p.axis, -1 + eased((t - 2.55) / 0.45), true};
  return {p.axis, 0, false};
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

// The IMU's axes as the drawing on the left has them, turned as one piece about one of them. How far each has come stands there, not here.
void draw_axes_turn(QPainter& g, const QRectF& room, const QFont& font, int axis, const Moment& m) {
  const double L = 0.30 * room.height(), line = QFontMetricsF(font).height();
  const QPointF o(room.width() / 2, 0.57 * room.height());
  const auto on = [&](const V& p) { return o + L * rig::from_above(p); };
  const auto near = [](const V& p) { return p[0] + p[1] + p[2]; };
  const auto a = static_cast<std::size_t>(axis);
  const double angle = kSwing * M_PI / 180 * m.share;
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

// The camera before the board, seen past it: the board stands. It is drawn nearer than it is; on it everything is true to its size (rig::Stand).
class BeforeBoard {
 public:
  static constexpr double kUnder = 0.95, kBeside = -1.2, kFar = 4.6;
  static constexpr double kTooFar = 2;  // by the guide's circle: how far the rig was swung in its last three recordings, 13 deg and more (docs/evidence/step2_recipe.md)
  static constexpr std::array<double, 5> kAlong{-1.0, -0.5, 0.0, 0.5, 1.0};
  // The turns, or the pushes with a turn after each; `too_far`: the one, 0 or 1, that is also drawn too wide, else -1. All that is ever drawn of them has its place, so
  // that nothing jumps.
  BeforeBoard(const QRectF& room, const engine::GuidePlace& place, bool pushed, int too_far) : stand(place, kPrintWide, kPrintHigh), eye_(rig::from_behind(40 * M_PI / 180, 16 * M_PI / 180)) {
    std::vector<V> all{{-kWide, -kHigh, kFar}, {kWide, -kHigh, kFar}, {-kWide, kFoot, kFar}, {kWide, kFoot, kFar}};
    const auto camera = [&](const rig::Turn& turned, const V& at = {0, 0, 0}) {
      for (int corner = 0; corner < 8; ++corner) {
        const V p = turned({corner & 1 ? 0.78 : -0.78, corner & 2 ? 0.5 : -0.5, corner & 4 ? 0.4 : -0.4});
        all.push_back({p[0] + at[0], p[1] + at[1], p[2] + at[2]});
      }
    };
    for (const double s : {-1.0, 1.0}) {
      all.push_back({(stand.circle + kHead) * s, 0, kFar}), all.push_back({0, (stand.circle + kHead) * s, kFar});
      if (too_far >= 0) all.push_back({too_far == 1 ? s * (kTooFar * stand.circle + kCross) : 0, too_far == 0 ? s * (kTooFar * stand.circle + kCross) : 0, kFar});
      camera(stand.towards(s, 0)), camera(stand.towards(0, s)), camera(rig::Stand::tilted(s));
      if (!pushed) continue;
      camera(rig::about(0, 0), {s * stand.push, 0, 0}), camera(rig::about(0, 0), {0, s * stand.push, 0}), camera(rig::about(0, 0), {0, 0, s * stand.push});
    }
    for (const double u : kAlong) {
      all.push_back(over(u));
      for (int axis = 0; pushed && axis < 3; ++axis) all.push_back(beside(axis, u));
    }
    for (int axis = 0; !pushed && axis < 3; ++axis) all.push_back(tip(axis));
    QPolygonF points;
    for (const V& p : all) points << flat(p);
    const QRectF box = points.boundingRect(), in = room.adjusted(6, 4, -6, pushed ? -9 : -4);  // the heads of the arrow under the camera stay off the words
    scale_ = std::min(in.width() / box.width(), in.height() / box.height());
    from_ = in.center() - scale_ * box.center();
  }
  const rig::Stand stand;
  QPointF on(const V& p) const { return from_ + scale_ * flat(p); }
  QPointF on_board(double x, double y) const { return on({stand.circle * x, stand.circle * y, kFar}); }  // by the circle's radius
  void draw_board(QPainter& g) const {
    const auto quad = [&](double xa, double ya, double xb, double yb) {
      return QPolygonF(QVector<QPointF>{on({xa, ya, kFar}), on({xb, ya, kFar}), on({xb, yb, kFar}), on({xa, yb, kFar})});
    };
    g.setPen(QPen(kQuiet, 3, Qt::SolidLine, Qt::FlatCap));  // what holds it
    g.drawLine(on({0, kHigh, kFar}), on({0, kFoot, kFar}));
    g.drawLine(on({-0.6, kFoot, kFar}), on({0.6, kFoot, kFar}));
    g.setPen(QPen(kDark, 1)), g.setBrush(Qt::white);
    g.drawPolygon(quad(-kWide, -kHigh, kWide, kHigh));
    g.setPen(Qt::NoPen), g.setBrush(kDark);
    constexpr double cell = kPrintWide / 3;
    for (int r = 0; r < 4; ++r) {
      for (int c = r % 2; c < 6; c += 2) g.drawPolygon(quad((c - 3) * cell, (r - 2) * cell, (c - 2) * cell, (r - 1) * cell));
    }
  }
  // The camera, and its view: a line to where its middle meets the board.
  void draw_camera(QPainter& g, const rig::Turn& turned, const QPointF& aim, const V& at = {0, 0, 0}) const {
    const auto place = [&](const V& p) { return on({p[0] + at[0], p[1] + at[1], p[2] + at[2]}); };
    g.setPen(QPen(kOrange, 2, Qt::DashLine)), g.setBrush(Qt::NoBrush);
    g.drawLine(place(turned({0, 0, 1})), aim);
    g.setPen(QPen(kDark, 1)), g.setBrush(kOrange);
    g.drawEllipse(aim, 4, 4);
    rig::draw_camera(g, place, eye_, turned);
  }
  // Where the axis of a turn comes out of the camera, on the side without the board: there it has its letter.
  static V tip(int axis) { return axis == 0 ? V{-1.45, 0, 0} : axis == 1 ? V{0, -1.15, 0} : V{0, 0, -1.5}; }
  static V over(double u) {  // around the way it looks, over it
    const double w = -M_PI / 2 + 42 * M_PI / 180 * u;
    return {0.95 * std::cos(w), 0.95 * std::sin(w), -0.6};
  }
  static V beside(int axis, double u) {  // along one of its axes
    V p = axis == 1 ? V{kBeside, 0, -0.4} : V{0, kUnder, axis == 0 ? -0.4 : 0.0};
    return p[static_cast<std::size_t>(axis)] = 0.75 * u, p;
  }

 private:
  static constexpr double kPrintWide = 0.99, kPrintHigh = 0.66, kWide = 1.15, kHigh = 0.8, kFoot = 1.25, kHead = 0.3, kCross = 0.27;
  QPointF flat(const V& p) const { return {rig::dot(p, eye_.right), rig::dot(p, eye_.down)}; }
  rig::Eye eye_;
  double scale_ = 1;
  QPointF from_;
};
constexpr int kRounds = 3;  // of the circle, before one tilt to each side
rig::GuideMove guide_move(double phase) { return rig::GuideMove::at(phase * rig::GuideMove::seconds(kRounds, 1), kRounds, 1); }

// The camera stays where it is: turned on the spot, its view draws the guide's circle on the board; then it tilts sideways.
void draw_circle_on_board(QPainter& g, const BeforeBoard& scene, const rig::GuideMove& m) {
  if (m.circling) rig::draw_circle(g, [&](double x, double y) { return scene.on_board(x, y); }, m, 2);
  scene.draw_camera(g, scene.stand.turned(m), scene.on_board(m.x(), m.y()));
  if (!m.circling) draw_to_and_fro(g, [&](double u) { return scene.on(BeforeBoard::over(u)); });
}

// The swing that is too wide, pale behind the right one and crossed out at both ends.
void draw_too_far(QPainter& g, const std::function<QPointF(double)>& along) {
  g.setPen(QPen(kQuiet, 2.5, Qt::DotLine, Qt::FlatCap));
  g.drawLine(along(-BeforeBoard::kTooFar), along(BeforeBoard::kTooFar));
  for (const double end : {-BeforeBoard::kTooFar, BeforeBoard::kTooFar}) {
    const QPointF c = along(end);
    g.setPen(QPen(kWords, 2.5, Qt::SolidLine, Qt::RoundCap));
    g.drawLine(c + QPointF(-4.5, -4.5), c + QPointF(4.5, 4.5)), g.drawLine(c + QPointF(-4.5, 4.5), c + QPointF(4.5, -4.5));
  }
}

// About one of the camera's axes: nodded or turned left and right as far as the guide's circle goes, on the board; or tilted.
// letter: of the IMU's axis it turns about; -1: not known, none is written.
void draw_turn(QPainter& g, const BeforeBoard& scene, const QFont& font, const Moment& m, int letter, bool less_far = false) {
  const auto along = [&](double u) { return m.axis == 0 ? scene.on_board(0, u) : m.axis == 1 ? scene.on_board(u, 0) : scene.on_board(0, 0); };
  if (letter >= 0) {  // the axis, through the camera
    const V tip = BeforeBoard::tip(m.axis);
    const double back = m.axis == 2 ? 0 : -0.9;
    g.setPen(QPen(kQuiet, 1.5, Qt::DashLine));
    g.drawLine(scene.on(tip), scene.on({back * tip[0], back * tip[1], back * tip[2]}));
    const double high = QFontMetricsF(font).height();
    const QPointF at = scene.on(tip) + (m.axis == 1 ? QPointF(11, 0.3 * high) : QPointF(-7, 0));
    g.setFont(font), g.setPen(kWords);
    g.drawText(QRectF(at.x() - 7, at.y() - high / 2, 14, high), Qt::AlignCenter, QString(QChar("xyz"[letter])));
  }
  if (less_far) draw_too_far(g, along);
  if (m.turning && m.axis != 2) draw_to_and_fro(g, along);
  scene.draw_camera(g, m.axis == 0 ? scene.stand.towards(0, m.share) : m.axis == 1 ? scene.stand.towards(m.share, 0) : rig::Stand::tilted(m.share), along(m.share));
  if (m.turning && m.axis == 2) draw_to_and_fro(g, [&](double u) { return scene.on(BeforeBoard::over(u)); });
}

// The camera is pushed along its own axes, one after the other, and turned in between.
void draw_push(QPainter& g, const BeforeBoard& scene, const QFont& font, const Moment& m) {
  if (!m.push) return draw_turn(g, scene, font, m, -1);
  V moved{};
  moved[static_cast<std::size_t>(m.axis)] = scene.stand.push * m.share;
  scene.draw_camera(g, rig::about(0, 0), scene.on({moved[0], moved[1], BeforeBoard::kFar}), moved);
  draw_to_and_fro(g, [&](double u) { return scene.on(BeforeBoard::beside(m.axis, u)); });
}
const QString kCircle = "circle on the board", kNext = "then the next", kKeepTurning = "keep turning";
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
    else if (w.turn = t.turn[static_cast<std::size_t>(t.next)]; w.turn != engine::RigTurn::Unknown) w.does = ask == Ask::TurnLessFar && w.turn != engine::RigTurn::SidewaysTilt ? Does::LessFar : Does::Turn;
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
  for (const QString& words : {name(engine::RigTurn::Nod), name(engine::RigTurn::LeftRight), name(engine::RigTurn::SidewaysTilt), kCircle, kNext, kKeepTurning, about(1),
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

void TurnPicture::set_place(const engine::GuidePlace& p) {
  place_ = p;
  update();
}

double TurnPicture::seconds() const {
  if (what_.does == Does::Nothing) return kToAndFro;
  if (what_.does == Does::BoardInMiddle) return rig::GuideMove::seconds(kRounds, 1);
  double all = 0;
  for (const Part& p : parts_of(what_)) all += p.all();
  return all;
}

void TurnPicture::show_at(double phase) {
  phase_ = phase - std::floor(phase);
  update();
}

QString TurnPicture::now() const {
  if (what_.does == Does::Nothing) return {};
  const Moment m = moment(what_, phase_);
  switch (what_.does) {
    case Does::Nothing: break;
    case Does::Turn:
    case Does::LessFar: return name(what_.turn);
    case Does::Faster: return about(what_.axis);
    case Does::BoardInMiddle: return guide_move(phase_).circling ? kCircle : name(engine::RigTurn::SidewaysTilt);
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
  const Moment m = moment(what_, phase_);
  QFont bold = font();
  bold.setBold(true);
  const double line = QFontMetricsF(bold).height();
  g.setFont(bold);
  g.setPen(m.turning ? kOrange : kWords);
  g.drawText(QRectF(0, height() - line - 1, width(), line), Qt::AlignCenter, now());
  g.setPen(kOrange);  // how far and how fast alone are not understood
  if (what_.does == Does::LessFar) g.drawText(QRectF(4, 0, width() - 8, line), Qt::AlignLeft | Qt::AlignVCenter, "less far");
  if (what_.does == Does::Faster) g.drawText(QRectF(0, 0, width() - 4, line), Qt::AlignRight | Qt::AlignVCenter, "faster");
  const QRectF room(0, 0, width(), height() - line);
  if (what_.axes_only) return draw_axes_turn(g, room, font(), m.axis, m);
  const bool less_far = what_.does == Does::LessFar;
  const BeforeBoard scene(room, place_, what_.does == Does::Push, less_far ? m.axis : -1);
  scene.draw_board(g);
  if (what_.does == Does::BoardInMiddle) draw_circle_on_board(g, scene, guide_move(phase_));
  else if (what_.does == Does::Push) draw_push(g, scene, font(), m);
  else draw_turn(g, scene, font(), m, what_.letter[static_cast<std::size_t>(m.axis)], less_far);
}

}  // namespace mscal::gui
