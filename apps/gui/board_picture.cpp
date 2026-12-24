// The small moving picture of what to do with the board (docs/direction.md, rule 2). It draws what the engine named and decides
// nothing: the frame is the camera's picture, and the board moves in it as it should be seen there.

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
using engine::Ask;
constexpr int kFrameMs = 80;  // 12 pictures a second, as the turning picture
constexpr double kMove = 0.9, kHold = 0.8;  // seconds; a calm example

// Where the board is: its middle in shares of the frame, its width as a share of the frame's, and how it is turned [degrees].
struct Pose {
  double x = 0.5, y = 0.5, size = 0.42, yaw = 0, pitch = 0;
};
struct Step {
  Pose to;
  bool still = true;  // to be held there
};
constexpr double kTilt = 38;                    // inside the 20 to 40 degrees the sentence asks for
constexpr double kBoardHigh = 0.75, kFrame = 4.0 / 3;  // height of the largest board by its width; width of the frame by its height

// The board with its paper, as large as it fits into one of 1 x kBoardHigh: so a high or a flat one stays in the picture wherever this one does.
struct Shape {
  double wide = 1, high = kBoardHigh, unit = 1;  // `unit`: the side of a square or tag
  explicit Shape(const BoardLook& b) {
    const double w = b.wide() + 2 * b.margin(), h = b.high() + 2 * b.margin();
    unit = std::min(1 / w, kBoardHigh / h), wide = unit * w, high = unit * h;
  }
};

Pose in_corner(int q, const Shape& b, double size = 0.42) {
  const double w = size * b.wide / 2 + 0.01, h = size * b.high * kFrame / 2 + 0.01;
  return {q == 1 || q == 2 ? 1 - w : w, q >= 2 ? 1 - h : h, size};
}
Pose tilted(Pose p, double yaw, double pitch) { return p.yaw = yaw, p.pitch = pitch, p; }
// Tilted, the near side is higher: a little further in, so that the whole board stays in the picture.
Pose tilted_in_corner(int q, const Shape& b) {
  Pose p = in_corner(q, b);
  p.y += (q >= 2 ? -1 : 1) * 0.065;
  return tilted(p, kTilt, 0);
}

Pose at_side(engine::Side s, const Shape& b) {
  const Pose left = in_corner(0, b), right = in_corner(2, b);
  switch (s) {
    case engine::Side::Left: return {left.x, 0.5};
    case engine::Side::Right: return {right.x, 0.5};
    case engine::Side::Top: return {0.5, left.y};
    case engine::Side::Bottom: return {0.5, right.y};
  }
  return {};
}

std::vector<Step> steps_for(const engine::Instruction& i, bool tour, const Shape& b) {
  const Pose middle;
  if (tour) {
    return {{middle}, {in_corner(0, b)}, {in_corner(1, b)}, {in_corner(2, b)}, {in_corner(3, b)}, {{0.5, 0.5, 0.86}}, {{0.5, 0.5, 0.24}},
            {tilted(middle, kTilt, 0)}, {tilted(middle, 0, kTilt)}};
  }
  const Pose corner = in_corner(i.corner.value_or(0), b);
  switch (i.ask) {
    case Ask::ShowBoard: return {{{1.02, 0.62}, false}, {middle}};  // from half outside the picture
    case Ask::Closer: return {{{0.5, 0.5, 0.3}, false}, {{0.5, 0.5, 0.86}}};
    case Ask::ToSide: return i.side ? std::vector<Step>{{middle, false}, {at_side(*i.side, b)}} : std::vector<Step>{};
    case Ask::TiltMore: return {{middle, false}, {tilted(middle, kTilt, 0)}, {middle, false}, {tilted(middle, 0, kTilt)}};
    case Ask::IntoCorner:
    case Ask::IntoCornerToo: return {{middle, false}, {corner}};
    case Ask::CornerOnceMore: return {{middle, false}, {tilted_in_corner(i.corner.value_or(0), b)}};
    case Ask::FurtherInCorner: {
      Pose near = corner;
      near.x += (0.5 - near.x) * 0.35, near.y += (0.5 - near.y) * 0.35;
      return {{near, false}, {tilted_in_corner(i.corner.value_or(0), b)}};
    }
    case Ask::TiltHere: return {{middle, false}, {tilted(middle, kTilt, 0)}, {middle, false}, {tilted(middle, 0, kTilt)}};
    // An example of other places, near and far: which ones are still open is hatched in the live picture.
    case Ask::MorePlaces: return {{in_corner(0, b)}, {{0.68, 0.5, 0.6}}, {{0.36, 0.7, 0.3}}, {{0.5, 0.3, 0.42}}};
    default: return {};
  }
}
}  // namespace

bool BoardPicture::draws(const engine::Instruction& i) { return !steps_for(i, false, Shape(BoardLook())).empty(); }

// Read from two metres with the board in the hands: it has to say what to do by itself.
QString BoardPicture::caption(const engine::Instruction& i) {
  const char* corners[4] = {"top left", "top right", "bottom right", "bottom left"};
  const char* sides[4] = {"far left", "far right", "top", "bottom"};  // engine::Side
  const QString corner = corners[i.corner.value_or(0) & 3];
  switch (i.ask) {
    case Ask::ShowBoard: return "Show the whole board and hold it still";
    case Ask::Closer: return "Bring the board closer, until it nearly fills the picture";
    case Ask::ToSide: return i.side ? QString("Move the board to the %1 of the picture").arg(sides[static_cast<int>(*i.side)]) : QString();
    case Ask::TiltMore: return "Tilt the board more: left side away, then the top\n20 to 40 degrees";
    case Ask::IntoCorner:
    case Ask::IntoCornerToo: return "Bring the board into the " + corner + " corner";
    case Ask::CornerOnceMore: return "Once more into the " + corner + " corner, with the board tilted";
    case Ask::FurtherInCorner: return QString("%1 % further into the %2 corner, with the board tilted").arg(i.percent).arg(corner);
    case Ask::TiltHere: return "This one is taken: tilt the board another way";
    case Ask::MorePlaces: return "Keep going: show the board in a few more places";
    default: return {};
  }
}

BoardPicture::BoardPicture(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_OpaquePaintEvent);  // what lies under it is not painted again
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  timer_.setInterval(kFrameMs);
  connect(&timer_, &QTimer::timeout, this, [this] { show_at(phase_ + kFrameMs / (1000 * seconds())); });
}

void BoardPicture::set_board(const BoardLook& b) {
  board_ = b;
  update();
}

void BoardPicture::show_instruction(const engine::Instruction& i) {
  const bool same = !tour_ && i.ask == ask_.ask && i.corner == ask_.corner && i.side == ask_.side;
  tour_ = false, ask_ = i;
  if (!same) phase_ = 0;  // else the movement goes on
  update();
}

void BoardPicture::show_tour(const QString& words) {
  if (!tour_) phase_ = 0;
  tour_ = true, words_ = words;
  update();
}

double BoardPicture::seconds() const {
  return std::max<double>(1, static_cast<double>(steps_for(ask_, tour_, Shape(board_)).size())) * (kMove + kHold);
}

void BoardPicture::show_at(double phase) {
  phase_ = phase - std::floor(phase);
  update();
}

QFont BoardPicture::words_font() const {
  QFont f = font();
  if (tour_) f.setPointSizeF(f.pointSizeF() * 1.4);  // it stands by itself in a large field
  else f.setBold(true);
  return f;
}

bool BoardPicture::beside() const { return !tour_ && height() < 6.5 * QFontMetricsF(words_font()).height(); }

QRectF BoardPicture::frame_at() const {
  if (beside()) {
    const double high = std::min(height() - 12.0, 0.42 * width() / kFrame);
    return {8, (height() - high) / 2, high * kFrame, high};
  }
  const double room = height() - words_at().height() - 16, high = std::max(10.0, std::min(room, (width() - 24) / kFrame));
  return {(width() - high * kFrame) / 2, 8 + (room - high) / 2, high * kFrame, high};
}

QRectF BoardPicture::words_at() const {
  if (beside()) {
    const double left = frame_at().right() + 12;
    return {left, 4, width() - left - 8, height() - 8.0};
  }
  // Two lines, so that the drawing keeps its size from one instruction to the next; a third where the panel is narrow.
  const QFontMetricsF type(words_font());
  const double wide = width() - 16.0;
  const double need = type.boundingRect(QRectF(0, 0, wide, 1000), Qt::AlignCenter | Qt::TextWordWrap, tour_ ? words_ : caption(ask_)).height();
  const double high = std::max(type.height() * 2.2, std::min(need + 2, height() * 0.45));
  return {8, height() - high - 2, wide, high};
}

bool BoardPicture::words_fit() const {
  const QRectF at = words_at(), need = QFontMetricsF(words_font()).boundingRect(at, Qt::AlignCenter | Qt::TextWordWrap, tour_ ? words_ : caption(ask_));
  return need.width() <= at.width() + 0.5 && need.height() <= at.height() + 0.5;
}

bool BoardPicture::all_words_fit(const QSize& size, const QFont& type) {
  BoardPicture p;
  p.setFont(type), p.resize(size);
  for (int a = 0; a <= static_cast<int>(Ask::CameraFirst); ++a) {
    for (int k = 0; k < 4; ++k) {  // the corners, and the sides
      p.ask_ = {static_cast<Ask>(a), k, static_cast<engine::Side>(k)}, p.ask_.percent = 88;
      if (draws(p.ask_) && !p.words_fit()) return false;
    }
  }
  return true;
}

void BoardPicture::showEvent(QShowEvent* e) {
  QWidget::showEvent(e);
  timer_.start();
}

void BoardPicture::hideEvent(QHideEvent* e) {
  QWidget::hideEvent(e);
  timer_.stop();
}

void BoardPicture::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), QColor("#202124"));
  const Shape shape(board_);
  const auto steps = steps_for(ask_, tour_, shape);
  if (steps.empty()) return;
  g.setRenderHint(QPainter::Antialiasing);
  const QColor orange("#f29900"), words("#e8eaed");
  g.setFont(words_font());
  g.setPen(tour_ ? words : orange);
  g.drawText(words_at(), Qt::AlignCenter | Qt::TextWordWrap, tour_ ? words_ : caption(ask_));

  // The frame: the camera's picture.
  const QRectF frame = frame_at();
  g.fillRect(frame, QColor("#5f6368"));

  // Which step, and how far into it.
  const double at = phase_ * static_cast<double>(steps.size());
  const auto n = std::min(static_cast<std::size_t>(at), steps.size() - 1);
  const double t = (at - static_cast<double>(n)) * (kMove + kHold);
  const Pose& from = steps[(n + steps.size() - 1) % steps.size()].to;
  const Pose& to = steps[n].to;
  const double u = std::clamp(t / kMove, 0.0, 1.0), s = u * u * (3 - 2 * u);
  const auto mix = [&](double a, double b) { return a + s * (b - a); };
  const Pose now{mix(from.x, to.x), mix(from.y, to.y), mix(from.size, to.size), mix(from.yaw, to.yaw), mix(from.pitch, to.pitch)};
  const bool held = t > kMove && steps[n].still;

  // A point of the board, from its middle, by the width of the largest one, as the camera sees it.
  const auto on = [&](const Pose& p, double x, double y) {
    const double a = p.yaw * M_PI / 180, b = p.pitch * M_PI / 180;
    const double z = -x * std::sin(a) - y * std::sin(b);  // positive: away. The left side and the top go away
    const double k = p.size * frame.width() / (1 + 0.7 * z);
    return QPointF(frame.left() + p.x * frame.width() + k * x * std::cos(a), frame.top() + p.y * frame.height() + k * y * std::cos(b));
  };
  const auto quad = [&](const Pose& p, double x0, double y0, double x1, double y1) {
    return QPolygonF(QVector<QPointF>{on(p, x0, y0), on(p, x1, y0), on(p, x1, y1), on(p, x0, y1)});
  };
  const double half = shape.high / 2, side = shape.wide / 2;
  g.save();
  g.setClipRect(frame);
  if (ask_.ask == Ask::TiltHere && !tour_) {  // the one that is taken already stays behind it
    g.setPen(QPen(words, 2, Qt::DashLine)), g.setBrush(Qt::NoBrush);
    g.drawPolygon(quad({}, -side - 0.03, -half - 0.03, side + 0.03, half + 0.03));
  }
  const Pose& goal = steps.back().to;  // where it is to go, and an arrow from where it was to there when it goes to another place
  const bool going = !tour_ && (ask_.corner || ask_.ask == Ask::ToSide || ask_.ask == Ask::Closer) && !held;
  if (going) g.setPen(QPen(orange, 2.5, Qt::DashLine)), g.setBrush(Qt::NoBrush), g.drawPolygon(quad(goal, -side, -half, side, half));
  board_.draw(g, [&](double x, double y) { return on(now, shape.unit * x, shape.unit * y); }, false);
  // Where it is to be held the outline is whole. No green and no tick: those say that something was taken, and here nothing was.
  if (held) g.setPen(QPen(orange, 4, Qt::SolidLine, Qt::SquareCap, Qt::MiterJoin)), g.setBrush(Qt::NoBrush), g.drawPolygon(quad(now, -side, -half, side, half));
  if (going && ask_.ask != Ask::Closer) {
    const Pose& start = steps.front().to;
    const QPointF a(frame.left() + start.x * frame.width(), frame.top() + start.y * frame.height()), b(frame.left() + goal.x * frame.width(), frame.top() + goal.y * frame.height());
    QPointF way = b - a;
    way /= std::max(1e-6, std::hypot(way.x(), way.y()));
    const QPointF across(-way.y(), way.x());
    const double w = std::max(4.0, frame.height() / 28);
    // One shape with a dark edge: it has to be seen on the board's squares too.
    g.setPen(QPen(QColor("#202124"), 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)), g.setBrush(orange);
    const QPointF neck = b - 3.2 * w * way;
    g.drawPolygon(QPolygonF(QVector<QPointF>{a + 0.5 * w * across, neck + 0.5 * w * across, neck + 1.6 * w * across, b, neck - 1.6 * w * across, neck - 0.5 * w * across, a - 0.5 * w * across}));
  }
  g.restore();
  // Before the first picture is taken: which board is looked for. A checkerboard with another count is rarely found, however it is held.
  if (tour_ || ask_.ask == Ask::ShowBoard) {
    QFont type = tour_ ? words_font() : font();
    if (!tour_) type.setPointSizeF(0.8 * type.pointSizeF());
    board_.draw_caption(g, {frame.center().x(), frame.bottom() - 4}, frame.width() - 8, type);
  }

  g.setBrush(Qt::NoBrush), g.setPen(QPen(QColor("#9aa0a6"), 1.5));
  g.drawRect(frame);
}

}  // namespace mscal::gui
