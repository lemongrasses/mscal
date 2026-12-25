// How to collect with an IMU, as a moving picture before it begins (docs/direction.md, rule 2): the whole movement once, calmly. It shows
// an example and measures nothing. Which way the IMU lies on the rig is not known, so no axis has a letter here.

#include <QFontMetricsF>
#include <QHideEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QShowEvent>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "gui.hpp"
#include "rig_drawing.hpp"

namespace mscal::gui {

namespace {
using rig::V;
constexpr int kFrameMs = 80;  // 12 pictures a second, as the other moving pictures
constexpr double kEachAxis = 2.8;  // seconds
const QColor kOrange("#f29900"), kWords("#e8eaed"), kQuiet("#9aa0a6"), kDark("#202124");

double eased(double u) { return u = std::clamp(u, 0.0, 1.0), u * u * (3 - 2 * u); }

// Before the board, the guide's movement: round and round, tilted with a push, and the same again the other way round.
constexpr int kRounds = 3, kTilts = 2;
double each_way() { return rig::GuideMove::seconds(kRounds, kTilts); }
rig::GuideMove before_board(double phase) {
  const double t = 2 * each_way() * phase;
  return rig::GuideMove::at(std::fmod(t, each_way()), kRounds, kTilts, t < each_way() ? 1 : -1);
}

// Between walls.
struct Moment {
  int axis = 0;       // y is the LiDAR's own up and down
  double angle = 0;   // share of the swing, -1 to 1
  bool turning = false;
};

// There, stop, back beyond the middle, stop, back to the middle, about one axis after the other.
Moment between_walls(double phase) {
  const int n = std::min(2, static_cast<int>(phase * 3));
  const double t = (phase * 3 - n) * kEachAxis;
  const int axis = n == 0 ? 1 : n == 1 ? 0 : 2;
  if (t < 0.5) return {axis, eased(t / 0.5), true};
  if (t < 1.0) return {axis, 1, false};
  if (t < 1.7) return {axis, 1 - 2 * eased((t - 1.0) / 0.7), true};
  if (t < 2.2) return {axis, -1, false};
  if (t < 2.7) return {axis, -1 + eased((t - 2.2) / 0.5), true};
  return {axis, 0, false};
}

// All of `points` in `room`, as large as it goes.
rig::Place fitted(const rig::Eye& eye, const std::vector<V>& points, const QRectF& room, double& scale) {
  double x0 = std::numeric_limits<double>::max(), y0 = x0, x1 = -x0, y1 = -x0;
  for (const V& p : points) {
    const double x = rig::dot(p, eye.right), y = rig::dot(p, eye.down);
    x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
  }
  scale = std::max(1.0, std::min(room.width() / (x1 - x0), room.height() / (y1 - y0)));
  const QPointF middle((x0 + x1) / 2, (y0 + y1) / 2);
  return [eye, k = scale, c = room.center(), middle](const V& p) { return c + k * (QPointF(rig::dot(p, eye.right), rig::dot(p, eye.down)) - middle); };
}

// The board stands, and so does whoever holds the camera: turned on the spot, its view's middle draws a circle, and all of the board stays in what it sees. Then it
// tilts sideways and is pushed towards the board and back. `place`: where that is, for the camera and the board in use; without one it is the guide's example, and no
// distance is written.
void draw_before_board(QPainter& g, const QRectF& room, const rig::GuideMove& now, const BoardLook& board, const std::optional<engine::GuidePlace>& place, const QFont& type) {
  constexpr double kFar = 6.5, kWide = 1.45, kHigh = 1.05, kFloor = 2.5, kGround = kFloor + 0.1;
  // The board that is set, as large as it fits into one of kWide x kHigh to each side.
  const double unit = std::min(kWide / (board.wide() / 2 + board.margin()), kHigh / (board.high() / 2 + board.margin()));
  const rig::Stand stand(place.value_or(engine::GuidePlace{}), unit * board.wide() / 2, unit * board.high() / 2);
  const rig::Eye eye = rig::from_behind(35 * M_PI / 180, 13 * M_PI / 180);
  const auto corners = [&](const rig::GuideMove& m) {  // of what it sees on the board's plane
    const rig::Turn turned = stand.turned(m);
    std::vector<V> c;
    for (const auto& [x, y] : {std::pair(-1, -1), std::pair(1, -1), std::pair(1, 1), std::pair(-1, 1)}) {
      const V ray = turned({x * stand.sees_x / stand.far, y * stand.sees_y / stand.far, 1});
      const double t = (stand.far - stand.push * m.push) / ray[2];
      c.push_back({t * ray[0], t * ray[1], kFar});
    }
    return c;
  };
  std::vector<V> all{{0, kGround, kFar - 0.9}, {-0.8, kGround, kFar}, {0.8, kGround, kFar}};  // all that is ever drawn, so that nothing jumps
  const auto keep = [&](const rig::GuideMove& m) {
    for (const V& p : corners(m)) all.push_back(p);
  };
  for (int quarter = 0; quarter < 4; ++quarter) keep({.out = 1, .way = quarter * M_PI / 2});
  for (const double s : {-1.0, 1.0}) {
    keep({.circling = false, .tilt = s, .push = -1});
    for (int corner = 0; corner < 4; ++corner) all.push_back({corner & 1 ? 0.9 : -0.9, corner & 2 ? 0.7 : -0.7, s * (0.4 + stand.push)});
  }
  // How far away, along the floor. In a low window only the words say it.
  QFont bold = type;
  bold.setBold(true);
  const QFontMetricsF letters(bold);
  const QString distance = place && room.height() > 8 * letters.height() ? metres(place->distance_m) : QString();
  double scale = 1;
  if (!distance.isEmpty()) all.push_back({0, kGround, 0});
  auto on = fitted(eye, all, room, scale);
  const auto written = [&] {  // under the middle of the line
    const QPointF from = on({0, kGround, 0}), to = on({0, kGround, kFar}), way = (to - from) / std::hypot(to.x() - from.x(), to.y() - from.y());
    const double w = letters.horizontalAdvance(distance) + 4, h = letters.height();
    const QPointF c = (from + to) / 2 + QPointF(-way.y(), way.x()) * (3 + (h * std::abs(way.x()) + w * std::abs(way.y())) / 2);
    return QRectF(c.x() - w / 2, c.y() - h / 2, w, h);
  };
  if (!distance.isEmpty()) on = fitted(eye, all, room.adjusted(0, 0, 0, -std::max(0.0, written().bottom() - room.bottom())), scale);
  const rig::Turn turned = stand.turned(now);
  const auto camera = [&](const V& p) { return on({p[0], p[1], p[2] + stand.push * now.push}); };
  // What the camera sees, where the board stands: its ground behind the board, its edge in front.
  QPolygonF seen;
  for (const V& p : corners(now)) seen << on(p);
  g.setPen(Qt::NoPen), g.setBrush(QColor(242, 153, 0, 26));
  g.drawPolygon(seen);
  g.setPen(QPen(kQuiet, std::max(2.0, 0.09 * scale), Qt::SolidLine, Qt::RoundCap));  // what holds the board
  g.drawLine(on({0, 0, kFar}), on({0, kFloor, kFar}));
  for (const V& foot : {V{-0.8, kGround, kFar}, V{0.8, kGround, kFar}, V{0, kGround, kFar - 0.9}}) g.drawLine(on({0, kFloor - 0.3, kFar}), on(foot));
  board.draw(g, [&](double x, double y) { return on({unit * x, unit * y, kFar}); }, false);
  g.setPen(QPen(kOrange, 2)), g.setBrush(Qt::NoBrush);
  g.drawPolygon(seen);
  if (!distance.isEmpty()) {
    const QPointF from = on({0, kGround, 0}), to = on({0, kGround, kFar}), way = (to - from) / std::hypot(to.x() - from.x(), to.y() - from.y()), across(-6 * way.y(), 6 * way.x());
    g.setPen(QPen(kWords, 1.6, Qt::SolidLine, Qt::FlatCap));
    g.drawLine(from, to), g.drawLine(from - across, from + across), g.drawLine(to - across, to + across);
    g.setFont(bold), g.drawText(written(), Qt::AlignCenter, distance);
    g.setPen(QPen(kQuiet, 1.2, Qt::DotLine)), g.drawLine(on({0, 0.5, 0}), from);  // down from the camera
  }
  const QPointF lens = camera(turned({0, 0, 1})), aim = on({stand.circle * now.x(), stand.circle * now.y(), kFar});
  g.setPen(QPen(QColor(242, 153, 0, 130), 1.2, Qt::DashLine));
  for (const auto& p : seen) g.drawLine(lens, p);
  const double pen = std::clamp(0.055 * scale, 1.2, 2.5);
  if (now.circling) rig::draw_circle(g, [&](double x, double y) { return on({stand.circle * x, stand.circle * y, kFar}); }, now, pen);
  g.setPen(QPen(kOrange, pen, Qt::DashLine));
  g.drawLine(lens, aim);
  g.setPen(QPen(kDark, 0.6 * pen)), g.setBrush(kOrange);
  g.drawEllipse(aim, 2.4 * pen, 2.4 * pen);
  rig::draw_camera(g, camera, eye, turned);
}

// Between walls: the LiDAR's rays meet them, elsewhere with every turn.
void draw_between_walls(QPainter& g, const QRectF& room, const Moment& now) {
  constexpr double kBack = 3, kLeft = -3, kRight = 2.6, kFront = -2.2, kTop = -1.9, kFloor = 1.5;  // of the room; two of its walls are drawn
  constexpr double kBoxL = 0.5, kBoxR = 1.9, kBoxF = 1.9, kBoxT = 0.1, kSwing = 22 * M_PI / 180;      // of a box in it
  const rig::Eye eye = rig::from_behind(42 * M_PI / 180, 26 * M_PI / 180);
  double scale = 1;
  const auto on = fitted(eye, {{kLeft, kTop, kBack}, {kRight, kTop, kBack}, {kLeft, kTop, kFront}, {kLeft, kFloor, kFront}, {kRight, kFloor, kFront}, {kRight, kFloor, kBack}}, room, scale);
  const auto wall = [&](const std::array<V, 4>& c, const char* colour) {
    QPolygonF p;
    for (const V& v : c) p << on(v);
    g.setPen(QPen(kDark, 1.2)), g.setBrush(QColor(colour)), g.drawPolygon(p);
  };
  wall({V{kLeft, kFloor, kFront}, V{kRight, kFloor, kFront}, V{kRight, kFloor, kBack}, V{kLeft, kFloor, kBack}}, "#3c4043");
  wall({V{kLeft, kTop, kFront}, V{kLeft, kTop, kBack}, V{kLeft, kFloor, kBack}, V{kLeft, kFloor, kFront}}, "#4d5156");
  wall({V{kLeft, kTop, kBack}, V{kRight, kTop, kBack}, V{kRight, kFloor, kBack}, V{kLeft, kFloor, kBack}}, "#5f6368");
  wall({V{kBoxL, kBoxT, kBoxF}, V{kBoxR, kBoxT, kBoxF}, V{kBoxR, kBoxT, kBack}, V{kBoxL, kBoxT, kBack}}, "#80868b");
  wall({V{kBoxR, kBoxT, kBoxF}, V{kBoxR, kBoxT, kBack}, V{kBoxR, kFloor, kBack}, V{kBoxR, kFloor, kBoxF}}, "#4d5156");
  wall({V{kBoxL, kBoxT, kBoxF}, V{kBoxR, kBoxT, kBoxF}, V{kBoxR, kFloor, kBoxF}, V{kBoxL, kFloor, kBoxF}}, "#6d7278");

  const double angle = kSwing * now.angle;
  g.setPen(Qt::NoPen), g.setBrush(kOrange);
  const double dot = std::max(1.2, 0.035 * scale);
  for (const double up : {-9.0, 0.0, 9.0}) {
    for (int i = 0; i < 96; ++i) {
      const double a = 2 * M_PI * i / 96, e = up * M_PI / 180;
      const V ray = rig::turned({std::cos(a) * std::cos(e), std::sin(e), std::sin(a) * std::cos(e)}, now.axis, angle);
      double t = std::numeric_limits<double>::max();
      const auto meets = [&](std::size_t k, double plane, const V& low, const V& high) {
        if (std::abs(ray[k]) < 1e-9) return;
        const double d = plane / ray[k];
        if (d <= 0 || d >= t) return;
        for (std::size_t j = 0; j < 3; ++j) {
          if (j != k && (d * ray[j] < low[j] || d * ray[j] > high[j])) return;
        }
        t = d;
      };
      const V low{kLeft, kTop, kFront}, high{kRight, kFloor, kBack};
      meets(2, kBack, low, high), meets(0, kLeft, low, high), meets(1, kFloor, low, high);
      meets(2, kBoxF, {kBoxL, kBoxT, 0}, {kBoxR, kFloor, 0}), meets(1, kBoxT, {kBoxL, 0, kBoxF}, {kBoxR, 0, kBack});
      if (t < 1e6) g.drawEllipse(on({t * ray[0], t * ray[1], t * ray[2]}), dot, dot);
    }
  }
  // The LiDAR on a grip.
  const auto at = [&](double x, double y, double z) { return on(rig::turned({x, y, z}, now.axis, angle)); };
  g.setPen(QPen(kQuiet, std::max(3.0, 0.2 * scale), Qt::SolidLine, Qt::RoundCap));
  g.drawLine(at(0, 0.4, 0), at(0, 1.2, 0));
  const auto ring = [&](double y) {
    QPolygonF p;
    for (int i = 0; i < 28; ++i) p << at(0.55 * std::cos(2 * M_PI * i / 28), y, 0.55 * std::sin(2 * M_PI * i / 28));
    return p;
  };
  const auto body = [&](double y0, double y1, const char* colour) {
    const QPolygonF a = ring(y0), b = ring(y1);
    QPainterPath side;  // one shape: drawn one by one, the parts would show their seams
    side.setFillRule(Qt::WindingFill);
    const auto add = [&](QPolygonF q) {
      double area = 0;  // all the same way round, or two that lie on each other would leave a hole
      for (int k = 0; k < q.size(); ++k) area += q[k].x() * q[(k + 1) % q.size()].y() - q[(k + 1) % q.size()].x() * q[k].y();
      if (area < 0) std::reverse(q.begin(), q.end());
      side.addPolygon(q), side.closeSubpath();
    };
    for (int i = 0; i < 28; ++i) add(QVector<QPointF>{a[i], a[(i + 1) % 28], b[(i + 1) % 28], b[i]});
    add(b);
    g.fillPath(side, QColor(colour));
  };
  body(-0.4, 0.4, "#9aa0a6"), body(-0.14, 0.14, "#202124");  // the dark band is its window
  g.setPen(QPen(kDark, 1.2)), g.setBrush(QColor("#f1f3f4"));
  g.drawPolygon(ring(-0.4));
}

// The board as a short exposure shows it, and as a long one does while the rig turns: smeared, and crossed out.
void draw_boards(QPainter& g, const QRectF& room) {
  const double wide = std::min(room.width() / 2.4, room.height() / 0.75), high = 0.7 * wide, smear = 0.2 * wide;
  const auto board = [&](QPainter& on, const QRectF& at) {
    on.setPen(Qt::NoPen), on.setBrush(Qt::white), on.drawRect(at);
    on.setBrush(kDark);
    constexpr int kAcross = 6, kDown = 4;
    const double cell = 0.88 * at.width() / kAcross, x0 = at.center().x() - kAcross * cell / 2, y0 = at.center().y() - kDown * cell / 2;
    for (int r = 0; r < kDown; ++r) {
      for (int c = r % 2; c < kAcross; c += 2) on.drawRect(QRectF(x0 + c * cell, y0 + r * cell, cell, cell));
    }
  };
  const QRectF sharp(room.left(), room.center().y() - high / 2, wide, high), second = sharp.translated(1.28 * wide, 0);
  constexpr int kMoments = 13;
  const double scale = g.device()->devicePixelRatioF();
  for (int i = 0; i < kMoments; ++i) {  // the mean of all of them, each with its ground
    QPixmap moment((room.size() * scale).toSize());
    moment.setDevicePixelRatio(scale), moment.fill(kDark);
    QPainter m(&moment);
    m.setRenderHint(QPainter::Antialiasing);
    m.translate(-room.topLeft());
    board(m, sharp), board(m, second.translated((i / (kMoments - 1.0) - 0.5) * smear, 0));
    m.end();
    g.setOpacity(1.0 / (i + 1)), g.drawPixmap(room.topLeft(), moment);
  }
  g.setOpacity(1);
  const QPointF c = second.bottomRight() - QPointF(0.1 * wide, 0.14 * wide);
  const double k = 0.11 * wide;
  for (const bool edge : {true, false}) {
    g.setPen(QPen(edge ? kDark : kOrange, (edge ? 0.12 : 0.06) * wide, Qt::SolidLine, Qt::RoundCap));
    g.drawLine(c + QPointF(-k, -k), c + QPointF(k, k)), g.drawLine(c + QPointF(-k, k), c + QPointF(k, -k));
  }
}
}  // namespace

bool as_big_as_the_board(const engine::GuidePlace& p) {
  const double by = 2 * p.circle_m / std::sqrt(p.board_m[0] * p.board_m[1]);
  return by > 0.75 && by < 1.35;
}

RigTour::RigTour(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_OpaquePaintEvent);  // what lies under it is not painted again
  timer_.setInterval(kFrameMs);
  connect(&timer_, &QTimer::timeout, this, [this] { show_at(phase_ + kFrameMs / (1000 * (lidar_ ? 3 * kEachAxis : 2 * each_way()))); });
}

void RigTour::set_board(const BoardLook& b) {
  board_ = b;
  update();
}

void RigTour::set_place(const std::optional<engine::GuidePlace>& p) {
  place_ = p;
  update();
}

void RigTour::show_tour(bool lidar, const QString& words, const QString& exposure) {
  if (lidar != lidar_) phase_ = 0;
  lidar_ = lidar, words_ = words, exposure_ = exposure;
  update();
}

void RigTour::show_at(double phase) {
  phase_ = phase - std::floor(phase);
  update();
}

// What is done at this moment.
QString RigTour::now() const {
  if (lidar_) return between_walls(phase_).turning ? "turn" : "stop";
  if (!before_board(phase_).circling) return "tilt sideways, push forward and back";
  return as_big_as_the_board(place_.value_or(engine::GuidePlace{})) ? "draw a circle as big as the board" : "draw a circle on the board";
}

// The boards give way before the type gets small, and the movement keeps more than half of the height.
RigTour::Places RigTour::places() const {
  const double wide = width() - 32.0;
  Places p;
  for (const bool drawn : {true, false}) {
    if (drawn && exposure_.isEmpty()) continue;
    for (const double size : {1.4, 1.2, 1.0, 0.9}) {
      if (drawn && size < 1.0) break;
      p.type = font(), p.type.setPointSizeF(font().pointSizeF() * size);
      const QFontMetricsF m(p.type);
      const auto need = [&](const QString& text, double room, int flags) {
        return text.isEmpty() ? QRectF() : m.boundingRect(QRectF(0, 0, room, 10000), flags | Qt::TextWordWrap, text);
      };
      const double boards = drawn ? 7.2 * m.height() : 0, gap = exposure_.isEmpty() ? 0 : 0.35 * m.height();
      const QRectF above = need(words_, wide, Qt::AlignCenter);
      const QRectF beside = need(exposure_, wide - (drawn ? boards + 14 : 0), drawn ? Qt::AlignLeft : Qt::AlignHCenter);
      const double row = std::max(beside.height() + 2, drawn ? 2.6 * m.height() : 0), high = above.height() + 2 + (exposure_.isEmpty() ? 0 : gap + row);
      p.fit = high <= 0.6 * height() && above.width() <= wide + 0.5 && beside.width() <= wide - (drawn ? boards + 14 : 0) + 0.5;
      const double top = height() - std::min(high, 0.6 * height()) - 8;
      p.words = QRectF(16, top, wide, above.height() + 2);
      const double y = p.words.bottom() + gap, left = drawn ? 16 + (wide - boards - 14 - beside.width()) / 2 : 16;
      p.boards = drawn ? QRectF(left, y, boards, row) : QRectF();
      p.exposure = exposure_.isEmpty() ? QRectF() : drawn ? QRectF(left + boards + 14, y, beside.width() + 2, row) : QRectF(16, y, wide, row);
      if (p.fit && high <= 0.42 * height()) return p;
    }
  }
  return p;
}

bool RigTour::words_fit() const { return places().fit; }

void RigTour::showEvent(QShowEvent* e) {
  QWidget::showEvent(e);
  timer_.start();
}

void RigTour::hideEvent(QHideEvent* e) {
  QWidget::hideEvent(e);
  timer_.stop();
}

void RigTour::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), kDark);
  g.setRenderHint(QPainter::Antialiasing);
  const Places at = places();
  const QRectF words = at.words;
  QFont f = at.type;
  g.setFont(f), g.setPen(kWords);
  g.drawText(words, Qt::AlignCenter | Qt::TextWordWrap, words_);
  if (!exposure_.isEmpty()) g.drawText(at.exposure, (at.boards.isEmpty() ? Qt::AlignCenter : Qt::AlignLeft | Qt::AlignVCenter) | Qt::TextWordWrap, exposure_);
  if (!at.boards.isEmpty()) {
    const QSize size = (at.boards.size() * devicePixelRatioF()).toSize();
    if (boards_.size() != size) {
      boards_ = QPixmap(size);
      boards_.setDevicePixelRatio(devicePixelRatioF()), boards_.fill(kDark);
      QPainter b(&boards_);
      b.setRenderHint(QPainter::Antialiasing);
      draw_boards(b, QRectF(QPointF(0, 0), at.boards.size()));
    }
    g.drawPixmap(at.boards.topLeft(), boards_);
  }
  f.setBold(true);
  const double line = QFontMetricsF(f).height();
  g.setFont(f), g.setPen(lidar_ && !between_walls(phase_).turning ? kWords : kOrange);
  g.drawText(QRectF(0, words.top() - line - 6, width(), line), Qt::AlignCenter, now());
  QRectF room(16, 10, width() - 32.0, words.top() - line - 6 - 18);
  if (!lidar_ && !board_.count().isEmpty()) {  // which board it is, above all that moves
    board_.draw_caption(g, {room.center().x(), room.top() + line}, room.width(), at.type);
    room.setTop(room.top() + line + 6);
  }
  if (room.height() < 40) return;  // too low for a drawing: the words are there
  lidar_ ? draw_between_walls(g, room, between_walls(phase_)) : draw_before_board(g, room, before_board(phase_), board_, place_, at.type);
}

}  // namespace mscal::gui
