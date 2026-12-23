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

#include "gui.hpp"
#include "rig_drawing.hpp"

namespace mscal::gui {

namespace {
using rig::V;
constexpr int kFrameMs = 80;  // 12 pictures a second, as the other moving pictures
constexpr double kEachAxis = 2.8;  // seconds
const QColor kOrange("#f29900"), kWords("#e8eaed"), kQuiet("#9aa0a6"), kDark("#202124");

double eased(double u) { return u = std::clamp(u, 0.0, 1.0), u * u * (3 - 2 * u); }

struct Moment {
  int axis = 0;       // of the camera's axes; for the LiDAR y is its own up and down
  double angle = 0;   // share of the swing, -1 to 1
  bool turning = false;
};

// Camera: to and fro without a stop. LiDAR: there, stop, back beyond the middle, stop, back to the middle.
Moment moment(bool lidar, double phase) {
  const double at = phase * 3;
  const int n = std::min(2, static_cast<int>(at));
  const double t = (at - n) * kEachAxis;
  if (!lidar) return {n, std::sin(2 * M_PI * std::clamp(t / (kEachAxis - 0.3), 0.0, 1.0)), t < kEachAxis - 0.3};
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

// The board stands; the camera turns in front of it, and the board stays in what the camera sees.
void draw_before_board(QPainter& g, const QRectF& room, const Moment& now) {
  constexpr double kFar = 4.2, kWide = 1.45, kHigh = 1.05, kSwing = 12 * M_PI / 180, kFloor = 2.5;
  const double sees_x = std::tan(37 * M_PI / 180), sees_y = std::tan(30 * M_PI / 180);
  const rig::Eye eye = rig::from_behind(48 * M_PI / 180, 16 * M_PI / 180);
  double scale = 1;
  const auto on = fitted(eye, {{-1.4, 1, -0.8}, {-1.4, -1, -0.8}, {-4.4, -3.6, kFar}, {4.4, -3.6, kFar}, {4.4, 3.4, kFar}, {-4.4, 3.4, kFar}}, room, scale);
  const auto quad = [&](double xa, double ya, double xb, double yb) {
    return QPolygonF(QVector<QPointF>{on({xa, ya, kFar}), on({xb, ya, kFar}), on({xb, yb, kFar}), on({xa, yb, kFar})});
  };
  // What the camera sees, where the board stands: its ground behind the board, its edge in front.
  const double angle = kSwing * now.angle;
  QPolygonF seen;
  for (const auto& [x, y] : {std::pair(-1, -1), std::pair(1, -1), std::pair(1, 1), std::pair(-1, 1)}) {
    const V ray = rig::turned({x * sees_x, y * sees_y, 1}, now.axis, angle);
    seen << on({kFar * ray[0] / ray[2], kFar * ray[1] / ray[2], kFar});
  }
  g.setPen(Qt::NoPen), g.setBrush(QColor(242, 153, 0, 26));
  g.drawPolygon(seen);
  g.setPen(QPen(kQuiet, std::max(2.0, 0.09 * scale), Qt::SolidLine, Qt::RoundCap));  // what holds the board
  g.drawLine(on({0, kHigh, kFar}), on({0, kFloor, kFar}));
  for (const V& foot : {V{-0.8, kFloor + 0.1, kFar}, V{0.8, kFloor + 0.1, kFar}, V{0, kFloor + 0.1, kFar - 0.9}}) g.drawLine(on({0, kFloor - 0.3, kFar}), on(foot));
  g.setPen(QPen(kDark, 1)), g.setBrush(Qt::white);
  g.drawPolygon(quad(-kWide, -kHigh, kWide, kHigh));
  g.setPen(Qt::NoPen), g.setBrush(kDark);
  constexpr int kAcross = 6, kDown = 4;
  const double cell = 1.68 * kWide / kAcross;
  for (int r = 0; r < kDown; ++r) {
    for (int c = r % 2; c < kAcross; c += 2) {
      const double x = (c - kAcross / 2.0) * cell, y = (r - kDown / 2.0) * cell;
      g.drawPolygon(quad(x, y, x + cell, y + cell));
    }
  }
  g.setPen(QPen(kOrange, 2)), g.setBrush(Qt::NoBrush);
  g.drawPolygon(seen);
  const QPointF lens = on(rig::turned({0, 0, 1}, now.axis, angle));
  g.setPen(QPen(QColor(242, 153, 0, 130), 1.2, Qt::DashLine));
  for (const auto& p : seen) g.drawLine(lens, p);
  rig::draw_camera(g, on, eye, now.axis, angle);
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

RigTour::RigTour(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_OpaquePaintEvent);  // what lies under it is not painted again
  timer_.setInterval(kFrameMs);
  connect(&timer_, &QTimer::timeout, this, [this] { show_at(phase_ + kFrameMs / (1000 * 3 * kEachAxis)); });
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
  const Moment m = moment(lidar_, phase_);
  if (lidar_) return m.turning ? "turn" : "stop";
  return TurnPicture::name(m.axis == 0 ? engine::RigTurn::Nod : m.axis == 1 ? engine::RigTurn::LeftRight : engine::RigTurn::SidewaysTilt);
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
  const Moment m = moment(lidar_, phase_);
  g.setFont(f), g.setPen(lidar_ && !m.turning ? kWords : kOrange);
  g.drawText(QRectF(0, words.top() - line - 6, width(), line), Qt::AlignCenter, now());
  const QRectF room(16, 10, width() - 32.0, words.top() - line - 6 - 18);
  if (room.height() < 40) return;  // too low for a drawing: the words are there
  lidar_ ? draw_between_walls(g, room, m) : draw_before_board(g, room, m);
}

}  // namespace mscal::gui
