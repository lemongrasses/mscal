// What the simple page draws (docs/direction.md): the picture with the map over it, and the bars. Both show the numbers of
// the engine's verdict as they are; nothing is decided here.

#include <QFontMetricsF>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

#include "gui.hpp"
#include "look.hpp"
#include "rig_drawing.hpp"

namespace mscal::gui {

namespace {
const QString kTurnsTitle = "Turning about the IMU's axes";
constexpr double kTurnsHeight = 120;  // the turning guide, under the picture: it must not hide the board

QString turns_foot(const engine::CollectTurns& t, QColor& ink) {
  const char* names[3] = {"x", "y", "z"};
  ink = QColor("#e8eaed");
  if (t.next >= 0) return ink = QColor("#f29900"), QString("turn back and forth about %1").arg(names[t.next]);
  if (t.one_at_a_time) return ink = QColor("#f29900"), QString("one axis at a time");
  if (t.apart_ok && t.ok[0] && t.ok[1] && t.ok[2]) return "✓ every axis turned";
  return {};
}

double turns_width(const QFont& f, const engine::CollectTurns& t, bool pictured) {
  QFont bold = f;
  bold.setBold(true);
  QColor ink;
  return 1.9 * kTurnsHeight + std::max(QFontMetricsF(f).horizontalAdvance(kTurnsTitle), QFontMetricsF(bold).horizontalAdvance(turns_foot(t, ink))) + 24 +
         (pictured ? TurnPicture::width_for(f) : 0);
}

// How wide a sign is, by the height of the word beside it.
double width_of(CollectView::Sign s) { return s == CollectView::Sign::None ? 0 : s == CollectView::Sign::TooNear ? 2.1 : 1.35; }

// In white on the badge's colour, told apart by its shape: read from two metres beside the word.
void draw_sign(QPainter& g, const QRectF& r, CollectView::Sign sign, const QColor& ground) {
  using Sign = CollectView::Sign;
  const double w = std::max(2.0, r.height() / 8);
  const QPen line(Qt::white, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  const auto squares = [&](const QRectF& b) {
    g.setPen(Qt::NoPen), g.setBrush(Qt::white);
    for (int k = 0; k < 6; ++k) {
      if ((k / 3 + k % 3) % 2 == 0) g.drawRect(QRectF(b.left() + (k % 3) * b.width() / 3, b.top() + (k / 3) * b.height() / 2, b.width() / 3, b.height() / 2));
    }
  };
  const QRectF board = r.adjusted(w / 2, w / 2, -w / 2, -w / 2);
  g.save();
  g.setPen(line), g.setBrush(Qt::NoBrush);
  switch (sign) {
    case Sign::None: break;
    case Sign::Board:
      g.drawRect(board);
      squares(board.adjusted(w, w, -w, -w));
      break;
    case Sign::PartOfBoard: {  // cut off; what is missing dotted
      const double cut = board.left() + 0.58 * board.width();
      g.save(), g.setClipRect(QRectF(r.topLeft(), QPointF(cut, r.bottom()))), squares(board.adjusted(w, w, -w, -w)), g.restore();
      g.setPen(QPen(Qt::white, w, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin)), g.setBrush(Qt::NoBrush);
      g.drawPolyline(QPolygonF(QVector<QPointF>{{cut, board.top()}, board.topLeft(), board.bottomLeft(), {cut, board.bottom()}}));
      QPen dots(Qt::white, w, Qt::CustomDashLine, Qt::FlatCap);
      dots.setDashPattern({1, 1});
      g.setPen(dots);
      g.drawPolyline(QPolygonF(QVector<QPointF>{{cut + w, board.top()}, board.topRight(), board.bottomRight(), {cut + w, board.bottom()}}));
      break;
    }
    case Sign::TooNear: {  // from the side: the camera, and away from the board
      const double h = r.height(), y = r.center().y(), x = r.left(), end = r.right();
      g.setPen(Qt::NoPen), g.setBrush(Qt::white);
      g.drawRect(QRectF(end - 0.16 * h, r.top(), 0.16 * h, h));
      g.drawRect(QRectF(x, y - 0.24 * h, 0.42 * h, 0.48 * h));
      g.drawPolygon(QPolygonF(QVector<QPointF>{{x + 0.42 * h, y - 0.08 * h}, {x + 0.6 * h, y - 0.2 * h}, {x + 0.6 * h, y + 0.2 * h}, {x + 0.42 * h, y + 0.08 * h}}));
      g.drawPolygon(QPolygonF(QVector<QPointF>{{x + 0.74 * h, y}, {x + 1.16 * h, y - 0.26 * h}, {x + 1.16 * h, y + 0.26 * h}}));
      g.setPen(QPen(Qt::white, w, Qt::SolidLine, Qt::FlatCap)), g.drawLine(QPointF(x + 1.1 * h, y), QPointF(end - 0.3 * h, y));
      break;
    }
    case Sign::NoBoard:  // its outline only, struck through
      g.drawRect(board);
      g.setPen(QPen(ground, 3 * w, Qt::SolidLine, Qt::FlatCap)), g.drawLine(r.bottomLeft(), r.topRight());
      g.setPen(line), g.drawLine(r.bottomLeft(), r.topRight());
      break;
    case Sign::HoldStill:  // as the pause of a player
      g.setPen(Qt::NoPen), g.setBrush(Qt::white);
      for (const double x : {0.28, 0.56}) g.drawRect(QRectF(r.left() + x * r.width(), r.top(), 0.16 * r.width(), r.height()));
      break;
    case Sign::TiltDifferently: {  // the board leaning back, its top away, and the way it is turned
      const double x = r.left(), y = r.top(), W = r.width(), H = r.height();
      const auto on_board = [&](double u, double v) { return QPointF(x + W * (0.35 + (u - 0.5) * (0.4 + 0.3 * v)), y + H * (0.08 + 0.84 * v)); };
      const auto part = [&](double u0, double v0, double u1, double v1) {
        return QPolygonF(QVector<QPointF>{on_board(u0, v0), on_board(u1, v0), on_board(u1, v1), on_board(u0, v1)});
      };
      g.drawPolygon(part(0, 0, 1, 1));
      g.setPen(Qt::NoPen), g.setBrush(Qt::white);
      for (int k = 0; k < 6; k += 2) g.drawPolygon(part((k % 3) / 3.0, (k / 3) / 2.0, (k % 3 + 1) / 3.0, (k / 3 + 1) / 2.0));
      g.drawPolygon(QPolygonF(QVector<QPointF>{{x + 0.76 * W, y + 0.62 * H}, {x + 1.06 * W, y + 0.62 * H}, {x + 0.88 * W, y + H}}));
      QPainterPath way;
      way.moveTo(x + 0.68 * W, y + 0.08 * H);
      way.quadTo(x + 0.93 * W, y + 0.14 * H, x + 0.91 * W, y + 0.66 * H);
      g.setPen(QPen(Qt::white, 1.2 * w, Qt::SolidLine, Qt::FlatCap)), g.setBrush(Qt::NoBrush);
      g.drawPath(way);
      break;
    }
  }
  g.restore();
}
}  // namespace

QString metres(double m) { return QString("%1 m").arg(m, 0, 'f', 1); }

// ================================================================ view

CollectView::CollectView(QWidget* parent) : QWidget(parent), device_(new TurnPicture(this)), tour_(new BoardPicture(this)), rig_tour_(new RigTour(this)) {
  device_->hide(), end_tour();
  setMinimumSize(360, kLeastHeight);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

int CollectView::turns_height() { return static_cast<int>(kTurnsHeight) + 8; }

void CollectView::show_tour(engine::CollectKind kind, const QString& words, const QString& exposure) {
  end_tour();
  QWidget* shown = rig_tour_;
  if (engine::uses_imu(kind)) rig_tour_->show_tour(engine::uses_lidar(kind), words, exposure);
  else shown = tour_, tour_->show_tour(words);
  shown->setToolTip(text_), shown->setGeometry(rect()), shown->show();
}

void CollectView::set_place(const std::optional<engine::GuidePlace>& p) {
  place_ = p;
  rig_tour_->set_place(p), device_->set_place(p.value_or(engine::GuidePlace{}));
  update();
}

void CollectView::end_tour() { tour_->hide(), rig_tour_->hide(); }

void CollectView::set_text(const QString& text) {
  end_tour();
  text_ = text;
  image_ = {};
  map_ = {};
  turns_.reset();
  badge_.clear();
  place_device();
  update();
}

void CollectView::set_map(const engine::CollectMap& m) {
  map_ = m;
  place_device();
  update();
}

void CollectView::set_preview(engine::CollectPreview p, const QString& badge, const QColor& color, Sign sign, Edges edges) {
  p_ = std::move(p);
  image_ = QImage(p_.gray.data(), p_.width, p_.height, p_.width, QImage::Format_Grayscale8).copy();
  badge_ = badge, color_ = color, sign_ = sign, edges_ = edges;
  end_tour();
  place_device();
  update();
}

void CollectView::settle(const engine::CollectMap& m) {
  badge_.clear(), sign_ = Sign::None, edges_ = Edges::Unmarked, light_.reset();
  p_.detected = false;
  set_map(m);
}

void CollectView::set_turns(const std::optional<engine::CollectTurns>& t, engine::Ask ask, engine::CollectKind kind, engine::Missing short_of) {
  turns_ = t;
  device_->show_what(t ? TurnPicture::what(*t, ask, kind, short_of) : TurnPicture::What{});
  place_device();
  update();
}

void CollectView::resizeEvent(QResizeEvent* e) {
  QWidget::resizeEvent(e);
  tour_->setGeometry(rect()), rig_tour_->setGeometry(rect());
  place_device();
}

double CollectView::legend() const {
  return map_.width > 0 || !badge_.isEmpty() ? 40 : 0;
}

QRectF CollectView::picture_at() const {
  const double W = image_.isNull() ? map_.width : p_.width, H = image_.isNull() ? map_.height : p_.height;
  if (W <= 0 || H <= 0) return {};
  const double strip = turns_ ? kTurnsHeight + 8 : 0;
  const double k = std::min(width() / W, (height() - legend() - strip) / H);
  return {(width() - k * W) / 2, (height() - legend() - strip - k * H) / 2, k * W, k * H};
}

QRectF CollectView::turns_at() const {
  if (turns_only_) return {4, 4, width() - 8.0, kTurnsHeight};
  const QRectF at = picture_at();
  const double w = std::min(width() - 8.0, std::max(at.width(), turns_width(font(), *turns_, pictured())));
  return {std::clamp(at.left(), 4.0, width() - 4.0 - w), at.bottom() + 8, w, kTurnsHeight};
}

void CollectView::place_device() {
  const bool shown = pictured() && (turns_only_ || !picture_at().isEmpty());
  if (shown) {
    const QRectF panel = turns_at();
    device_->setGeometry(QRectF(panel.right() - TurnPicture::width_for(font()) - 6, panel.top() + 3, TurnPicture::width_for(font()), panel.height() - 6).toRect());
  }
  device_->setVisible(shown);
}

// The IMU's three axes, drawn as a box seen from above at an angle, each with a ring that fills as the turning about it
// does. The axes are the IMU's own: which way they lie on the rig is not known, so no direction is claimed, only "back and
// forth about this one".
void CollectView::draw_turns(QPainter& g, const QRectF& panel) const {
  const auto& t = *turns_;
  const char* names[3] = {"x", "y", "z"};
  QColor ink;
  const QString foot = turns_foot(t, ink);
  g.save();
  g.setPen(Qt::NoPen);
  g.setBrush(QColor("#2d2e31"));
  g.drawRoundedRect(panel, 10, 10);
  // The drawing on the left, the words on its right.
  const double h = panel.height();
  const double L = 0.36 * h;
  const QPointF o(panel.left() + 0.95 * h, panel.top() + 0.62 * h);
  const auto project = [&](const std::array<double, 3>& p) { return o + L * rig::from_above(p); };
  QFont f = font();
  for (int a = 0; a < 3; ++a) {
    const bool next = t.next == a;
    // Only the axis asked for is strong orange; another one not yet turned enough is quieter.
    const QColor ring_ink = t.ok[a] ? QColor("#34a853") : next ? QColor("#f29900") : QColor(242, 153, 0, 110);
    std::array<double, 3> tip{};
    tip[a] = 1.0;
    g.setPen(QPen(next ? QColor("#f29900") : QColor("#9aa0a6"), next ? 4 : 2));
    g.drawLine(o, project(tip));
    // The ring around the axis, in the plane of the other two.
    const int b = (a + 1) % 3, c = (a + 2) % 3;
    const auto ring = [&](double from, double to) {
      QPainterPath path;
      for (int i = 0; i <= 48; ++i) {
        const double u = from + (to - from) * i / 48;
        std::array<double, 3> p{};
        p[a] = 0.72, p[b] = 0.32 * std::cos(u), p[c] = 0.32 * std::sin(u);
        i == 0 ? path.moveTo(project(p)) : path.lineTo(project(p));
      }
      return path;
    };
    g.setBrush(Qt::NoBrush);
    g.setPen(QPen(QColor(255, 255, 255, 50), next ? 6 : 5, Qt::SolidLine, Qt::RoundCap));
    g.drawPath(ring(0, 2 * M_PI));
    if (t.share[a] > 0) {
      g.setPen(QPen(ring_ink, next ? 6 : 5, Qt::SolidLine, Qt::RoundCap));
      g.drawPath(ring(0, 2 * M_PI * std::clamp(t.share[a], 0.0, 1.0)));
    }
    std::array<double, 3> label{};
    label[a] = 1.12;
    QFont lf = f;
    lf.setBold(true);
    g.setFont(lf);
    g.setPen(next ? QColor("#f29900") : QColor("#e8eaed"));
    const QString text = QString(names[a]) + (t.ok[a] ? " ✓" : next ? " ⟲⟳" : "");
    // Written away from the drawing: x to the left of its tip, y to the right, z above.
    const QPointF tip_at = project(label);
    const double tw = QFontMetricsF(lf).horizontalAdvance(text) + 6, th = QFontMetricsF(lf).height();
    const QRectF box = a == 0   ? QRectF(tip_at.x() - tw, tip_at.y() - th / 2, tw, th)
                       : a == 1 ? QRectF(tip_at.x(), tip_at.y() - th / 2, tw, th)
                                : QRectF(tip_at.x() - tw / 2, tip_at.y() - th, tw, th);
    g.drawText(box, Qt::AlignCenter, text);
  }
  const QRectF words(panel.left() + 1.9 * h, panel.top() + 8, panel.width() - 1.9 * h - 12 - (device_->isHidden() ? 0 : device_->width()), h - 16);
  g.setFont(f);
  g.setPen(QColor("#bdc1c6"));
  if (g.fontMetrics().horizontalAdvance(kTurnsTitle) <= words.width()) g.drawText(words, Qt::AlignTop | Qt::AlignLeft, kTurnsTitle);  // else a narrow window: not half of it
  QFont ff = f;
  ff.setBold(true);
  g.setFont(ff);
  g.setPen(ink);
  g.drawText(words, Qt::AlignVCenter | Qt::AlignLeft | Qt::TextWordWrap, foot);
  g.restore();
}

void CollectView::draw_map(QPainter& g, const QRectF& at) const {
  const double k = at.width() / map_.width;
  const auto place = [&](double x, double y) { return at.topLeft() + k * QPointF(x, y); };
  g.save();
  g.setClipRect(at);
  if (map_.area_px > 0) {  // a result: covered, less sure, not checked, as circles (docs/direction.md)
    const auto disc = [&](double radius) {
      QPainterPath p;
      if (radius > 0) p.addEllipse(place(map_.centre_x, map_.centre_y), k * radius, k * radius);
      return p;
    };
    QPainterPath all;
    all.addRect(at);
    g.fillPath(disc(map_.reached_px), QColor(52, 168, 83, 60));
    const QPainterPath unsure = disc(map_.area_px) - disc(map_.reached_px);
    g.fillPath(unsure, QColor(242, 153, 0, 60));
    g.fillPath(unsure, QBrush(QColor(255, 255, 255, 130), Qt::BDiagPattern));
    g.fillPath(all - disc(std::max(map_.area_px, map_.reached_px)), QColor(32, 33, 36, 210));
  }
  // Places without the board are hatched; the covered ones are clear. No meaning by colour alone.
  const double w = at.width() / std::max(1, map_.columns), h = at.height() / std::max(1, map_.rows);
  for (std::size_t i = 0; i < map_.cells.size(); ++i) {
    const auto c = static_cast<int>(i) % map_.columns, r = static_cast<int>(i) / map_.columns;
    const QRectF cell(at.left() + c * w, at.top() + r * h, w, h);
    if (map_.cells[i].covered || !map_.cells[i].counted) continue;
    g.fillRect(cell, QColor(32, 33, 36, 120));
    g.fillRect(cell, QBrush(QColor(255, 255, 255, 70), Qt::BDiagPattern));
  }
  // The circle to reach, and the one reached: they meet when the bar "Corners" is full.
  const auto circle = [&](double radius, const QPen& pen) {
    if (radius <= 0) return;
    g.setBrush(Qt::NoBrush);
    g.setPen(QPen(QColor(0, 0, 0, 140), pen.widthF() + 3));
    g.drawEllipse(place(map_.centre_x, map_.centre_y), k * radius, k * radius);
    g.setPen(pen);
    g.drawEllipse(place(map_.centre_x, map_.centre_y), k * radius, k * radius);
  };
  circle(map_.needed_px, QPen(Qt::white, 3, Qt::DashLine));
  circle(map_.reached_px, QPen(QColor("#34a853"), 4));
  if (map_.go_to) {
    const double size = 0.07 * at.height();
    QPointF to = place((*map_.go_to)[0], (*map_.go_to)[1]);
    to.setX(std::clamp(to.x(), at.left() + 1.3 * size, at.right() - 1.3 * size));
    to.setY(std::clamp(to.y(), at.top() + 1.3 * size, at.bottom() - 1.3 * size));
    QPointF way = to - at.center();
    way /= std::max(1.0, std::hypot(way.x(), way.y()));
    const QPointF side(-way.y(), way.x()), from = to - 4.2 * size * way, tip = to - 1.2 * size * way;
    g.setPen(Qt::NoPen);
    g.setBrush(QColor("#f29900"));
    const double b = 0.28 * size;
    g.setPen(QPen(QColor(32, 33, 36), 2));
    g.drawPolygon(QPolygonF(QVector<QPointF>{from + b * side, tip - size * way + b * side, tip - size * way + 2.4 * b * side, tip,
                            tip - size * way - 2.4 * b * side, tip - size * way - b * side, from - b * side}));
    g.setBrush(Qt::NoBrush);
    g.setPen(QPen(QColor(32, 33, 36), 9));
    g.drawEllipse(to, size, size);
    g.setPen(QPen(QColor("#f29900"), 5));
    g.drawEllipse(to, size, size);
  }
  g.restore();
}

// Too near: four corners in the middle of the picture, as far apart as the board's would be from where the guide's circle has room, with that distance; and arrows into
// them. The board is larger than that until whoever holds the camera has stepped back.
void CollectView::draw_right_size(QPainter& g, const QRectF& at) const {
  if (sign_ != Sign::TooNear || !place_) return;
  double wide = place_->board_share[0] * at.width(), high = place_->board_share[1] * at.height();
  if (std::log(wide / high) * std::log(p_.board.wide * at.width() / (p_.board.high * at.height())) < -0.02) std::swap(wide, high);  // it stands on its side
  const QPointF c = at.center();
  const double pen = std::max(3.0, 0.012 * at.height()), arm = 0.22 * std::min(wide, high), arrow = std::max(14.0, 0.055 * at.height());
  const QColor orange("#f29900"), dark(32, 33, 36, 190);
  g.save();
  g.setClipRect(at);
  for (const bool edge : {true, false}) {
    const QColor& ink = edge ? dark : orange;
    const double more = edge ? 3 : 0;
    for (const auto& [sx, sy] : {std::pair(-1, -1), std::pair(1, -1), std::pair(1, 1), std::pair(-1, 1)}) {
      const QPointF corner = c + QPointF(sx * wide / 2, sy * high / 2), way = QPointF(-sx, -sy) * M_SQRT1_2, side(-way.y(), way.x());
      g.setPen(QPen(ink, pen + more, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin)), g.setBrush(Qt::NoBrush);
      g.drawPolyline(QPolygonF(QVector<QPointF>{corner - QPointF(sx * arm, 0), corner, corner - QPointF(0, sy * arm)}));
      const QPointF tip = corner - (1.2 * pen - more / 2) * way;
      const double head = arrow + more;
      g.setPen(QPen(ink, 0.32 * arrow + more, Qt::SolidLine, Qt::FlatCap)), g.drawLine(tip - 1.9 * arrow * way, tip - 0.8 * head * way);
      g.setPen(Qt::NoPen), g.setBrush(ink);
      g.drawPolygon(QPolygonF(QVector<QPointF>{tip, tip - head * way + 0.62 * head * side, tip - head * way - 0.62 * head * side}));
    }
  }
  QFont f = font();
  f.setBold(true), f.setPointSizeF(f.pointSizeF() * 1.4);
  const QString far = metres(place_->distance_m);
  QRectF ground(0, 0, QFontMetricsF(f).horizontalAdvance(far) + 14, QFontMetricsF(f).height() + 2);
  ground.moveCenter(c + QPointF(0, high / 2));
  g.setPen(Qt::NoPen), g.setBrush(QColor(32, 33, 36, 230)), g.drawRoundedRect(ground, 5, 5);
  g.setFont(f), g.setPen(Qt::white), g.drawText(ground, Qt::AlignCenter, far);
  g.restore();
}

// Where the board goes on beyond the picture: arrows out over that edge, as on the signs of a sharp bend. A thin line with one arrow at first,
// a band of them once too little of the board is left.
void CollectView::draw_edges(QPainter& g, const QRectF& at) const {
  if (edges_ == Edges::Unmarked || !p_.board.over_an_edge()) return;
  const bool over = edges_ == Edges::Over;
  const QColor orange("#f29900"), dark("#202124");
  const double band = std::clamp(0.06 * at.height(), 16.0, 40.0), h = 0.6 * band, thin = std::max(3.0, 0.16 * band);
  g.save();
  g.setClipRect(at);
  g.setBrush(Qt::NoBrush);
  for (std::size_t k = 0; k < 4; ++k) {
    if (!p_.board.beyond[k]) continue;
    g.save();
    // Every edge as if it were the upper one: x along it, y into the picture.
    const double length = k < 2 ? at.height() : at.width(), room = length - 2 * band;  // where two bands meet there is no arrow
    g.translate(k == 0 ? at.bottomLeft() : k == 1 ? at.topRight() : k == 2 ? at.topLeft() : at.bottomRight());
    g.rotate(k == 0 ? -90 : k == 1 ? 90 : k == 2 ? 0 : 180);
    g.fillRect(QRectF(0, 0, length, over ? band : thin), orange);
    const auto arrow = [&](const QPointF& c, const QColor& ink, double wide) {
      g.setPen(QPen(ink, wide, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
      g.drawPolyline(QPolygonF(QVector<QPointF>{c + QPointF(-h, 0.42 * h), c + QPointF(0, -0.42 * h), c + QPointF(h, 0.42 * h)}));
    };
    if (over) {
      const int n = std::max(3, static_cast<int>(room / (3.4 * band)) | 1);
      for (int i = 0; i < n; ++i) arrow({band + (i + 0.5) * room / n, 0.5 * band}, dark, 0.42 * h);
    } else {
      const QPointF middle(length / 2, thin + 0.62 * band);
      arrow(middle, dark, 0.42 * h + 4), arrow(middle, orange, 0.42 * h);
    }
    g.restore();
  }
  g.restore();
}

QFont CollectView::type_of_text(QRect& at) const {
  at = rect().adjusted(40, 20, -40, -20);
  QFont f = font();
  for (const double size : {1.4, 1.2, 1.0, 0.9}) {
    f.setPointSizeF(font().pointSizeF() * size);
    if (at.contains(QFontMetrics(f).boundingRect(at, Qt::AlignCenter | Qt::TextWordWrap, text_))) break;
  }
  return f;
}

bool CollectView::text_fits() const {
  QRect at;
  const QFont f = type_of_text(at);
  return text_.isEmpty() || at.contains(QFontMetrics(f).boundingRect(at, Qt::AlignCenter | Qt::TextWordWrap, text_));
}

void CollectView::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), QColor("#202124"));
  g.setRenderHint(QPainter::Antialiasing);
  g.setRenderHint(QPainter::SmoothPixmapTransform);
  QFont f = font();
  const bool mapped = map_.width > 0 && map_.height > 0;
  if (turns_only_) {
    if (turns_) draw_turns(g, turns_at());
    return;
  }
  if (image_.isNull() && !mapped) {
    QRect words;
    g.setFont(type_of_text(words));
    g.setPen(QColor("#e8eaed"));
    g.drawText(words, Qt::AlignCenter | Qt::TextWordWrap, text_);
    return;
  }
  // A line below the picture says what is drawn, and what was seen in it: over the picture it would hide a place.
  const double legend = this->legend();
  g.setFont(f);
  const QRectF at = picture_at();
  const double k = at.width() / (image_.isNull() ? map_.width : p_.width);
  const double below = turns_ ? turns_at().bottom() : at.bottom();  // where the line under the picture begins
  if (image_.isNull()) g.fillRect(at, QColor("#5f6368"));
  else g.drawImage(at, image_);
  if (mapped) draw_map(g, at);
  g.setBrush(Qt::NoBrush);
  g.setPen(QPen(QColor("#34a853"), 2));
  if (!image_.isNull() && p_.detected) {
    for (const auto& c : p_.corners) g.drawEllipse(at.topLeft() + k * QPointF(c[0], c[1]), 3.5, 3.5);
  }
  if (!image_.isNull()) draw_right_size(g, at), draw_edges(g, at);
  QRectF badge;  // under the picture, at the right
  QFont bf = f;
  bf.setBold(true);
  bf.setPointSizeF(f.pointSizeF() * 1.2);
  const auto by = [](Sign sign) { return sign == Sign::None ? 0 : width_of(sign) + 0.3; };  // the sign and the gap to the word, by the height of the word
  const auto wide = [&](const QString& words, Sign sign) { return QFontMetricsF(bf).boundingRect(words).width() + 24 + by(sign) * QFontMetricsF(bf).height(); };
  const double longest = wide("only part of the board read", Sign::PartOfBoard);
  if (!badge_.isEmpty()) {
    g.setFont(bf);
    if (const double all = wide(badge_, sign_); all > at.width() - 8) bf.setPointSizeF(bf.pointSizeF() * (at.width() - 8) / all), g.setFont(bf);  // a long one in a narrow window
    const double word = g.fontMetrics().height(), sign = by(sign_) * word;
    const QRectF box = QRectF(g.fontMetrics().boundingRect(badge_)).adjusted(0, 0, 24 + sign, 8);
    badge = QRectF(at.right() - box.width() - 4, below + (legend - box.height()) / 2, box.width(), box.height());
    g.setPen(Qt::NoPen);
    g.setBrush(color_);
    g.drawRoundedRect(badge, 6, 6);
    g.setPen(Qt::white);
    g.drawText(badge.adjusted(sign, 0, 0, 0), Qt::AlignCenter, badge_);
    if (sign > 0) draw_sign(g, QRectF(badge.left() + 10, badge.center().y() - 0.48 * word, width_of(sign_) * word, 0.96 * word), sign_, color_);
  }
  if (turns_) draw_turns(g, turns_at());
  double free = std::max(turns_ ? turns_at().left() : at.left(), 12.0);  // the left end of what is free on that line
  if (light_ && legend > 0) {  // as if the longest badge stood there: so it stays as it is while they change
    const double end = draw_light(g, free, std::min(badge.isNull() ? at.right() : badge.left(), at.right() - longest) - 16, below + legend / 2);
    if (end > free) free = end + 22;
  }
  if (mapped) {
    g.setFont(f);
    const double y = below + legend / 2;
    double x = free;
    const double end = badge.isNull() ? at.right() : badge.left() - 12;
    const auto entry = [&](const QString& text, const std::function<void(const QRectF&)>& sign) {
      const double w = g.fontMetrics().horizontalAdvance(text);
      if (x + 32 + w > end) return;  // a narrow window: what does not fit is left out, never drawn under the badge
      sign(QRectF(x, y - 8, 26, 16));
      g.setPen(QColor("#e8eaed"));
      g.drawText(QRectF(x + 32, y - legend / 2, w + 4, legend), Qt::AlignVCenter | Qt::AlignLeft, text);
      x += 32 + w + 22;
    };
    const auto patch = [&](const QRectF& r, const QColor& c, bool hatched) {
      g.fillRect(r, c);
      if (hatched) g.fillRect(r, QBrush(QColor(255, 255, 255, 170), Qt::BDiagPattern));
      g.setBrush(Qt::NoBrush);  // the outline only: the brush may still be the badge's
      g.setPen(QPen(QColor("#9aa0a6"), 1)), g.drawRect(r);
    };
    const bool result = map_.area_px > 0;
    if (result) {
      entry("covered by pictures", [&](const QRectF& r) { patch(r, QColor("#4f8a60"), false); });
      if (map_.area_px > map_.reached_px) entry("less sure: no pictures", [&](const QRectF& r) { patch(r, QColor("#8a6f45"), true); });
      const double far = std::hypot(std::max(map_.centre_x, map_.width - map_.centre_x), std::max(map_.centre_y, map_.height - map_.centre_y));
      if (std::max(map_.area_px, map_.reached_px) < far - 1) entry("not checked", [&](const QRectF& r) { patch(r, QColor("#202124"), false); });
    } else {
      entry("board not shown here yet", [&](const QRectF& r) { patch(r, QColor("#5f6368"), true); });
    }
    const auto line = [&](const QRectF& r, const QPen& pen) { g.setPen(pen), g.drawLine(QPointF(r.left(), y), QPointF(r.right(), y)); };
    if (!result) entry("reached", [&](const QRectF& r) { line(r, QPen(QColor("#34a853"), 4)); });
    if (map_.needed_px > 0) entry("to reach", [&](const QRectF& r) { line(r, QPen(Qt::white, 3, Qt::DashLine)); });
  }
}

// ================================================================ bars

// A bar with the limit marked on it: at its end where full is the goal, before it for an error.
class CollectMeter : public QWidget {
 public:
  explicit CollectMeter(QWidget* parent = nullptr) : QWidget(parent) { setMinimumWidth(kLeast), setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed); }
  void set(const engine::CollectBar& b) {
    b_ = b;
    update();
  }
  static constexpr int kLeast = 60;
  QSize sizeHint() const override { return {kLeast, std::max(16, fontMetrics().height() * 9 / 10)}; }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter g(this);
    g.setRenderHint(QPainter::Antialiasing);
    g.setPen(Qt::NoPen);
    const BarInk ink;
    const double h = height() - 2;
    const QRectF all(0, 1, width(), h);
    QPainterPath round;
    round.addRoundedRect(all, h / 2, h / 2);
    g.setClipPath(round);
    g.fillRect(all, ink.track);
    // Full is where the mark begins, so that it never covers the little that is missing.
    const double mark = std::min(width() * b_.limit_at - 1.5, width() - 3.0), full = b_.limit_at < 1 ? width() : mark;
    g.fillRect(QRectF(0, 1, full * std::clamp(b_.progress, 0.0, 1.0), h), b_.ok ? ink.met : b_.required ? ink.open : ink.advisory);
    g.setClipping(false);
    g.setBrush(Qt::NoBrush), g.setPen(QPen(ink.edge, 1));  // so that its end is seen
    g.drawRoundedRect(all.adjusted(0.5, 0.5, -0.5, -0.5), h / 2, h / 2);
    g.setPen(Qt::NoPen);
    g.setBrush(ink.limit);
    g.drawRect(QRectF(mark, 0, 3, height()));
  }

 private:
  engine::CollectBar b_;
};

CollectBars::CollectBars(const QString& title, const QString& prefix, bool judged, QWidget* parent)
    : QWidget(parent), prefix_(prefix), judged_(judged), title_(new QPushButton) {
  rows_at_ = new QVBoxLayout(this);
  rows_at_->setContentsMargins(0, 0, 0, 0);
  title_->setObjectName(prefix + "title");
  title_->setFlat(true);
  set_role(title_, "fold");
  connect(title_, &QPushButton::clicked, this, [this] { set_folded(!folded_); });
  rows_at_->addWidget(title_);
  set_title(title);
  hide();
}

void CollectBars::set_title(const QString& title) {
  title_text_ = title;
  if (title.isEmpty()) folded_ = false;
  set_folded(folded_);
}

void CollectBars::set_folded(bool folded) {
  folded_ = folded && foldable_ && !title_text_.isEmpty();
  title_->setText(title_text_.isEmpty() ? "" : (!foldable_ ? "" : folded_ ? "▸ " : "▾ ") + title_text_);
  title_->setEnabled(foldable_);
  title_->setVisible(!title_text_.isEmpty());
  for (int i = 1; i < rows_at_->count(); ++i) rows_at_->itemAt(i)->widget()->setVisible(!folded_);
}

void CollectBars::show_bars(const std::vector<engine::CollectBar>& bars) {
  bool same = bars.size() == rows_.size();
  for (std::size_t i = 0; same && i < bars.size(); ++i) same = bars[i].id == rows_[i].id;
  if (!same) {
    while (rows_at_->count() > 1) {
      auto* item = rows_at_->takeAt(1);
      delete item->widget();
      delete item;
    }
    rows_.clear();
    for (const auto& b : bars) {
      auto* row = new QWidget;
      auto* r = new QHBoxLayout(row);
      r->setContentsMargins(0, 0, 0, 0);
      Row w{b.id, new QLabel(qs(b.label)), new QLabel, new CollectMeter};
      w.text->setWordWrap(true);  // a long value goes on to a second line rather than past the edge (with a scroll bar)
      w.meter->setObjectName(prefix_ + qs(b.id));
      w.text->setObjectName(prefix_ + qs(b.id) + "_text");
      for (QWidget* x : {static_cast<QWidget*>(w.label), static_cast<QWidget*>(w.text), static_cast<QWidget*>(w.meter)}) x->setFont(font());
      r->addWidget(w.label), r->addWidget(w.meter, 1), r->addWidget(w.text);
      rows_at_->addWidget(row);
      row->setVisible(!folded_);
      rows_.push_back(w);
    }
  }
  for (std::size_t i = 0; i < bars.size(); ++i) {
    const auto& b = bars[i];
    rows_[i].meter->set(b);
    QLabel* t = rows_[i].text;
    t->setText((b.ok ? "✓ " : judged_ && b.required ? "✗ " : "") + qs(b.text));  // not by colour alone
    rows_[i].label->setToolTip(b.required ? "" : "Makes the result better; not required");
  }
  if (!same) columns_ = {};
  setVisible(!bars.empty());
}

// All bars begin and end on one line, also those of another block. A column only gets wider while its rows stay, so that the
// bars do not change their length with every number.
void CollectBars::line_up(const std::vector<CollectBars*>& blocks, int room) {
  std::array<int, 2> need{0, 0};
  for (auto* b : blocks) {
    std::array<int, 2> own{0, 0};
    for (const auto& r : b->rows_) {
      own[0] = std::max(own[0], r.label->fontMetrics().horizontalAdvance(r.label->text()) + 4);
      own[1] = std::max(own[1], r.text->fontMetrics().horizontalAdvance(r.text->text()) + 4);
    }
    if (b->type_ != b->fontMetrics().height()) b->type_ = b->fontMetrics().height(), b->columns_ = own;
    for (int i : {0, 1}) b->columns_[i] = std::max(b->columns_[i], own[i]), need[i] = std::max(need[i], b->columns_[i]);
  }
  // A long value takes a second line rather than the bar's room.
  for (auto* b : blocks) {
    for (const auto& r : b->rows_) {
      const int most = std::max(90, std::min(room * 45 / 100, room - need[0] - CollectMeter::kLeast - 2 * r.label->parentWidget()->layout()->spacing()));
      if (r.label->minimumWidth() != need[0]) r.label->setFixedWidth(need[0]);
      if (const int w = std::min(need[1], most); r.text->minimumWidth() != w) r.text->setFixedWidth(w);
    }
  }
}

}  // namespace mscal::gui
