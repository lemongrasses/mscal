// The calibration board as it is set, drawn with its counts and its size: beside the form, so that a wrong count or size is seen before
// anything is collected, and in the moving pictures, so that they show the board that is looked for. Drawn as typed; nothing is judged here.

#include <QFontMetricsF>
#include <QPainter>

#include <algorithm>
#include <cmath>

#include "gui.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::gui {

namespace {
const QColor kDark("#202124"), kWords("#e8eaed"), kQuiet("#bdc1c6"), kOrange("#f29900");
constexpr double kLeastCell = 2;  // [px] smaller ones cannot be told apart

// At most two digits behind the point, and none that say nothing: "30", "99.5", "65.95".
QString mm(double value) {
  QString s = QString::number(value, 'f', 2);
  while (s.endsWith('0')) s.chop(1);
  if (s.endsWith('.')) s.chop(1);
  return s;
}

QString counted(int n, const char* one, const char* more) { return QString("%1 %2").arg(n).arg(n == 1 ? one : more); }
}  // namespace

// ================================================================ how a board looks

BoardLook BoardLook::of(const Json& target) {
  BoardLook b;
  if (!target.is_object()) return b;
  const auto t = targets::from_json(target);
  if (!t.ok()) return b.why = qs(t.error().message), b;
  b.stated = true;
  if (const auto* c = std::get_if<targets::Checkerboard>(&t.value())) {
    b.across = c->cols + 1, b.down = c->rows + 1, b.unit_mm = 1000 * c->col_m(), b.tall = c->row_m() / c->col_m();
  } else if (const auto* a = std::get_if<targets::AprilGrid>(&t.value())) {
    b.kind = Kind::Tags, b.across = a->tag_cols, b.down = a->tag_rows, b.unit_mm = 1000 * a->tag_size_m;
    b.gap = a->tag_spacing, b.border = a->tag_border_bits;
  } else if (const auto* s = std::get_if<targets::CheckerboardSet>(&t.value())) {
    b.kind = Kind::Several, b.unit_mm = 1000 * s->square_size_m, b.least = s->min_corners;
  }
  return b;
}

QString BoardLook::words(const Json& target) {
  const auto t = targets::from_json(target);
  if (!t.ok()) return "a board that cannot be read";
  if (const auto* c = std::get_if<targets::Checkerboard>(&t.value())) {
    const BoardLook b = of(target);
    return "Checkerboard, " + b.count() + ", " +
           (c->two_sizes() ? QString("%1 along the %2 and %3 along the %4").arg(b.along_cols()).arg(c->cols).arg(b.along_rows()).arg(c->rows) : mm(b.unit_mm) + " mm squares");
  }
  if (const auto* a = std::get_if<targets::AprilGrid>(&t.value())) {
    return QString("AprilGrid, %1 × %2 tags of %3 mm").arg(a->tag_rows).arg(a->tag_cols).arg(mm(1000 * a->tag_size_m));
  }
  return "Several checkerboards, " + mm(1000 * std::get<targets::CheckerboardSet>(t.value()).square_size_m) + " mm squares";
}

double BoardLook::wide() const { return across + (kind == Kind::Tags ? (across - 1) * gap : 0); }
double BoardLook::high() const { return kind == Kind::Tags ? down + (down - 1) * gap : down * tall; }
// The paper around the print; the small squares of a grid lie outside its tags.
double BoardLook::margin() const { return 0.095 * std::max(wide(), high()) + (kind == Kind::Tags ? gap : 0); }

// In the order and by the names of the form it is typed in: rows first, and of a checkerboard the inner corners.
QString BoardLook::count() const {
  if (!stated || kind == Kind::Several) return {};
  return kind == Kind::Tags ? QString("%1 × %2").arg(down).arg(counted(across, "tag", "tags")) : QString("%1 × %2 inner corners").arg(down - 1).arg(across - 1);
}

QString BoardLook::size() const {
  return !stated || kind == Kind::Several || tall != 1 ? QString() : QString("%1 × %2 mm").arg(mm(high() * unit_mm), mm(wide() * unit_mm));
}

QString BoardLook::along_cols() const { return stated && kind == Kind::Squares ? mm((across - 2) * unit_mm) + " mm" : QString(); }
QString BoardLook::along_rows() const { return stated && kind == Kind::Squares ? mm((down - 2) * tall * unit_mm) + " mm" : QString(); }

void BoardLook::draw(QPainter& g, const Paper& on, bool pattern) const {
  const double x0 = -wide() / 2, y0 = -high() / 2;
  const auto quad = [&](double xa, double ya, double xb, double yb) {
    return QPolygonF(QVector<QPointF>{on(xa, ya), on(xb, ya), on(xb, yb), on(xa, yb)});
  };
  const auto apart = [&](double by) {  // whether what is `by` large can be told apart
    const QPointF m = on(0, 0), a = on(by, 0) - m, b = on(0, by) - m;
    return std::max(std::hypot(a.x(), a.y()), std::hypot(b.x(), b.y())) >= kLeastCell;
  };
  g.save();
  g.setPen(QPen(kDark, 1)), g.setBrush(Qt::white);
  const double m = margin();
  g.drawPolygon(quad(x0 - m, y0 - m, m - x0, m - y0));
  g.setPen(Qt::NoPen);
  if (!apart(1)) {  // as grey as it is seen from afar
    g.setBrush(QColor("#8f9092")), g.drawPolygon(quad(x0, y0, -x0, -y0));
    return g.restore();
  }
  g.setBrush(kDark);
  if (kind != Kind::Tags) {
    for (int r = 0; r < down; ++r) {
      for (int c = r % 2; c < across; c += 2) g.drawPolygon(quad(x0 + c, y0 + r * tall, x0 + c + 1, y0 + (r + 1) * tall));
    }
    return g.restore();
  }
  // Every tag has another pattern: what stands for it is the same grey one in each, so that none is looked for on the board.
  const double pitch = 1 + gap, edge = border == 1 ? 1 / 8.0 : border == 2 ? 2 / 10.0 : 0.16, cell = (1 - 2 * edge) / 6;
  const bool fine = pattern && apart(cell);
  static const char* const kBits[6] = {"110100", "011011", "101001", "010110", "110010", "001101"};
  for (int r = 0; r < down; ++r) {
    for (int c = 0; c < across; ++c) {
      const double x = x0 + c * pitch, y = y0 + r * pitch;
      g.setBrush(kDark), g.drawPolygon(quad(x, y, x + 1, y + 1));
      g.setBrush(QColor("#bdc1c6")), g.drawPolygon(quad(x + edge, y + edge, x + 1 - edge, y + 1 - edge));
      if (!fine) continue;
      g.setBrush(QColor("#80868b"));
      for (int i = 0; i < 6; ++i) {
        for (int k = 0; k < 6; ++k) {
          const double u = x + edge + k * cell, v = y + edge + i * cell;
          if (kBits[i][k] == '1') g.drawPolygon(quad(u, v, u + cell, v + cell));
        }
      }
    }
  }
  g.setBrush(kDark);
  for (int r = 0; gap > 0 && r <= down; ++r) {
    for (int c = 0; c <= across; ++c) {
      const double x = x0 - gap + c * pitch, y = y0 - gap + r * pitch;
      g.drawPolygon(quad(x, y, x + gap, y + gap));
    }
  }
  g.restore();
}

void BoardLook::draw_caption(QPainter& g, const QPointF& foot, double room, const QFont& type) const {
  if (count().isEmpty()) return;
  const auto wide = [](const QString& text, const QFont& f) { return QFontMetricsF(f).horizontalAdvance(text) + 0.8 * QFontMetricsF(f).height(); };
  const QString both = size().isEmpty() ? count() : count() + ", " + size(), text = wide(both, type) <= 0.75 * room ? both : count();
  QFont f = type;  // smaller where it has to be, but not so small that nobody can read it
  if (const double all = wide(text, f); 0.65 * all > room) return;
  else if (all > room) f.setPointSizeF(f.pointSizeF() * room / all);
  const double w = wide(text, f), h = QFontMetricsF(f).height() + 2;
  const QRectF at(foot.x() - w / 2, foot.y() - h, w, h);
  g.setPen(Qt::NoPen), g.setBrush(QColor(32, 33, 36, 215));
  g.drawRoundedRect(at, 3, 3);
  g.setFont(f), g.setPen(kWords);
  g.drawText(at, Qt::AlignCenter, text);
}

// ================================================================ beside the form

TargetPicture::TargetPicture(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_OpaquePaintEvent);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void TargetPicture::set_target(const Json& target, bool by_distances) {
  look_ = BoardLook::of(target), by_distances_ = by_distances;
  update();
}

QString TargetPicture::question() const {
  if (!look_.stated) return "Your board";
  if (between_corners()) return "Is this your board? Count and measure it.";
  return look_.kind == BoardLook::Kind::Squares ? "Is this your board? Count its squares." : look_.kind == BoardLook::Kind::Tags ? "Is this your board? Count its tags." : "Are these your boards?";
}

// Below the drawing, the most telling first.
std::vector<TargetPicture::Line> TargetPicture::lines() const {
  const BoardLook& b = look_;
  if (!b.stated) return {{b.why, kQuiet}};
  const QString unit = mm(b.unit_mm) + " mm";
  switch (b.kind) {
    case BoardLook::Kind::Squares:
      if (between_corners()) {
        return {{b.count(), kOrange, true}, {QString("%1 × %2").arg(b.down).arg(counted(b.across, "square", "squares")), kWords, true},
                {"between the outermost corners", kQuiet},
                {b.tall == 1 ? "each square " + unit : "squares " + unit + " wide, " + mm(b.tall * b.unit_mm) + " high", kQuiet}};
      }
      // the corners in the colour they are drawn in
      return {{b.count(), kOrange, true}, {QString("%1 × %2").arg(b.down).arg(counted(b.across, "square", "squares")), kWords, true}, {b.size(), kWords, true}, {"each square " + unit, kQuiet}};
    case BoardLook::Kind::Tags:
      return {{b.count(), kWords, true}, {b.size(), kWords, true}, {"from the first tag to the last", kQuiet}, {"tag " + unit + ", gap " + mm(b.gap * b.unit_mm) + " mm", kQuiet}};
    case BoardLook::Kind::Several:
      return {{"Several boards", kWords, true}, {"each square " + unit, kWords, true}, {QString("each board %1 inner corners or more").arg(b.least), kQuiet}};
  }
  return {};
}

QSize TargetPicture::sizeHint() const {
  const int type = fontMetrics().height();
  return {15 * type, 21 * type};
}

TargetPicture::Places TargetPicture::places() const {
  Places p;
  const double w = width(), h = height(), pad = 10;
  QFont plain = font(), strong = font(), large = font();
  strong.setBold(true), large.setBold(true), large.setPointSizeF(1.5 * font().pointSizeF());
  // The lines, from the lower edge up.
  const auto said = lines();
  double bottom = h - pad;
  for (auto it = said.rbegin(); it != said.rend(); ++it) {
    const QFont& type = it->strong ? strong : plain;
    const QRectF need = QFontMetricsF(type).boundingRect(QRectF(0, 0, w - 2 * pad, 10000), Qt::AlignHCenter | Qt::TextWordWrap, it->text);
    p.written.push_back({QRectF(pad, bottom - need.height(), w - 2 * pad, need.height()), it->text, type, it->colour});
    bottom -= need.height() + 3;
  }
  std::reverse(p.written.begin(), p.written.end());
  const QRectF room(pad, pad, w - 2 * pad, bottom - 2 * pad);
  if (look_.kind == BoardLook::Kind::Several || !look_.stated) return p.board = room, p;
  // The counts along the two sides, as the form has them: columns above, rows at the left. Or the two distances, in the corners' colour.
  const bool measured = between_corners();
  if (measured) large.setPointSizeF(1.2 * font().pointSizeF());
  const QFontMetricsF m(large);
  const QString above = measured ? look_.along_cols() : QString::number(look_.across), beside = measured ? look_.along_rows() : QString::number(look_.down);
  const QColor ink = measured ? kOrange : kWords;
  const double left = m.horizontalAdvance(beside) + 6 + kMeasure, top = m.height() + kMeasure;
  const QRectF inner = room.adjusted(left, top, 0, 0);
  const double wide = look_.wide() + 2 * look_.margin(), high = look_.high() + 2 * look_.margin();
  const double k = std::max(0.01, std::min(inner.width() / wide, inner.height() / high));
  // The board and its two counts together in the middle.
  const QSizeF size(k * wide, k * high);
  p.board = QRectF(QPointF(room.left() + (room.width() - left - size.width()) / 2 + left, room.top() + (room.height() - top - size.height()) / 2 + top), size);
  p.unit = k;
  p.written.push_back({QRectF(p.board.center().x() - m.horizontalAdvance(above) / 2 - 1, p.board.top() - kMeasure - m.height(), m.horizontalAdvance(above) + 2, m.height()), above, large, ink});
  p.written.push_back({QRectF(p.board.left() - left, p.board.center().y() - m.height() / 2, m.horizontalAdvance(beside) + 2, m.height()), beside, large, ink});
  return p;
}

std::vector<TargetPicture::Written> TargetPicture::written() const { return places().written; }
QRectF TargetPicture::board_at() const { return places().board; }

void TargetPicture::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), kDark);
  g.setRenderHint(QPainter::Antialiasing);
  const Places p = places();
  for (const auto& x : p.written) {
    g.setFont(x.type), g.setPen(x.colour);
    g.drawText(x.at, Qt::AlignHCenter | Qt::AlignTop | Qt::TextWordWrap, x.text);
  }
  if (!look_.stated) return;
  if (look_.kind == BoardLook::Kind::Several) {  // three of any count, as they stand in a room
    struct One {
      double x, y, size, turned;
      int across, down;
    };
    for (const One& o : {One{0.27, 0.30, 0.42, -7, 7, 5}, One{0.74, 0.36, 0.34, 9, 5, 7}, One{0.46, 0.76, 0.44, 3, 9, 5}}) {
      BoardLook b;
      b.across = o.across, b.down = o.down;
      const double k = o.size * std::min(p.board.width(), 1.3 * p.board.height()) / std::max(b.wide(), b.high()), a = o.turned * M_PI / 180;
      const QPointF at(p.board.left() + o.x * p.board.width(), p.board.top() + o.y * p.board.height());
      b.draw(g, [&](double x, double y) { return at + k * QPointF(x * std::cos(a) - y * std::sin(a), x * std::sin(a) + y * std::cos(a)); });
    }
    return;
  }
  const QPointF middle = p.board.center();
  const BoardLook::Paper on = [&](double x, double y) { return middle + p.unit * QPointF(x, y); };
  look_.draw(g, on);
  // What is counted, from its first edge to its last; or where the ruler goes, from the first inner corner to the last.
  const bool measured = between_corners();
  const double in = measured ? 1 : 0;  // squares
  const QPointF a = on(in - look_.wide() / 2, in * look_.tall - look_.high() / 2), b = on(look_.wide() / 2 - in, look_.high() / 2 - in * look_.tall);
  const double up = p.board.top() - kMeasure / 2, side = p.board.left() - kMeasure / 2, tick = 4;
  if (measured) {  // from the corners out to the lines
    g.setPen(QPen(kOrange, 1.5));
    for (const double x : {a.x(), b.x()}) g.drawLine(QPointF(x, a.y()), QPointF(x, up));
    for (const double y : {a.y(), b.y()}) g.drawLine(QPointF(a.x(), y), QPointF(side, y));
  }
  g.setPen(QPen(measured ? kOrange : kWords, measured ? 2 : 1.5)), g.setBrush(Qt::NoBrush);
  g.drawLine(QPointF(a.x(), up), QPointF(b.x(), up)), g.drawLine(QPointF(side, a.y()), QPointF(side, b.y()));
  for (const double x : {a.x(), b.x()}) g.drawLine(QPointF(x, up - tick), QPointF(x, up + tick));
  for (const double y : {a.y(), b.y()}) g.drawLine(QPointF(side - tick, y), QPointF(side + tick, y));
  // The inner corners are what the form asks for. Not green: that says found.
  if (const double cell = p.unit * std::min(1.0, look_.tall); look_.kind == BoardLook::Kind::Squares && cell >= 6) {
    g.setPen(QPen(Qt::white, 1)), g.setBrush(kOrange);
    const double dot = std::clamp(0.16 * cell, 2.0, 4.5);
    for (int r = 1; r < look_.down; ++r) {
      for (int c = 1; c < look_.across; ++c) g.drawEllipse(on(c - look_.across / 2.0, (r - look_.down / 2.0) * look_.tall), dot, dot);
    }
  }
}

}  // namespace mscal::gui
