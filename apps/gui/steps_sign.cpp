// The sign beside "Camera first" (docs/direction.md, rule 2): step 1, still open, comes before step 2, which waits. It draws what the
// engine named and decides nothing; one line of words stays beside it.

#include <QEvent>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>

#include <cmath>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {

StepsSign::StepsSign(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_TransparentForMouseEvents);
  hide();
}

void StepsSign::show_for(engine::Ask a) { setVisible(a == engine::Ask::CameraFirst); }

// As high as nearly three lines of the sentence.
void StepsSign::fit() {
  unit_ = 2.3 * QFontMetricsF(font()).height();
  setFixedSize(static_cast<int>(std::ceil(3.0 * unit_)), static_cast<int>(std::ceil(1.2 * unit_)));
}

void StepsSign::changeEvent(QEvent* e) {
  QWidget::changeEvent(e);
  if (e->type() == QEvent::FontChange) fit();
}

void StepsSign::paintEvent(QPaintEvent*) {
  // On a sheet of its own: the lock is cut out of the ring, whatever the ground is.
  QPixmap sheet(size() * devicePixelRatioF());
  sheet.setDevicePixelRatio(devicePixelRatioF());
  sheet.fill(Qt::transparent);
  QPainter g(&sheet);
  g.setRenderHint(QPainter::Antialiasing);
  const double u = unit_, r = 0.48 * u, y = 0.6 * u;
  const QPointF one(0.56 * u, y), two(2.3 * u, y);
  const QColor open(ink::kCareful), waits(ink::kQuiet);
  const auto step = [&](const QPointF& c, const QString& n, const QPen& pen) {
    g.setPen(pen), g.setBrush(Qt::NoBrush);
    g.drawEllipse(c, r, r);
    QFont f = font();
    f.setBold(true), f.setPixelSize(std::max(1, static_cast<int>(0.62 * u)));
    g.setFont(f);
    g.drawText(QRectF(c.x() - r, c.y() - r, 2 * r, 2 * r), Qt::AlignCenter, n);
  };
  QPen dashed(open, 0.1 * u, Qt::DashLine, Qt::FlatCap);  // open, as what is missing is in the other drawings
  dashed.setDashPattern({2.2, 1.3});
  step(one, "1", dashed);
  step(two, "2", QPen(waits, 0.05 * u));
  g.setPen(QPen(waits, 0.07 * u, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  const double from = one.x() + r + 0.17 * u, to = two.x() - r - 0.17 * u;
  g.drawLine(QPointF(from, y), QPointF(to, y));
  g.drawPolyline(QPolygonF(QVector<QPointF>{{to - 0.16 * u, y - 0.16 * u}, {to, y}, {to - 0.16 * u, y + 0.16 * u}}));
  // The lock of step 2, at its lower right.
  const QRectF body(two.x() + 0.24 * u, y + 0.14 * u, 0.42 * u, 0.32 * u);
  QPainterPath bow;
  bow.moveTo(body.left() + 0.09 * u, body.top());
  bow.arcTo(QRectF(body.left() + 0.09 * u, body.top() - 0.24 * u, 0.24 * u, 0.3 * u), 180, -180);
  bow.lineTo(body.right() - 0.09 * u, body.top());
  g.setCompositionMode(QPainter::CompositionMode_Clear);
  g.setPen(QPen(Qt::black, 0.18 * u)), g.setBrush(Qt::black), g.drawPath(bow), g.drawRect(body);
  g.setCompositionMode(QPainter::CompositionMode_SourceOver);
  g.setPen(QPen(waits, 0.07 * u)), g.setBrush(Qt::NoBrush), g.drawPath(bow);
  g.setPen(Qt::NoPen), g.setBrush(waits), g.drawRoundedRect(body, 0.05 * u, 0.05 * u);
  g.end();
  QPainter(this).drawPixmap(0, 0, sheet);
}

}  // namespace mscal::gui
