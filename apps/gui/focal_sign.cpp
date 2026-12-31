// Two focal lengths of step 1 beside each other (KI-63). What it says comes from the engine (focal_twice.hpp); it decides nothing. Two that
// are near each other are not confirmed: so there is no green here, no check mark, and no word of praise.

#include <QEvent>
#include <QFontMetricsF>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {
using State = engine::FocalTwice::State;

void FocalScale::show_for(const engine::FocalTwice& f) { f_ = f, update(); }

void FocalScale::fit() {
  const double m = QFontMetricsF(font()).height();
  setFixedSize(static_cast<int>(std::ceil(7 * m)), static_cast<int>(std::ceil(1.9 * m)));
}

void FocalScale::changeEvent(QEvent* e) {
  QWidget::changeEvent(e);
  if (e->type() == QEvent::FontChange) fit();
}

// The other one is the ring in the middle, the band around it is as wide as the limit, this one is the dot. Further out than the scale goes,
// the dot stands at its end with an arrow.
void FocalScale::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.setRenderHint(QPainter::Antialiasing);
  const QColor quiet(ink::kQuiet), plain(f_.state == State::Far ? ink::kCareful : ink::kPlain);
  const double w = width(), h = height(), y = h / 2, r = 0.17 * h, pen = std::max(1.5, 0.05 * h);
  if (f_.state == State::OtherSize || f_.state == State::OtherModel) {  // two that do not go together
    g.setPen(QPen(quiet, pen, Qt::DashLine)), g.setBrush(Qt::NoBrush);
    const bool size = f_.state == State::OtherSize;
    const QRectF left(0.1 * w, y - 0.36 * h, 0.26 * w, 0.72 * h), right(0.7 * w, y - (size ? 0.22 : 0.36) * h, (size ? 0.16 : 0.2) * w, (size ? 0.44 : 0.72) * h);
    g.drawRect(left), size ? g.drawRect(right) : g.drawEllipse(right);
    g.setPen(QPen(plain, 1.4 * pen, Qt::SolidLine, Qt::RoundCap));
    const double x = 0.53 * w, s = 0.14 * h;
    g.drawLine(QPointF(x - s, y - 0.5 * s), QPointF(x + s, y - 0.5 * s)), g.drawLine(QPointF(x - s, y + 0.5 * s), QPointF(x + s, y + 0.5 * s));
    g.drawLine(QPointF(x - 0.6 * s, y + 1.4 * s), QPointF(x + 0.6 * s, y - 1.4 * s));
    return;
  }
  const double limit = w / 6, ends = w / 2 - 1.6 * r, off = (f_.this_px - f_.other_px) / f_.limit_px * limit;
  const bool out = std::abs(off) > ends;
  const double way = off < 0 ? -1 : 1, x = w / 2 + (out ? way * (ends - 1.2 * r) : off);
  g.setPen(Qt::NoPen), g.setBrush(QColor("#dfe3e8"));
  g.drawRect(QRectF(w / 2 - limit, y - 0.42 * h, 2 * limit, 0.84 * h));
  g.setPen(QPen(quiet, pen));
  g.drawLine(QPointF(0, y), QPointF(w, y));
  for (const double s : {-1.0, 1.0}) g.drawLine(QPointF(w / 2 + s * limit, y - 0.42 * h), QPointF(w / 2 + s * limit, y + 0.42 * h));
  g.setPen(QPen(plain, 1.6 * pen, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
  g.drawLine(QPointF(w / 2, y), QPointF(x, y));
  g.setBrush(Qt::white), g.drawEllipse(QPointF(w / 2, y), 1.35 * r, 1.35 * r);
  if (out) g.drawPolyline(QPolygonF(QVector<QPointF>{{x + way * 1.7 * r, y - r}, {x + way * 2.7 * r, y}, {x + way * 1.7 * r, y + r}}));
  g.setPen(Qt::NoPen), g.setBrush(plain), g.drawEllipse(QPointF(x, y), r, r);
}

FocalRow::FocalRow(QWidget* parent) : QFrame(parent), sign_(new StateSign(20)), scale_(new FocalScale), title_(new QLabel), values_(new QLabel), advice_(new QLabel) {
  setObjectName("simple_focal");
  title_->setObjectName("simple_focal_title"), values_->setObjectName("simple_focal_values"), advice_->setObjectName("simple_focal_advice");
  sign_->setObjectName("simple_focal_sign"), sign_->set_tone(Tone::Attention);
  auto* all = new QVBoxLayout(this);
  all->setContentsMargins(8, 6, 8, 6), all->setSpacing(4);
  auto* top = new QHBoxLayout;
  top->setSpacing(8), top->addWidget(sign_, 0, Qt::AlignTop), top->addWidget(title_, 1);
  auto* middle = new QHBoxLayout;
  middle->setSpacing(12), middle->addWidget(scale_, 0, Qt::AlignVCenter), middle->addWidget(values_, 1);
  all->addLayout(top), all->addLayout(middle), all->addWidget(advice_);
  for (auto* l : {title_, values_, advice_}) l->setWordWrap(true), l->setTextInteractionFlags(Qt::TextSelectableByMouse);
  fit(), hide();
}

void FocalRow::show_for(const std::optional<engine::FocalTwice>& f) {
  shown_ = f;
  setVisible(f.has_value());
  if (!f) return;
  const bool numbers = f->state == State::Near || f->state == State::Far;
  sign_->setVisible(f->state == State::Far);
  set_role(this, f->state == State::Far ? "far" : "", "said");
  title_->setText("<b>" + QString::fromStdString(f->title).toHtmlEscaped() + "</b>"), advice_->setText(QString::fromStdString(f->advice));
  const QString when = local_time(f->other_finished_at), other = when.isEmpty() ? QString("the other recording") : when.left(16);
  values_->setText(numbers ? QString("● %1 px  this one\n○ %2 px  %3").arg(f->this_px, 0, 'f', 1).arg(f->other_px, 0, 'f', 1).arg(other) : "with " + (when.isEmpty() ? other : "the one of " + other));
  scale_->show_for(*f);
}

void FocalRow::fit() {
  const int s = fontMetrics().height() * 5 / 4;
  if (sign_->width() != s) sign_->setFixedSize(s, s);
  QFont f = font();
  title_->setFont(f), scale_->setFont(f), values_->setFont(f), advice_->setFont(f);
  scale_->fit();
}

void FocalRow::changeEvent(QEvent* e) {
  QFrame::changeEvent(e);
  if (e->type() == QEvent::FontChange) fit();
}

}  // namespace mscal::gui
