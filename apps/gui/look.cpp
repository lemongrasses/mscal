#include "look.hpp"

#include <QApplication>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPalette>
#include <QProxyStyle>
#include <QStyle>
#include <QStyleOption>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace mscal::gui {

namespace {

// Words on the panel and on the page have a contrast of 4.5:1 or more; outlines of what can be used, 3:1.
const char* const kPage = "#e9ecf0";
const char* const kPanel = "#ffffff";
const char* const kLine = "#c3c8cf";
const char* const kWords = ink::kPlain;
const char* const kQuiet = ink::kQuiet;
const char* const kAccent = ink::kStep;
const char* const kAccentSoft = "#e3edfd";
const char* const kHover = "#eef1f5";
const char* const kOff = "#eceef1";
const char* const kOffWords = "#6b717a";
const char* const kOffTick = "#a3a9b1";
struct Shade {
  const char *name, *ink, *soft;
};
constexpr Shade kGreen{"green", ink::kGood, "#e4f3e8"}, kAmber{"amber", ink::kCareful, "#fdf0dc"}, kRed{"red", ink::kBad, "#fbe6e4"}, kGray{"gray", ink::kQuiet, "#eef0f3"};

const Shade& shade(Tone t) {
  switch (t) {
    case Tone::Enough:
    case Tone::Passed: return kGreen;
    case Tone::Open:
    case Tone::Candidate:
    case Tone::Attention: return kAmber;
    case Tone::Failed: return kRed;
    case Tone::Waiting:
    case Tone::Figure:
    case Tone::Busy: return kGray;
  }
  return kGray;
}

QString sheet() {
  QString q = R"(
    QMenuBar { background: @panel; color: @words; border-bottom: 1px solid @line; padding: 2px 8px; }
    QMenuBar::item { padding: 4px 10px; border-radius: 4px; background: transparent; }
    QMenuBar::item:selected { background: @hover; }
    QStatusBar { color: @quiet; border-top: 1px solid @line; }

    QPushButton { background: @panel; color: @words; border: 1px solid @line; border-radius: 6px; padding: 5px 14px; }
    QPushButton:hover { background: @hover; }
    QPushButton:pressed { background: @accentsoft; }
    QPushButton:focus { border: 2px solid @accent; padding: 4px 13px; }
    QPushButton:flat { background: transparent; border: none; padding: 2px; color: @accent; }
    QPushButton[role="main"] { background: @accent; color: white; border: 1px solid @accent; font-weight: bold; }
    QPushButton[role="main"]:focus { border: 2px solid @words; }
    QPushButton[role="careful"] { color: @accent; border: 2px solid @accent; padding: 4px 13px; font-weight: bold; }
    QPushButton[role="step"] { border-radius: 0; border-right-width: 0; padding: 0 18px; }
    QPushButton[role="step"][end="first"] { border-top-left-radius: 8px; border-bottom-left-radius: 8px; }
    QPushButton[role="step"][end="last"] { border-right-width: 1px; border-top-right-radius: 8px; border-bottom-right-radius: 8px; }
    QPushButton[role="step"][end="alone"] { border-right-width: 1px; border-radius: 8px; }
    QPushButton[role="step"]:focus { background: @hover; }
    QPushButton[role="step"]:checked { background: @accentsoft; border: 1px solid @accent; border-bottom: 4px solid @accent; padding: 3px 18px 0 18px; }
    QPushButton[role="step"][end="first"]:checked { border-bottom-left-radius: 0; }
    QPushButton[role="step"][end="last"]:checked { border-bottom-right-radius: 0; }
    QPushButton:disabled { background: @off; color: @offwords; border: 1px solid @line; font-weight: normal; }
    QPushButton[role="step"][end="alone"]:checked { border-bottom-left-radius: 0; border-bottom-right-radius: 0; }
    QPushButton[role="step"]:checked:disabled { background: @off; border-bottom: 4px solid @line; }
    QPushButton[role="fold"], QPushButton[role="fold"]:checked, QPushButton[role="fold"]:pressed { background: transparent; border: none; padding: 4px 0; text-align: left; color: @accent; }
    QPushButton[role="fold"]:hover, QPushButton[role="fold"]:focus { text-decoration: underline; }
    QPushButton[role="fold"]:disabled { background: transparent; border: none; color: @words; font-weight: bold; }

    QGroupBox { background: @panel; border: 1px solid @line; border-radius: 8px; margin-top: 24px; padding: 4px; }
    QGroupBox::title { subcontrol-origin: margin; left: 2px; padding: 0 0 4px 0; color: @quiet; }
    QWidget[ground="panel"] { background: @panel; }
    QGroupBox[role="closed"] { border-color: @panel; padding: 0; }
    QTableView::item { border: none; padding: 2px 5px; }
    QHeaderView::section { background: @hover; color: @words; border: none; border-right: 1px solid @line; border-bottom: 1px solid @line; padding: 4px 6px; }
    QLabel[quiet="yes"] { color: @quiet; }

    QScrollArea#simple_scroll, QWidget#simple_side { background: transparent; border: none; }
    QFrame#state_panel { background: @panel; border: 1px solid @line; border-radius: 10px; }
    QFrame#state_band { border-radius: 4px; }
    QFrame#simple_caution_row { background: @soft; border-left: 6px solid @careful; border-radius: 4px; }
    QFrame#simple_focal { background: @off; border-left: 6px solid @line; border-radius: 4px; }
    QFrame#simple_focal[said="far"] { background: @soft; border-left: 6px solid @careful; }
    QPlainTextEdit#simple_command { background: @off; border: 1px solid @line; border-radius: 6px; padding: 6px; }
  )";
  for (const auto& s : {kGreen, kAmber, kRed, kGray}) {
    q += QString("QFrame#state_band[shade=\"%1\"] { background: %3; border-left: 6px solid %2; } QLabel[shade=\"%1\"] { color: %2; }")
             .arg(s.name, s.ink, s.soft);
  }
  const std::pair<const char*, const char*> names[] = {  // the longer of two that begin alike comes first
      {"@accentsoft", kAccentSoft}, {"@accent", kAccent}, {"@offwords", kOffWords}, {"@off", kOff}, {"@page", kPage}, {"@panel", kPanel},
      {"@line", kLine}, {"@words", kWords}, {"@quiet", kQuiet}, {"@hover", kHover}, {"@soft", kAmber.soft}, {"@careful", kAmber.ink}};
  for (const auto& [k, v] : names) q.replace(k, v);
  return q;
}

// Fusion takes the tick of a locked box from the locked words, which are dark enough to be read: the box then looks as if it could be
// changed. The tick is lighter here, on the grey ground of what is locked.
class Style : public QProxyStyle {
 public:
  Style() : QProxyStyle("Fusion") {}
  void drawPrimitive(PrimitiveElement e, const QStyleOption* o, QPainter* g, const QWidget* w) const override {
    const auto* b = qstyleoption_cast<const QStyleOptionButton*>(o);
    if (e != PE_IndicatorCheckBox || !b || (o->state & State_Enabled)) return QProxyStyle::drawPrimitive(e, o, g, w);
    QStyleOptionButton locked(*b);
    locked.palette.setColor(QPalette::Text, QColor(kOffTick));
    locked.palette.setColor(QPalette::Base, QColor(kOff));
    QProxyStyle::drawPrimitive(e, &locked, g, w);
  }
};

}  // namespace

void put_on_look() {
  if (qApp->property("mscal_look").toBool()) return;
  qApp->setProperty("mscal_look", true);
  QApplication::setStyle(new Style);  // the application owns it
  // Ubuntu, where it is installed. Else what the desktop has, a little smaller: most others are wider.
  const bool ubuntu = QFontDatabase().hasFamily("Ubuntu");
  QFont f(ubuntu ? QString("Ubuntu") : QApplication::font().family());
  f.setPointSizeF(std::max(ubuntu ? 11.0 : 10.0, QApplication::font().pointSizeF()));
  QApplication::setFont(f);
  // All of it, so that a dark desktop does not put its light words on these light panels.
  QPalette p = QApplication::palette();
  const auto set = [&](QPalette::ColorRole r, const char* c) { p.setColor(r, QColor(c)); };
  set(QPalette::Window, kPage), set(QPalette::WindowText, kWords), set(QPalette::Base, kPanel), set(QPalette::AlternateBase, kHover);
  set(QPalette::Text, kWords), set(QPalette::Button, kHover), set(QPalette::ButtonText, kWords), set(QPalette::BrightText, "#ffffff");
  set(QPalette::Highlight, kAccent), set(QPalette::HighlightedText, "#ffffff"), set(QPalette::Link, kAccent), set(QPalette::LinkVisited, kAccent);
  set(QPalette::ToolTipBase, kPanel), set(QPalette::ToolTipText, kWords), set(QPalette::PlaceholderText, kOffWords);
  set(QPalette::Light, "#ffffff"), set(QPalette::Midlight, "#f4f5f7"), set(QPalette::Mid, "#b4bac2"), set(QPalette::Dark, "#969da6"), set(QPalette::Shadow, "#5a6069");
  for (const auto r : {QPalette::WindowText, QPalette::Text, QPalette::ButtonText}) p.setColor(QPalette::Disabled, r, QColor(kOffWords));
  p.setColor(QPalette::Disabled, QPalette::Base, QColor(kOff));
  QApplication::setPalette(p);
  qApp->setStyleSheet(sheet());
}

void set_role(QWidget* w, const QString& value, const char* name) {
  if (w->property(name).toString() == value) return;  // called with every new picture: only a change costs anything
  w->setProperty(name, value);
  w->style()->unpolish(w), w->style()->polish(w);
  w->update();
}

// Drawn on 40 x 40, whatever its size.
void StateSign::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.setRenderHint(QPainter::Antialiasing);
  g.scale(width() / 40.0, height() / 40.0);
  const QColor ink(shade(tone_).ink), on(shade(tone_).soft);
  const QPointF c(20, 20);
  const auto stroke = [&](const QColor& k, double w) { g.setPen(QPen(k, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)), g.setBrush(Qt::NoBrush); };
  const auto check = [&](const QColor& k) { stroke(k, 3.6), g.drawPolyline(QPolygonF(QVector<QPointF>{{12.5, 20.5}, {18, 26}, {28, 14.5}})); };
  const auto fill = [&] { g.setPen(Qt::NoPen), g.setBrush(ink); };
  switch (tone_) {
    case Tone::Figure: break;
    case Tone::Waiting: stroke(ink, 3), g.drawEllipse(c, 15, 15); break;
    case Tone::Busy:
      stroke(ink, 3), g.drawEllipse(c, 15, 15), fill();
      for (const double x : {13.0, 20.0, 27.0}) g.drawEllipse(QPointF(x, 20), 2.2, 2.2);
      break;
    case Tone::Open: stroke(ink, 4), g.drawArc(QRectF(5, 5, 30, 30), 200 * 16, -250 * 16); break;
    case Tone::Enough: stroke(ink, 3), g.drawEllipse(c, 15, 15), check(ink); break;
    case Tone::Passed: fill(), g.drawEllipse(c, 17, 17), check(on); break;
    case Tone::Candidate: {
      QPen p(ink, 3, Qt::CustomDashLine, Qt::FlatCap);
      p.setDashPattern({2.2, 1.5});
      g.setPen(p), g.setBrush(Qt::NoBrush), g.drawEllipse(c, 16, 16), check(ink);
      break;
    }
    case Tone::Attention:
      g.setPen(QPen(ink, 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)), g.setBrush(ink);
      g.drawPolygon(QPolygonF(QVector<QPointF>{{20, 5.5}, {36, 33.5}, {4, 33.5}}));
      stroke(on, 3.4), g.drawLine(QPointF(20, 15), QPointF(20, 23.5)), g.drawPoint(QPointF(20, 29));
      break;
    case Tone::Failed: {
      fill();
      QPolygonF p;
      for (int i = 0; i < 8; ++i) p << c + 18 * QPointF(std::cos((i + 0.5) * M_PI / 4), std::sin((i + 0.5) * M_PI / 4));
      g.drawPolygon(p);
      stroke(on, 3.6), g.drawLine(QPointF(14, 14), QPointF(26, 26)), g.drawLine(QPointF(26, 14), QPointF(14, 26));
      break;
    }
  }
}

Cautions::Cautions(QWidget* parent) : QWidget(parent), rows_(new QVBoxLayout(this)) {
  setObjectName("simple_cautions");
  rows_->setContentsMargins(0, 0, 0, 0), rows_->setSpacing(8);
  hide();
}

void Cautions::show_lines(const QStringList& lines) {
  if (lines == lines_) return;
  lines_ = lines;
  signs_.clear();
  while (auto* item = rows_->takeAt(0)) {
    delete item->widget();
    delete item;
  }
  for (const auto& line : lines) {
    auto* row = new QFrame;
    row->setObjectName("simple_caution_row");
    auto* r = new QHBoxLayout(row);
    r->setContentsMargins(8, 6, 8, 6), r->setSpacing(8);
    auto* sign = new StateSign(20);
    sign->setObjectName("simple_caution_sign");
    sign->set_tone(Tone::Attention);
    signs_.push_back(sign);
    auto* words = new QLabel(line);
    words->setObjectName("simple_caution");
    words->setWordWrap(true);
    words->setTextInteractionFlags(Qt::TextSelectableByMouse);
    words->setFont(font());
    r->addWidget(sign, 0, Qt::AlignTop), r->addWidget(words, 1);
    rows_->addWidget(row);
  }
  fit();
  setVisible(!lines.isEmpty());
}

void Cautions::changeEvent(QEvent* e) {
  QWidget::changeEvent(e);
  if (e->type() == QEvent::FontChange) fit();
}

void Cautions::fit() {
  const int s = fontMetrics().height() * 5 / 4;
  for (auto* x : signs_) if (x->width() != s) x->setFixedSize(s, s);
}

Bar::Bar(int top, QWidget* parent) : QProgressBar(parent) {
  setRange(0, top), setValue(0);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
}

QSize Bar::sizeHint() const { return {160, fontMetrics().height() + 6}; }

void Bar::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.setRenderHint(QPainter::Antialiasing);
  const BarInk ink;
  const QRectF all = QRectF(rect()).adjusted(0, 1, 0, -1);
  const double part = std::clamp((value() - minimum()) / static_cast<double>(std::max(1, maximum() - minimum())), 0.0, 1.0);
  const QRectF done(all.left(), all.top(), all.width() * part, all.height()), left(done.right(), all.top(), all.width() - done.width(), all.height());
  const bool met = state_ == State::Met || state_ == State::Caution;
  QPainterPath round;
  round.addRoundedRect(all, 4, 4);
  g.save();
  g.setClipPath(round);
  g.fillRect(all, ink.track);
  g.fillRect(done, met ? ink.met : state_ == State::Open ? ink.open : ink.advisory.lighter(115));  // lighter: words stand on it
  if (state_ == State::Caution) {
    g.setClipRect(left, Qt::IntersectClip);
    g.setPen(QPen(ink.open, 2.5));
    for (double x = left.left() - all.height(); x < left.right(); x += 7) g.drawLine(QPointF(x, all.bottom()), QPointF(x + all.height(), all.top()));
  }
  g.restore();
  g.setPen(QPen(ink.edge, 1)), g.setBrush(Qt::NoBrush);
  g.drawRoundedRect(all.adjusted(0.5, 0.5, -0.5, -0.5), 4, 4);
  if (limit_at_ > 0 && limit_at_ < 1) g.fillRect(QRectF(all.width() * limit_at_ - 1.5, 0, 3, height()), ink.limit);
  // White is read on the green only; so the words change colour where the green ends.
  const auto words = [&](const QRectF& where, const QColor& c) {
    g.save();
    g.setClipRect(where), g.setPen(c), g.drawText(all, Qt::AlignCenter, text());
    g.restore();
  };
  words(done, met ? QColor(Qt::white) : ink.limit), words(left, ink.limit);
}

void Bar::show_need(double value, double need, const QString& text) {
  setValue(static_cast<int>(minimum() + std::clamp(need > 0 ? value / need : 0.0, 0.0, 1.0) * (maximum() - minimum())));
  setFormat(text);
  show_state(value >= need ? State::Met : State::Open);
}

StatePanel::StatePanel(QLabel* headline, QLabel* hint, QWidget* parent) : QFrame(parent), headline_(headline), hint_(hint), band_(new QFrame), sign_(new StateSign(40, band_)) {
  setObjectName("state_panel"), band_->setObjectName("state_band");
  auto* all = new QVBoxLayout(this);
  all->setContentsMargins(16, 16, 16, 16);
  all->setSpacing(16);
  auto* b = new QVBoxLayout(band_);
  b->setContentsMargins(14, 12, 12, 12);
  b->setSpacing(8);
  auto* row = new QHBoxLayout;
  row->setSpacing(12);
  row->addWidget(sign_, 0, Qt::AlignVCenter), row->addWidget(headline, 1);
  hint_row_ = new QHBoxLayout;
  hint_row_->setSpacing(12);
  hint_row_->addWidget(hint, 1);
  b->addLayout(row), b->addLayout(hint_row_);
  all->addWidget(band_);
  set_role(band_, shade(tone_).name, "shade"), set_role(headline_, shade(tone_).name, "shade");
  fit();
}

// The sizes of type: 1, 1.2 and 1.4 of the basic one, and the headline. One step up where there is room.
void StatePanel::fit() {
  const bool wide = large_;
  const double pt = QApplication::font().pointSizeF();
  const auto size = [&](QWidget* w, double k, bool bold) {
    QFont f = QApplication::font();
    f.setPointSizeF(pt * k), f.setBold(bold);
    if (w->font().pointSizeF() != f.pointSizeF() || w->font().bold() != bold) w->setFont(f);
  };
  size(headline_, wide ? 3.0 : 2.1, true), size(hint_, (wide ? 1.8 : 1.4) * (hint_->text().size() > 100 || std::any_of(hint_signs_.begin(), hint_signs_.end(), [](const QWidget* w) { return !w->isHidden(); }) ? 0.8 : 1), false);
  for (auto* w : larger_) {
    size(w, wide ? 1.4 : 1.0, false);
    for (auto* c : w->findChildren<QWidget*>()) size(c, wide ? 1.4 : 1.0, false);
  }
  for (auto* w : hint_signs_) size(w, hint_->font().pointSizeF() / pt, false);
  const int s = wide ? 56 : 40;
  if (sign_->width() != s) sign_->setFixedSize(s, s);
  if (picture_) picture_->setFixedHeight(std::clamp(room_, kLeastPicture, full_picture())), size(picture_, wide ? 1.8 : 1.4, false);
}

void StatePanel::set_picture(QWidget* w) {
  picture_ = w;
  static_cast<QVBoxLayout*>(band_->layout())->insertWidget(1, w);
  w->hide();
  fit();
}

void StatePanel::add_sign(QWidget* w) {
  hint_signs_.push_back(w);
  hint_row_->insertWidget(0, w, 0, Qt::AlignTop);
  fit();
}

// The words stay where they are, and are what one gets by pointing at the picture.
void StatePanel::show_picture(bool on) {
  drawn_ = on;
  const bool seen = on && room_ >= kLeastPicture;
  picture_->setToolTip(hint_->text());
  picture_->setVisible(seen), hint_->setVisible(!seen);
}

void StatePanel::set_picture_room(int height) {
  room_ = height;
  fit();
  if (picture_) show_picture(drawn_);
}

QString breakable(const QString& text) {
  QString out;
  int since = 0;  // letters since the last place where a line may end
  for (int i = 0; i < text.size(); ++i) {
    out += text[i];
    since = text[i].isSpace() ? 0 : since + 1;
    if (text[i] == '_' && since >= 8) out += QChar(0x200b), since = 0;
  }
  return out;
}

void StatePanel::set_hint(const QString& text) {
  hint_->setText(breakable(text));
  fit();
}

void StatePanel::set_tone(Tone t) {
  if (t == tone_) return;
  tone_ = t, sign_->set_tone(t), sign_->setVisible(t != Tone::Figure);
  set_role(band_, shade(t).name, "shade"), set_role(headline_, shade(t).name, "shade");
  fit();  // the style sheet may have taken the type back
}

}  // namespace mscal::gui
