// Result viewer: draws engine::ResultEvidence (plots, hints, tables, camera views). The content per
// calibration kind comes from the engine; this file only presents it.

#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QPainter>
#include <QPainterPath>
#include <QScrollArea>
#include <QSplitter>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <limits>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {
namespace {

const char* kPalette[] = {"#1a73e8", "#e8710a", "#188038", "#d93025", "#9334e6", "#12b5cb"};

// Tick positions for a linear axis: 1, 2 or 5 times a power of ten, about `target` of them.
std::vector<double> nice_ticks(double lo, double hi, int target = 6) {
  std::vector<double> t;
  if (!(hi > lo)) return t;
  const double raw = (hi - lo) / target;
  const double mag = std::pow(10.0, std::floor(std::log10(raw)));
  double step = mag;
  for (double m : {1.0, 2.0, 5.0, 10.0}) {
    if (raw <= m * mag) {
      step = m * mag;
      break;
    }
  }
  for (double v = std::ceil(lo / step) * step; v <= hi + step * 1e-9; v += step) t.push_back(std::abs(v) < step * 1e-9 ? 0 : v);
  return t;
}

QString tick_text(double v, bool log) {
  const double e = std::log10(v);
  if (log && std::abs(e - std::round(e)) < 1e-9) return QString("1e%1").arg(static_cast<int>(std::round(e)));
  return QString::number(v, 'g', 4);  // also 2e-3, 5e-3 on log axes spanning less than a decade
}

}  // namespace

// ================================================================ PlotWidget

PlotWidget::PlotWidget(engine::Plot plot, QWidget* parent) : QWidget(parent), plot_(std::move(plot)) {
  setMinimumSize(420, 280);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  setFixedHeight(320);
}

void PlotWidget::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.fillRect(rect(), Qt::white);
  const QRectF area(64, 26, width() - 64 - 14, height() - 26 - 44);
  p.setPen(QColor("#202124"));
  QFont title = font();
  title.setBold(true);
  p.setFont(title);
  p.drawText(QRectF(0, 2, width(), 22), Qt::AlignCenter, QString::fromStdString(plot_.title));
  p.setFont(font());

  // Data range (positive values only on log axes).
  const double inf = std::numeric_limits<double>::infinity();
  double x0 = inf, x1 = -inf, y0 = inf, y1 = -inf;
  bool bars = false;
  for (const auto& s : plot_.series) {
    bars = bars || s.style == engine::PlotSeries::Style::Bars;
    for (std::size_t i = 0; i < s.x.size() && i < s.y.size(); ++i) {
      const double x = s.x[i], y = s.y[i];
      if (!std::isfinite(x) || !std::isfinite(y) || (plot_.log_x && x <= 0) || (plot_.log_y && y <= 0)) continue;
      x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
    }
  }
  if (!std::isfinite(x0)) {
    p.drawText(area, Qt::AlignCenter, "no data");
    return;
  }
  for (const auto& l : plot_.lines) {
    if (!std::isfinite(l.value)) continue;
    if (l.vertical && !plot_.log_x) x0 = std::min(x0, l.value), x1 = std::max(x1, l.value);
    if (!l.vertical && !plot_.log_y) y0 = std::min(y0, l.value), y1 = std::max(y1, l.value);
  }
  if (bars) {
    x0 -= 0.6, x1 += 0.6;
    y0 = std::min(0.0, y0);
  }
  if (plot_.has_frame) {
    x0 = plot_.frame[0], y0 = plot_.frame[1], x1 = plot_.frame[2], y1 = plot_.frame[3];
  }
  auto tx = [&](double v) { return plot_.log_x ? std::log10(v) : v; };
  auto ty = [&](double v) { return plot_.log_y ? std::log10(v) : v; };
  double X0 = tx(x0), X1 = tx(x1), Y0 = ty(y0), Y1 = ty(y1);
  if (X1 - X0 < 1e-12) X0 -= 0.5, X1 += 0.5;
  if (Y1 - Y0 < 1e-12) Y0 -= 0.5, Y1 += 0.5;
  if (!plot_.has_frame) {
    const double px = (X1 - X0) * 0.05, py = (Y1 - Y0) * 0.08;
    X0 -= px, X1 += px, Y0 -= py, Y1 += py;
    if (bars && y0 >= 0) Y0 = 0;
  }
  if (plot_.equal_aspect) {  // same units per pixel on both axes
    const double sx = (X1 - X0) / area.width(), sy = (Y1 - Y0) / area.height();
    if (sx > sy) {
      const double c = (Y0 + Y1) / 2, h = sx * area.height() / 2;
      Y0 = c - h, Y1 = c + h;
    } else {
      const double c = (X0 + X1) / 2, w = sy * area.width() / 2;
      X0 = c - w, X1 = c + w;
    }
  }
  auto mx = [&](double v) { return area.left() + (tx(v) - X0) / (X1 - X0) * area.width(); };
  auto my = [&](double v) {
    const double f = (ty(v) - Y0) / (Y1 - Y0);
    return plot_.y_down ? area.top() + f * area.height() : area.bottom() - f * area.height();
  };

  // Grid and ticks.
  QFont small = font();
  small.setPointSizeF(font().pointSizeF() * 0.85);
  p.setFont(small);
  auto ticks = [](double lo, double hi, bool log) {
    if (!log) return nice_ticks(lo, hi);
    std::vector<double> t;
    for (double e = std::ceil(lo); e <= std::floor(hi); e += 1) t.push_back(std::pow(10.0, e));
    if (t.size() < 2) {  // less than a decade in view: 1-2-5 steps
      t.clear();
      for (double e = std::floor(lo); e <= std::ceil(hi); e += 1) {
        for (double m : {1.0, 2.0, 5.0}) {
          const double v = m * std::pow(10.0, e);
          if (std::log10(v) >= lo && std::log10(v) <= hi) t.push_back(v);
        }
      }
    }
    if (t.size() < 2) {  // narrower still: linear nice ticks inside the visible range
      t.clear();
      for (double v : nice_ticks(std::pow(10.0, lo), std::pow(10.0, hi), 4)) {
        if (v > 0) t.push_back(v);
      }
    }
    return t;
  };
  for (double v : ticks(X0, X1, plot_.log_x)) {
    const double x = mx(v);
    p.setPen(QColor("#e8eaed"));
    p.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()));
    p.setPen(QColor("#5f6368"));
    p.drawText(QRectF(x - 40, area.bottom() + 2, 80, 16), Qt::AlignHCenter | Qt::AlignTop, tick_text(v, plot_.log_x));
  }
  for (double v : ticks(Y0, Y1, plot_.log_y)) {
    const double y = my(v);
    p.setPen(QColor("#e8eaed"));
    p.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
    p.setPen(QColor("#5f6368"));
    p.drawText(QRectF(0, y - 8, area.left() - 4, 16), Qt::AlignRight | Qt::AlignVCenter, tick_text(v, plot_.log_y));
  }
  p.setPen(QColor("#9aa0a6"));
  p.drawRect(area);
  p.setPen(QColor("#3c4043"));
  p.drawText(QRectF(area.left(), height() - 22, area.width(), 18), Qt::AlignCenter, QString::fromStdString(plot_.x_label));
  p.save();
  p.translate(12, area.center().y());
  p.rotate(-90);
  p.drawText(QRectF(-area.height() / 2, -10, area.height(), 18), Qt::AlignCenter, QString::fromStdString(plot_.y_label));
  p.restore();
  if (plot_.has_frame) {
    p.setPen(QPen(QColor("#3c4043"), 1.5));
    p.drawRect(QRectF(QPointF(mx(plot_.frame[0]), my(plot_.frame[1])), QPointF(mx(plot_.frame[2]), my(plot_.frame[3]))).normalized());
  }

  // Series.
  p.setClipRect(area.adjusted(-1, -1, 1, 1));
  double bar_w = 0.8;
  for (const auto& s : plot_.series) {
    if (s.style == engine::PlotSeries::Style::Bars && s.x.size() > 1) {
      double dmin = 1e18;
      for (std::size_t i = 1; i < s.x.size(); ++i) dmin = std::min(dmin, std::abs(s.x[i] - s.x[i - 1]));
      bar_w = std::min(bar_w, 0.8 * dmin);
    }
  }
  int k = 0;
  std::vector<std::pair<QString, QColor>> legend;
  for (const auto& s : plot_.series) {
    const QColor color(s.color.empty() ? kPalette[k % 6] : s.color.c_str());
    ++k;
    if (!s.name.empty() && !s.dashed) legend.emplace_back(QString::fromStdString(s.name), color);
    if (s.style == engine::PlotSeries::Style::Line) {
      QPen pen(color, 1.6);
      if (s.dashed) pen.setStyle(Qt::DashLine);
      p.setPen(pen);
      QPainterPath path;
      bool started = false;
      for (std::size_t i = 0; i < s.x.size() && i < s.y.size(); ++i) {
        if (!std::isfinite(s.x[i]) || !std::isfinite(s.y[i]) || (plot_.log_x && s.x[i] <= 0) || (plot_.log_y && s.y[i] <= 0)) {
          started = false;
          continue;
        }
        const QPointF q(mx(s.x[i]), my(s.y[i]));
        if (started) path.lineTo(q);
        else path.moveTo(q), started = true;
      }
      p.drawPath(path);
    } else if (s.style == engine::PlotSeries::Style::Points) {
      QColor c = color;
      c.setAlpha(s.x.size() > 2000 ? 90 : 160);
      p.setPen(Qt::NoPen);
      p.setBrush(c);
      const double r = s.x.size() > 2000 ? 1.4 : 2.2;
      for (std::size_t i = 0; i < s.x.size() && i < s.y.size(); ++i) {
        if (std::isfinite(s.x[i]) && std::isfinite(s.y[i])) p.drawEllipse(QPointF(mx(s.x[i]), my(s.y[i])), r, r);
      }
      p.setBrush(Qt::NoBrush);
    } else {
      p.setPen(Qt::NoPen);
      p.setBrush(color);
      for (std::size_t i = 0; i < s.x.size() && i < s.y.size(); ++i) {
        if (!std::isfinite(s.y[i])) continue;
        const double base = plot_.log_y ? std::pow(10.0, Y0) : 0.0;
        p.drawRect(QRectF(QPointF(mx(s.x[i] - bar_w / 2), my(s.y[i])), QPointF(mx(s.x[i] + bar_w / 2), my(base))).normalized());
      }
      p.setBrush(Qt::NoBrush);
    }
  }
  for (const auto& l : plot_.lines) {
    if (!std::isfinite(l.value)) continue;
    p.setPen(QPen(QColor(l.label.empty() ? "#9aa0a6" : "#d93025"), 1.2, l.label.empty() ? Qt::SolidLine : Qt::DashLine));
    if (l.vertical) {
      const double x = mx(l.value);
      p.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()));
      if (!l.label.empty()) p.drawText(QPointF(x + 3, area.top() + 12), QString::fromStdString(l.label));
    } else {
      const double y = my(l.value);
      p.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
      if (!l.label.empty()) p.drawText(QPointF(area.left() + 4, y - 3), QString::fromStdString(l.label));
    }
  }
  p.setClipping(false);
  // Legend (top right).
  if (legend.size() > 1 || (legend.size() == 1 && plot_.series.size() > 1)) {
    const QFontMetrics fm(small);
    int w = 0;
    for (const auto& [name, c] : legend) w = std::max(w, fm.horizontalAdvance(name));
    const QRectF box(area.right() - w - 30, area.top() + 4, w + 26, 6 + 16 * static_cast<double>(legend.size()));
    p.setPen(QColor("#dadce0"));
    p.setBrush(QColor(255, 255, 255, 220));
    p.drawRect(box);
    p.setBrush(Qt::NoBrush);
    for (std::size_t i = 0; i < legend.size(); ++i) {
      const double y = box.top() + 11 + 16 * static_cast<double>(i);
      p.setPen(QPen(legend[i].second, 3));
      p.drawLine(QPointF(box.left() + 5, y), QPointF(box.left() + 17, y));
      p.setPen(QColor("#3c4043"));
      p.drawText(QPointF(box.left() + 21, y + 4), legend[i].first);
    }
  }
}

// ================================================================ ViewOverlayWidget

ViewOverlayWidget::ViewOverlayWidget(QWidget* parent) : QWidget(parent) { setMinimumSize(400, 280); }

void ViewOverlayWidget::set_view(const engine::ViewOverlay* view) {
  view_ = view;
  image_ = view ? load_dataset_image(view->image_path) : QImage();
  update();
}

void ViewOverlayWidget::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.fillRect(rect(), QColor("#202124"));
  if (!view_) {
    p.setPen(Qt::white);
    p.drawText(rect(), Qt::AlignCenter, "Select a view");
    return;
  }
  QSizeF size = image_.isNull() ? QSizeF(640, 480) : QSizeF(image_.size());
  const double s = std::min(width() / size.width(), (height() - 22) / size.height());
  const QRectF target((width() - size.width() * s) / 2, 22, size.width() * s, size.height() * s);
  if (!image_.isNull()) p.drawImage(target, image_);
  else {
    p.setPen(Qt::white);
    p.drawText(target, Qt::AlignCenter, "image not found:\n" + QString::fromStdString(view_->image_path));
  }
  auto map = [&](const std::array<double, 2>& q) { return QPointF(target.left() + q[0] * s, target.top() + q[1] * s); };
  constexpr double kGain = 10.0;  // residual vectors drawn 10x longer
  for (std::size_t i = 0; i < view_->detected.size() && i < view_->reprojected.size(); ++i) {
    const QPointF d = map(view_->detected[i]);
    const std::array<double, 2> far = {view_->detected[i][0] + kGain * (view_->reprojected[i][0] - view_->detected[i][0]),
                                       view_->detected[i][1] + kGain * (view_->reprojected[i][1] - view_->detected[i][1])};
    p.setPen(QPen(QColor("#fbbc04"), 1.2));
    p.drawLine(d, map(far));
    p.setPen(QPen(QColor("#34a853"), 1.5));
    p.drawEllipse(d, 3.5, 3.5);
    const QPointF r = map(view_->reprojected[i]);
    p.setPen(QPen(QColor("#ea4335"), 1.5));
    p.drawLine(r + QPointF(-3, -3), r + QPointF(3, 3));
    p.drawLine(r + QPointF(-3, 3), r + QPointF(3, -3));
  }
  p.setPen(Qt::white);
  p.drawText(QRectF(6, 2, width() - 12, 18), Qt::AlignLeft | Qt::AlignVCenter,
             QString("%1%2 — RMS %3 px   (green: detected, red: reprojected, yellow: error ×10)")
                 .arg(QString::fromStdString(view_->name), view_->holdout ? " (held out)" : "")
                 .arg(view_->rms_px, 0, 'f', 2));
}

// ================================================================ ResultView

ResultView::ResultView(QWidget* parent) : QWidget(parent) {
  auto* lay = new QVBoxLayout(this);
  lay->setContentsMargins(0, 0, 0, 0);
  scroll_ = new QScrollArea;
  scroll_->setWidgetResizable(true);
  lay->addWidget(scroll_);
  show_message("Select a run.");
}

void ResultView::show_message(const QString& text) {
  ev_ = {};
  auto* l = new QLabel(text);
  l->setAlignment(Qt::AlignCenter);
  set_role(l, "panel", "ground");
  scroll_->setWidget(l);
}

void ResultView::set_evidence(engine::ResultEvidence ev) {
  ev_ = std::move(ev);
  auto* content = new QWidget;
  auto* lay = new QVBoxLayout(content);
  // The same strip for every kind: state (as the Workflow and Status pages show it), run, validation.
  const QString outcome = QString::fromStdString(ev_.validation_outcome.empty() ? "not validated" : ev_.validation_outcome_text);
  const QString state_color = phase_color(static_cast<engine::StepPhase>(ev_.phase), !ev_.caution.empty());
  auto* head = new QLabel((QString("<b>%1</b><br><span style='color:%2;font-weight:bold'>%3</span>"
                                   " &nbsp;·&nbsp; run: %4 &nbsp;·&nbsp; validation: %5<br><span style='color:") + ink::kQuiet + "'>%6</span>")
                              .arg(QString::fromStdString(ev_.title).toHtmlEscaped(), state_color,
                                   QString::fromStdString(ev_.state).toHtmlEscaped(), QString::fromStdString(ev_.status), outcome,
                                   QString::fromStdString(ev_.message).toHtmlEscaped()));
  head->setObjectName("result_state");
  head->setTextFormat(Qt::RichText);
  head->setWordWrap(true);
  lay->addWidget(head);
  // Why it did not pass: the failed checks with what to change, or why the run failed.
  if (!ev_.failed_checks.empty() || !ev_.run_failure.empty()) {
    QString why = "<b>Why it did not pass</b>";
    if (!ev_.run_failure.empty()) {
      why += "<ul style='margin:2px'>";
      for (const auto& line : ev_.run_failure) why += "<li>" + QString::fromStdString(line).toHtmlEscaped() + "</li>";
      why += "</ul>";
    }
    if (!ev_.failed_checks.empty()) {
      why += "<table cellspacing='0' cellpadding='3'><tr><th align='left'>Check</th><th align='left'>Measured</th>"
             "<th align='left'>Limit</th><th align='left'>What to change</th></tr>";
      for (const auto& f : ev_.failed_checks) {
        why += (QString("<tr><td valign='top'>%1 <span style='color:") + ink::kQuiet + "'>(%2, %3)</span></td><td valign='top'>%4</td>"
                        "<td valign='top'>%5</td><td valign='top'>%6</td></tr>")
                   .arg(QString::fromStdString(f.title).toHtmlEscaped(), QString::fromStdString(f.check_class),
                        QString::fromStdString(f.status), QString::fromStdString(f.value.empty() ? "—" : f.value).toHtmlEscaped(),
                        QString::fromStdString(f.limit.empty() ? "—" : f.limit).toHtmlEscaped(),  // "<=" is not a tag
                        QString::fromStdString(f.advice).toHtmlEscaped());
      }
      why += "</table>";
    }
    auto* box = new QLabel(why);
    box->setObjectName("why_failed");
    box->setTextFormat(Qt::RichText);
    box->setWordWrap(true);
    box->setStyleSheet(QString(kFailedBox) + "padding:6px");
    lay->addWidget(box);
  }
  if (!ev_.caution.empty()) {
    auto* c = new QLabel("<b>Caution:</b> " + QString::fromStdString(ev_.caution).toHtmlEscaped());
    c->setTextFormat(Qt::RichText);
    c->setWordWrap(true);
    c->setStyleSheet(QString(kCautionBox) + "padding:6px");
    lay->addWidget(c);
  }

  if (ev_.pose) {  // where the sensors are; the numbers are below, in the summary and here in words
    auto* drawing = new PoseView;
    drawing->setObjectName("result_pose");
    drawing->setFixedHeight(480);
    drawing->setMaximumWidth(900);
    drawing->set_pose(ev_.pose);
    QStringList lines{qs(ev_.pose->sentence)};
    if (!ev_.pose->note.empty()) lines << qs(ev_.pose->note);
    for (const auto& n : ev_.pose->numbers) lines << "• " + qs(n);
    auto* words = new QLabel(lines.join("\n"));
    words->setObjectName("result_pose_text");
    words->setWordWrap(true);
    words->setTextInteractionFlags(Qt::TextSelectableByMouse);
    lay->addWidget(drawing), lay->addWidget(words);
  }

  // Summary (left) and quality hints (right).
  auto* top = new QHBoxLayout;
  auto* sum = new QGridLayout;
  int row = 0;
  for (const auto& [k, v] : ev_.summary) {
    auto* kl = new QLabel("<b>" + QString::fromStdString(k).toHtmlEscaped() + "</b>");
    auto* vl = new QLabel(QString::fromStdString(v));
    vl->setTextInteractionFlags(Qt::TextSelectableByMouse);
    vl->setWordWrap(true);
    sum->addWidget(kl, row, 0, Qt::AlignTop);
    sum->addWidget(vl, row, 1, Qt::AlignTop);
    ++row;
  }
  sum->setColumnStretch(1, 1);
  sum->setRowStretch(row, 1);
  auto* sumw = new QWidget;
  sumw->setLayout(sum);
  top->addWidget(sumw, 1, Qt::AlignTop);
  QString hints;
  for (const auto& h : ev_.hints) {
    QString icon, color;
    switch (h.level) {
      case engine::QualityHint::Level::Good: icon = "✓", color = ink::kGood; break;
      case engine::QualityHint::Level::Info: icon = "ℹ", color = ink::kStep; break;
      case engine::QualityHint::Level::Warning: icon = "▲", color = ink::kCareful; break;
      case engine::QualityHint::Level::Problem: icon = "✗", color = ink::kBad; break;
    }
    hints += QString("<tr><td valign='top' style='color:%1;padding-right:6px'><b>%2</b></td><td>%3</td></tr>")
                 .arg(color, icon, QString::fromStdString(h.text).toHtmlEscaped());
  }
  auto* hl = new QLabel("<b>Quality</b><table cellspacing='0' cellpadding='2'>" + hints + "</table>");
  hl->setObjectName("quality_hints");
  hl->setTextFormat(Qt::RichText);
  hl->setWordWrap(true);
  hl->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  hl->setMinimumWidth(460);
  top->addWidget(hl, 1, Qt::AlignTop);
  lay->addLayout(top);

  // Plots, two per row, each with its caption.
  auto* grid = new QGridLayout;
  for (std::size_t i = 0; i < ev_.plots.size(); ++i) {
    auto* box = new QWidget;
    auto* bl = new QVBoxLayout(box);
    bl->setContentsMargins(0, 0, 0, 0);
    bl->addWidget(new PlotWidget(ev_.plots[i]));
    if (!ev_.plots[i].caption.empty()) {
      auto* cap = new QLabel(QString::fromStdString(ev_.plots[i].caption));
      cap->setWordWrap(true);
      cap->setStyleSheet(QString("color:") + ink::kQuiet);
      bl->addWidget(cap);
    }
    grid->addWidget(box, static_cast<int>(i / 2), static_cast<int>(i % 2), Qt::AlignTop);
  }
  lay->addLayout(grid);

  for (const auto& t : ev_.tables) {
    lay->addWidget(new QLabel("<b>" + QString::fromStdString(t.title).toHtmlEscaped() + "</b>"));
    auto* tw = new QTableWidget(static_cast<int>(t.rows.size()), static_cast<int>(t.columns.size()));
    QStringList cols;
    for (const auto& c : t.columns) cols << QString::fromStdString(c);
    tw->setHorizontalHeaderLabels(cols);
    tw->verticalHeader()->setVisible(false);
    tw->setEditTriggers(QAbstractItemView::NoEditTriggers);
    for (std::size_t r = 0; r < t.rows.size(); ++r) {
      for (std::size_t c = 0; c < t.rows[r].size(); ++c) {
        tw->setItem(static_cast<int>(r), static_cast<int>(c), new QTableWidgetItem(QString::fromStdString(t.rows[r][c])));
      }
    }
    tw->resizeColumnsToContents();
    tw->setFixedHeight(std::min(300, tw->horizontalHeader()->height() + 4 + tw->verticalHeader()->length()));
    lay->addWidget(tw);
  }

  if (!ev_.views.empty()) {
    lay->addWidget(new QLabel("<b>Views</b> (worst first; select one to see its corners)"));
    auto* split = new QSplitter;
    auto* list = new QListWidget;
    list->setObjectName("views");
    for (const auto& v : ev_.views) {
      auto* it = new QListWidgetItem(QString("%1 px  %2%3")
                                         .arg(v.rms_px, 0, 'f', 2)
                                         .arg(QString::fromStdString(fs::path(v.name).filename().string()))
                                         .arg(v.holdout ? "  (held out)" : ""));
      it->setToolTip(QString::fromStdString(v.name));
      list->addItem(it);
    }
    list->setMinimumWidth(300);
    auto* overlay = new ViewOverlayWidget;
    split->addWidget(list);
    split->addWidget(overlay);
    split->setStretchFactor(1, 3);
    split->setFixedHeight(460);
    connect(list, &QListWidget::currentRowChanged, overlay, [this, overlay](int r) {
      overlay->set_view(r >= 0 && r < static_cast<int>(ev_.views.size()) ? &ev_.views[static_cast<std::size_t>(r)] : nullptr);
    });
    list->setCurrentRow(0);
    lay->addWidget(split);
  }
  if (!ev_.images.empty()) {
    lay->addWidget(new QLabel("<b>Evidence images</b>"));
    auto* imgs = new EvidenceView;
    std::vector<std::pair<QString, QString>> list;
    for (const auto& [caption, path] : ev_.images) list.emplace_back(QString::fromStdString(caption), QString::fromStdString(path));
    imgs->set_images(list);
    imgs->setFixedHeight(460);
    lay->addWidget(imgs);
  }
  if (!ev_.missing.empty()) {
    QStringList m;
    for (const auto& x : ev_.missing) m << QString::fromStdString(x);
    auto* ml = new QLabel("Not available for this run: " + m.join("; "));
    ml->setWordWrap(true);
    ml->setStyleSheet(QString("color:") + ink::kQuiet);
    lay->addWidget(ml);
  }
  lay->addStretch(1);
  set_role(content, "panel", "ground");  // the plots are white: one ground for all
  scroll_->setWidget(content);
}

}  // namespace mscal::gui
