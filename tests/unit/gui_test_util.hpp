#pragma once

// Helpers for tests that drive the real Qt widgets (offscreen).

#include <gtest/gtest.h>

#include <functional>
#include <iostream>
#include <string>

#include <QApplication>
#include <QElapsedTimer>
#include <QFontInfo>
#include <QFontMetrics>
#include <QPushButton>
#include <QTabWidget>
#include <QTimer>

#include "gui.hpp"

namespace mscal::gui::ui_test {

// One QApplication per test (offscreen).
struct App {
  int argc = 1;
  char name[16] = "test_gui";
  char* argv[2] = {name, nullptr};
  QApplication app{argc, argv};
};

// The application's type at a height in pixels while this lives, whatever the family and the dots per inch are here: what fits in a window
// depends on it. The largest size that has the height, the one that needs the most room. `height`: what it came to.
struct TypeOfHeight {
  explicit TypeOfHeight(int px) {
    QFont f = was;
    for (double pt = 4; pt <= 40; pt += 0.1) {
      f.setPointSizeF(pt);
      if (const int h = QFontMetrics(f).height(); h > px) break;
      else size = pt, height = h;
    }
    f.setPointSizeF(size);
    QApplication::setFont(f);
  }
  ~TypeOfHeight() { QApplication::setFont(was); }
  TypeOfHeight(const TypeOfHeight&) = delete;
  TypeOfHeight& operator=(const TypeOfHeight&) = delete;
  std::string text() const { return QFontInfo(QApplication::font()).family().toStdString() + ", " + std::to_string(height) + " px high (" + std::to_string(size) + " pt)"; }

  const QFont was = QApplication::font();
  double size = 4;
  int height = 0;
};
inline constexpr int kDesktopType = 17;  // [px] of an Ubuntu desktop: Ubuntu, 11 pt at 96 dpi

inline QPushButton* button(QWidget* root, const QString& text) {
  for (auto* b : root->findChildren<QPushButton*>()) {
    if (b->text() == text) return b;
  }
  return nullptr;
}

// Switches to the tab whose label starts with `label` (tab order may change) and returns its page.
inline QWidget* open_tab(MainWindow& w, const QString& label) {
  for (int i = 0; i < w.tabs()->count(); ++i) {
    if (w.tabs()->tabText(i).startsWith(label)) {
      w.tabs()->setCurrentIndex(i);
      return w.tabs()->widget(i);
    }
  }
  ADD_FAILURE() << "no tab " << label.toStdString();
  return nullptr;
}

inline bool wait_until(const std::function<bool()>& cond, int ms) {
  QElapsedTimer t;
  t.start();
  while (!cond()) {
    if (t.elapsed() > ms) return false;
    QApplication::processEvents(QEventLoop::AllEvents, 50);
  }
  if (t.elapsed() > 5000) std::cout << "waited " << t.elapsed() / 1000 << " s (limit " << ms / 1000 << " s)" << std::endl;  // how near a slow machine is
  return true;
}

// Runs `f` on the next modal dialog once it is up.
inline void on_modal(std::function<void(QWidget*)> f) {
  auto* poll = new QTimer;
  poll->setInterval(100);
  QObject::connect(poll, &QTimer::timeout, [poll, f] {
    if (QWidget* m = QApplication::activeModalWidget()) {
      poll->stop();
      poll->deleteLater();
      f(m);
    }
  });
  poll->start();
}

}  // namespace mscal::gui::ui_test
