#pragma once

// Helpers for tests that drive the real Qt widgets (offscreen).

#include <gtest/gtest.h>

#include <functional>
#include <iostream>

#include <QApplication>
#include <QElapsedTimer>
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
