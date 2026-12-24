// The History page reads what its rows share once for a fill, not once for each row (KI-48). Counted as the opening of files, which
// the kernel reports (inotify), and not as time, which differs between computers. Offscreen.

#include <gtest/gtest.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <map>
#include <set>

#include <sys/inotify.h>
#include <unistd.h>

#include <QTableWidget>

#include "gui.hpp"
#include "gui_test_util.hpp"
#include "input_scene.hpp"
#include "mscal/engine/workflow.hpp"

namespace mscal::gui {
namespace {

namespace fs = std::filesystem;

// Reports the opening of files of a folder; `fd` < 0 and `why` when this computer cannot (no inotify, no watch left).
struct Watch {
  explicit Watch(const fs::path& folder) : fd(inotify_init1(IN_NONBLOCK)) {
    if (fd >= 0 && inotify_add_watch(fd, folder.c_str(), IN_OPEN) >= 0) return;
    why = std::strerror(errno);
    if (fd >= 0) close(fd);
    fd = -1;
  }
  ~Watch() {
    if (fd >= 0) close(fd);
  }
  Watch(const Watch&) = delete;
  Watch& operator=(const Watch&) = delete;
  int fd;
  std::string why;
};

// How often each file was opened while `f` ran.
template <typename F>
std::map<std::string, int> opened(const Watch& watch, F f) {
  std::map<std::string, int> times;
  const int fd = watch.fd;
  f();
  alignas(inotify_event) char buf[65536];
  for (ssize_t n; (n = read(fd, buf, sizeof(buf))) > 0;) {
    for (ssize_t at = 0; at < n;) {
      const auto* e = reinterpret_cast<const inotify_event*>(buf + at);
      if (e->mask & IN_Q_OVERFLOW) throw std::runtime_error("more openings than the kernel keeps");
      if (e->len > 0 && !(e->mask & IN_ISDIR)) ++times[e->name];
      at += static_cast<ssize_t>(sizeof(inotify_event) + e->len);
    }
  }
  return times;
}

TEST(GuiHistory, WhatTheRowsShareIsReadOnceForAFillAndEveryRowSaysTheSame) {
  ui_test::App app;
  std::map<int, int> most;  // number of runs -> how often the validation read most often was opened
  for (const int more : {4, 24}) {
    SCOPED_TRACE(more);
    const fs::path root = fs::temp_directory_path() / ("mscal_gui_history_" + new_id("t"));
    const auto scene = testing::input_scene(root, testing::CameraFrom::Ours);
    {
      auto e = engine::Engine::open_workspace(root / "ws").value();
      const auto first = e->store().run(scene.run_id).value();
      std::set<std::string> own;  // the validations of the runs added here; the camera's is looked up by each row that names it
      for (int i = 0; i < more; ++i) {
        auto r = first;
        r.content_sha256.clear();
        own.insert(testing::in_use(*e, r, false).validation_id + ".json");
      }
      HistoryPage page;
      page.set_engine(e.get());
      const Watch watch(root / "ws" / "validations");
      if (watch.fd < 0) {
        fs::remove_all(root);
        GTEST_SKIP() << "the opening of files cannot be watched here: " << watch.why;
      }
      const auto times = opened(watch, [&] { page.refresh(); });
      for (const auto& name : own) {
        ASSERT_TRUE(times.count(name)) << name;  // the counting works
        most[more] = std::max(most[more], times.at(name));
      }
      auto* rows = page.findChild<QTableWidget*>("runs");
      ASSERT_NE(rows, nullptr);
      ASSERT_EQ(rows->rowCount(), more + 2);  // with the camera's and the one in use
      std::set<QString> said;
      for (int i = 0; i < rows->rowCount(); ++i) {
        const auto run = e->store().run(rows->item(i, 0)->text().toStdString());
        ASSERT_TRUE(run.ok());
        const auto alone = engine::describe_run(*e, run.value());  // reads everything itself
        EXPECT_EQ(rows->item(i, 2)->text().toStdString(), alone.label);
        EXPECT_EQ(rows->item(i, 2)->foreground().color(), QColor(phase_color(alone.phase, !alone.caution.empty())));
        said.insert(rows->item(i, 2)->text());
      }
      EXPECT_EQ(said, (std::set<QString>{"Adopted", "Validated — ready to adopt"}));

      // Nothing is kept for the next fill: what changed in between is shown.
      model::AdoptionEvent ev;
      const auto newest = e->store().runs().back();
      for (const auto& v : e->store().validations()) {
        if (v.run_id == newest.id) ev.validation_id = v.id;
      }
      ev.type = "adopt", ev.slot_key = scene.slot, ev.run_id = newest.id;
      ASSERT_TRUE(e->store().append_event(ev).ok());
      page.refresh();
      for (int i = 0; i < rows->rowCount(); ++i) {
        const std::string id = rows->item(i, 0)->text().toStdString();
        if (id == newest.id) EXPECT_EQ(rows->item(i, 2)->text(), "Adopted");
        if (id == scene.run_id) EXPECT_EQ(rows->item(i, 2)->text(), "Validated — ready to adopt");
      }
    }
    fs::remove_all(root);
  }
  EXPECT_EQ(most[24], most[4]) << "each record is read again for every row";
}

}  // namespace
}  // namespace mscal::gui
