// Step 1 recorded twice, on the simple page (KI-63; offscreen, made-up results). MSCAL_GUI_SHOTS=<folder> keeps the pictures.

#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <memory>

#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>

#include "focal_scene.hpp"
#include "gui.hpp"
#include "gui_test_util.hpp"
#include "look.hpp"
#include "tree_path.hpp"

namespace mscal::gui {
namespace {

using namespace mscal::testing;
using State = engine::FocalTwice::State;
namespace fs = std::filesystem;

class GuiFocal : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / new_id("mscal_gui_focal");
    setenv("MSCAL_HARDWARE_POLICY", (root_ / "config" / "hardware.json").c_str(), 1);  // never this machine's own
  }
  void TearDown() override { w_.reset(), unsetenv("MSCAL_HARDWARE_POLICY"), fs::remove_all(root_); }
  // The page with `now` in use and `other`, when there is one, from an earlier recording.
  void window(const MadeUpLens& now, const std::optional<MadeUpLens>& other, QSize size = {1280, 860}) {
    w_.reset();
    ws_ = root_ / new_id("ws");
    {
      auto e = stored(engine::Engine::create_workspace(ws_, "ws", model::WorkspaceKind::Project));
      const auto cam = stored(e->add_sensor("camera", model::SensorRole::Camera)).id;
      if (other) store_lens(*e, cam, *other);
      auto in_use = now;
      in_use.adopt = true, in_use.recording = "now", in_use.finished_at = "2026-12-31T02:00:00.000Z";
      store_lens(*e, cam, in_use);
    }
    said_ = cli("status");  // before the window takes the folder
    w_ = std::make_unique<MainWindow>();
    w_->show_simple(true), w_->resize(size), w_->show();
    ASSERT_TRUE(w_->open_workspace(QString::fromStdString(ws_.string())));
    for (int i = 0; i < 12; ++i) QApplication::processEvents();
  }
  template <typename T = QLabel>
  T* part(const char* name) { return w_->simple()->findChild<T*>(name); }
  FocalRow* row() { return part<FocalRow>("simple_focal"); }
  std::string cli(const std::string& args) {
    const std::string cmd = "'" + tree_path(MSCAL_CLI) + "' -w '" + ws_.string() + "' " + args + " 2>&1";
    std::unique_ptr<FILE, int (*)(FILE*)> p(popen(cmd.c_str(), "r"), pclose);
    std::string out;
    std::array<char, 4096> buf{};
    while (p && fgets(buf.data(), static_cast<int>(buf.size()), p.get())) out += buf.data();
    return out;
  }
  void shot(const char* name) {
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) w_->grab().save(QString("%1/%2.png").arg(dir, name));
  }
  // The words are whole: nothing is cut, and the row is no wider than its panel.
  void whole() {
    for (const char* n : {"simple_focal_title", "simple_focal_values", "simple_focal_advice"}) {
      const auto* l = part(n);
      EXPECT_TRUE(l->isVisible()) << n;
      EXPECT_GE(l->height(), l->heightForWidth(l->width())) << n;
      EXPECT_TRUE(row()->rect().contains(QRect(l->mapTo(row(), QPoint()), l->size()))) << n;
    }
    EXPECT_EQ(part<QScrollArea>("simple_scroll")->horizontalScrollBar()->maximum(), 0);
  }
  ui_test::App app_;
  fs::path root_, ws_;
  std::string said_;  // what `mscal status` says of the same folder
  std::unique_ptr<MainWindow> w_;
};

MadeUpLens lens(double f) {
  MadeUpLens l;
  l.fx = f, l.fy = f - 1;
  return l;
}
int green(const QImage& i) {
  int n = 0;
  for (int y = 0; y < i.height(); ++y) {
    for (int x = 0; x < i.width(); ++x) {
      const QColor c = i.pixelColor(x, y);
      n += c.green() > c.red() + 25 && c.green() > c.blue() + 25;
    }
  }
  return n;
}

TEST_F(GuiFocal, EachCaseIsShownAndTheResultStaysAsItIs) {
  MadeUpLens half = lens(1191.5), fisheye = lens(2383.1), board = lens(2383.1), beyond = lens(2300);
  half.width = 960, half.height = 600, fisheye.model = "pinhole-equi", board.rows = 6;
  struct Case {
    const char* name;
    std::optional<MadeUpLens> other;
    std::optional<State> state;
  };
  const Case cases[] = {{"1_no_other", {}, {}}, {"2_near", lens(2405.2), State::Near}, {"3_far", lens(2383.1), State::Far}, {"4_very_far", beyond, State::Far},
                        {"5_far_other_board", board, State::Far}, {"6_other_size", half, State::OtherSize}, {"7_other_model", fisheye, State::OtherModel}};
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    window(lens(2410.4), c.other);
    // Whatever it says: in use, passed, nothing blocked.
    EXPECT_EQ(part("simple_headline")->text(), "Calibrated");
    EXPECT_EQ(part<StatePanel>("state_panel")->tone(), Tone::Passed);
    EXPECT_TRUE(part<QPushButton>("simple_save")->isEnabled());
    shot(c.name);
    ASSERT_EQ(row()->isVisible(), c.state.has_value());
    if (!c.state) {
      EXPECT_EQ(said_.find("Focal length"), std::string::npos);
      continue;
    }
    const auto f = row()->shown();
    EXPECT_EQ(f->state, *c.state);
    whole();
    EXPECT_EQ(green(row()->grab().toImage()), 0);  // two that are near each other are not a passed check
    EXPECT_EQ(part<QWidget>("simple_focal_sign")->isVisible(), *c.state == State::Far);  // a sign of its own shape, not the colour alone
    EXPECT_EQ(part("simple_focal_values")->text().contains("2410.4 px"), *c.state == State::Near || *c.state == State::Far);
    // The terminal has the same words.
    for (const auto& line : {f->title, f->advice}) {
      EXPECT_NE(said_.find(line), std::string::npos) << line << "\n" << said_;
    }
    for (const auto& d : f->details) {
      EXPECT_NE(said_.find(d), std::string::npos) << d;
      const QString here = qs(d).replace(qs(f->other_finished_at), local_time(f->other_finished_at));  // this computer's time, as in the row
      EXPECT_TRUE(part("simple_details_text")->text().contains(here)) << here.toStdString();
    }
    EXPECT_FALSE(part("simple_details_text")->text().contains(qs(f->other_finished_at)));
  }
}

TEST_F(GuiFocal, IsWholeInASmallWindowAndGoesWithTheStep) {
  window(lens(2410.4), lens(2383.1), {1000, 640});
  whole();
  shot("8_small_window");
  part<QPushButton>("simple_camera_imu")->click();
  EXPECT_FALSE(row()->isVisible());
  part<QPushButton>("simple_camera")->click();
  EXPECT_TRUE(row()->isVisible());
}

}  // namespace
}  // namespace mscal::gui
