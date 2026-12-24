// "All three" on the simple page (offscreen; results read off a made-up rig, never seen on real data). MSCAL_GUI_SHOTS=<folder> keeps the
// pictures.

#include <gtest/gtest.h>

#include <memory>

#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>

#include "gui.hpp"
#include "gui_test_util.hpp"
#include "look.hpp"
#include "loop_scene.hpp"

namespace mscal::gui {
namespace {

using namespace mscal::testing;
namespace fs = std::filesystem;

class GuiLoop : public ::testing::Test {
 protected:
  void SetUp() override { root_ = fs::temp_directory_path() / new_id("mscal_gui_loop"); }
  void TearDown() override { w_.reset(), fs::remove_all(root_); }
  // A window on a workspace with these results in use.
  void window(const std::function<void(LoopScene&)>& fill) {
    w_.reset();
    const fs::path ws = root_ / new_id("ws");
    {
      auto s = loop_scene(ws);
      in_use(*s.e, camera_run(s.cam, "camera_intrinsics.opencv"));  // step 1
      fill(s);
    }
    w_ = std::make_unique<MainWindow>();
    w_->show_simple(true), w_->resize(1280, 860), w_->show();
    ASSERT_TRUE(w_->open_workspace(QString::fromStdString(ws.string())));
    settle();
  }
  static void settle() {
    for (int i = 0; i < 12; ++i) QApplication::processEvents();
  }
  SimplePage& page() { return *w_->simple(); }
  QPushButton* b(const char* name) { return page().findChild<QPushButton*>(name); }
  void press(const char* name) { b(name)->setFocus(), b(name)->click(), settle(); }  // as the mouse does
  std::string text(const char* name) { return page().findChild<QLabel*>(name)->text().toStdString(); }
  LoopView* view() { return page().findChild<LoopView*>("simple_loop"); }
  void shot(const std::string& name) {
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(w_->grab().save(QString("%1/%2.png").arg(dir, name.c_str())));
  }
  static Rig off(double deg, const V3& by) {
    Rig r;
    r.camera = r.camera.turned(1, deg).moved(by);
    return r;
  }
  ui_test::App app_;
  fs::path root_;
  std::unique_ptr<MainWindow> w_;
};

TEST_F(GuiLoop, OfferedWithTwoOfTheThree) {
  for (const char* kind : {"camera_imu", "lidar_imu", "lidar_camera"}) {
    window([&](LoopScene& s) { adopt_from(s, kind); });
    EXPECT_FALSE(b("simple_all_three")->isVisible()) << kind;
  }
}

// The rig as two results give it. What no result holds is dashed and said to be worked out; there is no gap to speak of.
TEST_F(GuiLoop, TheRigFromTwoResults) {
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  const std::array<std::array<const char*, 3>, 3> cases{{{"camera_imu", "lidar_imu", "LiDAR + camera"}, {"camera_imu", "lidar_camera", "LiDAR + IMU"}, {"lidar_imu", "lidar_camera", "camera + IMU"}}};
  for (std::size_t i = 0; i < cases.size(); ++i) {
    window([&](LoopScene& s) { adopt_from(s, cases[i][0]), adopt_from(s, cases[i][1]); });
    ASSERT_TRUE(b("simple_all_three")->isVisible()) << i;
    press("simple_all_three");
    EXPECT_TRUE(view()->isVisible()) << i;
    EXPECT_EQ(text("simple_headline"), "Two of three");
    EXPECT_NE(text("simple_hint").find(std::string("No ") + cases[i][2] + " result in use for these sensors. The dashed part is worked out from the other two, not measured."), std::string::npos) << text("simple_hint");
    EXPECT_NE(text("simple_details_text").find("Worked out from the other two, not measured: the "), std::string::npos) << text("simple_details_text");
    EXPECT_EQ(view()->loop().missing_kind, i == 0 ? "lidar_camera" : i == 1 ? "lidar_imu" : "camera_imu");
    EXPECT_EQ((text("simple_headline") + text("simple_hint") + text("simple_notes")).find("apart"), std::string::npos);
    ASSERT_EQ(view()->loop().sensors.size(), 2u);
    EXPECT_EQ(view()->loop().sensors[0].worked_out, i == 1);  // the LiDAR
    EXPECT_EQ(view()->loop().sensors[1].worked_out, i == 2);  // the camera
    for (const int height : {860, 720, 670}) {
      w_->resize(1280, height), settle();
      EXPECT_EQ(page().findChild<QScrollArea*>("simple_scroll")->verticalScrollBar()->maximum(), 0) << i << " " << height;
      shot("two_" + std::to_string(i) + "_" + std::to_string(height));
    }
  }
}

// The record of one of the two was changed: nothing is worked out from it, and nothing drawn.
TEST_F(GuiLoop, NothingIsWorkedOutFromAResultThatCannotBeUsed) {
  window([&](LoopScene& s) {
    adopt_from(s, "camera_imu");
    change_record(s, adopt_from(s, "lidar_imu").run_id, "2026-12-21", "2026-12-23");
  });
  press("simple_all_three");
  EXPECT_EQ(text("simple_headline"), "Not compared");
  EXPECT_FALSE(view()->isVisible());
  EXPECT_NE(text("simple_notes").find("LiDAR + IMU: its record was changed after it was sealed"), std::string::npos) << text("simple_notes");
  EXPECT_EQ((text("simple_notes") + text("simple_details_text")).find("orked out"), std::string::npos) << text("simple_details_text");
}

TEST_F(GuiLoop, TheNumbersThePictureAndNoVerdict) {
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  window([](LoopScene& s) { adopt_from(s, "camera_imu"), adopt_from(s, "lidar_imu"), adopt_from(s, "lidar_camera", off(4, {0.03, -0.05, 0.02})); });
  press("simple_all_three");
  EXPECT_EQ(text("simple_headline"), "4.00° and 61.6 mm apart");
  EXPECT_EQ(text("simple_hint"), engine::kLoopMeaning);
  EXPECT_TRUE(view()->isVisible());
  const std::string notes = text("simple_notes");
  for (const char* line : {"camera + IMU: passed its checks, computed 2026-12-20\nits two halves differ by 0.31° and 12.1 mm", "LiDAR + IMU: passed its checks, a candidate, computed 2026-12-21",
                           "LiDAR + camera: passed its checks, a candidate, computed 2026-12-22"}) {
    EXPECT_NE(notes.find(line), std::string::npos) << notes;
  }
  const std::string details = text("simple_details_text");
  for (const char* line : {"Along the IMU's axes", "No limit is set", "can partly cancel", "LiDAR's own origin", "Time, worked out and not checked"}) EXPECT_NE(details.find(line), std::string::npos) << line;
  // Nothing on it says good or bad, and nothing can be pressed for it.
  for (const char* sign : {"✓", "✗"}) EXPECT_EQ((text("simple_headline") + text("simple_hint") + notes + details).find(sign), std::string::npos);
  for (const char* name : {"simple_start", "simple_compute", "simple_use", "simple_save"}) EXPECT_FALSE(b(name)->isVisible()) << name;
  for (const int height : {860, 720, 670}) {
    w_->resize(1280, height), settle();
    EXPECT_TRUE(view()->isVisible()) << height;
    EXPECT_EQ(page().findChild<QScrollArea*>("simple_scroll")->verticalScrollBar()->maximum(), 0) << height;
    for (std::size_t side = 0; side < 3; ++side) EXPECT_EQ(view()->names(side).size(), 3u) << height << " " << side;
    shot("loop_" + std::to_string(height));
  }
  // And back to a step.
  press("simple_camera_imu");
  EXPECT_FALSE(view()->isVisible() || b("simple_all_three")->isChecked());
  EXPECT_TRUE(b("simple_start")->isVisible() && b("simple_camera_imu")->isChecked());
}

// Each sensor on the side where it is: right is more, up is more, at one scale in all three views.
TEST_F(GuiLoop, TheDrawingIsToScaleAndNotMirrored) {
  window([](LoopScene& s) { adopt_from(s, "camera_imu"), adopt_from(s, "lidar_imu"), adopt_from(s, "lidar_camera"); });
  press("simple_all_three");
  const auto* v = view();
  double k = 0;
  for (std::size_t side = 0; side < 3; ++side) {
    const auto& s = engine::kPoseSides[side];
    const QPointF imu = v->place(side, {});
    for (const auto& sensor : v->loop().sensors) {
      const QPointF d = v->place(side, sensor.place) - imu;
      const double right = sensor.place[static_cast<std::size_t>(s.right)], up = sensor.place[static_cast<std::size_t>(s.up)];
      if (k == 0) k = d.x() / right;
      EXPECT_GT(k, 0);
      EXPECT_NEAR(d.x(), k * right, 1e-6);
      EXPECT_NEAR(-d.y(), k * up, 1e-6);
    }
  }
  shot("loop_agree");
}

TEST_F(GuiLoop, WhyThereIsNoGap) {
  window([](LoopScene& s) {
    const std::string cam1 = need(s.e->add_sensor("cam1", model::SensorRole::Camera)).id;
    adopt_from(s, "camera_imu"), adopt_from(s, "lidar_imu"), adopt_from(s, "lidar_camera", {}, {cam1, s.lidar});
  });
  press("simple_all_three");
  EXPECT_EQ(text("simple_headline"), "Two of three");
  EXPECT_NE(text("simple_hint").find("LiDAR + camera (cam1, lidar0)"), std::string::npos) << text("simple_hint");
  // The page stands for no camera where there are two, so the panel says of which ones it speaks.
  for (const char* of : {"camera + IMU (cam0, imu0): passed", "LiDAR + IMU (lidar0, imu0): passed"}) EXPECT_NE(text("simple_notes").find(of), std::string::npos) << text("simple_notes");
  EXPECT_FALSE(view()->loop().gap.has_value());
  shot("loop_other_sensors");
}

}  // namespace
}  // namespace mscal::gui
