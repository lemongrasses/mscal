// The drawing of a result on the simple page (offscreen, hand-built results with a known answer): the sensor is on the side
// where it is, and the page and the terminal say the same. MSCAL_GUI_SHOTS=<folder> keeps the pictures.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <memory>

#include <QLabel>
#include <QPushButton>

#include "gui.hpp"
#include "gui_test_util.hpp"
#include "look.hpp"
#include "mscal/core/ids.hpp"
#include "pose_scene.hpp"
#include "tree_path.hpp"

namespace mscal::gui {
namespace {

using engine::CollectKind;
using mscal::testing::pose_run;
using mscal::testing::pose_validation;
using model::Outcome;

void keep(QWidget& w, const char* name) {
  if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) {
    QApplication::processEvents();
    w.grab().save(QString("%1/%2.png").arg(dir, name));
  }
}

// The middle of everything drawn in one colour within a part of the picture; not asked of the widget.
std::optional<QPointF> middle_of(const QImage& all, const QRect& part, const QColor& colour) {
  double x = 0, y = 0;
  int n = 0;
  for (int v = part.top(); v <= part.bottom(); ++v) {
    for (int u = part.left(); u <= part.right(); ++u) {
      if (all.pixelColor(u, v) == colour) x += u, y += v, ++n;
    }
  }
  return n < 20 ? std::nullopt : std::optional<QPointF>(QPointF(x / n, y / n));
}

TEST(PoseViewTest, TheSensorIsOnTheSideWhereItIs) {
  ui_test::App app;
  const auto passed = pose_validation(Outcome::Passed);
  PoseView view;
  view.resize(800, 640);
  view.set_pose(engine::sensor_pose(pose_run("camera_imu"), &passed, false));
  const QImage all = view.grab().toImage();
  keep(view, "pose_known_mounting");
  // At (+10, -25, +40) cm. Top left: x right, y up; below it: x right, z up; beside that: y right, z up.
  struct Case {
    QRect part;
    int right, up;
  };
  const std::vector<Case> cases{{QRect(6, 30, 388, 284), +1, -1}, {QRect(6, 350, 388, 284), +1, +1}, {QRect(406, 350, 388, 284), -1, +1}};
  for (std::size_t i = 0; i < cases.size(); ++i) {
    SCOPED_TRACE(i);
    const auto imu = middle_of(all, cases[i].part, QColor("#e8eaed")), camera = middle_of(all, cases[i].part, QColor("#8ab4f8"));
    ASSERT_TRUE(imu && camera);
    EXPECT_GT(cases[i].right * (camera->x() - imu->x()), 8);
    EXPECT_GT(-cases[i].up * (camera->y() - imu->y()), 8);
  }
}

// How it is turned: its x along +y, its y nearly along +z, its z nearly along +x. The letters of its axes stand at their tips.
TEST(PoseViewTest, TheAxesPointWhereTheyPoint) {
  ui_test::App app;
  const auto passed = pose_validation(Outcome::Passed);
  PoseView view;
  view.resize(800, 640);
  const auto p = *engine::sensor_pose(pose_run("camera_imu"), &passed, false);
  view.set_pose(p);
  struct Case {
    std::size_t side;
    const char* letter;
    double right, up;
  };
  for (const auto& c : std::vector<Case>{{0, "x", 0, 1}, {0, "z", 1, 0}, {1, "y", 0, 1}, {1, "z", 1, 0}, {2, "x", 1, 0}, {2, "y", 0, 1}}) {
    SCOPED_TRACE(std::to_string(c.side) + c.letter);
    const auto w = view.written(c.side);
    const auto it = std::find_if(w.begin(), w.end(), [&](const auto& x) { return !x.bold && x.text == c.letter; });
    ASSERT_NE(it, w.end());
    const QPointF d = it->at.center() - view.place(c.side, p.offset_m);
    EXPECT_GT(c.right * d.x() - c.up * d.y(), 15);  // along the direction expected ...
    EXPECT_GT(c.right * d.x() - c.up * d.y(), std::abs(c.up * d.x() + c.right * d.y()));  // ... more than across it
  }
}

TEST(PoseViewTest, SmallAndLargeOffsetsAreVisibleAndFit) {
  ui_test::App app;
  const auto passed = pose_validation(Outcome::Passed);
  PoseView view;
  view.resize(700, 540);
  auto p = *engine::sensor_pose(pose_run("camera_imu"), &passed, false);
  for (const double size : {0.03, 1.0, 30.0}) {
    p.offset_m = {size, -size / 2, 0.7 * size};
    view.set_pose(p);
    for (std::size_t side = 0; side < 3; ++side) {
      const QPointF a = view.place(side, {}), b = view.place(side, p.offset_m);
      EXPECT_GT(std::hypot(b.x() - a.x(), b.y() - a.y()), 40) << size;
      for (const auto& q : {a, b}) EXPECT_TRUE(view.rect().adjusted(30, 30, -30, -30).contains(q.toPoint())) << size;
    }
    keep(view, size < 0.1 ? "pose_3cm" : size < 2 ? "pose_1m" : "pose_30m");
  }
}

// Also where the sensors lie on one line, on top of each other, or without a place: every word can be read. The numbers
// have the sign the result has.
TEST(PoseViewTest, NothingIsWrittenOverAnythingElse) {
  ui_test::App app;
  put_on_look();
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  SCOPED_TRACE("type " + type.text());
  ASSERT_EQ(type.height, ui_test::kDesktopType);
  const auto passed = pose_validation(Outcome::Passed);
  PoseView view;
  const auto known = *engine::sensor_pose(pose_run("camera_imu"), &passed, false);
  auto drum = *engine::sensor_pose(pose_run("lidar_imu"), &passed, true);
  drum.axes[0].direction = {1, 0, 0}, drum.axes[1].direction = {0, -1, 0}, drum.axes[2].direction = {0, 0, -1};  // as on the Hilti rig
  auto turned = known;
  turned.axes[0].direction = {0, -1, 0}, turned.axes[1].direction = {0, 0, -1}, turned.axes[2].direction = {1, 0, 0};
  std::vector<engine::SensorPose> all{*engine::sensor_pose(pose_run("camera_imu_rotation"), &passed, false)};
  for (auto p : {known, drum, turned}) {
    for (const auto& o : std::vector<std::array<double, 3>>{{0.017, 0.001, 0.123}, {-0.123, 0.001, 0.0}, {0, 0.12, 0}, {0, 0, -0.12}, {0, 0, 0}, {-0.024, -0.070, 0.017}, {0.278, -0.022, -0.131}}) {
      p.offset_m = o;
      all.push_back(p);
    }
  }
  for (const QSize size : {QSize(738, 474), QSize(738, 450), QSize(900, 480)}) {  // the page at 1280 x 800, and Advanced
    view.resize(size);
    for (std::size_t i = 0; i < all.size(); ++i) {
      view.set_pose(all[i]);
      for (std::size_t side = 0; side < 3; ++side) {
        const auto w = view.written(side);
        for (std::size_t a = 0; a < w.size(); ++a) {
          EXPECT_TRUE(QRectF(view.rect()).contains(w[a].at)) << i << " side " << side << " " << w[a].text.toStdString();
          for (std::size_t b = 0; b < a; ++b) {
            EXPECT_FALSE(w[a].at.intersects(w[b].at)) << i << " side " << side << " " << w[a].text.toStdString() << " / " << w[b].text.toStdString();
          }
        }
      }
      if (i == 0) keep(view, "pose_rotation_only");
      if (i == 8) keep(view, "pose_on_one_line");
    }
  }
  // The letters stay off the line between the sensors, also where an axis runs along it.
  view.resize(738, 474);
  auto rig = turned;
  rig.offset_m = {-0.092, 0.037, -0.012};
  drum.offset_m = {0.017, 0.001, 0.123};
  for (const auto& p : {known, drum, rig}) {
    view.set_pose(p);
    for (std::size_t side = 0; side < 3; ++side) {
      const QPointF from = view.place(side, {}), way = view.place(side, p.offset_m) - from;
      for (const auto& w : view.written(side)) {
        if (w.text.size() != 1) continue;
        for (int i = 0; i <= 200; ++i) {
          ASSERT_FALSE(w.at.contains(from + way * i / 200)) << p.sensor << " side " << side << " " << w.text.toStdString();
        }
      }
    }
  }
  view.set_pose(known);
  std::string words;
  for (const auto& w : view.written(0)) words += w.text.toStdString() + "\n";
  EXPECT_NE(words.find("x +10.0 cm\n"), std::string::npos) << words;
  EXPECT_NE(words.find("y −25.0 cm\n"), std::string::npos) << words;
}

// The words beside the views, in the views the page has at 1850 x 1016, 1280 x 640 and 1016 x 436: all of them there, none on another,
// and the scale line by itself. In the last one, the lowest there is, they do not all end above the view below: it is too low for this drawing.
TEST(PoseViewTest, TheWordsStayOffTheScaleLine) {
  ui_test::App app;
  put_on_look();
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);  // without a desktop Qt takes a larger one
  SCOPED_TRACE("type " + type.text());
  ASSERT_EQ(type.height, ui_test::kDesktopType);
  const auto passed = pose_validation(Outcome::Passed), weak = pose_validation(Outcome::Passed, model::CheckStatus::Failed);
  std::vector<engine::SensorPose> all;
  for (const char* kind : {"camera_imu", "lidar_imu", "camera_imu_rotation"}) {
    for (const auto* v : {&passed, &weak}) all.push_back(*engine::sensor_pose(pose_run(kind), v, std::string(kind) == "lidar_imu"));
  }
  EXPECT_TRUE(std::any_of(all.begin(), all.end(), [](const auto& p) { return p.has_position && !p.note.empty(); }));  // the most lines
  PoseView view;
  for (const QSize size : {QSize(1064, 640), QSize(739, 308), QSize(568, 240)}) {
    view.resize(size);
    const QRectF part(size.width() / 2.0, 0, size.width() / 2.0, size.height() / 2.0);
    std::size_t most = 0;
    for (const auto& p : all) {
      SCOPED_TRACE(p.sensor + " " + p.note + " " + std::to_string(size.width()));
      view.set_pose(p);
      const auto w = view.words();
      most = std::max(most, w.size());
      for (std::size_t a = 0; a < w.size(); ++a) {
        if (size.height() > 240) EXPECT_TRUE(part.contains(w[a].at)) << w[a].text.toStdString() << " ends at " << w[a].at.bottom();
        EXPECT_GE(w[a].size, 1);  // never smaller than the rest of the page
        if (a > 0) EXPECT_GE(w[a].at.top(), w[a - 1].at.bottom()) << w[a].text.toStdString();
      }
    }
    EXPECT_EQ(most, 7u);
    view.set_pose(all[1]);
    keep(view, size.width() > 1000 ? "pose_words_1064" : size.width() > 700 ? "pose_words_739" : "pose_words_568");
  }
}

// The scale line stands for 1, 2 or 5 times a power of ten: the smallest that is not less than the largest distance drawn and can be read;
// where that has no room, the largest that has.
TEST(PoseViewTest, TheScaleLineIsAsLongAsTheDistances) {
  ui_test::App app;
  put_on_look();
  const auto passed = pose_validation(Outcome::Passed);
  auto p = *engine::sensor_pose(pose_run("camera_imu"), &passed, false);
  std::vector<double> units;  // [m], from small to large
  for (int e = -5; e < 4; ++e) for (const double k : {1, 2, 5}) units.push_back(k * std::pow(10, e));
  PoseView view;
  int with_room = 0, without = 0;
  for (const QSize size : {QSize(1081, 705), QSize(739, 308)}) {  // the page at 1850 x 1016 and 1280 x 640
    view.resize(size);
    for (const auto& o : std::vector<std::array<double, 3>>{{0.1, -0.25, 0.4}, {0.07, 0.05, -0.03}, {0.2, 0, 0}, {0.201, 0, 0}, {0, 0, -1.2}, {30, -15, 21}, {0.001, 0, 0}, {0, 0, 0}}) {
      p.offset_m = o;
      view.set_pose(p);
      const auto line = view.words().back();
      SCOPED_TRACE(line.text.toStdString() + " for " + std::to_string(o[0]) + " " + std::to_string(o[1]) + " " + std::to_string(o[2]) + ", " + std::to_string(size.width()) + " wide");
      const auto parts = line.text.split(' ');
      ASSERT_EQ(parts.size(), 2);
      const double metres = parts[0].toDouble() * (parts[1] == "cm" ? 0.01 : 1), px = (view.place(0, {1, 0, 0}) - view.place(0, {})).x();
      const auto it = std::find_if(units.begin(), units.end(), [&](double u) { return std::abs(u - metres) < 1e-6 * u; });
      ASSERT_TRUE(it != units.begin() && it != units.end());
      const double largest = std::max({std::abs(o[0]), std::abs(o[1]), std::abs(o[2])}), room = size.width() / 2.0 - 30 - 80;
      const auto enough = [&](double u) { return u >= largest * (1 - 1e-6) && u * px >= 30 - 1e-6; };
      EXPECT_LE(metres * px, room + 5);
      EXPECT_GE(metres * px, 30 - 1e-6);
      if (enough(metres)) {
        EXPECT_FALSE(enough(*(it - 1)));
        ++with_room;
      } else {
        EXPECT_GT(*(it + 1) * px, room - 5);
        ++without;
      }
      EXPECT_NEAR(line.at.width() - 10 - QFontMetricsF(view.font()).horizontalAdvance(line.text), metres * px, 1);  // drawn as long as it says
      if (o[2] == 0.4) {
        EXPECT_EQ(line.text.toStdString(), "50 cm");
      }
    }
  }
  EXPECT_GT(with_room, 0);
  EXPECT_GT(without, 0);
}

// Where the drawing calls itself whole, every view has all its words in it and none on another, with the most lines beside them; from
// some height on it is whole, and never below.
TEST(PoseViewTest, WholeFromTheHeightItNeedsOn) {
  ui_test::App app;
  put_on_look();
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  SCOPED_TRACE("type " + type.text());
  ASSERT_EQ(type.height, ui_test::kDesktopType);
  const auto passed = pose_validation(Outcome::Passed);
  for (const char* kind : {"camera_imu", "lidar_imu", "camera_imu_rotation"}) {
    auto p = *engine::sensor_pose(pose_run(kind), &passed, std::string(kind) == "lidar_imu");
    for (const auto& o : std::vector<std::array<double, 3>>{{0.1, -0.25, 0.4}, {-0.123, 0.001, 0.0}, {0, 0.12, 0}, {0, 0, 0}, {0.278, -0.022, -0.131}}) {
      p.offset_m = o;
      PoseView view;
      view.set_pose(p);
      for (const int width : {568, 739, 1081}) {
        SCOPED_TRACE(std::string(kind) + " " + std::to_string(o[0]) + " wide " + std::to_string(width));
        EXPECT_FALSE(view.whole_at({width, 200}));
        EXPECT_TRUE(view.whole_at({width, 640}));
        bool was = false;
        for (int height = 200; height <= 640; height += 10) {
          const bool whole = view.whole_at({width, height});
          EXPECT_TRUE(whole || !was) << height;
          was = whole;
          if (!whole) continue;
          view.setMinimumSize(0, 0), view.resize(width, height);
          const double w = width / 2.0, h = height / 2.0;
          const QRectF parts[4] = {{0, 0, w, h}, {0, h, w, h}, {w, h, w, h}, {w, 0, w, h}};
          for (std::size_t part = 0; part < 4; ++part) {
            const auto all = part < 3 ? view.written(part) : view.words(true);
            for (std::size_t a = 0; a < all.size(); ++a) {
              EXPECT_TRUE(parts[part].contains(all[a].at)) << height << " " << all[a].text.toStdString();
              for (std::size_t b = 0; b < a; ++b) EXPECT_FALSE(all[a].at.intersects(all[b].at)) << height << " " << all[a].text.toStdString() << " / " << all[b].text.toStdString();
            }
          }
        }
      }
    }
  }
}

// Dashed says one thing, trust the distance less, and only where the note says why; what did not pass is grey, not dashed.
TEST(PoseViewTest, OnlyADistanceToTrustLessIsDashed) {
  ui_test::App app;
  const auto passed = pose_validation(Outcome::Passed), less = pose_validation(Outcome::Passed, model::CheckStatus::Failed);
  const auto failed = pose_validation(Outcome::Failed);
  PoseView view;
  view.resize(738, 474);
  // How much of the line between the sensors is drawn, in the view from +x.
  const auto drawn = [&](const model::Validation& v, const char* name) {
    view.set_pose(engine::sensor_pose(pose_run("camera_imu"), &v, false));
    const QImage all = view.grab().toImage();
    keep(view, name);
    const QPointF from = view.place(2, {}), way = view.place(2, mscal::testing::kPoseOffset) - from;
    int bright = 0;
    for (int i = 0; i < 100; ++i) bright += all.pixelColor((from + way * (0.45 + 0.3 * i / 100)).toPoint()).lightness() > 90;
    return bright;
  };
  EXPECT_GT(drawn(passed, "pose_solid"), 95);
  EXPECT_LT(drawn(less, "pose_dashed"), 92);  // Qt's dash: 5 of 6 parts drawn, with the caps
  EXPECT_GT(drawn(failed, "pose_grey"), 95);
}

std::string cli(const fs::path& ws, const std::string& args) {
  const std::string cmd = std::string("'") + mscal::testing::tree_path(MSCAL_CLI) + "' -w '" + ws.string() + "' " + args + " 2>&1";
  std::unique_ptr<FILE, int (*)(FILE*)> p(popen(cmd.c_str(), "r"), pclose);
  std::string out;
  std::array<char, 4096> buf{};
  while (p && fgets(buf.data(), static_cast<int>(buf.size()), p.get())) out += buf.data();
  return out;
}

// Results in use, sealed and adopted by hand: the page draws them, and `mscal status` prints the same sentence and numbers.
TEST(PoseOnThePage, AResultInUseIsDrawnAndTheTerminalSaysTheSame) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_pose_" + new_id("t")), ws = root / "ws";
  std::string cam, imu, lidar, lidar_camera_run;
  const auto in_use = [&](Engine& e, model::Run r, const std::vector<std::string>& sensors, const std::vector<model::InputBinding>& inputs) {
    r.id = new_id("run"), r.sensors = sensors, r.inputs = inputs;
    EXPECT_TRUE(e.store().begin_run(r).ok());
    r = e.store().seal_run(r).value();
    auto v = pose_validation(Outcome::Passed);
    v.run_id = r.id;
    v = e.store().add_validation(v).value();
    model::AdoptionEvent ev;
    ev.type = "adopt", ev.slot_key = model::slot_key(r.kind, sensors), ev.run_id = r.id, ev.validation_id = v.id;
    EXPECT_TRUE(e.store().append_event(ev).ok());
    model::InputBinding in;
    in.name = "intrinsics", in.source = "active", in.slot_key = ev.slot_key, in.run_id = r.id, in.validation_id = v.id;
    return in;
  };
  model::Run intrinsics;
  intrinsics.kind = "camera_intrinsics", intrinsics.algorithm_id = "camera_intrinsics.opencv", intrinsics.status = model::RunStatus::Succeeded;
  {
    auto e = Engine::create_workspace(ws, "ws", model::WorkspaceKind::Project).value();
    cam = e->add_sensor("cam0", model::SensorRole::Camera).value().id;
    imu = e->add_sensor("imu0", model::SensorRole::Imu).value().id;
    lidar = e->add_sensor("lidar0", model::SensorRole::Lidar).value().id;
    const auto in = in_use(*e, intrinsics, {cam}, {});
    in_use(*e, pose_run("camera_imu"), {cam, imu}, {in});
    in_use(*e, pose_run("lidar_imu"), {lidar, imu}, {});
    lidar_camera_run = in_use(*e, pose_run("lidar_camera"), {cam, lidar}, {in}).run_id;
  }
  const auto status = cli(ws, "status");
  const auto text = [](MainWindow& w, const char* name) { return w.simple()->findChild<QLabel*>(name)->text().toStdString(); };
  {
    MainWindow w;
    w.show_simple(true);
    w.resize(1280, 800);
    w.show();
    ASSERT_TRUE(w.open_workspace(qs(ws.string())));
    auto* pose = w.simple()->findChild<PoseView*>("simple_pose");
    auto* other = w.simple()->findChild<QPushButton*>("simple_pose_switch");
    w.simple()->choose(CollectKind::CameraIntrinsics);
    EXPECT_FALSE(pose->isVisible() || pose->pose().has_value());
    for (const auto k : {CollectKind::CameraImu, CollectKind::LidarImu}) {
      w.simple()->choose(k);
      SCOPED_TRACE(engine::to_string(k));
      ASSERT_TRUE(pose->isVisible());
      ASSERT_TRUE(pose->pose().has_value());
      const std::string sentence = text(w, "simple_pose_text");
      EXPECT_NE(sentence.find(mscal::testing::kPoseWhere), std::string::npos) << sentence;
      EXPECT_NE(status.find("  " + sentence + "\n"), std::string::npos) << sentence << "\n---\n" << status;
      for (const auto& n : pose->pose()->numbers) {
        EXPECT_NE(text(w, "simple_details_text").find(n), std::string::npos) << n;
        EXPECT_NE(status.find("    " + n + "\n"), std::string::npos) << n;
      }
      EXPECT_EQ(pose->pose()->standing, k == CollectKind::LidarImu ? engine::PoseStanding::Candidate : engine::PoseStanding::Passed);
      keep(w, k == CollectKind::LidarImu ? "pose_page_lidar" : "pose_page_camera");
      other->click();  // what it covers is one press away, and back
      EXPECT_FALSE(pose->isVisible());
      other->click();
      EXPECT_TRUE(pose->isVisible());
    }
    w.simple()->choose(CollectKind::CameraIntrinsics);
    EXPECT_FALSE(pose->isVisible());
    // LiDAR + camera has no step on this page: its result is under Advanced, with the same drawing.
    w.show_simple(false);
    auto* history = qobject_cast<HistoryPage*>(ui_test::open_tab(w, "History"));
    ASSERT_NE(history, nullptr);
    history->focus(lidar_camera_run, "");
    auto* result = history->findChild<ResultView*>();
    auto* drawn = result->findChild<PoseView*>("result_pose");
    ASSERT_NE(drawn, nullptr);
    ASSERT_TRUE(drawn->pose().has_value());
    EXPECT_EQ(drawn->pose()->reference, "LiDAR");
    EXPECT_EQ(drawn->pose()->standing, engine::PoseStanding::Candidate);
    const std::string words = result->findChild<QLabel*>("result_pose_text")->text().toStdString();
    EXPECT_NE(words.find(mscal::testing::kPoseWhere + std::string("LiDAR.")), std::string::npos) << words;
    EXPECT_NE(status.find("  " + drawn->pose()->sentence + "\n"), std::string::npos) << status;
    keep(w, "pose_advanced_lidar_camera");
    w.resize(1280, 640);
    keep(w, "pose_advanced_low");
    EXPECT_TRUE(drawn->whole_at(drawn->size()));  // it has a height of its own there; the page scrolls
    w.close();
  }
  {  // the camera calibrated again: what was calculated with the old one is out of date, and drawn so
    auto e = Engine::open_workspace(ws).value();
    in_use(*e, intrinsics, {cam}, {});
  }
  {
    MainWindow w;
    w.show_simple(true);
    w.show();
    ASSERT_TRUE(w.open_workspace(qs(ws.string())));
    w.simple()->choose(CollectKind::CameraImu);
    const auto& p = w.simple()->findChild<PoseView*>("simple_pose")->pose();
    ASSERT_TRUE(p.has_value());
    EXPECT_EQ(p->standing, engine::PoseStanding::OutOfDate);
    EXPECT_FALSE(p->position_supported || p->turning_supported);
    EXPECT_EQ(text(w, "simple_pose_text").rfind("Out of date. ", 0), 0u);
    keep(w, "pose_page_out_of_date");
  }
  fs::remove_all(root);
}

}  // namespace
}  // namespace mscal::gui
