// The simple page through its real widgets (offscreen, synthetic data): from an empty folder to a result in use, and
// what it says when the data is not enough, a sensor is missing or the hardware gate is closed.
// MSCAL_GUI_SHOTS=<folder> keeps a picture of every state.

#include <gtest/gtest.h>

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>

#include <sys/wait.h>
#include <unistd.h>

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPainter>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSpinBox>

#include "aprilgrid_scene.hpp"
#include "collect_scene.hpp"
#include "gui.hpp"
#include "rig_drawing.hpp"
#include "look.hpp"
#include "focal_scene.hpp"
#include "gui_test_util.hpp"
#include "lidar_imu_scene.hpp"
#include "pose_scene.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/devices/sources.hpp"
#include "mscal/engine/recording.hpp"
#include "tree_path.hpp"

namespace mscal::gui {
namespace {

namespace fs = std::filesystem;
using engine::CollectKind;
using mscal::testing::board_images;
using mscal::testing::board_images_with_margin;
using mscal::testing::kBoard;
using mscal::testing::ScriptedDevice;
using ui_test::on_modal;
using ui_test::wait_until;
using Stage = SimplePage::Stage;

// Ends a wait that would never end; no expectation of speed. Collecting 45 places took 39 s on emulated ARM64 alone, 53
// to over 60 s beside other tests (2026-12-17).
constexpr int kHang = 180000;

class GuiSimple : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_simple_" + new_id("t"));
    fs::create_directories(root_);
    // Never this machine's own policy file.
    setenv("MSCAL_HARDWARE_POLICY", (root_ / "config" / "hardware.json").c_str(), 1);
    w_ = std::make_unique<MainWindow>();
    w_->show_simple(true);
    w_->resize(1280, 800);
    w_->show();
  }
  void TearDown() override {
    w_.reset();
    unsetenv("MSCAL_HARDWARE_POLICY");
    fs::remove_all(root_);
  }
  SimplePage& page() { return *w_->simple(); }
  QPushButton* b(const char* name) { return page().findChild<QPushButton*>(name); }
  std::string text(const char* name) { return page().findChild<QLabel*>(name)->text().toStdString(); }
  std::string headline() { return text("simple_headline"); }
  bool open(const char* name = "ws") { return w_->open_or_create(QString::fromStdString((root_ / name).string())); }
  // The page with the board known, as after the first use.
  void open_with_board() {
    {
      auto e = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
      CollectSettings s;
      s.target = kBoard;
      ASSERT_TRUE(s.save(*e).ok());
    }
    ASSERT_TRUE(open());
  }
  // The board known and a camera calibration in use, as step 2 needs it. The folder is not open yet. `lens`: its result; without one the page does not know how
  // far to stand from the board, and nothing is said of it.
  void make_ready_for_step_2(const Json& board, const Json& lens = Json::object()) {
    auto e = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
    CollectSettings s;
    s.target = board;
    ASSERT_TRUE(s.save(*e).ok());
    model::Run r;
    r.id = new_id("run"), r.kind = "camera_intrinsics", r.algorithm_id = "camera_intrinsics.opencv", r.status = model::RunStatus::Succeeded;
    r.sensors = {engine::collect_sensor(*e, model::SensorRole::Camera).value()}, r.result = lens;
    ASSERT_TRUE(e->store().begin_run(r).ok());
    ASSERT_TRUE(e->store().seal_run(r).ok());
    auto v = mscal::testing::pose_validation(model::Outcome::Passed);
    v.run_id = r.id;
    const auto added = e->store().add_validation(v);
    ASSERT_TRUE(added.ok());
    model::AdoptionEvent ev;
    ev.type = "adopt", ev.slot_key = model::slot_key(r.kind, r.sensors), ev.run_id = r.id, ev.validation_id = added.value().id;
    ASSERT_TRUE(e->store().append_event(ev).ok());
  }
  void source(std::function<void(ScriptedDevice&)> f) {
    page().set_source([this, f](CollectKind) -> Result<std::unique_ptr<devices::Device>> {
      auto d = std::make_unique<ScriptedDevice>();
      looked_at_ = 0;  // of this camera nothing yet: with the last one's count it would run ahead, and both would wait for ever
      f(*d);
      return std::unique_ptr<devices::Device>(std::move(d));
    });
  }
  // A camera with ScriptedDevice::looked_at = &looked_at_ goes on while this waits. At its own pace a slow computer took too few pictures
  // for ENOUGH, however long it waited.
  bool wait_in_step(const std::function<bool()>& done) {
    return wait_until([&] { return looked_at_ = page().looked_at(), done(); }, kHang);
  }
  // Runs `f` on the review window, once its pictures are open.
  void review(std::function<void(CaptureWindow&)> f) {
    on_modal([this, f](QWidget* m) {
      if (auto* c = qobject_cast<CaptureWindow*>(m)) f(*c);
      else review(f);  // still opening
    });
  }
  void shot(const char* name) {
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) {
      QApplication::processEvents();
      w_->grab().save(QString("%1/%2.png").arg(dir, name));
    }
  }
  ui_test::App app_;
  fs::path root_;
  std::atomic<std::size_t> looked_at_{0};
  std::unique_ptr<MainWindow> w_;
};

// Right after the calculation, with an earlier step 1 result whose focal length is far off (KI-63): the page says so, and the result passed and can
// be used as before. Calculated again from the same recording it is still compared with the other one.
TEST_F(GuiSimple, AnEarlierFocalLengthFarOffIsSaidAndHindersNothing) {
  {
    auto e = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
    CollectSettings settings;
    settings.target = kBoard;
    ASSERT_TRUE(settings.save(*e).ok());
    mscal::testing::MadeUpLens l;
    l.fx = l.fy = 520, l.width = 640, l.height = 480;  // the drawn camera has 500
    mscal::testing::store_lens(*e, engine::collect_sensor(*e, model::SensorRole::Camera).value(), l);
  }
  ASSERT_TRUE(open());
  source([this](ScriptedDevice& d) {
    d.images = board_images_with_margin();
    d.repeats = 4, d.finite = false, d.go_on = [] { return true; }, d.looked_at = &looked_at_;
  });
  b("simple_start")->click();
  ASSERT_TRUE(wait_in_step([&] { return headline() == "ENOUGH"; })) << text("simple_hint");
  auto* row = page().findChild<FocalRow*>("simple_focal");
  EXPECT_FALSE(row->isVisible());
  b("simple_compute")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
  ASSERT_EQ(page().stage(), Stage::Passed) << text("simple_notes");
  EXPECT_EQ(headline(), "Passed");
  ASSERT_TRUE(row->isVisible());
  EXPECT_EQ(row->shown()->state, engine::FocalTwice::State::Far);
  EXPECT_NEAR(row->shown()->other_px, 520, 1e-9);
  EXPECT_NEAR(row->shown()->apart_px, 20, 3);
  EXPECT_TRUE(b("simple_use")->isEnabled());
  EXPECT_EQ(b("simple_use")->text(), "Use this result");
  shot("98_far_from_the_earlier");
  b("simple_use")->click();  // no second question: nothing was in use
  EXPECT_EQ(page().stage(), Stage::InUse);
  EXPECT_EQ(headline(), "Calibrated");
  EXPECT_TRUE(row->isVisible());
}

TEST_F(GuiSimple, FromAnEmptyFolderToAResultInUse) {
  ASSERT_TRUE(open());
  EXPECT_LE(w_->height(), 820);  // fits a 1080-line screen with its panels
  EXPECT_EQ(headline(), "Not calibrated yet");
  shot("1_start");
  // Step 2 waits for step 1.
  b("simple_camera_imu")->click();
  EXPECT_EQ(headline(), "Camera first");
  const auto* steps = page().findChild<StepsSign*>("simple_steps_sign");
  EXPECT_TRUE(steps->isVisible());  // 1, then 2; one line of words stays beside it
  EXPECT_EQ(text("simple_hint"), "Do step 1 and press “Use this result”.");
  EXPECT_FALSE(b("simple_start")->isEnabled());
  shot("2_step2_locked");
  b("simple_camera")->click();
  EXPECT_FALSE(steps->isVisible());
  source([this](ScriptedDevice& d) {
    d.images = board_images_with_margin();
    d.repeats = 4;
    d.finite = false;
    d.go_on = [] { return true; };  // until Stop or Compute
    d.looked_at = &looked_at_;
  });
  // The first time it asks which board.
  on_modal([&](QWidget* m) {
    m->findChild<TargetEditor*>()->set_value(kBoard);
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) m->grab().save(QString(dir) + "/3_settings.png");
    m->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
  });
  b("simple_start")->click();
  ASSERT_EQ(page().stage(), Stage::Collecting);
  EXPECT_EQ(b("simple_start")->text(), "Stop");
  EXPECT_FALSE(b("simple_compute")->isEnabled());
  EXPECT_FALSE(b("simple_settings")->isEnabled());
  ASSERT_TRUE(wait_until([&] { return page().findChild<QWidget*>("bar_tilt") != nullptr && page().findChild<CollectView*>()->has_picture(); }, 10000));
  EXPECT_EQ(headline(), "NOT ENOUGH YET");
  ASSERT_TRUE(wait_in_step([&] { return looked_at_ >= 40; }));  // the camera waits here
  EXPECT_FALSE(page().findChild<CollectView*>()->light());  // the board is as white as it can be, but it is held still here: nothing to gain
  shot("4_collecting");
  const auto* view = page().findChild<CollectView*>();
  EXPECT_EQ(view->map().width, 640);
  EXPECT_GT(view->map().needed_px, 0);
  ASSERT_EQ(view->map().cells.size(), 48u);
  EXPECT_TRUE(std::any_of(view->map().cells.begin(), view->map().cells.end(), [](const auto& c) { return c.covered; }));
  EXPECT_FALSE(view->turns().has_value());  // the turning guide is of step 2 only
  // Compute becomes available with ENOUGH; one press closes, checks, computes and validates.
  ASSERT_TRUE(wait_in_step([&] { return headline() == "ENOUGH"; })) << text("simple_hint");
  shot("5_enough");
  ASSERT_TRUE(b("simple_compute")->isEnabled());
  b("simple_compute")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
  ASSERT_EQ(page().stage(), Stage::Passed) << text("simple_notes");
  shot("6_passed");
  // A passed result: the recording's bars, all met, are folded and can be opened.
  auto* recording = b("bar_title");
  ASSERT_TRUE(recording && recording->isVisible());
  EXPECT_FALSE(page().findChild<QWidget*>("bar_tilt")->isVisible());
  EXPECT_FALSE(page().findChild<QWidget*>("result_min_views"));  // one count of pictures, not two
  recording->click();
  EXPECT_TRUE(page().findChild<QWidget*>("bar_tilt")->isVisible());
  shot("6c_passed_unfolded");
  EXPECT_FALSE(b("simple_compute")->isVisible());
  // The pictures can be reviewed; leaving one out calculates again, as a task of its own.
  const auto tasks = [&] { return std::distance(fs::directory_iterator(root_ / "ws" / "tasks"), fs::directory_iterator{}); };
  ASSERT_EQ(tasks(), 1);
  ASSERT_TRUE(b("simple_review")->isVisible());
  review([&](CaptureWindow& c) {
    EXPECT_TRUE(c.findChild<QLabel*>("review_counts")->text().contains("in the result"));
    const std::size_t n = c.session().accepted().size(), first = c.session().accepted().front();
    EXPECT_EQ(c.session().frame(first).value().status, "used");
    c.findChild<QPushButton*>("review_next")->click();
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) c.grab().save(QString(dir) + "/6a_review.png");
    ui_test::button(&c, "Leave out")->click();
    EXPECT_EQ(c.session().accepted().size(), n - 1);
    EXPECT_TRUE(c.session().frame(first).value().accepted);
    c.findChild<QComboBox*>("review_show")->setCurrentIndex(2);
    c.findChild<QPushButton*>("review_previous")->click();
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) c.grab().save(QString(dir) + "/6b_left_out.png");
    ui_test::button(&c, "Calculate again")->click();
  });
  b("simple_review")->click();
  EXPECT_EQ(page().stage(), Stage::Computing);
  EXPECT_FALSE(b("simple_review")->isVisible());
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
  ASSERT_EQ(page().stage(), Stage::Passed) << text("simple_notes");
  EXPECT_NE(text("simple_notes").find("Pictures chosen by hand: 1 left out, 0 added."), std::string::npos) << text("simple_notes");
  EXPECT_EQ(tasks(), 2);
  // Closed without calculating: nothing changes.
  review([&](CaptureWindow& c) {
    EXPECT_EQ(c.windowTitle(), "Review pictures — camera");
    ui_test::button(&c, "Close")->click();
  });
  b("simple_review")->click();
  EXPECT_EQ(page().stage(), Stage::Passed);
  EXPECT_EQ(tasks(), 2);
  b("simple_use")->click();
  EXPECT_EQ(page().stage(), Stage::InUse);
  EXPECT_EQ(headline(), "Calibrated");
  EXPECT_TRUE(b("simple_camera")->text().contains("done"));
  EXPECT_TRUE(b("simple_review")->isVisible());  // also later, of the result in use
  shot("7_in_use");
  EXPECT_EQ(view->map().width, 0);  // of a collection, not of the result in use
  // Step 2 is open now; the other pages know the result; a restart shows it.
  b("simple_camera_imu")->click();
  EXPECT_TRUE(b("simple_start")->isEnabled());
  source([](ScriptedDevice& d) {
    d.images = board_images(30);
    d.repeats = 2;
    d.with_imu = true, d.imu_stamps_frozen = true, d.finite = false;
  });
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return text("simple_notes").find("stand still") != std::string::npos; }, 20000)) << text("simple_notes");
  EXPECT_NE(page().findChild<QWidget*>("bar_rate_x"), nullptr);
  // Step 2 draws the turns about the IMU's axes (their values: CollectVerdictTest.TheTurnsAreTheBarsThatDecide).
  // They come with the first picture that was looked at; the warning above needs none, so on a slow computer it is there first.
  ASSERT_TRUE(wait_until([&] { return view->turns().has_value(); }, kHang));
  wait_until([] { return false; }, 800);
  shot("7_step2_collecting");
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Collected; }, kHang)) << text("simple_hint");
  EXPECT_EQ(headline(), "NOT ENOUGH");  // far shorter than a minute
  EXPECT_TRUE(view->turns().has_value());  // the advice is still the recording's, and so is the drawing
  b("simple_advanced")->click();
  EXPECT_TRUE(w_->tabs()->isVisible());
  // There, too, the choice of a task is opened as it was made, not begun anew.
  auto* advanced = w_->findChild<TaskPage*>();
  std::string id, recorded;
  for (const auto& f : fs::directory_iterator(root_ / "ws" / "tasks")) {
    const Json t = Json::parse(read_file(f.path()).value());
    if (t["kind"] == "camera_intrinsics") id = t["id"], recorded = std::to_string(t["settings"]["frames"].size());
  }
  w_->tabs()->setCurrentWidget(advanced);
  advanced->open_task(id, false);
  bool seen = false;
  review([&](CaptureWindow& c) {
    seen = true;
    EXPECT_EQ(c.session().based_on(), id);
    EXPECT_EQ(std::to_string(c.session().accepted().size()), recorded);
    ui_test::button(&c, "Close")->click();
  });
  ui_test::button(advanced, "Capture frames…")->click();
  EXPECT_TRUE(seen);
  w_->findChild<QPushButton*>("simple_button")->click();
  EXPECT_TRUE(page().isVisible());
  w_.reset();
  w_ = std::make_unique<MainWindow>();
  w_->show_simple(true);
  ASSERT_TRUE(open());
  EXPECT_EQ(headline(), "Calibrated");
  EXPECT_FALSE(page().findChild<CollectView*>()->turns().has_value());  // nothing being collected: no turning guide
  EXPECT_EQ(text("simple_notes").find("older program"), std::string::npos) << text("simple_notes");
  // Checked by an older program: said in one line, and nothing else changes. (The record as that program would have sealed it.)
  w_.reset();
  for (const auto& f : fs::directory_iterator(root_ / "ws" / "validations")) {
    if (f.path().extension() != ".json") continue;
    Json v = Json::parse(read_file(f.path()).value());
    v["validator_version"] = "1.2.0";
    v["content_sha256"] = store::WorkspaceStore::content_hash(v);
    std::ofstream(f.path()) << v.dump(2);
  }
  w_ = std::make_unique<MainWindow>();
  w_->resize(1280, 800);
  w_->show_simple(true);
  ASSERT_TRUE(open());
  EXPECT_EQ(headline(), "Calibrated");
  EXPECT_NE(text("simple_notes").find("Checked by an older program. It stays in use."), std::string::npos) << text("simple_notes");
  shot("8_older_checks");
}

// A camera + IMU result in use says when the camera calibration it rests on has the old AprilGrid corners (KI-18), and only then.
TEST_F(GuiSimple, AResultOnOldAprilGridCornersSaysSo) {
  for (const char* version : {"1.2.0", "1.3.0"}) {
    const fs::path ws = root_ / version;
    {
      auto e = Engine::create_workspace(ws, "ws", model::WorkspaceKind::Project).value();
      const auto cam = e->add_sensor("camera", model::SensorRole::Camera).value().id, imu = e->add_sensor("imu", model::SensorRole::Imu).value().id;
      const auto in_use = [&](model::Run r) {  // written by hand: what is tested is what the page says of the records
        r.id = new_id("run"), r.status = model::RunStatus::Succeeded;
        EXPECT_TRUE(e->store().begin_run(r).ok());
        model::Validation v;
        v.run_id = e->store().seal_run(r).value().id, v.mode = model::ValidationMode::Acceptance, v.outcome = model::Outcome::Passed;
        v = e->store().add_validation(v).value();
        model::AdoptionEvent ev;
        ev.type = "adopt", ev.slot_key = model::slot_key(r.kind, r.sensors), ev.run_id = r.id, ev.validation_id = v.id;
        EXPECT_TRUE(e->store().append_event(ev).ok());
        model::InputBinding b;
        b.name = "intrinsics", b.source = "active", b.slot_key = ev.slot_key, b.run_id = r.id, b.validation_id = v.id;
        return b;
      };
      model::Run camera;
      camera.kind = "camera_intrinsics", camera.algorithm_id = "camera_intrinsics.opencv", camera.algorithm_version = version, camera.sensors = {cam};
      camera.selection["resolved_target"] = {{"type", "aprilgrid"}};
      model::Run both;
      both.kind = "camera_imu", both.algorithm_id = "camera_imu.accel_lever_arm", both.algorithm_version = "1.6.0", both.sensors = {cam, imu};
      both.inputs = {in_use(camera)};
      in_use(both);
    }
    ASSERT_TRUE(open(version));
    page().choose(CollectKind::CameraImu);
    EXPECT_EQ(headline(), "Calibrated") << text("simple_hint");
    // In short beside a sign, the whole sentence under Details.
    const bool old = std::string(version) == "1.2.0";
    const auto short_ones = page().findChildren<QLabel*>("simple_caution");
    ASSERT_EQ(short_ones.size(), old ? 1 : 0) << version;
    if (old) EXPECT_TRUE(short_ones[0]->isVisible() && short_ones[0]->text().contains("AprilGrid corners up to half a pixel off. Calibrate the camera again"));
    EXPECT_EQ(text("simple_details_text").find("half a pixel off (KI-18)") != std::string::npos, old) << version << ": " << text("simple_details_text");
    EXPECT_EQ(text("simple_notes").find("half a pixel"), std::string::npos) << text("simple_notes");
  }
}

// The collecting program is killed in the middle: the page finds the recording when it opens, and it can be used.
TEST_F(GuiSimple, AKilledCollectionIsOfferedAndCanBeUsed) {
  ScriptedDevice dev;
  dev.images = board_images(45), dev.repeats = 3;
  engine::RecordRequest rec;
  rec.options.out_dir = root_ / "recording";
  rec.options.min_free_bytes = 1 << 20;
  ASSERT_TRUE(engine::record(dev, rec).ok());
  {
    auto e = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
    CollectSettings s;
    s.target = kBoard;
    ASSERT_TRUE(s.save(*e).ok());
  }
  const std::string ws = (root_ / "ws").string(), source = rec.options.out_dir.string(), target = kBoard.dump(), cli = mscal::testing::tree_path(MSCAL_CLI);
  const pid_t pid = fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    if (!std::freopen("/dev/null", "w", stdout)) _exit(126);
    execl(cli.c_str(), cli.c_str(), "-w", ws.c_str(), "collect", "camera", "--min-free-mb", "1", "--replay", source.c_str(), "--target", target.c_str(), nullptr);
    _exit(127);
  }
  const auto written = [&] {  // pictures of the recording in progress
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(root_ / "ws" / "recordings", ec)) {
      const auto d = fs::directory_iterator(e.path() / "mav0" / "cam0" / "data", ec);
      return ec ? std::ptrdiff_t{0} : std::distance(d, fs::directory_iterator{});
    }
    return std::ptrdiff_t{0};
  };
  EXPECT_TRUE(wait_until([&] { return written() >= 100; }, kHang));
  ASSERT_EQ(kill(pid, SIGKILL), 0);  // the program started above
  int status = 0;
  ASSERT_EQ(waitpid(pid, &status, 0), pid);
  ASSERT_TRUE(WIFSIGNALED(status));

  ASSERT_TRUE(open());
  EXPECT_EQ(headline(), "Not finished");
  EXPECT_NE(text("simple_hint").find("was cut off"), std::string::npos) << text("simple_hint");
  ASSERT_TRUE(b("simple_check")->isVisible());
  EXPECT_TRUE(b("simple_start")->isEnabled());  // a new one can be started instead
  shot("11_not_finished");
  b("simple_check")->click();
  EXPECT_FALSE(b("simple_check")->isVisible());
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
  ASSERT_EQ(page().stage(), Stage::Collected) << text("simple_hint");
  EXPECT_NE(text("simple_notes").find("was cut off"), std::string::npos) << text("simple_notes");
  EXPECT_NE(text("simple_notes").find("were repaired"), std::string::npos) << text("simple_notes");
  shot("12_checked");
  b("simple_compute")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
  EXPECT_EQ(page().stage(), Stage::Passed) << text("simple_hint") << text("simple_notes");
  // Not offered again.
  ASSERT_TRUE(open("other"));
  ASSERT_TRUE(open());
  EXPECT_EQ(headline(), "Not calibrated yet");
  EXPECT_FALSE(b("simple_check")->isVisible());
}

// One recording through the page, its review window and the `mscal collect` program: the same pictures, verdict, checks.
// The program judges the files the page recorded. A replay of its own would be another recording, with other times: after
// a gap of over 0.5 s another one of several equal pictures is taken (seen on a busy machine, 2026-12-17).
TEST_F(GuiSimple, ThePageTheReviewAndTheProgramAgree) {
  for (const bool good : {true, false}) {
    SCOPED_TRACE(good ? "enough" : "not enough");
    const std::string tag = good ? "good" : "bad";
    auto dev = std::make_unique<ScriptedDevice>();
    dev->images = board_images(good ? 45 : 14);
    dev->repeats = 3;
    engine::RecordRequest rec;
    rec.options.out_dir = root_ / ("recording_" + tag);
    rec.options.min_free_bytes = 1 << 20;
    ASSERT_TRUE(engine::record(*dev, rec).ok());

    {
      auto e = Engine::create_workspace(root_ / tag, tag, model::WorkspaceKind::Project).value();
      CollectSettings s;
      s.target = kBoard, s.live = false, s.recording = rec.options.out_dir.string();
      ASSERT_TRUE(s.save(*e).ok());
    }
    ASSERT_TRUE(open(tag.c_str()));
    page().set_source([&](CollectKind k) { return engine::replay_source(rec.options.out_dir, k); });
    b("simple_start")->click();
    ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
    ASSERT_EQ(page().stage(), Stage::Collected) << text("simple_hint");
    const std::string verdict = headline();
    std::size_t reviewed = 0;
    review([&](CaptureWindow& c) {
      reviewed = c.session().accepted().size();
      ui_test::button(&c, "Close")->click();
    });
    b("simple_review")->click();
    b("simple_compute")->click();
    ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
    const bool passed = page().stage() == Stage::Passed;
    w_.reset();  // lets go of the workspace
    w_ = std::make_unique<MainWindow>();
    w_->show_simple(true);

    std::vector<fs::path> made;
    for (const auto& f : fs::directory_iterator(root_ / tag / "recordings")) made.push_back(f.path());
    ASSERT_EQ(made.size(), 1u);
    const std::string ws = (root_ / (tag + "_cli")).string(), log = (root_ / (tag + ".log")).string();
    const std::string cli = "'" + mscal::testing::tree_path(MSCAL_CLI) + "' ";
    ASSERT_EQ(std::system((cli + "init '" + ws + "' > /dev/null").c_str()), 0);
    const int rc = std::system((cli + "-w '" + ws + "' collect camera --check '" + made.front().string() + "' --target '" + kBoard.dump() +
                                "' --compute-anyway > '" + log + "' 2>&1").c_str());
    const std::string said = read_file(log).value();
    EXPECT_EQ(WEXITSTATUS(rc), verdict == "ENOUGH" && passed ? 0 : 3) << said;
    EXPECT_NE(said.find("\n" + verdict + " - "), std::string::npos) << said;
    EXPECT_EQ(verdict, good ? "ENOUGH" : "NOT ENOUGH") << said;

    // The pictures by their place in the recording, and every check of the validation.
    const auto result = [](const fs::path& workspace) {
      auto e = Engine::open_workspace(workspace).value();
      const auto tasks = e->store().tasks();
      EXPECT_EQ(tasks.size(), 1u);
      auto s = engine::CaptureSession::open_task(*e, tasks.front().id).value();
      Json checks = Json::object();
      for (const auto& v : e->store().validations()) {
        for (const auto& c : v.checks) checks[c.id] = model::to_string(c.status);
      }
      return std::pair{s->accepted(), checks};
    };
    const auto a = result(root_ / tag), c = result(ws);
    EXPECT_EQ(a.first.size(), reviewed);
    EXPECT_EQ(a.first, c.first);
    EXPECT_FALSE(a.second.empty());
    EXPECT_EQ(a.second, c.second);
  }
}

// The program alone, from a replay to a result. Its pictures are its own (other times than the source), so not compared.
TEST_F(GuiSimple, TheProgramReplaysAndComputes) {
  ScriptedDevice dev;
  dev.images = board_images(45), dev.repeats = 3;
  engine::RecordRequest rec;
  rec.options.out_dir = root_ / "recording";
  rec.options.min_free_bytes = 1 << 20;
  ASSERT_TRUE(engine::record(dev, rec).ok());
  const std::string ws = (root_ / "cli").string(), log = (root_ / "cli.log").string(), cli = "'" + mscal::testing::tree_path(MSCAL_CLI) + "' ";
  ASSERT_EQ(std::system((cli + "init '" + ws + "' > /dev/null").c_str()), 0);
  const int rc = std::system((cli + "-w '" + ws + "' collect camera --min-free-mb 1 --replay '" + rec.options.out_dir.string() + "' --target '" +
                              kBoard.dump() + "' --compute > '" + log + "' 2>&1").c_str());
  const std::string said = read_file(log).value();
  ASSERT_TRUE(WIFEXITED(rc)) << said;
  EXPECT_EQ(WEXITSTATUS(rc), 0) << said;
  EXPECT_NE(said.find("\nENOUGH - "), std::string::npos) << said;
  EXPECT_NE(said.find("use this result: mscal adopt "), std::string::npos) << said;
}

TEST_F(GuiSimple, NotEnoughIsSaidAndAFailedResultIsNotOffered) {
  open_with_board();
  source([](ScriptedDevice& d) {  // the same few places near the middle, flat
    std::vector<mscal::testing::Pose> poses;
    for (int i = 0; i < 12; ++i) {
      mscal::testing::Pose p;
      p.rvec = cv::Vec3d(0.02 * (i % 3), 0.02 * (i % 2), 0);
      p.tvec = cv::Vec3d(-0.12 + 0.03 * (i % 4), -0.07 + 0.03 * (i / 4), 0.5 + 0.02 * i);
      poses.push_back(p);
    }
    for (const auto& p : poses) d.images.push_back(mscal::testing::render_checkerboard(mscal::testing::kK, p, 6, 9, 0.03, {640, 480}));
    d.repeats = 5;
  });
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Collected; }, kHang)) << headline() << text("simple_hint");
  EXPECT_EQ(headline(), "NOT ENOUGH");
  EXPECT_FALSE(text("simple_hint").empty());
  EXPECT_EQ(b("simple_compute")->text(), "Compute anyway");
  EXPECT_TRUE(b("simple_review")->isVisible());  // before anything was computed
  shot("8_not_enough");
  b("simple_compute")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
  EXPECT_EQ(page().stage(), Stage::Failed);
  EXPECT_EQ(headline(), "Did not pass");
  EXPECT_FALSE(b("simple_use")->isVisible());
  EXPECT_EQ(b("simple_start")->text(), "Collect again");
  shot("9_failed");
}

// Enough places for a result, but the board always flat to the camera: the check says so in numbers a user can read, and
// the bars of the recording stay beside it.
TEST_F(GuiSimple, AFailedCheckIsSaidInPlainWords) {
  open_with_board();
  source([](ScriptedDevice& d) {
    for (int i = 0; i < 24; ++i) {
      mscal::testing::Pose p;
      const double z = i < 12 ? 0.5 : 0.75;
      p.rvec = cv::Vec3d(0.06 * (i % 3 - 1), 0.06 * (i % 2), 0);
      p.tvec = cv::Vec3d(z * (-0.55 + 0.23 * (i % 4)), z * (-0.38 + 0.19 * (i / 4 % 3)), z);
      d.images.push_back(mscal::testing::render_checkerboard(mscal::testing::kK, p, 6, 9, 0.03, {640, 480}));
    }
    d.repeats = 5;
  });
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Collected; }, kHang)) << headline() << text("simple_hint");
  EXPECT_EQ(headline(), "NOT ENOUGH");
  b("simple_compute")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
  ASSERT_EQ(page().stage(), Stage::Failed);
  ASSERT_NE(page().findChild<QWidget*>("result_pose_diversity"), nullptr) << text("simple_details_text");
  const std::string tilt = text("result_pose_diversity_text");
  EXPECT_EQ(tilt.rfind("✗ ", 0), 0u) << tilt;
  EXPECT_NE(tilt.find(", needs 5.0°"), std::string::npos) << tilt;
  EXPECT_NE(text("simple_hint").find("Tilt the board more"), std::string::npos) << text("simple_hint");
  // Tilt and corners once, as the result has them; the rest of the recording is met, and folded.
  EXPECT_FALSE(page().findChild<QWidget*>("bar_tilt"));
  EXPECT_FALSE(page().findChild<QWidget*>("bar_reach"));
  EXPECT_FALSE(page().findChild<QWidget*>("bar_count")->isVisible());
  EXPECT_EQ(b("bar_title")->text().toStdString(), "▸ The rest of the recording: met");
  EXPECT_EQ(text("simple_notes").find("violates"), std::string::npos) << text("simple_notes");
  EXPECT_FALSE(page().findChild<QLabel*>("simple_details_text")->isVisible());
  const auto& map = page().findChild<CollectView*>()->map();
  EXPECT_EQ(map.width, 640);
  EXPECT_GT(map.area_px, 0);
  shot("9a_failed_check");
  b("simple_details")->click();
  EXPECT_TRUE(page().findChild<QLabel*>("simple_details_text")->isVisible());
  EXPECT_NE(text("simple_details_text").find("tilt spread"), std::string::npos) << text("simple_details_text");
  shot("9b_details");
}

TEST_F(GuiSimple, TheClosedGateIsExplainedAndNotOpened) {
  open_with_board();
  b("simple_start")->click();
  EXPECT_EQ(page().stage(), Stage::Idle);
  auto* command = page().findChild<QPlainTextEdit*>("simple_command");
  if (engine::live_gate().in_build) {
    EXPECT_EQ(headline(), "Live sensors are off");
    EXPECT_TRUE(command->isVisible());
    EXPECT_TRUE(command->toPlainText().contains(QString::fromStdString((root_ / "config" / "hardware.json").string())));
    shot("10_gate");
  } else {
    EXPECT_EQ(headline(), "Live sensors not available");
  }
  EXPECT_FALSE(fs::exists(root_ / "config"));  // the page only shows how
}

TEST_F(GuiSimple, AMissingSensorIsSaid) {
  open_with_board();
  source([](ScriptedDevice& d) { d.open_error = "Nothing arrives on /cam."; });
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, 10000));
  EXPECT_EQ(text("simple_hint"), "Nothing arrives on /cam.");
  EXPECT_TRUE(b("simple_start")->isEnabled());
}

TEST_F(GuiSimple, SeveralCamerasAreNotChosenBetween) {
  {
    auto e = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("left", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("right", model::SensorRole::Camera).ok());
  }
  ASSERT_TRUE(open());
  EXPECT_EQ(headline(), "Which sensor?");
  EXPECT_NE(text("simple_hint").find("2 cameras (left, right)"), std::string::npos) << text("simple_hint");
  EXPECT_FALSE(b("simple_start")->isEnabled());
}

// The camera changes its picture size in the middle: what is on the disk is named, not passed over.
TEST_F(GuiSimple, AStoppedRecordingIsNamed) {
  open_with_board();
  source([](ScriptedDevice& d) {
    d.images = board_images(6);
    d.images.push_back(cv::Mat(100, 100, CV_8UC1, cv::Scalar(90)));
    d.repeats = 4;
  });
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
  EXPECT_EQ(headline(), "Stopped");
  EXPECT_NE(text("simple_hint").find("size changed"), std::string::npos) << text("simple_hint");
  EXPECT_NE(text("simple_notes").find("recordings"), std::string::npos) << text("simple_notes");
  EXPECT_TRUE(b("simple_start")->isEnabled());
}

TEST_F(GuiSimple, ClosingOrChangingTheFolderWhileCollecting) {
  open_with_board();
  source([](ScriptedDevice& d) {
    d.images = board_images(5);
    d.repeats = 1000;
    d.finite = false;
  });
  b("simple_start")->click();
  wait_until([] { return false; }, 500);
  EXPECT_EQ(page().stage(), Stage::Collecting);
  ASSERT_TRUE(open("other"));
  EXPECT_EQ(page().stage(), Stage::Idle);
  ASSERT_TRUE(open());
  b("simple_start")->click();
  wait_until([] { return false; }, 500);
  ASSERT_EQ(page().stage(), Stage::Collecting);
  w_.reset();
}

// The third step on a synthetic recording: nothing about a board, the newest scan for a picture, and a result that passes
// its checks is said and used as a candidate, never as calibrated (docs/direction.md, rule 8).
TEST_F(GuiSimple, LidarImuIsACandidateFromStartToUse) {
  mscal::testing::LidarImuScene scene;  // a calibration-length recording, as test_lidar_imu's that passes its validation
  scene.beams = 32, scene.columns = 1024, scene.duration_s = 30;
  scene.write(root_ / "seq", 7);
  {
    auto e = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
    CollectSettings s;
    s.live = true;  // first as it is on a rig: live sensors
    ASSERT_TRUE(s.save(*e).ok());
  }
  ASSERT_TRUE(open());
  b("simple_lidar_imu")->click();
  EXPECT_EQ(headline(), "Choose a recording");  // no LiDAR from live sensors yet: said, not tried
  EXPECT_FALSE(b("simple_start")->isEnabled());
  {  // then with the recording chosen
    auto e = Engine::create_workspace(root_ / "ws2", "ws2", model::WorkspaceKind::Project).value();
    CollectSettings s;
    s.live = false, s.recording = (root_ / "seq").string();
    ASSERT_TRUE(s.save(*e).ok());
  }
  ASSERT_TRUE(open("ws2"));
  b("simple_lidar_imu")->click();
  EXPECT_EQ(headline(), "Not calibrated yet");
  ASSERT_TRUE(b("simple_start")->isEnabled());
  const fs::path seq = root_ / "seq";
  page().set_source([seq](CollectKind k) -> Result<std::unique_ptr<devices::Device>> {
    EXPECT_EQ(k, CollectKind::LidarImu);
    devices::ReplayOptions ro;
    ro.speed = 0, ro.streams = {"lidar0", "imu0"};
    // Arrival times as on a rig, each with its own delay (as fast as possible would put every scan in one moment).
    ro.clocks["lidar0"] = {0, 0, 0, 0.012, 0.002};
    ro.clocks["imu0"] = {0, 0, 0, 0.001, 0.0002};
    return devices::make_replay_device(seq, "auto", ro);
  });
  b("simple_start")->click();  // no board is asked for
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Collected; }, kHang)) << headline() << text("simple_hint");
  shot("li_1_collected");
  EXPECT_EQ(headline(), "ENOUGH") << text("simple_hint");
  b("simple_compute")->click();
  // A hang guard, as kHang: the calculation of 30 s took 45 s on the PC (2026-12-18) and is several times slower with ASan.
  constexpr int kLidarHang = 1200000;
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kLidarHang));
  shot("li_2_result");
  ASSERT_EQ(page().stage(), Stage::Passed) << headline() << text("simple_hint") << "\n" << text("simple_details_text");
  EXPECT_EQ(headline(), "Passed, as a candidate");
  EXPECT_NE(text("simple_hint").find(engine::kCheckedNotAccepted), std::string::npos) << text("simple_hint");
  EXPECT_EQ(b("simple_use")->text(), "Use as a candidate");
  bool cautioned = false;
  on_modal([&](QWidget* m) {  // the adoption says the accuracy is not accepted
    cautioned = m->findChild<QLabel*>("adopt_caution") != nullptr;
    for (auto* b : m->findChildren<QPushButton*>()) {
      if (b->text() == "Adopt") EXPECT_EQ(b->property("role").toString(), "careful");
    }
    m->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
  });
  b("simple_use")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::InUse; }, 5000)) << headline();
  EXPECT_TRUE(cautioned);
  shot("li_3_in_use");
  EXPECT_EQ(headline(), "Candidate in use");
  EXPECT_NE(text("simple_hint").find("candidate"), std::string::npos) << text("simple_hint");
  EXPECT_NE(b("simple_lidar_imu")->text().toStdString().find("candidate"), std::string::npos);
  for (const auto* name : {"simple_headline", "simple_hint"}) EXPECT_EQ(text(name).find("Calibrated"), std::string::npos) << name;
  ASSERT_TRUE(open());  // lets ws2 go
  {  // back on live sensors, as on the rig
    auto e = Engine::open_workspace(root_ / "ws2").value();
    CollectSettings s = CollectSettings::load(*e);
    s.live = true;
    ASSERT_TRUE(s.save(*e).ok());
  }
  ASSERT_TRUE(open("ws2"));
  b("simple_lidar_imu")->click();
  EXPECT_EQ(headline(), "Candidate in use");  // what is in use is still said
  EXPECT_NE(text("simple_notes").find("Choose a recording"), std::string::npos) << text("simple_notes");
  EXPECT_FALSE(b("simple_start")->isEnabled());
  shot("li_4_in_use_live");
}

TEST_F(GuiSimple, SettingsAreKept) {
  open_with_board();
  on_modal([&](QWidget* m) {
    m->findChild<QLineEdit*>("camera_topic")->setText("/my/camera");
    m->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
  });
  b("simple_settings")->click();
  auto e = (w_.reset(), Engine::open_workspace(root_ / "ws"));
  ASSERT_TRUE(e.ok());
  const auto s = CollectSettings::load(*e.value());
  EXPECT_EQ(s.ros.camera_topic, "/my/camera");
  EXPECT_EQ(s.target["type"], "checkerboard");
  EXPECT_TRUE(s.live);
}

// ADR-0013: page_board.json beside a board in workspace.json, as a stop between the two files or an older program leaves them. The program
// does not guess: it names both, and nothing is collected or written before the answer.
TEST_F(GuiSimple, TwoStoredBoardsAreAskedAboutBeforeAnythingIsCollected) {
  const Json two = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", 0.05975}, {"row_spacing_m", 0.06}};
  const fs::path own = root_ / "ws" / "page_board.json", other = root_ / "ws" / "workspace.json";
  {
    auto e = Engine::create_workspace(root_ / "ws", "ws", model::WorkspaceKind::Project).value();
    CollectSettings s;
    s.target = kBoard;
    ASSERT_TRUE(s.save(*e).ok());
    ASSERT_TRUE(e->store().save_page_board(two).ok());
  }
  ASSERT_TRUE(open());
  int opened = 0;
  page().set_source([&](CollectKind) -> Result<std::unique_ptr<devices::Device>> {
    ++opened;
    return make_error("test", "no camera here");
  });
  const auto before = std::pair(read_file(own).value(), read_file(other).value());
  int asked = 0;
  const auto answer = [&](const QString& with) {
    on_modal([&, with](QWidget* m) {
      ASSERT_EQ(m->objectName(), "which_board");
      ++asked;
      QStringList says;
      for (auto* p : m->findChildren<TargetPicture*>()) says << p->toolTip();
      EXPECT_TRUE(says.contains("Checkerboard, 6 × 9 inner corners, 30 mm squares")) << says.join(" | ").toStdString();
      EXPECT_TRUE(says.contains("Checkerboard, 8 × 9 inner corners, 478 mm along the 9 and 420 mm along the 8")) << says.join(" | ").toStdString();
      // Both drawn, and measured the same way.
      const auto pictures = m->findChildren<TargetPicture*>();
      ASSERT_EQ(pictures.size(), 2);
      const auto drawn = [&](int i) {
        QStringList all;
        for (const auto& w : pictures[i]->written()) all << w.text;
        return all;
      };
      EXPECT_TRUE(drawn(0).contains("240 mm") && drawn(0).contains("150 mm")) << drawn(0).join(" | ").toStdString();
      EXPECT_TRUE(drawn(1).contains("478 mm") && drawn(1).contains("420 mm")) << drawn(1).join(" | ").toStdString();
      if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) m->grab().save(QString("%1/two_boards.png").arg(dir));
      QAbstractButton* press = nullptr;
      for (auto* x : m->findChildren<QAbstractButton*>()) {
        if (x->text().contains(with)) press = x;
      }
      ASSERT_NE(press, nullptr);
      press->click();
    });
  };
  for (const char* button : {"simple_start", "simple_settings"}) {
    answer("Cancel");
    b(button)->click();
  }
  EXPECT_EQ(asked, 2);
  EXPECT_EQ(opened, 0);
  EXPECT_TRUE(std::pair(read_file(own).value(), read_file(other).value()) == before);

  answer("second");
  b("simple_start")->click();
  EXPECT_EQ(asked, 3);
  EXPECT_EQ(opened, 1);  // goes on with it
  b("simple_start")->click();
  EXPECT_EQ(asked, 3);  // once
  w_.reset();
  auto e = Engine::open_workspace(root_ / "ws").value();
  EXPECT_EQ(CollectSettings::load(*e).target, two);
  EXPECT_TRUE(e->store().workspace().settings["collect"]["target"].is_null());
}

TEST_F(GuiSimple, ABoardThatCannotBeReadIsSaidAndNotOverwrittenUnasked) {
  open_with_board();
  ASSERT_TRUE(open("other"));  // lets ws go
  const std::string text = R"({"schema": "mscal.page_board.v2", "target": {}})";
  const fs::path own = root_ / "ws" / "page_board.json";
  std::ofstream(own) << text;
  ASSERT_TRUE(open());
  std::string said;
  const auto answer = [&](QMessageBox::StandardButton with) {
    on_modal([&, with](QWidget* m) {
      auto* q = qobject_cast<QMessageBox*>(m);
      ASSERT_NE(q, nullptr);
      said = q->text().toStdString();
      q->button(with)->click();
    });
  };
  answer(QMessageBox::Cancel);
  b("simple_start")->click();
  EXPECT_NE(said.find("cannot be read"), std::string::npos) << said;
  EXPECT_NE(said.find("newer"), std::string::npos) << said;
  EXPECT_EQ(read_file(own).value(), text);
  EXPECT_NE(page().stage(), Stage::Collecting);
  bool typed = false;
  on_modal([&](QWidget* m) {
    on_modal([&](QWidget* d) {
      auto* s = qobject_cast<CollectSettingsDialog*>(d);
      ASSERT_NE(s, nullptr);
      EXPECT_EQ(read_file(own).value(), text);  // still
      typed = true;
      d->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
    });
    qobject_cast<QMessageBox*>(m)->button(QMessageBox::Ok)->click();
  });
  b("simple_settings")->click();
  EXPECT_TRUE(typed);
  EXPECT_FALSE(fs::exists(own));
}

// Times are stored in UTC and shown as this computer's, as the recording folders are named.
TEST(LocalTime, AStoredTimeIsShownInThisComputersTimeToTheSecond) {
  const char* before = std::getenv("TZ");
  const std::string keep = before ? before : "";
  setenv("TZ", "Asia/Taipei", 1), tzset();
  EXPECT_EQ(local_time("2026-12-22T14:56:54.242Z").toStdString(), "2026-12-22 22:56:54");
  EXPECT_EQ(local_time("2026-12-22T20:00:00Z").toStdString(), "2026-12-23 04:00:00");  // the day too
  setenv("TZ", "UTC", 1), tzset();
  EXPECT_EQ(local_time("2026-12-22T14:56:54.242Z").toStdString(), "2026-12-22 14:56:54");
  EXPECT_EQ(local_time("").toStdString(), "");
  EXPECT_EQ(local_time("yesterday").toStdString(), "yesterday");
  before ? setenv("TZ", keep.c_str(), 1) : unsetenv("TZ"), tzset();
}

// The small picture of what to do with the board: another one for each instruction, it moves only while it is seen, and what has no
// picture keeps its words (docs/direction.md, rules 2 and 3).
TEST(BoardPictures, EachInstructionHasItsOwnAndTheOthersKeepTheirWords) {
  using engine::Ask;
  ui_test::App app;
  put_on_look();
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);  // whether the words fit depends on it (KI-33)
  SCOPED_TRACE("type " + desktop.text());
  ASSERT_EQ(desktop.height, ui_test::kDesktopType);
  BoardPicture picture;
  picture.resize(318, 220);  // as in the narrowest panel, in its type
  QFont type = QApplication::font();
  type.setPointSizeF(type.pointSizeF() * 1.4);
  picture.setFont(type);
  picture.show();
  const auto at = [&](double phase) {
    picture.show_at(phase);
    return picture.grab().toImage();
  };
  const auto shot = [&](const char* name) {  // the movement in four pictures side by side
    const char* dir = std::getenv("MSCAL_GUI_SHOTS");
    if (!dir || !*dir) return;
    QImage all(4 * picture.width() + 24, picture.height(), QImage::Format_RGB32);
    all.fill(Qt::white);
    QPainter g(&all);
    for (int i = 0; i < 4; ++i) g.drawImage(i * (picture.width() + 8), 0, at(0.12 + i * 0.25));
    g.end();
    EXPECT_TRUE(all.save(QString("%1/board_%2.png").arg(dir, name)));
  };
  // Green says that something was taken or is met (as "✓ taken" does): never in an example.
  const auto not_done = [&](const char* name) {
    for (int i = 0; i < 40; ++i) {
      const QImage p = at(i / 40.0);
      int green = 0;
      for (int y = 0; y < p.height(); ++y) {
        for (int x = 0; x < p.width(); ++x) {
          const QColor c = p.pixelColor(x, y);
          green += c.green() > c.red() + 30 && c.green() > c.blue() + 30;
        }
      }
      EXPECT_EQ(green, 0) << name << " at " << i / 40.0;
    }
  };
  std::vector<QImage> seen;
  const auto check = [&](const engine::Instruction& i, const char* name) {
    ASSERT_TRUE(BoardPicture::draws(i)) << name;
    EXPECT_FALSE(BoardPicture::caption(i).isEmpty() || BoardPicture::caption(i).contains("✓")) << name;
    picture.show_instruction(i);
    EXPECT_TRUE(picture.moving());
    EXPECT_TRUE(picture.words_fit()) << name;
    not_done(name);
    const QImage end = at(0.99);
    EXPECT_NE(end, at(0.3)) << name << " does not move";
    for (const auto& other : seen) EXPECT_NE(end, other) << name;
    seen.push_back(end);
    shot(name);
  };
  check({Ask::TiltMore}, "tilt");
  check({Ask::TiltHere}, "tilt_here");
  EXPECT_TRUE(BoardPicture::caption({Ask::TiltMore}).contains("20 to 40 degrees"));  // numbers stay in sight
  const char* corner[4] = {"top_left", "top_right", "bottom_right", "bottom_left"};
  for (int q = 0; q < 4; ++q) check({Ask::IntoCorner, q}, corner[q]);
  check({Ask::CornerOnceMore, 1}, "once_more");
  check({Ask::FurtherInCorner, 1, {}, {}, engine::RigTurn::Unknown, 6}, "further");
  check({Ask::ShowBoard}, "whole_board");
  check({Ask::Closer}, "closer");
  check({Ask::MorePlaces}, "more_places");
  for (const auto& [side, name] : {std::pair(engine::Side::Left, "far left"), std::pair(engine::Side::Right, "far right"), std::pair(engine::Side::Top, "top"), std::pair(engine::Side::Bottom, "bottom")}) {
    const engine::Instruction i{Ask::ToSide, {}, side};
    check(i, (std::string("side_") + name).c_str());
    EXPECT_NE(engine::sentence(i).find(name), std::string::npos);  // the picture's words name the side the sentence names
    EXPECT_TRUE(BoardPicture::caption(i).contains(name));
  }
  for (int a = 0; a <= static_cast<int>(Ask::CameraFirst); ++a) {
    const engine::Instruction i{static_cast<Ask>(a)};
    EXPECT_EQ(BoardPicture::draws(i), !BoardPicture::caption(i).isEmpty()) << a;
  }
  EXPECT_FALSE(BoardPicture::draws({Ask::Other}));
  picture.resize(900, 600);
  picture.show_tour("Show the board like this.");
  shot("tour");
  not_done("tour");
  picture.hide();
  EXPECT_FALSE(picture.moving());  // costs nothing when nobody sees it

  // On the panel: the picture stands for the words, which stay behind it; without a picture the words are there.
  auto *headline = new QLabel("NOT ENOUGH YET"), *hint = new QLabel;
  StatePanel panel(headline, hint);
  auto* small = new BoardPicture;
  panel.set_picture(small);
  panel.show();
  panel.set_hint("Tilt the board more"), panel.show_picture(true);
  EXPECT_TRUE(small->isVisible() && small->moving() && !hint->isVisible());
  EXPECT_EQ(small->toolTip(), "Tilt the board more");
  panel.set_hint("A sentence that was added later"), panel.show_picture(BoardPicture::draws({}));
  EXPECT_TRUE(hint->isVisible() && !small->isVisible() && !small->moving());
}

// How to collect in steps 2 and 3: each its own movement, which says what is done now; still when nobody sees it.
TEST(RigTours, ShowTheTurnsAndTheStops) {
  ui_test::App app;
  put_on_look();
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);  // whether the words fit depends on it (KI-33)
  SCOPED_TRACE("type " + desktop.text());
  ASSERT_EQ(desktop.height, ui_test::kDesktopType);
  CollectView view;
  view.show();
  auto* tour = view.findChild<RigTour*>();
  ASSERT_NE(tour, nullptr);
  for (const auto kind : {engine::CollectKind::CameraImu, engine::CollectKind::LidarImu}) {
    SCOPED_TRACE(engine::to_string(kind));
    const QString words = engine::uses_lidar(kind) ? "Stand between walls and corners and turn the rig like this, for half a minute or more.\n"
                                                     "Its result is a candidate: the checks can pass, its accuracy is not formally accepted."
                                                   : "Fix the board, stand 2.5 m from it and turn the rig like this, for 2 minutes. Keep the whole board in view.";
    const QString exposure = engine::uses_lidar(kind) ? "" : "Use a short, fixed exposure: automatic exposure blurs the pictures and shifts their time.";
    view.set_text("All of it in words."), view.show_tour(kind, words, exposure);
    EXPECT_TRUE(view.touring() && tour->isVisible() && tour->moving() && !view.tour().isVisible());
    EXPECT_EQ(tour->lidar(), engine::uses_lidar(kind));
    EXPECT_EQ(tour->toolTip(), "All of it in words.");
    for (const QSize size : {QSize(360, 240), QSize(740, 580), QSize(1100, 800)}) {
      view.resize(size);
      QApplication::processEvents();
      EXPECT_EQ(tour->size(), size);
      EXPECT_TRUE(tour->words_fit()) << size.width();
      EXPECT_EQ(tour->boards_shown(), !engine::uses_lidar(kind) && size.width() > 360) << size.width();  // they give way, the words stay
      if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(tour->grab().save(QString("%1/tour_%2_wide%3.png").arg(dir, engine::to_string(kind)).arg(size.width())));
    }
    view.resize(740, 580);
    std::set<QString> said;
    std::vector<QImage> parts;
    for (int i = 0; i < 60; ++i) {
      tour->show_at(i / 60.0);
      said.insert(tour->now());
      const QImage p = tour->grab().toImage();
      int green = 0;  // says that something is met: never in an example
      for (int y = 0; y < p.height(); y += 2) {
        for (int x = 0; x < p.width(); x += 2) {
          const QColor c = p.pixelColor(x, y);
          green += c.green() > c.red() + 30 && c.green() > c.blue() + 30;
        }
      }
      EXPECT_EQ(green, 0) << i;
      if (i % 20 == 5) parts.push_back(p);
      if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir && i % 5 == 0) {
        EXPECT_TRUE(p.save(QString("%1/tour_%2_%3.png").arg(dir, engine::to_string(kind)).arg(i, 2, 10, QChar('0'))));
      }
    }
    EXPECT_EQ(said, engine::uses_lidar(kind) ? (std::set<QString>{"turn", "stop"}) : (std::set<QString>{"draw a circle as big as the board", "tilt sideways, push forward and back"}));
    ASSERT_EQ(parts.size(), 3u);
    EXPECT_TRUE(parts[0] != parts[1] && parts[1] != parts[2] && parts[0] != parts[2]);  // another movement each time
    if (engine::uses_lidar(kind)) continue;
    // Where to stand, once the camera and the board are known: the distance is drawn, and the circle as large on the board as it is from there.
    tour->show_at(0.1);
    const QImage example = tour->grab().toImage();
    engine::GuidePlace place;
    view.set_place(place);
    const QImage measured = tour->grab().toImage();
    EXPECT_NE(measured, example);
    EXPECT_EQ(tour->now(), "draw a circle as big as the board");
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) {
      for (const QSize size : {QSize(360, 240), QSize(740, 580), QSize(1100, 800)}) {
        view.resize(size);
        QApplication::processEvents();
        EXPECT_TRUE(tour->grab().save(QString("%1/tour_place_wide%2.png").arg(dir).arg(size.width())));
      }
      view.resize(740, 580);
      tour->show_at(0.1);  // it may have moved on meanwhile
    }
    place.distance_m = 0.9, place.circle_m = 0.1025, place.shown_m = {1.47, 0.94};  // a wide lens
    view.set_place(place);
    EXPECT_NE(tour->grab().toImage(), measured);
    EXPECT_EQ(tour->now(), "draw a circle on the board");
    view.set_place({});
    EXPECT_EQ(tour->grab().toImage(), example);
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) {  // each beside the page's words for it
      view.set_place(place), view.show_tour(kind, QString(words).replace("2.5 m", "0.9 m"), exposure), tour->show_at(0.1);
      EXPECT_TRUE(tour->grab().save(QString("%1/tour_place_near.png").arg(dir)));
      view.set_place({}), view.show_tour(kind, QString(words).remove(", stand 2.5 m from it"), exposure), tour->show_at(0.1);
      EXPECT_TRUE(tour->grab().save(QString("%1/tour_place_none.png").arg(dir)));
    }
  }
  view.set_text("Words.");
  EXPECT_FALSE(view.touring() || tour->moving());
  view.show_tour(engine::CollectKind::CameraIntrinsics, "Show the board like this.");
  EXPECT_TRUE(view.tour().isVisible() && !tour->isVisible());
}

// About a clock: a sign for the camera and one for the IMU, failed or being checked, each another one also without its colours; and the
// sentence stays beside it, whole.
TEST(ClockSigns, StandBesideTheSentenceAndNeverInstead) {
  using engine::Ask;
  ui_test::App app;
  put_on_look();
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);  // whether the words fit depends on it (KI-33)
  SCOPED_TRACE("type " + desktop.text());
  ASSERT_EQ(desktop.height, ui_test::kDesktopType);
  auto *headline = new QLabel("NOT ENOUGH YET"), *hint = new QLabel;
  headline->setWordWrap(true), hint->setWordWrap(true);
  StatePanel panel(headline, hint);
  panel.set_picture(new BoardPicture);
  auto* sign = new ClockSign;
  panel.add_sign(sign);
  panel.set_tone(Tone::Open);
  panel.show();
  std::vector<QImage> seen;
  for (int a = 0; a <= static_cast<int>(Ask::CameraFirst); ++a) {
    const Ask ask = static_cast<Ask>(a);
    const std::string words = engine::sentence({ask});
    SCOPED_TRACE(words);
    const bool clock = words.find("clock") != std::string::npos;
    sign->show_for(ask), panel.set_hint(QString::fromStdString(words)), panel.show_picture(BoardPicture::draws({ask}));
    EXPECT_EQ(sign->isVisible(), clock);
    if (!clock) continue;
    ASSERT_TRUE(sign->shown().has_value());
    EXPECT_EQ(sign->shown()->camera, words.find("camera's") != std::string::npos);
    EXPECT_EQ(sign->shown()->failed, words.find("failed") != std::string::npos);
    for (const int width : {400, 700}) {
      panel.set_large(width == 700);
      QApplication::processEvents();  // the layout takes the new type first
      panel.resize(width, panel.heightForWidth(width));
      QApplication::processEvents();
      EXPECT_TRUE(hint->isVisible());
      EXPECT_GE(hint->height(), hint->heightForWidth(hint->width()));
      EXPECT_FALSE(hint->geometry().intersects(sign->geometry()));
      if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(panel.grab().save(QString("%1/clock_%2_%3.png").arg(dir).arg(a).arg(width)));
    }
    QImage p(sign->size(), QImage::Format_ARGB32);
    p.fill(Qt::white);
    sign->render(&p, QPoint(), QRegion(), QWidget::DrawChildren);
    int orange = 0, green = 0;
    for (int y = 0; y < p.height(); ++y) {
      for (int x = 0; x < p.width(); ++x) {
        const QColor c = p.pixelColor(x, y);
        orange += c.red() > c.blue() + 60, green += c.green() > c.red() + 30 && c.green() > c.blue() + 30;
      }
    }
    EXPECT_EQ(orange > 0, sign->shown()->failed);
    EXPECT_EQ(green, 0);
    if (ask == Ask::CameraClockCheckedStill || ask == Ask::ImuClockCheckedStill) continue;  // the same as before ENOUGH
    const QImage grey = p.convertToFormat(QImage::Format_Grayscale8);
    for (const auto& other : seen) EXPECT_NE(grey, other);
    seen.push_back(grey);
  }
  EXPECT_EQ(seen.size(), 4u);
}

// What a sign of the legend looks like is what is drawn (docs/direction.md, rule 5): the badge beside it does not colour it.
// The moving picture is there only when the engine names the turn it asks for, and then draws that one.
TEST(CollectViewTurns, TheTurnAskedForIsShownWhenItIsKnown) {
  using engine::RigTurn;
  ui_test::App app;
  CollectView view;
  view.resize(960, 760);
  engine::CollectPreview p;
  p.width = 960, p.height = 600;
  p.gray.assign(960 * 600, 128);
  view.set_preview(p, "board found", QColor("#188038"));
  view.show();
  engine::CollectTurns t;
  t.share = {1, 0.4, 0.7}, t.ok = {true, false, false}, t.next = 1;
  const auto shot = [&](const char* name) {
    QApplication::processEvents();
    const QImage all = view.grab().toImage();
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) all.save(QString("%1/turn_%2.png").arg(dir, name));
    return all;
  };
  view.set_turns(t);  // not known how the IMU lies: as before
  EXPECT_FALSE(view.turn_picture().isVisible());
  EXPECT_FALSE(view.turn_picture().moving());
  const QImage plain = shot("unknown");
  t.turn = {RigTurn::SidewaysTilt, RigTurn::Nod, RigTurn::LeftRight};
  std::vector<QImage> seen;
  for (int next = 0; next < 3; ++next) {
    t.next = next, t.ok = {next != 0, next != 1, next != 2};
    view.set_turns(t);
    EXPECT_TRUE(view.turn_picture().isVisible());
    EXPECT_TRUE(view.turn_picture().moving());
    EXPECT_EQ(view.turn_picture().turn(), t.turn[static_cast<std::size_t>(next)]);
    const QRect at = view.turn_picture().geometry();
    EXPECT_TRUE(view.rect().contains(at));
    EXPECT_GT(at.top(), 600);  // under the picture: the board stays in view
    auto& device = const_cast<TurnPicture&>(view.turn_picture());
    device.show_at(0.25);
    const QImage one = device.grab().toImage();
    shot(next == 0 ? "x_a" : next == 1 ? "y_a" : "z_a");
    device.show_at(0.75);
    EXPECT_NE(one, device.grab().toImage());  // it moves
    shot(next == 0 ? "x_b" : next == 1 ? "y_b" : "z_b");
    for (const auto& other : seen) EXPECT_NE(one, other);
    seen.push_back(one);
  }
  t.next = -1, t.one_at_a_time = true;  // no single turn is asked for
  view.set_turns(t);
  EXPECT_FALSE(view.turn_picture().isVisible());
  EXPECT_FALSE(view.turn_picture().moving());
  t.next = 0;
  view.set_turns(t);
  EXPECT_TRUE(view.turn_picture().moving());
  view.hide();
  EXPECT_FALSE(view.turn_picture().moving());  // costs nothing when nobody sees it
  view.show();
  view.set_text("stopped");
  EXPECT_FALSE(view.turn_picture().moving());
  EXPECT_FALSE(plain.isNull());
}

// While collecting with an IMU each thing asked for has a moving picture of its own; what the page says itself is not worked out here.
TEST(CollectViewTurns, EachThingAskedForHasItsOwnMovement) {
  using engine::Ask;
  using engine::CollectKind;
  using engine::RigTurn;
  using Does = TurnPicture::Does;
  ui_test::App app;
  ui_test::TypeOfHeight type(ui_test::kDesktopType);
  CollectView view;
  view.resize(760, 560);
  engine::CollectPreview p;
  p.width = 960, p.height = 600;
  p.gray.assign(960 * 600, 128);
  view.set_preview(p, "board found", QColor("#188038"));
  view.show();
  auto& picture = const_cast<TurnPicture&>(view.turn_picture());
  engine::CollectTurns known;
  known.share = {0.5, 0.5, 0.5};
  known.turn = {RigTurn::SidewaysTilt, RigTurn::Nod, RigTurn::LeftRight};
  engine::CollectTurns unknown = known;
  unknown.turn = {};
  const auto with_next = [](engine::CollectTurns t, int next) { return t.next = next, t; };
  struct Case {
    const char* name;
    engine::CollectTurns turns;
    Ask ask;
    CollectKind kind;
    Does does;
    engine::Missing short_of = engine::Missing::Nothing;
  };
  const std::vector<Case> cases{
      {"more", with_next(known, 1), Ask::TurnMore, CollectKind::CameraImu, Does::Turn},
      {"less_far", with_next(known, 1), Ask::TurnLessFar, CollectKind::CameraImu, Does::LessFar},
      {"less_far_left_right", with_next(known, 2), Ask::TurnLessFar, CollectKind::CameraImu, Does::LessFar},
      {"sideways", with_next(known, 0), Ask::TurnMore, CollectKind::CameraImu, Does::Turn},
      {"one_by_one", known, Ask::OneAxisAtATime, CollectKind::CameraImu, Does::OneByOne},
      {"middle", known, Ask::KeepBoardInMiddle, CollectKind::CameraImu, Does::BoardInMiddle},
      {"every_axis", known, Ask::KeepTurning, CollectKind::CameraImu, Does::EveryAxis},
      {"lidar_faster", with_next(unknown, 2), Ask::TurnFaster, CollectKind::LidarImu, Does::Faster},
      {"lidar_one_by_one", unknown, Ask::OneAxisAtATime, CollectKind::LidarImu, Does::OneByOne},
      {"lidar_stops", unknown, Ask::ChangeSpeed, CollectKind::LidarImu, Does::StopsAndTurns},
      {"lidar_every_axis", unknown, Ask::KeepTurningForScans, CollectKind::LidarImu, Does::EveryAxis},
      {"push", known, Ask::PressCompute, CollectKind::CameraImu, Does::Push, engine::Missing::Pushing},
  };
  const char* dir = std::getenv("MSCAL_GUI_SHOTS");
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    view.set_turns(c.turns, c.ask, c.kind, c.short_of);
    QApplication::processEvents();
    EXPECT_EQ(picture.shown().does, c.does);
    EXPECT_EQ(picture.shown().axes_only, c.kind == CollectKind::LidarImu);
    EXPECT_TRUE(picture.isVisible());
    EXPECT_TRUE(picture.moving());
    EXPECT_TRUE(view.rect().contains(picture.geometry()));
    QFont bold = picture.font();
    bold.setBold(true);
    std::set<QString> said;
    std::vector<QImage> moments;
    for (int i = 0; i < 60; ++i) {
      picture.show_at(i / 60.0);
      const QString now = picture.now();
      said.insert(now);
      EXPECT_FALSE(now.isEmpty());
      EXPECT_LE(QFontMetricsF(bold).horizontalAdvance(now), picture.width()) << now.toStdString();
      const QImage shot = picture.grab().toImage();
      if (moments.empty() || shot != moments.back()) moments.push_back(shot);
      for (int y = 0; y < shot.height(); ++y) {
        for (int x = 0; x < shot.width(); ++x) {
          const QColor k = shot.pixelColor(x, y);
          ASSERT_FALSE(k.green() > k.red() + 30 && k.green() > k.blue() + 30) << "green: looks done";
        }
      }
      if (dir && *dir) EXPECT_TRUE(shot.save(QString("%1/do_%2_%3.png").arg(dir, c.name).arg(i, 2, 10, QChar('0'))));
    }
    EXPECT_GT(moments.size(), 10u);
    const bool all = c.does == Does::OneByOne || c.does == Does::EveryAxis;
    EXPECT_EQ(said.count("keep turning"), c.does == Does::Push ? 1u : 0u);  // or ENOUGH is lost
    const bool circle = c.does == Does::BoardInMiddle;  // on the board, and then the tilt
    EXPECT_EQ(said.size(), c.does == Does::OneByOne || c.does == Does::Push ? 4u : all ? 3u : circle || c.does == Does::StopsAndTurns ? 2u : 1u);
    EXPECT_EQ(said.count("circle on the board"), circle ? 1u : 0u);
    EXPECT_EQ(said.count("then the next"), c.does == Does::OneByOne ? 1u : 0u);
    EXPECT_EQ(said.count("stop"), c.does == Does::StopsAndTurns ? 1u : 0u);
    // The verdict comes several times a second: the movement goes on.
    picture.show_at(0.4);
    const double before = picture.phase();
    view.set_turns(c.turns, c.ask, c.kind, c.short_of);
    EXPECT_EQ(picture.phase(), before);
    if (dir && *dir) EXPECT_TRUE(view.grab().save(QString("%1/view_%2.png").arg(dir, c.name)));
  }
  const auto takes = [&](const Case& c) { return view.set_turns(c.turns, c.ask, c.kind), picture.seconds(); };
  // The camera turns as fast as the guide says, also when it is to turn less far: a smaller turn that is slower too does not reach what the check asks for
  // (docs/evidence/turning_words.md). Until 2026-12-25 "more slowly" was asked for here, and drawn.
  EXPECT_NEAR(takes(cases[0]), engine::recipe::kRoundS, 1e-9);
  EXPECT_NEAR(takes(cases[1]), engine::recipe::kRoundS, 1e-9);
  EXPECT_NEAR(takes(cases[3]), engine::recipe::kTiltS, 1e-9);
  EXPECT_LT(3 * takes(cases[7]), takes(cases[10]));  // faster than the same turn when nothing is asked of its pace
  // As far as the guide's circle goes from where one stands.
  const auto quarter = [&](const Case& c) { return view.set_turns(c.turns, c.ask, c.kind), picture.show_at(0.25), picture.grab().toImage(); };
  const QImage usual = quarter(cases[0]);
  EXPECT_NE(quarter(cases[1]), usual);  // less far: the swing that is too wide stands beside it
  EXPECT_EQ(quarter(cases[0]), usual);
  engine::GuidePlace close;
  close.circle_m = 0.1;
  view.set_place(close), picture.show_at(0.25);
  EXPECT_NE(picture.grab().toImage(), usual);
  view.set_place({}), picture.show_at(0.25);
  EXPECT_EQ(picture.grab().toImage(), usual);

  // How the IMU lies is not known: the camera's turns are drawn, without a letter; and a turn about an axis of the IMU is not drawn at all.
  view.set_turns(unknown, Ask::KeepTurning, CollectKind::CameraImu);
  EXPECT_TRUE(picture.isVisible());
  EXPECT_EQ(picture.shown().letter, (std::array<int, 3>{-1, -1, -1}));
  picture.show_at(0.1);
  const QImage without = picture.grab().toImage();
  view.set_turns(known, Ask::KeepTurning, CollectKind::CameraImu);
  EXPECT_EQ(picture.shown().letter, (std::array<int, 3>{1, 2, 0}));
  picture.show_at(0.1);
  EXPECT_NE(without, picture.grab().toImage());
  view.set_turns(with_next(unknown, 0), Ask::TurnLessFar, CollectKind::CameraImu);
  EXPECT_FALSE(picture.isVisible());
  // Nothing else has one, and none is guessed from bars that are full.
  for (int a = 0; a <= static_cast<int>(Ask::CameraFirst); ++a) {
    const Ask ask = static_cast<Ask>(a);
    const bool drawn = ask == Ask::OneAxisAtATime || ask == Ask::KeepTurning || ask == Ask::KeepTurningForScans || ask == Ask::ChangeSpeed || ask == Ask::KeepBoardInMiddle || ask == Ask::SeeBoardMore;
    engine::CollectTurns full = known;
    full.share = {1, 1, 1}, full.ok = {true, true, true}, full.apart = 1, full.apart_ok = true;
    view.set_turns(full, ask, CollectKind::CameraImu);
    EXPECT_EQ(picture.isVisible(), drawn) << engine::sentence({ask});
    EXPECT_EQ(picture.moving(), drawn);
    // Too little pushing is drawn only when nothing else is asked for, and all three ways of it whatever is known of the turns.
    view.set_turns(full, ask, CollectKind::CameraImu, engine::Missing::Pushing);
    EXPECT_EQ(picture.shown().does == Does::Push, ask == Ask::PressCompute) << engine::sentence({ask});
    EXPECT_EQ(picture.isVisible(), drawn || ask == Ask::PressCompute);
    view.set_turns(full, ask, CollectKind::LidarImu, engine::Missing::Pushing);
    EXPECT_NE(picture.shown().does, Does::Push);
  }
  view.set_turns(std::nullopt);
  EXPECT_FALSE(picture.moving());
}

// The IMU's axes are drawn as a right-handed set, as they are printed on one, in the rings and in the moving symbol beside them.
TEST(CollectViewTurns, TheAxesAreRightHandedInBothDrawings) {
  using engine::Ask;
  using engine::CollectKind;
  const QPointF x = rig::from_above({1, 0, 0}), y = rig::from_above({0, 1, 0}), z = rig::from_above({0, 0, 1});
  // Seen from where all three come towards us, x, y, z follow each other against the clock. Down is positive on the screen.
  const auto against_the_clock = [](const QPointF& a, const QPointF& b) { return a.x() * b.y() - a.y() * b.x() < 0; };
  EXPECT_TRUE(against_the_clock(x, y));
  EXPECT_TRUE(against_the_clock(y, z));
  EXPECT_TRUE(against_the_clock(z, x));
  // And both drawings are drawn so: the axis asked for, the only orange, lies on its side of each.
  ui_test::App app;
  ui_test::TypeOfHeight type(ui_test::kDesktopType);
  CollectView view;
  view.show_turns_only();
  view.resize(760, CollectView::turns_height());
  view.show();
  const auto orange_from = [](const QImage& p, const QRect& in, const QPointF& middle) {
    QPointF sum;
    int n = 0;
    for (int v = in.top(); v <= in.bottom(); ++v) {
      for (int u = in.left(); u <= in.right(); ++u) {
        const QColor c = p.pixelColor(u, v);
        if (c.red() > 200 && c.green() > 120 && c.green() < 180 && c.blue() < 60) sum += QPointF(u, v), ++n;
      }
    }
    EXPECT_GT(n, 40);
    return n ? sum / n - middle : QPointF();
  };
  auto& picture = const_cast<TurnPicture&>(view.turn_picture());
  for (int a = 0; a < 3; ++a) {
    SCOPED_TRACE(a);
    engine::CollectTurns t;
    t.next = a;
    view.set_turns(t, Ask::TurnFaster, CollectKind::LidarImu);
    QApplication::processEvents();
    picture.show_at(0);
    const QImage all = view.grab().toImage(), symbol = picture.grab().toImage();
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(all.save(QString("%1/axes_%2.png").arg(dir).arg("xyz"[a])));
    // The middles as the drawings place them: 0.95 and 0.62 of the panel's height of 120, 4 from the corner; the middle of the widget.
    const QPointF rings = orange_from(all, QRect(0, 0, 226, all.height()), {4 + 0.95 * 120, 4 + 0.62 * 120});
    const int under = QFontMetrics(picture.font()).height() + 2;  // the words are not looked at, nor "faster" at the top right
    const QPointF box = orange_from(symbol, QRect(20, 0, symbol.width() - 80, symbol.height() - under), {symbol.width() / 2.0, 0.57 * (symbol.height() - under)});
    for (const QPointF& at : {rings, box}) {
      if (a == 0) EXPECT_TRUE(at.x() < -8 && at.y() > 0) << at.x() << " " << at.y();
      if (a == 1) EXPECT_TRUE(at.x() > 8 && at.y() > 0) << at.x() << " " << at.y();
      if (a == 2) EXPECT_TRUE(std::abs(at.x()) < 8 && at.y() < -8) << at.x() << " " << at.y();
    }
  }
}

TEST(CollectViewLegend, TheBoxesKeepTheirOwnColourBesideABadge) {
  ui_test::App app;
  engine::CollectMap collecting;
  collecting.width = 1200, collecting.height = 480;
  collecting.centre_x = 600, collecting.centre_y = 240;
  collecting.reached_px = 150, collecting.needed_px = 220;
  collecting.columns = 8, collecting.rows = 6, collecting.cells.resize(48);
  engine::CollectMap result = collecting;
  result.needed_px = 0, result.area_px = 300;  // smaller than the corners' distance: all three areas are there
  struct Case {
    const char* name;
    const engine::CollectMap& map;
    std::vector<std::pair<QColor, bool>> boxes;  // the fill, and whether it is hatched; from the left
  };
  const std::vector<Case> cases{{"collecting", collecting, {{QColor("#5f6368"), true}}},
                                {"result", result, {{QColor("#4f8a60"), false}, {QColor("#8a6f45"), true}, {QColor("#202124"), false}}}};
  for (const auto& c : cases) {
    // None, then the page's three colours of a badge and one that is drawn nowhere else.
    for (const char* colour : {"", "#188038", "#b06000", "#5f6368", "#ff00ff"}) {
      SCOPED_TRACE(std::string(c.name) + ", badge " + colour);
      CollectView view;
      view.resize(1200, 520);  // the picture at its own size, and 40 below it for the legend
      engine::CollectPreview p;
      p.width = 1200, p.height = 480;
      p.gray.assign(1200 * 480, 128);
      view.set_preview(p, *colour ? "taken" : "", QColor(colour));
      view.set_map(c.map);
      const QImage all = view.grab().toImage();
      if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) {
        all.save(QString("%1/legend_%2_%3.png").arg(dir, c.name, *colour ? QString(colour).mid(1) : "none"));
      }
      // The boxes, by their left edge: nothing else in the legend is 16 high without a break. Every one has to be found.
      std::vector<int> found;
      for (int x = 0; x + 26 < all.width(); ++x) {
        int high = 0;
        for (int y = 492; y < 508; ++y) high += all.pixelColor(x, y) != QColor("#202124");
        if (high == 16 && (found.empty() || x > found.back() + 30)) found.push_back(x);
        if (*colour && x > 1100) break;  // the badge
      }
      ASSERT_EQ(found.size(), c.boxes.size());
      for (std::size_t i = 0; i < found.size(); ++i) {
        int fill = 0, lighter = 0;
        for (int x = found[i] + 4; x < found[i] + 24; ++x) {
          for (int y = 495; y < 505; ++y) {
            const QColor at = all.pixelColor(x, y);
            if (at == c.boxes[i].first) ++fill;
            else if (at.lightness() > c.boxes[i].first.lightness() + 20) ++lighter;
          }
        }
        EXPECT_GT(fill, 200 / 3) << "box " << i;  // of 200
        if (c.boxes[i].second) EXPECT_GT(lighter, 10) << "box " << i;  // the hatching
        else EXPECT_EQ(fill, 200) << "box " << i;
      }
    }
  }
}

// ENOUGH while collecting, Compute pressed, and the recording as a whole is not enough: said, and not calculated as if it
// were. The clock of the source is set back in the middle, so most of what the live view saw is not in the recording.
TEST_F(GuiSimple, ComputeWaitsForTheRecordingToBeEnough) {
  open_with_board();
  source([this](ScriptedDevice& d) {
    d.images = board_images_with_margin();
    d.repeats = 4;
    d.finite = false;
    d.go_on = [] { return true; };  // until Stop or Compute
    d.looked_at = &looked_at_;
    d.clock_back_after = 40;
  });
  b("simple_start")->click();
  ASSERT_TRUE(wait_in_step([&] { return b("simple_compute")->isEnabled(); })) << headline() << text("simple_hint");
  EXPECT_EQ(headline(), "ENOUGH");
  b("simple_compute")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
  EXPECT_EQ(page().stage(), Stage::Collected);
  EXPECT_EQ(headline(), "NOT ENOUGH");
  EXPECT_NE(text("simple_notes").find("looked like enough"), std::string::npos) << text("simple_notes");
  EXPECT_FALSE(ui_test::wait_until([&] { return page().stage() != Stage::Collected; }, 500));
  EXPECT_TRUE(b("simple_start")->isEnabled());
  ASSERT_TRUE(b("simple_compute")->isEnabled());
  EXPECT_EQ(b("simple_compute")->text(), "Compute anyway");
  shot("7a_not_enough_after_all");
  b("simple_compute")->click();  // the user's own step
  EXPECT_EQ(page().stage(), Stage::Computing);
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }, kHang));
}

// The same in text: --compute does not go on to calculate from a recording that is not enough; --compute-anyway does.
TEST_F(GuiSimple, TheProgramComputesOnlyWhatIsEnoughUnlessAsked) {
  ScriptedDevice dev;
  dev.images = board_images(14), dev.repeats = 3;
  engine::RecordRequest rec;
  rec.options.out_dir = root_ / "recording";
  rec.options.min_free_bytes = 1 << 20;
  ASSERT_TRUE(engine::record(dev, rec).ok());
  for (const bool anyway : {false, true}) {
    SCOPED_TRACE(anyway);
    const std::string ws = (root_ / (anyway ? "anyway" : "compute")).string(), log = ws + ".log", cli = "'" + mscal::testing::tree_path(MSCAL_CLI) + "' ";
    ASSERT_EQ(std::system((cli + "init '" + ws + "' > /dev/null").c_str()), 0);
    const int rc = std::system((cli + "-w '" + ws + "' collect camera --check '" + rec.options.out_dir.string() + "' --target '" + kBoard.dump() +
                                (anyway ? "' --compute-anyway > '" : "' --compute > '") + log + "' 2>&1").c_str());
    const std::string said = read_file(log).value();
    EXPECT_EQ(WEXITSTATUS(rc), 3) << said;
    EXPECT_NE(said.find("\nNOT ENOUGH - "), std::string::npos) << said;
    EXPECT_EQ(said.find("not computed: ") == std::string::npos, anyway) << said;
    EXPECT_EQ(Engine::open_workspace(ws).value()->store().tasks().size(), anyway ? 1u : 0u) << said;
  }
}

// Each corner was taken, 309 px far out where 325 are needed, and the board comes back in the same pose: once no further out, once
// 342 px. All are refused as not new (novelty 0 and 0.12; over 0.2 is new), and in the corner asked for the page says what to
// change. The source is in step with the page: at its own pace the page skipped other pictures on every computer, and on slow ones
// the hint never came. The four corners are alike and no other picture reaches further: it does not matter which is asked for.
// What is missing is drawn beside the sentence, which stays whole: no green, no two alike, and it does not move.
TEST(MissingPictures, StandBesideTheSentenceAndNeverInstead) {
  using engine::Missing;
  ui_test::App app;
  put_on_look();
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);  // whether the words fit depends on it (KI-33)
  SCOPED_TRACE("type " + desktop.text());
  ASSERT_EQ(desktop.height, ui_test::kDesktopType);
  auto *headline = new QLabel("Did not pass"), *hint = new QLabel;
  headline->setWordWrap(true), hint->setWordWrap(true);
  StatePanel panel(headline, hint);
  auto* drawing = new MissingPicture;
  panel.add_sign(drawing);
  panel.set_tone(Tone::Failed);
  panel.show();
  struct Case {
    const char* name;
    Missing missing;
    const char* words;
    std::optional<int> axis{};
    bool lidar = false;
  };
  const char* turning = "Turn the rig back and forth more about the IMU's y axis: nod it up and down.";
  std::vector<QImage> seen, seen_small;
  for (const Case& c : {Case{"nothing", Missing::Nothing, "Collect again."}, {"tilt", Missing::Tilt, "Tilt the board more, in every direction: the pictures show it too flat to the camera."},
                        {"corners", Missing::Corners, "Bring the board right into the corners and edges of the picture."},
                        {"area", Missing::Area, "Move the board over more of the picture."},
                        {"board", Missing::BoardThatFits, "The corners do not fit well: check the board size in Settings, keep the board flat and hold it still."},
                        {"flat", Missing::FlatBoard, "Some pictures do not fit the rest: hold the board still and keep it flat."},
                        {"turning", Missing::Turning, "Turn the rig more, about every axis."}, {"turning_y", Missing::Turning, turning, 1},
                        {"pushing", Missing::Pushing, "Move the rig more along every axis as well as turning it."},
                        {"gaps", Missing::ImuWithoutGaps, "The IMU's data keeps breaking off. Stop, check its cable and driver, close other programs and collect again."},
                        {"whole_board", Missing::WholeBoard, "Camera and IMU do not show the same motion well enough. Keep the whole board in the picture all the time: turn less far, or step back."},
                        {"times", Missing::CommonTime, "Camera and IMU times do not overlap."}, {"times_lidar", Missing::CommonTime, "LiDAR and IMU times do not overlap.", {}, true}}) {
    SCOPED_TRACE(c.name);
    drawing->show_for(c.missing, c.axis, c.lidar), panel.set_hint(c.words);
    EXPECT_EQ(drawing->isVisible(), c.missing != Missing::Nothing);
    if (c.missing == Missing::Nothing) continue;
    for (const int width : {400, 700}) {
      panel.set_large(width == 700);
      QApplication::processEvents();  // the layout takes the new type first
      panel.resize(width, panel.heightForWidth(width));
      QApplication::processEvents();
      EXPECT_TRUE(hint->isVisible());
      EXPECT_EQ(hint->text(), c.words);
      EXPECT_GE(hint->height(), hint->heightForWidth(hint->width()));
      EXPECT_FALSE(hint->geometry().intersects(drawing->geometry()));
      EXPECT_TRUE(hint->parentWidget()->rect().contains(drawing->geometry()));
      if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(panel.grab().save(QString("%1/missing_%2_%3.png").arg(dir, c.name).arg(width)));
    }
    // Small, where there is little room: still told apart from the rest, and never higher than three lines.
    drawing->set_small(true), QApplication::processEvents();
    EXPECT_LT(drawing->height(), 3 * QFontMetrics(drawing->font()).height());
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(panel.grab().save(QString("%1/missing_%2_small.png").arg(dir, c.name)));
    const QImage little = drawing->grab().toImage().convertToFormat(QImage::Format_Grayscale8);
    if (!c.lidar) {  // two sensors without a common time: small, it has no room for their names
      for (const auto& other : seen_small) EXPECT_NE(little, other);
      seen_small.push_back(little);
    }
    drawing->set_small(false), QApplication::processEvents();
    const QImage p = drawing->grab().toImage();
    int orange = 0, green = 0;
    for (int y = 0; y < p.height(); ++y) {
      for (int x = 0; x < p.width(); ++x) {
        const QColor k = p.pixelColor(x, y);
        orange += k.red() > 200 && k.blue() < 60, green += k.green() > k.red() + 30 && k.green() > k.blue() + 30;
      }
    }
    EXPECT_GT(orange, 40);  // what is missing
    EXPECT_EQ(green, 0);
    const QImage grey = p.convertToFormat(QImage::Format_Grayscale8);
    for (const auto& other : seen) EXPECT_NE(grey, other);
    seen.push_back(grey);
    QApplication::processEvents();
    EXPECT_EQ(p, drawing->grab().toImage());
  }
}

// Every instruction of steps 2 and 3 as the page shows it: the sentence always, the moving picture only while it is collected, and after Stop
// what is missing as a still drawing.
class GuiSimpleAsks : public GuiSimple {
 protected:
  void walk(engine::CollectKind kind, const std::map<engine::Ask, TurnPicture::Does>& moving, const std::vector<engine::Ask>& asks) {
    using engine::Ask;
    using engine::Missing;
    const ui_test::TypeOfHeight type(ui_test::kDesktopType);
    open_with_board();
    page().choose(kind);
    auto* view = page().findChild<CollectView*>();
    const auto* still = page().findChild<MissingPicture*>("simple_missing");
    engine::CollectPreview p;
    p.width = 960, p.height = 600;
    p.gray.assign(960 * 600, 128);
    view->set_preview(p, "", QColor(Qt::gray));
    for (const auto ask : asks) {
      engine::CollectStatus st;
      auto& v = st.verdict;
      v.ask = {ask}, v.turns = engine::CollectTurns();
      const bool about_one = ask == Ask::TurnMore || ask == Ask::TurnLessFar || ask == Ask::TurnFaster;
      if (about_one) v.ask.axis = v.turns->next = 1;
      if (kind == engine::CollectKind::CameraImu) v.turns->turn = {engine::RigTurn::SidewaysTilt, engine::RigTurn::Nod, engine::RigTurn::LeftRight};
      v.next = engine::sentence(v.ask);
      SCOPED_TRACE(v.next);
      const auto does = moving.find(ask);
      const Missing missing = engine::missing_of(ask);
      const bool of_the_data = missing == Missing::ImuWithoutGaps || missing == Missing::CommonTime;
      for (const auto state : {engine::CollectState::Recording, engine::CollectState::Checking, engine::CollectState::Ready}) {
        const bool now = state == engine::CollectState::Recording, over = state == engine::CollectState::Ready;
        SCOPED_TRACE(now ? "recording" : over ? "after Stop" : "checking");
        st.state = state;
        if (!now) v.turns->turn = {};  // as the engine: how the IMU lies is known only while it is collected
        page().show_status(st);
        QApplication::processEvents();
        EXPECT_EQ(headline(), now ? "NOT ENOUGH YET" : over ? "NOT ENOUGH" : "Checking…");
        if (now || over) {
          EXPECT_EQ(text("simple_hint"), v.next);
          EXPECT_TRUE(page().findChild<QLabel*>("simple_hint")->isVisible());
        }
        const auto& picture = view->turn_picture();
        EXPECT_EQ(picture.moving(), now && does != moving.end());
        if (now && does != moving.end()) {
          EXPECT_EQ(static_cast<int>(picture.shown().does), static_cast<int>(does->second));
          EXPECT_EQ(picture.shown().axes_only, kind == engine::CollectKind::LidarImu);
        }
        const bool drawn = missing != Missing::Nothing && (over || (now && of_the_data));
        EXPECT_EQ(still->isVisible(), drawn);
        if (drawn) EXPECT_EQ(static_cast<int>(still->shown()), static_cast<int>(missing));
        EXPECT_FALSE(picture.moving() && still->isVisible());  // one drawing at a time says what to do
        if (now || over) shot((std::string("ask_") + engine::to_string(kind) + "_" + std::to_string(static_cast<int>(ask)) + (now ? "_now" : "_stop")).c_str());
      }
    }
  }
};

TEST_F(GuiSimpleAsks, OfStep2) {
  using engine::Ask;
  using Does = TurnPicture::Does;
  walk(engine::CollectKind::CameraImu,
       {{Ask::KeepBoardInMiddle, Does::BoardInMiddle}, {Ask::TurnMore, Does::Turn}, {Ask::TurnLessFar, Does::LessFar}, {Ask::OneAxisAtATime, Does::OneByOne}, {Ask::KeepTurning, Does::EveryAxis}, {Ask::SeeBoardMore, Does::BoardInMiddle}},
       {Ask::PointAtBoard, Ask::KeepBoardInMiddle, Ask::TurnMore, Ask::TurnLessFar, Ask::OneAxisAtATime, Ask::KeepTurning, Ask::SeeBoardMore, Ask::MoreWithoutGaps, Ask::ImuBreaksOff,
        Ask::NotTheSameMotion, Ask::AgreeTooLittle, Ask::TimesApart, Ask::CameraFirst});
}

TEST_F(GuiSimpleAsks, OfStep3) {
  using engine::Ask;
  using Does = TurnPicture::Does;
  walk(engine::CollectKind::LidarImu,
       {{Ask::TurnFaster, Does::Faster}, {Ask::OneAxisAtATime, Does::OneByOne}, {Ask::ChangeSpeed, Does::StopsAndTurns}, {Ask::KeepTurningForScans, Does::EveryAxis}, {Ask::KeepMoving, Does::EveryAxis}},
       {Ask::PointAtWalls, Ask::NoTimes, Ask::LidarTimesApart, Ask::ImuBreaksOff, Ask::KeepMoving, Ask::TurnFaster, Ask::OneAxisAtATime, Ask::ChangeSpeed, Ask::KeepTurningForScans,
        Ask::MoreScansWithoutGaps});
}

// How to collect with an IMU goes on moving until the first picture is there, and not after Stop.
TEST_F(GuiSimple, TheStartPictureStaysUntilTheFirstPicture) {
  open_with_board();
  auto* view = page().findChild<CollectView*>();
  for (const auto kind : {engine::CollectKind::CameraImu, engine::CollectKind::LidarImu}) {
    SCOPED_TRACE(engine::to_string(kind));
    page().choose(kind);
    engine::CollectStatus st;
    st.verdict.ask = {kind == engine::CollectKind::CameraImu ? engine::Ask::PointAtBoard : engine::Ask::PointAtWalls};
    st.verdict.next = engine::sentence(st.verdict.ask);
    const auto at = [&](engine::CollectState s) { st.state = s, page().show_status(st), QApplication::processEvents(); };
    view->set_text("All of it in words."), view->show_tour(kind, "Like this.");
    for (const auto s : {engine::CollectState::Connecting, engine::CollectState::Recording}) {
      at(s);
      EXPECT_TRUE(view->touring() && view->rig_tour().moving());
    }
    EXPECT_EQ(text("simple_hint"), st.verdict.next);
    at(engine::CollectState::Ready);
    EXPECT_FALSE(view->touring() || view->rig_tour().moving());
  }
}

// A checkerboard with another count is rarely found, however it is held: until the board is found regularly, the page says which one it looks for.
// From the first use on, where it asks for the board.
TEST_F(GuiSimple, TheBoardLookedForIsNamedUntilItIsFoundRegularly) {
  ASSERT_TRUE(open());
  const auto flat = [](int cols, int rows) {
    cv::Mat m(480, 640, CV_8U, cv::Scalar(120));
    constexpr int kPx = 36;
    const cv::Point from((640 - (cols + 1) * kPx) / 2, (480 - (rows + 1) * kPx) / 2);
    if (cols == 0) return m;
    cv::rectangle(m, cv::Rect(from.x - 20, from.y - 20, (cols + 1) * kPx + 40, (rows + 1) * kPx + 40), cv::Scalar(235), cv::FILLED);
    for (int r = 0; r <= rows; ++r) {
      for (int c = r % 2; c <= cols; c += 2) cv::rectangle(m, cv::Rect(from.x + c * kPx, from.y + r * kPx, kPx, kPx), cv::Scalar(20), cv::FILLED);
    }
    return m;
  };
  const cv::Mat none = flat(0, 0), other = flat(9, 5), own = flat(9, 6);
  const auto* view = page().findChild<CollectView*>();
  auto* picture = page().findChild<BoardPicture*>("simple_hint_picture");
  EXPECT_EQ(view->tour().board().count(), "");  // none is set: an example moves, and no count is claimed
  source([&](ScriptedDevice& d) {
    d.images.assign(10, other);
    d.images.push_back(own);  // found by chance, as now and then with a wrong count
    d.images.push_back(other);
    d.images.insert(d.images.end(), 10, own);
    d.more = {none};
    d.finite = false;
    d.go_on = [] { return true; };
    d.looked_at = &looked_at_;
  });
  on_modal([](QWidget* m) {
    m->findChild<TargetEditor*>()->set_value(kBoard);
    m->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
  });
  b("simple_start")->click();
  ASSERT_EQ(page().stage(), Stage::Collecting);
  EXPECT_EQ(picture->board().count(), "6 × 9 inner corners");
  // The camera stops after `n` pictures, so the page shows the last of them; then what the badge says of it.
  const auto after = [&](std::size_t n, bool found) {
    EXPECT_TRUE(wait_until([&] { return looked_at_ = std::min(page().looked_at(), n - 1), page().looked_at() == n; }, kHang)) << page().looked_at();
    EXPECT_TRUE(wait_until([&] { return !view->badge().isEmpty() && view->badge().startsWith("no board") != found; }, kHang)) << view->badge().toStdString();
    return view->badge();
  };
  EXPECT_EQ(after(10, false), "no board with 6 × 9 inner corners");
  // It is not asked for a board that is in view already: the count that was seen is named (KI-51), in words, as no picture says it.
  const auto asked = [&] { return static_cast<int>(picture->instruction().ask); };
  const auto* hint = page().findChild<QLabel*>("simple_hint");
  EXPECT_EQ(asked(), static_cast<int>(engine::Ask::OtherBoard));
  EXPECT_TRUE(hint->isVisible() && !picture->isVisible());
  EXPECT_EQ(QString(hint->text()).remove(QChar(0x200b)), "The board in the pictures has 5 × 9 inner corners (6 × 10 squares), not 6 × 9: correct the board in Settings.");
  shot("71_another_board");
  after(11, true);
  EXPECT_EQ(after(12, false), "no board with 6 × 9 inner corners");  // one find does not settle it
  EXPECT_EQ(asked(), static_cast<int>(engine::Ask::OtherBoard));
  after(22, true);
  // The right one has been seen as often by now. Waited for: the badge said "found" before, so it does not tell that the page shows this picture.
  EXPECT_TRUE(wait_until([&] { return asked() != static_cast<int>(engine::Ask::OtherBoard); }, kHang));
  EXPECT_EQ(after(23, false), "no board");  // the right one, out of view for a moment
  shot("72_no_board_for_a_moment");
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
  b("simple_camera")->click();
  EXPECT_TRUE(view->touring());
  EXPECT_EQ(view->tour().board().count(), "6 × 9 inner corners");  // from now on what moves before the start is the board that is set
  shot("70_start_with_board");
}

// A sign of its own shape before each word of the badge, also without its colour; the word stays.
TEST(CollectViewBadges, EachHasItsOwnSign) {
  using Sign = CollectView::Sign;
  ui_test::App app;
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  CollectView view;
  view.resize(760, 560);
  view.show();
  engine::CollectPreview p;
  p.width = 960, p.height = 600;
  p.gray.assign(960 * 600, 128);
  const auto shown = [&](const char* word, Sign sign) {
    view.set_preview(p, word, QColor("#b06000"), sign);
    QApplication::processEvents();
    return view.grab().toImage();
  };
  std::vector<QImage> seen{shown("board", Sign::None)};
  for (const auto& [word, sign] : {std::pair("no board", Sign::NoBoard), std::pair("board found", Sign::Board), std::pair("only part of the board", Sign::PartOfBoard), std::pair("too near: step back", Sign::TooNear), std::pair("hold still", Sign::HoldStill), std::pair("tilt differently", Sign::TiltDifferently)}) {
    const QImage same_word = shown("board", sign);
    for (const auto& other : seen) EXPECT_NE(same_word, other) << word;
    seen.push_back(same_word);
    const QImage now = shown(word, sign);
    if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(now.save(QString("%1/badge_%2.png").arg(dir, QString(word).replace(' ', '_'))));
  }
}

// Step 2 while the board goes over the picture's edge again and again. It is found in every picture, so "board in view" is met; what the page asks for
// is to keep it in the middle, and only then more turning.
TEST_F(GuiSimple, ABoardThatIsCutAgainAndAgainIsToStayInThePicture) {
  using mscal::testing::seen_grid;
  using Does = TurnPicture::Does;
  using Edges = CollectView::Edges;
  make_ready_for_step_2(Json::parse(mscal::testing::kSeenGrid));
  ASSERT_TRUE(open());
  b("simple_camera_imu")->click();
  const cv::Mat none(600, 960, CV_8U, cv::Scalar(200)), over = seen_grid(470, 10), whole = seen_grid(470, 300), other = seen_grid(500, 320, 42, 0.1, -6);
  source([&](ScriptedDevice& d) {
    for (int i = 0; i < 15; ++i) d.images.insert(d.images.end(), {whole, other});
    d.images.insert(d.images.end(), 11, over);
    d.images.push_back(none);
    d.images.insert(d.images.end(), 21, whole);
    d.more = {none};
    d.with_imu = true, d.finite = false, d.go_on = [] { return true; }, d.looked_at = &looked_at_;
  });
  const auto* view = page().findChild<CollectView*>();
  const auto top = std::array<bool, 4>{false, false, true, false};
  // The camera stops after `n` pictures, so the page shows the last of them.
  std::string badge;
  const auto after = [&](std::size_t n) {
    EXPECT_TRUE(wait_until([&] { return looked_at_ = std::min(page().looked_at(), n - 1), page().looked_at() == n && view->preview().serial == n; }, kHang)) << page().looked_at();
    badge = view->badge().toStdString();
    return view->edges();
  };
  b("simple_start")->click();
  ASSERT_EQ(page().stage(), Stage::Collecting);
  EXPECT_EQ(static_cast<int>(after(30)), static_cast<int>(Edges::Unmarked));
  EXPECT_EQ(badge, "board found");
  EXPECT_EQ(text("simple_hint").find("in the middle"), std::string::npos) << text("simple_hint");
  shot("90_whole");
  // Cut once: the picture says so at once, the advice does not change yet.
  EXPECT_EQ(static_cast<int>(after(31)), static_cast<int>(Edges::Over));
  EXPECT_EQ(badge, "only part of the board");
  EXPECT_EQ(view->preview().board.beyond, top);
  EXPECT_EQ(text("simple_hint").find("in the middle"), std::string::npos) << text("simple_hint");
  // Over a quarter of the last pictures.
  EXPECT_EQ(static_cast<int>(after(41)), static_cast<int>(Edges::Over));
  EXPECT_TRUE(wait_until([&] { return text("simple_hint") == "Keep the board in the middle of the picture while you turn the rig."; }, kHang)) << text("simple_hint");
  EXPECT_EQ(static_cast<int>(view->turn_picture().shown().does), static_cast<int>(Does::BoardInMiddle));
  shot("91_cut");
  EXPECT_EQ(static_cast<int>(after(42)), static_cast<int>(Edges::Over));  // it went out there a moment ago
  EXPECT_EQ(badge, "no board");
  shot("92_gone");
  EXPECT_EQ(static_cast<int>(after(43)), static_cast<int>(Edges::Unmarked));
  EXPECT_FALSE(view->light());  // its white is at 210
  EXPECT_EQ(badge, "board found");
  EXPECT_EQ(text("simple_hint"), "Keep the board in the middle of the picture while you turn the rig.");  // the last ten seconds still count
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
  EXPECT_EQ(static_cast<int>(view->edges()), static_cast<int>(Edges::Unmarked));
}

// Step 2 with a camera calibration that says how far to stand. From nearer the badge asks to step back, until the guide's circle has room; and nothing else of the page
// changes with it.
TEST_F(GuiSimple, TooNearIsSaidUntilTheCircleHasRoom) {
  using mscal::testing::seen_grid;
  using Sign = CollectView::Sign;
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  make_ready_for_step_2(Json::parse(mscal::testing::kSeenGrid), Json{{"model", "pinhole-radtan"},
                                                                     {"width", 960},
                                                                     {"height", 600},
                                                                     {"intrinsics", {{"fx", 1100}, {"fy", 1100}, {"cx", 480}, {"cy", 300}}},
                                                                     {"distortion", {{"coefficients", {0, 0, 0, 0}}}}});
  ASSERT_TRUE(open());
  b("simple_camera_imu")->click();
  const auto* view = page().findChild<CollectView*>();
  ASSERT_TRUE(view->rig_tour().isVisible());
  EXPECT_TRUE(view->rig_tour().words_fit());
  b("simple_details")->click();
  EXPECT_NE(text("simple_details_text").find("stand 2.0 m from it"), std::string::npos) << text("simple_details_text");  // for this lens, not the guide's 2.5
  EXPECT_NE(text("simple_details_text").find("23 cm from the middle"), std::string::npos) << text("simple_details_text");
  b("simple_details")->click();
  shot("93_where_to_stand");
  const cv::Mat near = seen_grid(480, 300, 42), far = seen_grid(480, 300, 36);
  source([&](ScriptedDevice& d) {
    d.images.assign(40, near), d.more = {far};
    d.with_imu = true, d.finite = false, d.go_on = [] { return true; }, d.looked_at = &looked_at_;
  });
  // The camera stops after `n` pictures, so the page shows the last of them.
  const auto after = [&](std::size_t n) {
    EXPECT_TRUE(wait_until([&] { return looked_at_ = std::min(page().looked_at(), n - 1), page().looked_at() == n && view->preview().serial == n; }, kHang)) << page().looked_at();
    return view->sign();
  };
  b("simple_start")->click();
  ASSERT_EQ(page().stage(), Stage::Collecting);
  EXPECT_EQ(static_cast<int>(after(4)), static_cast<int>(Sign::Board));  // four pictures say nothing yet
  EXPECT_EQ(static_cast<int>(after(30)), static_cast<int>(Sign::TooNear));
  EXPECT_EQ(view->badge(), "too near: step back");
  EXPECT_EQ(static_cast<int>(view->edges()), static_cast<int>(CollectView::Edges::Unmarked));  // all of it is in the picture still
  EXPECT_TRUE(wait_until([&] { return text("simple_notes").find("board 1.7 m away") != std::string::npos; }, kHang)) << text("simple_notes");
  EXPECT_NE(text("simple_details_text").find("Too near"), std::string::npos) << text("simple_details_text");
  EXPECT_NE(text("simple_details_text").find("Stand 2.0 m from the board."), std::string::npos) << text("simple_details_text");
  EXPECT_EQ(text("simple_hint").find("near"), std::string::npos) << text("simple_hint");
  shot("94_too_near");
  // Half of the last five seconds from further away, and it is gone.
  EXPECT_EQ(static_cast<int>(after(100)), static_cast<int>(Sign::Board));
  EXPECT_TRUE(wait_until([&] { return text("simple_notes").find("board 2.0 m away") != std::string::npos; }, kHang)) << text("simple_notes");
  EXPECT_EQ(text("simple_details_text").find("Too near"), std::string::npos) << text("simple_details_text");
  shot("95_far_enough");
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
  EXPECT_TRUE(view->badge().isEmpty());
}

// Step 2, the board's white at the most a picture can hold: a scale under the picture says it, and Details what to do. It changes nothing else.
TEST_F(GuiSimple, LightToSpareIsSaidWhileTheRigIsTurned) {
  make_ready_for_step_2(Json::parse(mscal::testing::kSeenGrid));
  ASSERT_TRUE(open());
  b("simple_camera_imu")->click();
  source([&](ScriptedDevice& d) {
    cv::Mat bright;
    mscal::testing::seen_grid(470, 300).convertTo(bright, -1, 1.3);
    d.images = {bright}, d.more = d.images;
    d.with_imu = true, d.finite = false, d.go_on = [] { return true; }, d.looked_at = &looked_at_;
  });
  const auto* view = page().findChild<CollectView*>();
  b("simple_start")->click();
  ASSERT_TRUE(wait_in_step([&] { return view->light().has_value(); }));
  EXPECT_EQ(view->light()->white, 255);
  EXPECT_EQ(view->badge(), "board found");
  ASSERT_TRUE(wait_in_step([&] { return text("simple_details_text").find("• Light to spare: ") != std::string::npos; }));
  EXPECT_EQ(text("simple_hint").find("exposure"), std::string::npos) << text("simple_hint");
  shot("96_light_to_spare");
  b("simple_details")->click();
  shot("97_light_to_spare_details");
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return page().stage() != Stage::Collecting; }, kHang));
  EXPECT_FALSE(view->light());
  EXPECT_EQ(text("simple_details_text").find("Light to spare"), std::string::npos);
}

// The pictures do not fit together: the drawing of the board stands beside the words already while it is collected.
TEST_F(GuiSimple, CheckBoardIsDrawnWhileCollecting) {
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  open_with_board();
  const auto* still = page().findChild<MissingPicture*>("simple_missing");
  engine::CaptureCoverage places;
  places.x = places.y = places.size = places.skew = 1, places.accepted = 30;
  engine::CollectStatus st;
  st.state = engine::CollectState::Recording, st.elapsed_s = 74;
  st.verdict = engine::judge_intrinsics(places, {}, {24, true, 8.0, 1.4});
  st.verdict.ask = {engine::Ask::CheckBoard}, st.verdict.next = engine::sentence(st.verdict.ask);
  for (const int height : {860, 720, 670}) {
    w_->resize(1280, height);
    page().show_status(st);
    for (int i = 0; i < 10; ++i) QApplication::processEvents();
    EXPECT_TRUE(still->isVisible()) << height;
    EXPECT_EQ(static_cast<int>(still->shown()), static_cast<int>(engine::Missing::BoardThatFits));
    EXPECT_TRUE(page().findChild<QLabel*>("simple_hint")->isVisible());
    EXPECT_NE(text("simple_notes").find("1.40 px (at most 1.00)"), std::string::npos) << text("simple_notes");  // the numbers stay
    shot(("check_board_" + std::to_string(height)).c_str());
  }
}

// Turned enough but hardly pushed: ENOUGH stays as it is, the words keep the limit, and the moving picture shows how to push.
TEST_F(GuiSimple, EnoughButHardlyPushedShowsHowToPush) {
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);
  open_with_board();
  page().choose(engine::CollectKind::CameraImu);
  auto* view = page().findChild<CollectView*>();
  engine::CollectPreview p;
  p.width = 960, p.height = 600;
  p.gray.assign(960 * 600, 128);
  view->set_preview(p, "", QColor(Qt::gray));
  engine::CameraImuCaptureStatus s;
  s.frames_seen = s.frames_detected = s.frames_in_area = 900, s.rate_rms = {0.44, 0.52, 0.39}, s.excitation = {0.35, 0.4, 0.5};
  s.intrinsics_adopted = s.enough = s.stretches_enough = true, s.imu_support = 1, s.correlation = 0.97, s.overlap_s = 74;
  for (const auto& [accel, pushed] : {std::pair(0.05, false), std::pair(1.0, true)}) {
    SCOPED_TRACE(accel);
    s.accel_dynamic_rms = accel;
    engine::CollectStatus st;
    st.verdict = engine::judge_camera_imu(s, 74), st.elapsed_s = 74;
    ASSERT_TRUE(st.verdict.enough);
    for (const auto state : {engine::CollectState::Recording, engine::CollectState::Ready}) {
      st.state = state;
      page().show_status(st);
      QApplication::processEvents();
      EXPECT_EQ(headline(), "ENOUGH");
      EXPECT_EQ(text("simple_hint"), "Press Compute.");
      const bool drawn = !pushed && state == engine::CollectState::Recording;
      EXPECT_EQ(view->turn_picture().moving(), drawn);
      EXPECT_EQ(view->turn_picture().shown().does == TurnPicture::Does::Push, drawn);
      for (const int height : {670, 720, 860}) {
        w_->resize(1280, height), QApplication::processEvents();
        if (drawn) EXPECT_TRUE(view->rect().contains(view->turn_picture().geometry())) << height;
        shot(("push_" + std::string(pushed ? "enough_" : "little_") + (state == engine::CollectState::Recording ? "now_" : "stop_") + std::to_string(height)).c_str());
      }
    }
  }
}

// The status comes several times a second. The same one again moves nothing, not even for the moment until the events are worked off.
TEST_F(GuiSimple, TheSameStatusAgainDoesNotMoveThePanel) {
  open_with_board();
  auto* panel = page().findChild<StatePanel*>("state_panel");
  for (const auto kind : {engine::CollectKind::CameraIntrinsics, engine::CollectKind::CameraImu, engine::CollectKind::LidarImu}) {
    page().choose(kind);
    for (int a = 0; a <= static_cast<int>(engine::Ask::CameraFirst); ++a) {
      for (const bool timed : {false, true}) {
        engine::CollectStatus st;
        st.state = engine::CollectState::Recording;
        st.verdict.ask = {static_cast<engine::Ask>(a)}, st.verdict.next = engine::sentence(st.verdict.ask);
        if (timed) st.timed = {"Camera: timed by arrival (it has no times of its own)"};
        SCOPED_TRACE(std::string(engine::to_string(kind)) + " " + std::to_string(a) + (timed ? " with details: " : ": ") + st.verdict.next);
        page().show_status(st);
        for (int i = 0; i < 10; ++i) QApplication::processEvents();
        const int high = panel->height();
        ASSERT_EQ(high, panel->heightForWidth(panel->width()));
        page().show_status(st);
        EXPECT_EQ(panel->height(), high);  // before any event
      }
    }
  }
}

// A drawing takes room from the sentence beside it: in a low window it brings no scroll bar where the page had none without it.
// Where there was one already it stays, and what it adds is printed.
TEST_F(GuiSimple, ADrawingOfWhatIsMissingBringsNoScrollBar) {
  using engine::Ask;
  using engine::Missing;
  using K = engine::CollectKind;
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);
  SCOPED_TRACE("type " + desktop.text());
  ASSERT_EQ(desktop.height, ui_test::kDesktopType);
  open_with_board();
  auto* still = page().findChild<MissingPicture*>("simple_missing");
  auto* panel = page().findChild<StatePanel*>("state_panel");
  const auto* scroll = page().findChild<QScrollArea*>("simple_scroll")->verticalScrollBar();
  const auto* hint = page().findChild<QLabel*>("simple_hint");
  struct Seen {
    int all = 0, gave_way = 0, longer = 0, grew = 0;  // `longer`: with a scroll bar without a drawing too, and the most one grew
  };
  std::map<int, Seen> seen;  // by the window's height
  const auto settle = [] { for (int i = 0; i < 10; ++i) QApplication::processEvents(); };
  // `show` puts the state on the page; without the drawing it is laid out as it was before there were any.
  const auto check = [&](const std::string& name, const std::function<void()>& show) {
    for (const int height : {670, 720}) {
      w_->resize(1280, height);
      show(), settle();
      if (still->shown() == Missing::Nothing) continue;
      ASSERT_EQ(w_->height(), height);
      EXPECT_TRUE(hint->isVisible()) << name;
      const bool drawn = !still->isHidden();
      const int as_it_is = scroll->maximum();
      const auto length = [&](bool on) { return still->setVisible(on), panel->set_hint(hint->text()), settle(), scroll->maximum(); };
      shot(("scroll_" + name + "_" + std::to_string(height)).c_str());
      const int without = length(false), with = length(true);
      EXPECT_EQ(as_it_is, drawn ? with : without) << name << " at " << height;
      // It gives way only where it alone would bring the scroll bar.
      EXPECT_EQ(drawn, with == 0 || without > 0) << name << " at " << height << ": " << with << " px too long, without the drawing " << without;
      auto& n = seen[height];
      ++n.all, n.gave_way += !drawn;
      if (without > 0) ++n.longer, n.grew = std::max(n.grew, with - without);
      if (with > 0) printf("%s at 1280 x %d: too long by %d px, without the drawing %d px: %s\n", name.c_str(), height, with, without, drawn ? still->small() ? "drawn small" : "drawn" : "in words only");
    }
  };
  engine::CameraImuCaptureStatus met;
  met.frames_seen = met.frames_detected = met.frames_in_area = 900, met.rate_rms = {0.44, 0.52, 0.39}, met.excitation = {0.35, 0.4, 0.5};
  met.intrinsics_adopted = met.enough = met.stretches_enough = true, met.imu_support = 1, met.correlation = 0.97;
  engine::LidarImuCaptureStatus walls;
  engine::CaptureCoverage places;
  places.x = places.y = places.size = places.skew = 1, places.accepted = 30;
  const auto recording = [&](K kind) {
    return kind == K::CameraImu ? engine::judge_camera_imu(met, 74) : kind == K::LidarImu ? engine::judge_lidar_imu(walls) : engine::judge_intrinsics(places, {}, {24, true, 8.0, 0.3});
  };
  struct Check {
    const char* id;
    double good, bad, limit;
    const char* comparator;
  };
  const std::vector<Check> camera = {{"pose_diversity", 8, 3, 5, ">="}, {"radial_coverage", 420, 300, 400, ">="}, {"coverage_fraction", 0.8, 0.4, 0.6, ">="},
                                     {"rms_px", 0.3, 1.4, 1, "<="}, {"holdout_rms_px", 0.4, 1.6, 1, "<="}, {"max_view_rms_px", 0.6, 3, 2, "<="}};
  const std::vector<Check> with_imu = {{"rotational_excitation", 0.35, 0.1, 0.2, ">="}, {"correlation_peak", 0.97, 0.87, 0.9, ">="}, {"residual_rms", 0.02, 0.3, 0.1, "<="},
                                       {"refined_reprojection_rms", 0.4, 3, 1, "<="}, {"trajectory_scale", 0.01, 0.402, 0.03, "<="},
                                       {"segment_translation_diff", 0.008, 0.027, 0.02, "<="}, {"imu_support", 1, 0.7, 0.9, ">="}};
  for (const auto kind : {K::CameraIntrinsics, K::CameraImu, K::LidarImu}) {
    page().choose(kind);
    const std::string step = engine::to_string(kind);
    for (int a = 0; a <= static_cast<int>(Ask::CameraFirst); ++a) {
      const Ask ask = static_cast<Ask>(a);
      if (engine::missing_of(ask) == Missing::Nothing) continue;
      for (const auto state : {engine::CollectState::Recording, engine::CollectState::Ready}) {
        engine::CollectStatus st;
        st.state = state, st.verdict = recording(kind), st.verdict.enough = false, st.camera_hz = 20, st.imu_hz = 200, st.elapsed_s = 74;
        st.verdict.ask = {ask}, st.verdict.next = engine::sentence({ask});
        if (kind == K::CameraImu) st.timed = {"Camera: timed by arrival (it has no times of its own)", "IMU: timed by its own clock"};
        check(step + "_ask" + std::to_string(a) + (state == engine::CollectState::Ready ? "_stop" : "_now"), [&] { page().show_status(st); });
      }
    }
    const auto& checks = kind == K::CameraIntrinsics ? camera : with_imu;
    const auto result = [&](const std::string& name, const std::set<std::string>& fail) {
      model::Validation v;
      v.outcome = model::Outcome::Failed;
      for (const auto& c : checks) {
        const bool bad = fail.count(c.id) > 0;
        model::CheckResult r;
        r.id = c.id, r.value = bad ? c.bad : c.good, r.threshold = c.limit, r.comparator = c.comparator;
        r.status = bad ? model::CheckStatus::Failed : model::CheckStatus::Passed, r.reason = bad ? "outside its limit" : "";
        v.checks.push_back(r);
      }
      engine::CollectStatus st;
      st.state = engine::CollectState::Ready, st.verdict = recording(kind), st.elapsed_s = 306;
      check(step + "_" + name, [&] { page().show_status(st), page().show_result(mscal::testing::pose_run(engine::to_string(kind)), v); });
    };
    for (const auto& c : checks) result(c.id, {c.id});
    if (kind == K::CameraImu) result("as_on_the_rig", {"correlation_peak", "trajectory_scale", "segment_translation_diff"});
  }
  ASSERT_EQ(seen.size(), 2u);
  for (const auto& [height, n] : seen) {
    printf("1280 x %d: %d states, %d in words only; %d have a scroll bar without the drawing too, and it adds %d px at most\n", height, n.all, n.gave_way, n.longer, n.grew);
    EXPECT_GT(n.all, 40);
  }
}

// The moving pictures of step 1 are as high as the window leaves room for: they bring no scroll bar where the words bring none. The height is
// found once for a size of the window: a line that comes while pictures are collected does not make the picture jump.
TEST_F(GuiSimple, ABoardPictureIsAsHighAsThereIsRoom) {
  using engine::Ask;
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);
  SCOPED_TRACE("type " + desktop.text());
  ASSERT_EQ(desktop.height, ui_test::kDesktopType);
  open_with_board();
  auto* picture = page().findChild<BoardPicture*>("simple_hint_picture");
  auto* panel = page().findChild<StatePanel*>("state_panel");
  const auto* scroll = page().findChild<QScrollArea*>("simple_scroll")->verticalScrollBar();
  const auto settle = [] { for (int k = 0; k < 10; ++k) QApplication::processEvents(); };
  engine::CaptureCoverage places;
  places.x = places.y = places.size = places.skew = 1, places.accepted = 30;
  std::vector<engine::Instruction> all{{Ask::ShowBoard}, {Ask::Closer}, {Ask::TiltMore}, {Ask::TiltHere}};
  for (const auto side : {engine::Side::Left, engine::Side::Right, engine::Side::Top, engine::Side::Bottom}) all.push_back({Ask::ToSide, {}, side});
  for (int q = 0; q < 4; ++q) {
    for (const auto ask : {Ask::IntoCorner, Ask::IntoCornerToo, Ask::CornerOnceMore}) all.push_back({ask, q});
    all.push_back({Ask::FurtherInCorner, q, {}, {}, engine::RigTurn::Unknown, 12});
  }
  std::map<std::pair<int, int>, std::set<int>> high;  // by the window's size
  const auto show = [&](const engine::Instruction& i, engine::CollectState state, std::vector<std::string> warnings = {}) {
    engine::CollectStatus st;
    st.state = state, st.verdict = engine::judge_intrinsics(places, {}, {24, true, 8.0, 0.3}), st.camera_hz = 20, st.elapsed_s = 20;
    st.verdict.ask = i, st.verdict.next = engine::sentence(i), st.warnings = std::move(warnings);
    page().show_status(st), settle();
  };
  for (const auto& [width, height] : {std::pair(1280, 670), std::pair(1280, 720), std::pair(1280, 860), std::pair(1016, 670), std::pair(1016, 760)}) {  // 1280 x 860: as it opens
    w_->resize(width, height), settle();
    for (const auto state : {engine::CollectState::Recording, engine::CollectState::Ready}) {
      for (std::size_t k = 0; k < all.size(); ++k) {
        SCOPED_TRACE(engine::sentence(all[k]) + " at " + std::to_string(width) + " x " + std::to_string(height));
        show(all[k], state);
        ASSERT_EQ(w_->height(), height);
        const bool seen = picture->isVisible();
        EXPECT_NE(seen, page().findChild<QLabel*>("simple_hint")->isVisible());
        high[{width, height}].insert(seen ? picture->height() : 0);
        if (seen) EXPECT_TRUE(picture->words_fit()) << picture->height();
        const int with = scroll->maximum();
        picture->show_at(0.6);
        if (state == engine::CollectState::Recording) shot(("low_" + std::to_string(k) + "_" + std::to_string(height) + (width == 1280 ? "" : "_narrow")).c_str());
        panel->show_picture(false), settle();
        if (scroll->maximum() == 0) EXPECT_EQ(with, 0);
        panel->show_picture(true), settle();
      }
    }
    show(all[0], engine::CollectState::Recording);
    const int before = picture->height();
    EXPECT_EQ(picture->isVisible(), picture->moving());
    show(all[0], engine::CollectState::Recording, {"The camera's pictures came late three times, by up to 0.4 s: close other programs."});
    EXPECT_EQ(picture->height(), before);
    show(all[0], engine::CollectState::Recording);  // the next size is looked at without that line
  }
  for (const auto& [size, heights] : high) {
    printf("%d x %d: pictures of", size.first, size.second);
    for (const int h : heights) printf(" %d", h);
    printf(" px\n");
    EXPECT_EQ(heights.size(), 1u);  // one height for a size of the window, or words for all
    if (size.first == 1280) EXPECT_EQ(heights.count(0), 0u) << size.second;
  }
  EXPECT_EQ((high[{1280, 860}]), std::set<int>{220});
}

// The rig's recording of 2026-12-23: three checks failed, 306 s where 60 are asked for. Each thing to do is said once, and only what the
// numbers call for.
TEST_F(GuiSimple, AResultThatFailedSaysEachThingToDoOnce) {
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);
  open_with_board();
  page().choose(engine::CollectKind::CameraImu);
  engine::CameraImuCaptureStatus met;
  met.frames_seen = met.frames_detected = met.frames_in_area = 900, met.rate_rms = {0.44, 0.52, 0.39}, met.excitation = {0.35, 0.4, 0.5};
  met.intrinsics_adopted = met.enough = met.stretches_enough = true, met.imu_support = 1, met.correlation = 0.97;
  const auto show = [&](double seconds, double alike) {
    engine::CollectStatus st;
    st.state = engine::CollectState::Ready, st.verdict = engine::judge_camera_imu(met, seconds), st.elapsed_s = seconds;
    page().show_status(st);
    model::Validation v;
    v.outcome = model::Outcome::Failed;
    const auto add = [&](const char* id, double value, double limit, const char* comparator, bool ok) {
      model::CheckResult c;
      c.id = id, c.value = value, c.threshold = limit, c.comparator = comparator, c.status = ok ? model::CheckStatus::Passed : model::CheckStatus::Failed;
      v.checks.push_back(c);
    };
    add("rotational_excitation", 0.35, 0.2, ">=", true), add("correlation_peak", alike, 0.9, ">=", false), add("residual_rms", 0.02, 0.1, "<=", true);
    add("trajectory_scale", 0.402, 0.03, "<=", false), add("segment_translation_diff", 0.027, 0.02, "<=", false);
    page().show_result(mscal::testing::pose_run("camera_imu"), v);
    for (int i = 0; i < 10; ++i) QApplication::processEvents();
  };
  const std::string whole_board = "Camera and IMU do not show the same motion well enough. Keep the whole board in the picture all the time: turn less far, or step back.";
  const std::string push = "Also: Move the rig more along every axis as well as turning it";
  const auto notes = [&] { return text("simple_also") + "\n" + text("simple_notes"); };
  const auto* second = page().findChild<MissingPicture*>("simple_also_missing");
  for (const int height : {670, 720, 1000}) {
    w_->resize(height == 1000 ? 1800 : 1280, height);
    show(306, 0.87);
    shot(("rig_" + std::to_string(height)).c_str());
    EXPECT_EQ(text("simple_hint"), whole_board);
    EXPECT_EQ(notes().substr(0, notes().find("\n")), push + ".");
    EXPECT_TRUE(page().findChild<QLabel*>("simple_also")->isVisible());
    EXPECT_EQ(static_cast<int>(second->shown()), static_cast<int>(engine::Missing::Pushing));  // as the engine names it
    EXPECT_TRUE(second->small());
    if (height == 1000) EXPECT_TRUE(second->isVisible());
    EXPECT_EQ(page().findChild<QScrollArea*>("simple_scroll")->verticalScrollBar()->maximum() > 0 && second->isVisible(), false);  // it gives way first
    EXPECT_EQ(notes().find("longer"), std::string::npos) << notes();
    EXPECT_EQ(notes().find("Move the rig", push.size()), std::string::npos) << notes();
  }
  show(40, 0.3);  // too short, and another motion altogether
  EXPECT_EQ(text("simple_hint"), whole_board + " Far too low: check that both are on the same rig.");
  EXPECT_EQ(notes().substr(0, notes().find("\n")), push + ", and record longer.");
  shot("rig_short");
  {  // the next thing said takes it away
    engine::CollectStatus st;
    st.state = engine::CollectState::Ready, st.verdict = engine::judge_camera_imu(met, 74);
    page().show_status(st), QApplication::processEvents();
    EXPECT_FALSE(second->isVisible() || page().findChild<QLabel*>("simple_also")->isVisible());
  }
  w_->resize(1280, 670);  // where the bars are shortest
  show(306, 0.87);
  // The limit is marked on every bar: at the end where full is the goal, and before it for an error.
  for (const char* id : {"result_correlation_peak", "result_rotational_excitation", "result_residual_rms", "bar_time"}) {
    if (std::string(id) == "bar_time") w_->findChild<QPushButton*>("bar_title")->click(), QApplication::processEvents();
    auto* meter = page().findChild<QWidget*>(id);
    ASSERT_NE(meter, nullptr) << id;
    const QImage p = meter->grab().toImage();
    int from = -1, to = -1;
    for (int x = 0; x < p.width(); ++x) {
      if (p.pixelColor(x, p.height() / 2).lightness() < 60) from = from < 0 ? x : from, to = x;
    }
    const bool error = std::string(id) == "result_residual_rms";
    EXPECT_NEAR(from, error ? p.width() * 2 / 3 - 1 : p.width() - 3, 2) << id;
    EXPECT_NEAR(to - from, 2, 1) << id;
    // What little is missing at 0.87 of 0.90 is seen beside the mark.
    if (std::string(id) == "result_correlation_peak") EXPECT_NE(p.pixelColor(from - 2, p.height() / 2), p.pixelColor(p.width() / 2, p.height() / 2));
  }
}

class GuiSimpleCorner : public GuiSimple {
 protected:
  void comes_back(double from_the_edge, const std::string& says, const char* picture) {
    open_with_board();
    std::atomic<std::size_t> looked_at{0};
    source([&](ScriptedDevice& d) {
      d.images = board_images(20);
      for (const int far_out : {18, 16, 8, 2, 0}) d.images.erase(d.images.begin() + far_out);
      const auto in_the_corners = [](double edge) {
        std::vector<mscal::testing::Pose> p(4);
        for (auto& x : p) x.rvec = {0, 0, 0}, x.tvec = {-0.12, -0.075, 0.6};
        mscal::testing::push_to_edges(p, 8 * 0.03, 5 * 0.03, mscal::testing::kK, {640, 480}, 1, 0.045, edge);
        std::vector<cv::Mat> out;
        for (const auto& x : p) out.push_back(mscal::testing::render_checkerboard(mscal::testing::kK, x, 6, 9, 0.03, {640, 480}));
        return out;
      };
      for (auto& img : in_the_corners(28)) d.images.push_back(img);
      d.more = in_the_corners(from_the_edge);
      d.repeats = 4;
      d.finite = false;
      d.go_on = [] { return true; };
      d.looked_at = &looked_at;
    });
    b("simple_start")->click();
    const auto explained = [&] {
      looked_at = page().looked_at();
      return text("simple_hint").rfind(says, 0) == 0;
    };
    EXPECT_TRUE(wait_until(explained, kHang)) << text("simple_hint");
    EXPECT_EQ(headline(), "NOT ENOUGH YET");
    shot(picture);
    page().release();  // the source still looks at looked_at
  }
};
TEST_F(GuiSimpleCorner, ShownTheSameWayAgainFarEnoughOut) { comes_back(4, "Tilt the board differently here", "4a_tilt_differently"); }
TEST_F(GuiSimpleCorner, ShownTheSameWayAgainNotFarEnoughOut) { comes_back(28, "Further into the ", "4b_further"); }

// KI-21: what times each stream is under Details while collecting and after the check. Once opened it stays open while the numbers change.
TEST_F(GuiSimple, DetailsSayWhatTimesTheCameraAndTheImu) {
  const ui_test::TypeOfHeight desktop(ui_test::kDesktopType);  // whether all of it is in sight depends on it (KI-33)
  SCOPED_TRACE("type " + desktop.text());
  ASSERT_EQ(desktop.height, ui_test::kDesktopType);
  make_ready_for_step_2(kBoard);
  ASSERT_TRUE(open());
  b("simple_camera_imu")->click();
  source([](ScriptedDevice& d) {
    d.images = board_images(40), d.with_imu = true, d.finite = false;
    d.go_on = [] { return true; };  // until Stop
  });
  // ENOUGH while a clock is checked: Compute can be pressed, but is marked as the next step only before and after.
  engine::CollectStatus st;
  st.state = engine::CollectState::Recording, st.verdict.enough = true;
  for (const auto ask : {engine::Ask::PressCompute, engine::Ask::CameraClockCheckedStill, engine::Ask::PressCompute, engine::Ask::ImuClockCheckedStill, engine::Ask::PressCompute}) {
    st.verdict.ask = {ask}, st.verdict.next = engine::sentence({ask});
    page().show_status(st);
    EXPECT_EQ(headline(), "ENOUGH");
    EXPECT_EQ(text("simple_hint"), st.verdict.next);
    EXPECT_TRUE(b("simple_compute")->isEnabled());
    EXPECT_EQ(b("simple_compute")->property("role").toString().toStdString(), ask == engine::Ask::PressCompute ? "main" : "") << st.verdict.next;
    if (ask == engine::Ask::CameraClockCheckedStill) shot("ci_0_clock_checked");
  }
  // The sign of a clock takes room beside the sentence: in a low window all that stands below it stays in sight, "Details" and the note
  // about the distance too.
  w_->resize(1280, 670);  // what the bars of a desktop leave of a screen 720 high
  engine::CameraImuCaptureStatus met;
  met.frames_seen = met.frames_detected = met.frames_in_area = 900, met.rate_rms = {0.44, 0.52, 0.39}, met.excitation = {0.35, 0.4, 0.5};
  met.intrinsics_adopted = met.enough = met.stretches_enough = true, met.imu_support = 1, met.correlation = 0.97;
  for (const auto ask : {engine::Ask::CameraClockFailed, engine::Ask::ImuClockFailed, engine::Ask::CameraClockChecked, engine::Ask::ImuClockChecked,
                         engine::Ask::CameraClockCheckedStill, engine::Ask::ImuClockCheckedStill}) {
    st.verdict = engine::judge_camera_imu(met, 74);
    ASSERT_EQ(st.verdict.notes.size(), 1u);
    st.verdict.enough = ask == engine::Ask::CameraClockCheckedStill || ask == engine::Ask::ImuClockCheckedStill;
    st.verdict.ask = {ask}, st.verdict.next = engine::sentence({ask});
    st.camera_hz = 20, st.imu_hz = 200, st.elapsed_s = 74, st.timed = {"IMU: timed by arrival (its clock jumps)"};
    page().show_status(st);
    for (int i = 0; i < 8; ++i) QApplication::processEvents();
    EXPECT_TRUE(page().findChild<ClockSign*>()->isVisible() && b("simple_details")->isVisible());
    EXPECT_EQ(w_->height(), 670);
    EXPECT_EQ(page().findChild<QScrollArea*>("simple_scroll")->verticalScrollBar()->maximum(), 0) << st.verdict.next;
  }
  const auto says_both = [&] {
    const std::string t = text("simple_details_text");
    return t.find("• Camera: timed by arrival (it has no times of its own)") != std::string::npos && t.find("• IMU: timed by ") != std::string::npos;
  };
  b("simple_start")->click();
  ASSERT_TRUE(wait_until([&] { return says_both(); }, kHang)) << headline() << text("simple_hint");
  EXPECT_FALSE(b("simple_details")->isChecked());
  EXPECT_FALSE(page().findChild<QLabel*>("simple_details_text")->isVisible());
  b("simple_details")->click();
  const std::string then = text("simple_notes");
  ASSERT_TRUE(wait_until([&] { return text("simple_notes") != then; }, kHang));  // the seconds go on
  EXPECT_TRUE(b("simple_details")->isChecked());
  EXPECT_TRUE(says_both()) << text("simple_details_text");
  shot("ci_1_timed");
  b("simple_start")->click();  // Stop
  ASSERT_TRUE(wait_until([&] { return page().stage() == Stage::Collected; }, kHang)) << headline() << text("simple_hint");
  EXPECT_TRUE(says_both()) << text("simple_details_text");
}

}  // namespace
}  // namespace mscal::gui
