// How the simple page shows its states (apps/gui/look.hpp), at every headline it passes through: the sign that belongs to it,
// at most one button marked as the next step, and no text cut off. No state may look more finished than it is.
// MSCAL_LOOK_SHOTS=<folder> keeps a picture of each; MSCAL_LOOK_SIZE=1850x1016 sets the window's size;
// MSCAL_LOOK_EUROC=<EuRoC cam_april> also walks steps 1 and 2 on it (minutes; its pictures are not to be passed on).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <fstream>
#include <map>
#include <set>

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSpinBox>
#include <QTabWidget>
#include <QWheelEvent>

#include "collect_scene.hpp"
#include "gui.hpp"
#include "gui_test_util.hpp"
#include "lidar_imu_scene.hpp"
#include "look.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/devices/sources.hpp"
#include "pose_scene.hpp"

// QEvent's own friend, which QtTest uses too: Qt hands a wheel event on to the widgets around only when it comes from the window system.
class QSpontaneKeyEvent {
 public:
  static void from_the_window_system(QEvent* e) { e->spont = true; }
};

namespace mscal::gui {
namespace {

namespace fs = std::filesystem;
using engine::CollectKind;
using mscal::testing::kBoard;
using mscal::testing::ScriptedDevice;
using ui_test::wait_until;
using Stage = SimplePage::Stage;
constexpr int kHang = 1200000;  // ends a wait that would never end

const std::map<std::string, Tone> kTones{
    {"No folder open", Tone::Waiting}, {"Not calibrated yet", Tone::Waiting},
    {"Connecting…", Tone::Busy}, {"Checking…", Tone::Busy}, {"Computing…", Tone::Busy}, {"Checking the result…", Tone::Busy},
    {"NOT ENOUGH YET", Tone::Open}, {"ENOUGH", Tone::Enough},
    {"NOT ENOUGH", Tone::Attention}, {"Which sensor?", Tone::Attention}, {"Camera first", Tone::Attention}, {"Choose a recording", Tone::Attention},
    {"Not finished", Tone::Attention}, {"Out of date", Tone::Attention}, {"Live sensors not available", Tone::Attention}, {"Live sensors are off", Tone::Attention},
    {"Passed", Tone::Passed}, {"Calibrated", Tone::Passed},  // only these two
    {"Passed, as a candidate", Tone::Candidate}, {"Candidate in use", Tone::Candidate},
    {"Cannot start", Tone::Failed}, {"Stopped", Tone::Failed}, {"Nothing recorded", Tone::Failed}, {"Did not pass", Tone::Failed}, {"Cannot compute", Tone::Failed}, {"Do not use this result", Tone::Failed}};

// The pictures of board_images_with_margin(), or four that reach far out, of a board whose two ends lie `bend_mm` behind its middle along
// the rows: every ray of the camera meets the curved board, not a plane.
std::vector<cv::Mat> bent_board_images(double bend_mm, bool far_out) {
  const cv::Size size(640, 480);
  const double square = 0.03, w = 8 * square, h = 5 * square;
  auto poses = far_out ? mscal::testing::random_poses(400, w, h, 22) : mscal::testing::random_poses(65, w, h, 21);
  if (far_out) {
    mscal::testing::push_to_edges(poses, w, h, mscal::testing::kK, size, 1);
    poses = {poses[25], poses[35], poses[139], poses[176]};
  } else {
    mscal::testing::push_to_edges(poses, w, h, mscal::testing::kK, size);
    std::copy(poses.begin() + 60, poses.end(), poses.begin() + 15);
    poses.resize(45);
  }
  // The board as mscal::testing::render_checkerboard paints it, seen straight on: `px` pixels a square, one square of white around.
  constexpr int px = 40;
  cv::Mat paint(9 * px, 12 * px, CV_8U, cv::Scalar(255));
  for (int r = 0; r < 7; ++r) for (int c = 0; c < 10; ++c) if ((r + c) % 2 == 0) cv::rectangle(paint, cv::Rect((c + 1) * px, (r + 1) * px, px, px), cv::Scalar(0), cv::FILLED);
  std::vector<cv::Mat> out;
  for (const auto& p : poses) {
    cv::Matx33d R;
    cv::Rodrigues(p.rvec, R);
    const cv::Vec3d eye = R.t() * (p.tvec * -1.0);  // the camera, from the board
    const cv::Matx33d back = R.t() * mscal::testing::kK.inv();
    cv::Mat x(size, CV_32F), y(size, CV_32F);
    for (int v = 0; v < size.height; ++v) {
      for (int u = 0; u < size.width; ++u) {
        const cv::Vec3d ray = back * cv::Vec3d(u, v, 1);
        double z = 0;
        cv::Vec3d at;
        for (int k = 0; k < 6; ++k) {
          at = eye + ray * ((z - eye[2]) / ray[2]);
          const double along = std::clamp(2 * at[0] / w - 1, -2.0, 2.0);
          z = 1e-3 * bend_mm * along * along;
        }
        x.at<float>(v, u) = static_cast<float>((at[0] / square + 2) * px - 0.5), y.at<float>(v, u) = static_cast<float>((at[1] / square + 2) * px - 0.5);
      }
    }
    cv::Mat img;
    cv::remap(paint, img, x, y, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(128));
    out.push_back(img);
  }
  return out;
}

class GuiLook : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("look_" + new_id("t").substr(18));
    fs::create_directories(root_);
    setenv("MSCAL_HARDWARE_POLICY", (root_ / "config" / "hardware.json").c_str(), 1);  // never this machine's own
  }
  void TearDown() override {
    w_.reset();
    unsetenv("MSCAL_HARDWARE_POLICY");
    fs::remove_all(root_);
  }
  SimplePage& page() { return *w_->simple(); }
  QPushButton* b(const char* name) { return page().findChild<QPushButton*>(name); }
  std::string headline() { return page().findChild<QLabel*>("simple_headline")->text().toStdString(); }
  std::string hint() { return page().findChild<QLabel*>("simple_hint")->text().toStdString(); }
  fs::path workspace(const std::function<void(Engine&, CollectSettings&)>& f = {}, const char* name = "demo") {
    auto e = Engine::create_workspace(root_ / name, name, model::WorkspaceKind::Project).value();
    CollectSettings s;
    s.target = kBoard;
    if (f) f(*e, s);
    EXPECT_TRUE(s.save(*e).ok());
    return root_ / name;
  }
  void window(const fs::path& ws = {}) {
    w_ = std::make_unique<MainWindow>();
    w_->show_simple(true);
    int width = 1280, height = 800;
    if (const char* s = std::getenv("MSCAL_LOOK_SIZE")) std::sscanf(s, "%dx%d", &width, &height);
    w_->resize(width, height);
    w_->show();
    if (!ws.empty()) ASSERT_TRUE(w_->open_workspace(qs(ws.string())));
    QApplication::processEvents();
  }
  void source(const std::function<void(ScriptedDevice&)>& f) {
    page().set_source([this, f](CollectKind) -> Result<std::unique_ptr<devices::Device>> {
      auto d = std::make_unique<ScriptedDevice>();
      looked_at_ = 0;  // of this camera nothing yet: with the last one's count it would run ahead, and both would wait for ever
      f(*d);
      return std::unique_ptr<devices::Device>(std::move(d));
    });
  }

  // The page as it is now: judged, and kept as a picture when it is asked for.
  void look(const std::string& name) {
    settle();
    judge(name);
    if (const char* dir = std::getenv("MSCAL_LOOK_SHOTS")) {
      fs::create_directories(dir);
      EXPECT_TRUE(w_->grab().save(QString("%1/%2.png").arg(dir, qs(name))));
    }
  }
  // Qt lays out nested parts one level at a time, over several rounds of events: until nothing moves the panel can have its old height.
  void settle() {
    const auto* panel = page().findChild<StatePanel*>();
    const auto* side = page().findChild<QScrollArea*>("simple_scroll");
    const auto now = [&] { return std::array<int, 4>{panel->height(), panel->heightForWidth(panel->width()), side->viewport()->width(), side->widget()->minimumSizeHint().width()}; };
    auto was = now();
    for (int same = 0, i = 0; same < 5 && i < 100; ++i) {
      QApplication::processEvents();
      const auto is = now();
      same = is == was ? same + 1 : 0, was = is;
    }
  }
  void judge(const std::string& name) {
    SCOPED_TRACE(name + ": " + headline());
    const auto t = kTones.find(headline());
    ASSERT_NE(t, kTones.end()) << "a headline without a sign";
    EXPECT_EQ(static_cast<int>(page().findChild<StatePanel*>()->tone()), static_cast<int>(t->second));
    // The state is read from two metres: always the largest type on the page, and the bars grow with it.
    const double pt = QApplication::font().pointSizeF(), head = page().findChild<QLabel*>("simple_headline")->font().pointSizeF();
    const bool wide = page().findChild<QScrollArea*>("simple_scroll")->width() >= 620;
    EXPECT_NEAR(head, (wide ? 3.0 : 2.1) * pt, 0.1);
    for (auto* x : page().findChildren<CollectBars*>()) {
      for (auto* t : x->findChildren<QLabel*>()) EXPECT_NEAR(t->font().pointSizeF(), (wide ? 1.4 : 1.0) * pt, 0.1) << t->text().toStdString();
    }
    // The panel is as high as what it holds: nothing cut off below, and no empty strip.
    auto* panel = page().findChild<StatePanel*>();
    EXPECT_EQ(panel->height(), panel->heightForWidth(panel->width()));
    for (auto* x : panel->findChildren<QLabel*>()) {
      if (x->isVisible() && x->wordWrap()) EXPECT_GE(x->height(), x->heightForWidth(x->width())) << x->text().toStdString() << " is cut off";
    }
    // The guide in the picture's place is whole.
    const auto* view = page().findChild<CollectView*>();
    if (view->isVisible() && !view->has_picture()) {
      EXPECT_TRUE(view->text_fits());
      // The moving picture covers the view: then it is the one that has to be whole.
      const QWidget* shown = view;
      if (view->tour().isVisible()) shown = &view->tour();
      if (view->rig_tour().isVisible()) shown = &view->rig_tour();
      EXPECT_EQ(shown->size(), view->size());
      EXPECT_EQ(shown->visibleRegion().boundingRect(), shown->rect()) << "cut off by what is around it";
    }
    // One thing moves at a time, and what is written below it is whole.
    int moving = page().findChild<TurnPicture*>()->moving() ? 1 : 0;
    if (view->touring()) EXPECT_TRUE(b("simple_start")->isEnabled()) << "shows what cannot be begun";
    const RigTour& rig = view->rig_tour();
    EXPECT_EQ(rig.moving(), rig.isVisible());
    if (rig.isVisible()) {
      ++moving;
      EXPECT_TRUE(rig.words_fit());
    }
    for (auto* x : page().findChildren<BoardPicture*>()) {
      EXPECT_EQ(x->moving(), x->isVisible());
      if (!x->isVisible()) continue;
      ++moving;
      EXPECT_TRUE(x->words_fit());
      if (const auto* side = page().findChild<QScrollArea*>("simple_scroll"); side->isAncestorOf(x)) {
        EXPECT_LE(x->mapTo(side->widget(), QPoint(0, x->height())).y(), side->viewport()->height()) << "one has to scroll to what is to be done";
      }
    }
    EXPECT_LE(moving, 1);
    int next = 0;
    for (auto* x : page().findChildren<QPushButton*>()) {
      if (!x->isVisible()) continue;
      const std::string text = x->text().toStdString();
      const QString role = x->property("role").toString();
      if (role == "main" || role == "careful") {
        ++next;
        EXPECT_TRUE(x->isEnabled()) << text;
      }
      if (role == "main") EXPECT_TRUE(text != "Compute anyway" && text != "Use as a candidate" && text != "Stop") << text;
      EXPECT_GE(x->width(), x->minimumSizeHint().width()) << text << " is cut off";
    }
    EXPECT_LE(next, 1);
    const auto* scroll = page().findChild<QScrollArea*>("simple_scroll");
    EXPECT_LE(scroll->widget()->minimumSizeHint().width(), scroll->viewport()->width()) << "the words are cut off at the right";
  }
  void keep(const std::string& name, QWidget* what) {
    // What a page has replaced goes away when the program's event loop turns; a test has none, and it would be drawn over the new.
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    for (auto* x : what->findChildren<QPushButton*>()) {
      const QString role = x->property("role").toString();
      if (x->isVisible() && (role == "main" || role == "careful")) EXPECT_TRUE(x->isEnabled()) << name << ": " << x->text().toStdString();
    }
    if (const char* dir = std::getenv("MSCAL_LOOK_SHOTS")) EXPECT_TRUE(what->grab().save(QString("%1/%2.png").arg(dir, qs(name))));
  }
  // The pages behind "Advanced" and the review window, with what the simple page left in the workspace.
  void advanced(const std::string& name) {
    const auto settle = [] {
      QApplication::processEvents();
      QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
      QApplication::processEvents();
    };
    w_->show_simple(false);
    auto* tabs = w_->tabs();
    for (int i = 0; i < tabs->count(); ++i) {
      tabs->setCurrentIndex(i);
      QWidget* tab = tabs->currentWidget();
      const std::string at = name + "_" + std::to_string(i);
      if (tabs->tabText(i).startsWith("Tasks")) {
        if (auto* l = tab->findChild<QListWidget*>(); l && l->count() > 0) l->setCurrentRow(l->count() - 1);
        settle(), keep(at, w_.get());
        for (auto* x : tab->findChildren<QPushButton*>()) {
          if (!x->text().startsWith("Capture frames") && !x->text().startsWith("Review recording")) continue;
          ui_test::on_modal([&](QWidget* m) {
            EXPECT_EQ(qobject_cast<QMessageBox*>(m), nullptr);
            keep(name + "_review", m), m->close();
          });
          x->click();
          break;
        }
      } else if (tabs->tabText(i) == "History") {
        auto* inner = tab->findChild<QTabWidget*>();
        for (int k = 0; k < inner->count(); ++k) inner->setCurrentIndex(k), settle(), keep(at + "_" + std::to_string(k), w_.get());
      } else {
        settle(), keep(at, w_.get());
      }
    }
    w_->show_simple(true);
  }
  // Waits, and looks at each headline on the way, a moment after it came.
  bool until(const std::string& name, const std::function<bool()>& done, int ms = kHang) {
    std::string last;
    int same = 0;
    const bool ok = wait_until([&] {
      looked_at_ = page().looked_at();
      const std::string now = headline();
      if (now != last) last = now, same = 0;
      if (const auto& t = page().findChild<CollectView*>()->turn_picture(); t.moving()) {
        EXPECT_TRUE(page().stage() == Stage::Collecting && now != "Checking…") << "shows what to do after Stop: " << now;
        EXPECT_EQ(t.shown().axes_only, b("simple_lidar_imu")->isChecked());
      }
      const bool over = done();
      if ((++same == 3 || over) && !over && met_.insert(name + now).second) look(name + "_" + file(now));
      return over;
    }, ms);
    QApplication::processEvents();
    return ok;
  }
  static std::string file(std::string s) {
    std::string out;
    for (const char c : s) if (c == ' ' || std::isalnum(static_cast<unsigned char>(c))) out += c == ' ' ? '_' : c;
    return out;
  }
  bool collected(const std::string& name) { return until(name, [&] { return page().stage() == Stage::Collected || page().stage() == Stage::Idle; }); }
  bool computed(const std::string& name) { return until(name, [&] { return page().stage() == Stage::Passed || page().stage() == Stage::Failed; }); }

  // A result in use, as if it had been computed and adopted.
  static model::InputBinding in_use(Engine& e, model::Run r, const std::vector<std::string>& sensors, const std::vector<model::InputBinding>& inputs,
                                    const std::function<void(model::Validation&)>& change = {}) {
    r.id = new_id("run"), r.task_id = new_id("task"), r.sensors = sensors, r.inputs = inputs;
    EXPECT_TRUE(e.store().begin_run(r).ok());
    r = e.store().seal_run(r).value();
    auto v = mscal::testing::pose_validation(model::Outcome::Passed);
    v.run_id = r.id, v.task_id = r.task_id, v.acceptance_revision = 1;
    if (change) change(v);
    v = e.store().add_validation(v).value();
    model::AdoptionEvent ev;
    ev.type = "adopt", ev.slot_key = model::slot_key(r.kind, sensors), ev.run_id = r.id, ev.validation_id = v.id;
    EXPECT_TRUE(e.store().append_event(ev).ok());
    model::InputBinding in;
    in.name = "intrinsics", in.source = "active", in.slot_key = ev.slot_key, in.run_id = r.id, in.validation_id = v.id;
    return in;
  }
  // Its limits were changed since, and with them it did not pass: what makes a result that rests on nothing out of date.
  static void no_longer_passes(Engine& e, const model::InputBinding& of) {
    const auto run = e.store().run(of.run_id).value();
    model::Task t;
    t.id = run.task_id, t.name = "t", t.kind = run.kind, t.sensors = run.sensors, t.algorithm_id = run.algorithm_id, t.acceptance.revision = 2;
    EXPECT_TRUE(e.store().save_task(t).ok());
    auto v = mscal::testing::pose_validation(model::Outcome::Failed);
    v.run_id = run.id, v.task_id = run.task_id, v.acceptance_revision = 2;
    EXPECT_TRUE(e.store().add_validation(v).ok());
  }
  // Every warning with a result: sign and words whole and in view without scrolling, above the bars, with the buttons in view too.
  void warnings_in_view(int how_many, const char* button) {
    settle();
    SCOPED_TRACE(headline() + " at " + std::to_string(w_->width()) + "x" + std::to_string(w_->height()));
    const auto* scroll = page().findChild<QScrollArea*>("simple_scroll");
    EXPECT_EQ(scroll->verticalScrollBar()->value(), 0);
    const auto at = [&](const QWidget* x) { return QRect(x->mapTo(w_.get(), QPoint(0, 0)), x->size()); };
    const QRect seen = at(scroll->viewport());
    const auto rows = page().findChildren<QFrame*>("simple_caution_row");
    ASSERT_EQ(rows.size(), how_many);
    for (auto* row : rows) {
      const auto* words = row->findChild<QLabel*>("simple_caution");
      const auto* sign = row->findChild<QWidget*>("simple_caution_sign");
      ASSERT_TRUE(row->isVisible() && words && words->isVisible() && sign && sign->isVisible());
      EXPECT_FALSE(words->text().isEmpty());
      EXPECT_GE(words->height(), words->heightForWidth(words->width())) << "cut off";
      EXPECT_GE(sign->width(), words->fontMetrics().height());
      for (const QWidget* x : {static_cast<const QWidget*>(row), static_cast<const QWidget*>(words), sign}) {
        EXPECT_TRUE(seen.contains(at(x))) << x->objectName().toStdString() << " ends at " << at(x).bottom() << ", what is seen at " << seen.bottom();
      }
      for (auto* bars : page().findChildren<CollectBars*>()) if (bars->isVisible()) EXPECT_LT(at(row).bottom(), at(bars).top());
    }
    ASSERT_TRUE(b(button)->isVisible());
    EXPECT_TRUE(w_->rect().contains(at(b(button))));
  }
  // Another number in a stored result, as by a hand or a bad disk.
  static void change_a_digit(const fs::path& file) {
    std::string all;
    { std::ifstream f(file); all.assign(std::istreambuf_iterator<char>(f), {}); }
    const auto at = all.find("\"translation\"");
    ASSERT_NE(at, std::string::npos);
    const auto digit = all.find_first_of("123456789", at);
    ASSERT_NE(digit, std::string::npos);
    all[digit] = all[digit] == '9' ? '8' : static_cast<char>(all[digit] + 1);
    std::ofstream(file) << all;
  }
  // A collection that was cut off, as its folder tells; test_gui_simple does it with a killed program.
  static void cut_off(const fs::path& ws, const std::string& kind) {
    const fs::path at = ws / "recordings" / ("20261222_101500_" + kind);
    fs::create_directories(at / "mav0");
    std::ofstream(at / "capture.json") << R"({"schema": "mscal.capture/4", "state": "recording"})";
  }
  static model::Run intrinsics() {
    model::Run r;
    r.kind = "camera_intrinsics", r.algorithm_id = "camera_intrinsics.opencv", r.status = model::RunStatus::Succeeded;
    return r;
  }

  ui_test::App app_;
  fs::path root_;
  std::atomic<std::size_t> looked_at_{0};  // for ScriptedDevice::looked_at, up to date while until() waits
  std::unique_ptr<MainWindow> w_;
  std::set<std::string> met_;
};

TEST_F(GuiLook, BeforeCollecting) {
  window();
  EXPECT_EQ(headline(), "No folder open");
  look("00_no_folder");
  window(workspace());
  EXPECT_EQ(headline(), "Not calibrated yet");
  look("01_start");
  EXPECT_TRUE(b("simple_details")->isVisible());  // the words behind the moving picture
  EXPECT_TRUE(page().findChild<QLabel*>("simple_details_text")->text().contains("every corner"));
  EXPECT_EQ(b("simple_start")->property("role").toString(), "main");
  b("simple_camera_imu")->click();
  EXPECT_EQ(headline(), "Camera first");
  look("02_camera_first");
  b("simple_lidar_imu")->click();
  EXPECT_EQ(headline(), "Choose a recording");
  EXPECT_FALSE(page().findChild<CollectView*>()->touring());
  look("03_choose_recording");
  b("simple_camera")->click();
  b("simple_start")->click();
  look("04_gate");
  page().set_source([](CollectKind) -> Result<std::unique_ptr<devices::Device>> { return make_error("x", "The recording cannot be read: no image folder in it."); });
  b("simple_start")->click();
  EXPECT_EQ(headline(), "Cannot start");
  look("05_cannot_start");
  source([](ScriptedDevice& d) { d.open_error = "Nothing arrives on /cam."; });
  b("simple_start")->click();
  ASSERT_TRUE(until("06", [&] { return page().stage() == Stage::Idle; }));
  look("06_nothing_recorded");
  const fs::path cut = workspace({}, "cut");
  cut_off(cut, "camera_intrinsics");
  window(cut);
  EXPECT_EQ(headline(), "Not finished");
  look("09_not_finished");
  EXPECT_EQ(b("simple_check")->property("role").toString(), "main");
  window(workspace([](Engine& e, CollectSettings&) {
    EXPECT_TRUE(e.add_sensor("left", model::SensorRole::Camera).ok() && e.add_sensor("right", model::SensorRole::Camera).ok());
  }, "two"));
  EXPECT_EQ(headline(), "Which sensor?");
  look("07_which_sensor");
}

TEST_F(GuiLook, ACollectionThatStops) {
  window(workspace());
  source([](ScriptedDevice& d) {
    d.images = mscal::testing::board_images(6);
    d.images.push_back(cv::Mat(100, 100, CV_8UC1, cv::Scalar(90)));
    d.repeats = 4;
  });
  b("simple_start")->click();
  ASSERT_TRUE(until("08", [&] { return page().stage() == Stage::Idle; }));
  EXPECT_EQ(headline(), "Stopped");
  look("08_stopped");
}

TEST_F(GuiLook, EnoughPassedInUse) {
  window(workspace());
  // In step: at its own pace a slow computer took too few pictures for ENOUGH, however long it waited.
  source([this](ScriptedDevice& d) {
    d.images = mscal::testing::board_images_with_margin(), d.repeats = 4, d.finite = false, d.go_on = [] { return true; }, d.looked_at = &looked_at_;
  });
  b("simple_start")->click();
  ASSERT_TRUE(until("10_a", [&] { return page().findChild<CollectView*>()->map().width > 0 && page().findChild<CollectView*>()->has_picture(); }));
  ASSERT_TRUE(until("10_b", [&] { return looked_at_ >= 40; }));  // the camera waits here
  look("11_collecting");
  ASSERT_TRUE(until("11", [&] { return headline() == "ENOUGH"; }));
  wait_until([&] { return b("simple_compute")->isEnabled(); }, 2000);
  EXPECT_EQ(b("simple_compute")->property("role").toString(), "main");
  look("12_enough");
  b("simple_start")->click();
  ASSERT_TRUE(collected("13"));
  look("13_after_stop");
  auto* notes = page().findChild<QLabel*>("simple_notes");  // step 2 can say this beside ENOUGH
  notes->setText("The board's motion and the IMU's agree only partly so far (0.70; the result needs 0.90). Keep the whole board in the picture all the time: turn less far, or step back. The check after Stop decides.");
  notes->show();
  look("13_enough_with_a_note");
  b("simple_compute")->click();
  ASSERT_TRUE(computed("14"));
  EXPECT_EQ(headline(), "Passed");
  look("15_passed");
  EXPECT_EQ(b("simple_use")->property("role").toString(), "main");
  b("simple_use")->click();
  EXPECT_EQ(headline(), "Calibrated");
  look("16_in_use");
  b("simple_camera_imu")->click();
  EXPECT_TRUE(page().findChild<CollectView*>()->rig_tour().isVisible());
  look("17_step2_start");
  ui_test::on_modal([&](QWidget* m) { keep("18_settings", m), m->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Cancel)->click(); });
  b("simple_settings")->click();
  advanced("60_camera");
  // The board is lost from the picture: how to keep it there is shown while it is collected, and nothing to do any more after Stop.
  source([this](ScriptedDevice& d) {
    d.images = mscal::testing::board_images_with_margin();
    d.images.resize(2);  // and from then on none
    d.more = {cv::Mat(d.images[0].size(), d.images[0].type(), cv::Scalar::all(128))};
    d.with_imu = true, d.finite = false, d.go_on = [] { return true; }, d.looked_at = &looked_at_;
  });
  b("simple_start")->click();
  const auto& picture = page().findChild<CollectView*>()->turn_picture();
  ASSERT_TRUE(until("17", [&] { return looked_at_ >= 10 && picture.moving(); })) << hint();
  EXPECT_EQ(picture.shown().does, TurnPicture::Does::BoardInMiddle);
  EXPECT_NE(hint().find("in the middle"), std::string::npos) << hint();
  look("17_step2_board_lost");
  b("simple_start")->click();
  ASSERT_TRUE(collected("17_stop"));
  EXPECT_EQ(headline(), "NOT ENOUGH");
  EXPECT_NE(hint().find("in the middle"), std::string::npos) << hint();  // still what was wrong ...
  EXPECT_FALSE(picture.moving());                                        // ... but not to be done now
  look("17_step2_board_lost_after_stop");
}

TEST_F(GuiLook, NotEnoughAndFailed) {
  put_on_look();
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);  // how many lines a hint takes depends on it (KI-33)
  SCOPED_TRACE("type " + type.text());
  ASSERT_EQ(type.height, ui_test::kDesktopType);
  window(workspace());
  source([](ScriptedDevice& d) {
    for (int i = 0; i < 24; ++i) {  // the board always flat to the camera
      mscal::testing::Pose p;
      const double z = i < 12 ? 0.5 : 0.75;
      p.rvec = cv::Vec3d(0.06 * (i % 3 - 1), 0.06 * (i % 2), 0);
      p.tvec = cv::Vec3d(z * (-0.55 + 0.23 * (i % 4)), z * (-0.38 + 0.19 * (i / 4 % 3)), z);
      d.images.push_back(mscal::testing::render_checkerboard(mscal::testing::kK, p, 6, 9, 0.03, {640, 480}));
    }
    d.repeats = 5;
  });
  b("simple_start")->click();
  ASSERT_TRUE(collected("20"));
  EXPECT_EQ(headline(), "NOT ENOUGH");
  look("20_not_enough");
  {  // the picture of what to do, in the smallest window too
    const QSize was = w_->size();
    w_->resize(1016, 436), look("28_not_enough_small");
    EXPECT_FALSE(page().findChild<BoardPicture*>("simple_hint_picture")->isVisible());  // no room: in words
    EXPECT_TRUE(page().findChild<QLabel*>("simple_hint")->isVisible());
    w_->resize(was), look("29_not_enough_again");
  }
  auto* hint = page().findChild<QLabel*>("simple_hint");
  const QString said = hint->text();
  // The longest ones of the engine, whatever step they belong to: in the band they take no more room than three lines of a short one.
  auto* panel = page().findChild<StatePanel*>();
  panel->show_picture(false);  // these have none
  const int line = QFontMetrics(hint->font()).lineSpacing();
  char which = 'a';
  for (const char* text : {"Further into the top left corner, by about 4 % of the picture's width, and tilt the board another way: a picture like this one is taken already.",
                           "The camera and the IMU do not show the same motion. Check that both are fixed to this rig, and that the right camera and the right IMU are chosen in Settings.",
                           "The board's motion and the IMU's agree too little. Collect again. Keep the whole board in the picture all the time: turn less far, or step back.",
                           "Turn the rig less far about the IMU's z axis, but keep it quick: turn it left and right, there and back in a little over a second, with the whole board in the picture.",
                           // One word that is wider than the panel: the name of a recording, as it is said while computing.
                           "opening dataset 20261223_024414_camera_intrinsics_second_try_with_the_large_board"}) {
    panel->set_hint(text);
    look(std::string("24_long_hint_") + which++);
    if (w_->width() >= 1280) EXPECT_LE(hint->height(), 3.4 * line) << text;
  }
  panel->set_hint(said);
  EXPECT_EQ(QFontMetrics(hint->font()).lineSpacing(), line);
  EXPECT_EQ(b("simple_compute")->text(), "Compute anyway");
  EXPECT_EQ(b("simple_start")->property("role").toString(), "main");
  b("simple_compute")->click();
  ASSERT_TRUE(computed("21"));
  EXPECT_EQ(headline(), "Did not pass");
  const auto* missing = page().findChild<MissingPicture*>("simple_missing");
  EXPECT_TRUE(missing->isVisible() && missing->shown() == engine::Missing::Tilt) << hint->text().toStdString();
  EXPECT_NE(hint->text().toStdString().find("Tilt the board more"), std::string::npos) << hint->text().toStdString();
  look("22_failed");
  b("simple_details")->click();
  QApplication::processEvents();
  look("23_failed_details");
  // The window made small and large again with a result on it: judged at each size.
  const QSize was = w_->size();
  for (const auto& [name, size] : {std::pair{"25_small", QSize(1016, 436)}, {"26_large", QSize(1850, 1016)}, {"27_small_again", QSize(1016, 436)}}) w_->resize(size), look(name);
  w_->resize(was);
  advanced("61_failed");
  w_.reset();
}

TEST_F(GuiLook, ResultsInUseAndOutOfDate) {
  std::string cam;
  const fs::path ws = workspace([&](Engine& e, CollectSettings&) {
    cam = e.add_sensor("cam0", model::SensorRole::Camera).value().id;
    const std::string imu = e.add_sensor("imu0", model::SensorRole::Imu).value().id, lidar = e.add_sensor("lidar0", model::SensorRole::Lidar).value().id;
    const auto in = in_use(e, intrinsics(), {cam}, {});
    in_use(e, mscal::testing::pose_run("camera_imu"), {cam, imu}, {in});
    in_use(e, mscal::testing::pose_run("lidar_imu"), {lidar, imu}, {});
  });
  window(ws);
  page().choose(CollectKind::CameraImu);
  EXPECT_EQ(headline(), "Calibrated");
  look("30_sensors_in_use");
  const auto* since = page().findChild<QLabel*>("simple_hint");
  ASSERT_TRUE(since->toolTip().endsWith("Z")) << since->toolTip().toStdString();
  EXPECT_TRUE(since->text().contains("since " + local_time(ss(since->toolTip())).left(10))) << since->text().toStdString();
  page().choose(CollectKind::LidarImu);
  EXPECT_EQ(headline(), "Candidate in use");
  look("31_candidate_in_use");
  w_.reset();
  {
    auto e = Engine::open_workspace(ws).value();
    in_use(*e, intrinsics(), {cam}, {});
  }
  window(ws);
  page().choose(CollectKind::CameraImu);
  EXPECT_EQ(headline(), "Out of date");
  look("32_out_of_date");
  const QString why = page().findChild<QLabel*>("simple_notes")->text();  // the sensor by its name; what is copied holds no hidden marks
  EXPECT_EQ(why, "The result of step 1 (Camera) changed after this was computed.");
  EXPECT_TRUE(page().findChild<QLabel*>("simple_details_text")->text().contains("stale: upstream camera_intrinsics:" + qs(cam)));  // the engine's own words
  EXPECT_TRUE(b("simple_start")->isEnabled());  // the camera's new result can be taken
}

// The drawing of where the sensors are: whole, or in a low window not at all, and then the page says that there is one.
TEST_F(GuiLook, TheDrawingIsWholeOrNotShown) {
  window(workspace([&](Engine& e, CollectSettings&) {
    const std::string cam = e.add_sensor("cam0", model::SensorRole::Camera).value().id, imu = e.add_sensor("imu0", model::SensorRole::Imu).value().id;
    in_use(e, mscal::testing::pose_run("camera_imu"), {cam, imu}, {in_use(e, intrinsics(), {cam}, {})});
  }));
  page().choose(CollectKind::CameraImu);
  auto* drawing = page().findChild<PoseView*>("simple_pose");
  const auto* low = page().findChild<QLabel*>("simple_pose_low");
  const auto* sentence = page().findChild<QLabel*>("simple_pose_text");
  for (const int width : {1016, 1280, 1850}) {
    int lowest = 0;
    bool was = false;
    for (int height = 430; height <= 1010; height += 10) {
      w_->resize(width, height), settle();
      SCOPED_TRACE(std::to_string(width) + "x" + std::to_string(height) + ", is " + std::to_string(w_->height()) + " high");
      const bool shown = drawing->isVisible();
      if (shown) {
        EXPECT_TRUE(drawing->whole_at(drawing->size()));
        EXPECT_EQ(drawing->visibleRegion().boundingRect(), drawing->rect());  // nothing cut off by what is around it
      }
      EXPECT_TRUE(shown || !was);  // a higher window never takes it away
      EXPECT_EQ(low->isVisible(), !shown);
      EXPECT_EQ(b("simple_pose_switch")->isVisible(), shown);
      EXPECT_TRUE(shown || page().findChild<CollectView*>()->text_fits());
      EXPECT_TRUE(sentence->isVisible());
      EXPECT_GE(sentence->height(), sentence->heightForWidth(sentence->width())) << "the sentence is cut off";
      if (shown && !was) lowest = w_->height();
      was = shown;
    }
    EXPECT_GT(lowest, 0);
    std::printf("the drawing is whole from %d x %d on, with type %d px high\n", width, lowest, page().fontMetrics().height());
  }
  // What the switch covers stays covered, also through a low window.
  b("simple_pose_switch")->click();
  for (const int height : {436, 1010}) {
    w_->resize(1280, height), settle();
    EXPECT_FALSE(drawing->isVisible());
  }
  b("simple_pose_switch")->click();
  EXPECT_TRUE(drawing->isVisible());
  for (const auto& [name, size] : {std::pair{"45_drawing_large", QSize(1850, 1016)}, {"45_drawing_low", QSize(1280, 640)}, {"45_drawing_small", QSize(1016, 436)}}) w_->resize(size), look(name);
}

// The low screen the page is held to has the drawing, with every result that has one, also with the longer sentence of one out of date.
// In type as high as an Ubuntu desktop's; larger type needs a higher window, and how much larger still fits here is printed.
TEST_F(GuiLook, ALowScreenHasTheDrawing) {
  put_on_look();
  std::array<std::string, 2> of;  // the workspaces: in use, out of date
  for (const bool valid : {true, false}) {
    of[valid ? 0 : 1] = workspace([&](Engine& e, CollectSettings&) {
      const std::string cam = e.add_sensor("cam0", model::SensorRole::Camera).value().id, imu = e.add_sensor("imu0", model::SensorRole::Imu).value().id;
      const std::string lidar = e.add_sensor("lidar0", model::SensorRole::Lidar).value().id;
      for (const auto& run : {in_use(e, mscal::testing::pose_run("camera_imu"), {cam, imu}, {in_use(e, intrinsics(), {cam}, {})}),
                              in_use(e, mscal::testing::pose_run("lidar_imu"), {lidar, imu}, {})}) {
        if (!valid) no_longer_passes(e, run);
      }
    }, valid ? "valid" : "out");
  }
  int most = 0;
  for (int px = ui_test::kDesktopType; px <= 30; ++px) {
    const ui_test::TypeOfHeight type(px);
    const bool held = px == ui_test::kDesktopType;
    if (held) ASSERT_EQ(type.height, px) << type.text();
    if (type.height != px) continue;  // no size of this family is this high
    bool all = true;
    for (const bool valid : {true, false}) {
      window(of[valid ? 0 : 1]);
      w_->resize(1280, 640);
      for (const auto kind : {CollectKind::CameraImu, CollectKind::LidarImu}) {
        page().choose(kind);
        settle();
        const auto* drawing = page().findChild<PoseView*>("simple_pose");
        const bool whole = w_->height() == 640 && drawing->isVisible() && drawing->whole_at(drawing->size());
        all = all && whole;
        if (!held) continue;
        const std::string name = std::string("46_low_") + (kind == CollectKind::CameraImu ? "camera" : "lidar") + (valid ? "" : "_out_of_date");
        look(name);
        SCOPED_TRACE(name + ", type " + type.text());
        EXPECT_EQ(headline(), !valid ? "Out of date" : kind == CollectKind::CameraImu ? "Calibrated" : "Candidate in use");
        EXPECT_EQ(w_->height(), 640);
        EXPECT_TRUE(whole) << "the drawing is " << drawing->height() << " high";
        EXPECT_FALSE(page().findChild<QLabel*>("simple_pose_low")->isVisible());
      }
    }
    w_.reset();
    std::printf("%s at 1280 x 640 with type %s\n", all ? "whole" : "not whole", type.text().c_str());
    if (!all) break;
    most = px;
  }
  EXPECT_GE(most, ui_test::kDesktopType);
}

// Step 2 with a camera calibration that is there but that no run would take: a recording for it could not be computed.
TEST_F(GuiLook, CameraFirstAlsoWhenItsCalibrationIsOutOfDate) {
  std::string cam, imu;
  const fs::path ws = workspace([&](Engine& e, CollectSettings&) {
    cam = e.add_sensor("cam0", model::SensorRole::Camera).value().id, imu = e.add_sensor("imu0", model::SensorRole::Imu).value().id;
    no_longer_passes(e, in_use(e, intrinsics(), {cam}, {}));
    const auto all = e.active_slots(false);
    const auto it = std::find_if(all.begin(), all.end(), [&](const auto& s) { return s.slot_key == model::slot_key("camera_intrinsics", {cam}); });
    ASSERT_NE(it, all.end());
    EXPECT_FALSE(engine::usable_as_input(*it));
    EXPECT_EQ(it->issues, std::vector<engine::SlotIssue>{engine::SlotIssue::FailedReevaluation});
  });
  window(ws);
  EXPECT_EQ(headline(), "Out of date");  // step 1 itself
  EXPECT_EQ(page().findChild<QLabel*>("simple_notes")->text(), "This result did not pass with the limits that now apply to it.");
  page().choose(CollectKind::CameraImu);
  EXPECT_FALSE(b("simple_start")->isEnabled());
  EXPECT_EQ(headline(), "Camera first");
  EXPECT_TRUE(page().findChild<QLabel*>("simple_hint")->text().contains("out of date. Do step 1 again"));
  EXPECT_TRUE(page().findChild<StepsSign*>("simple_steps_sign")->isVisible());
  look("33_camera_out_of_date");
  w_.reset();
  {  // with a result of step 2: that is what is spoken of, and step 1 comes first there too
    auto e = Engine::open_workspace(ws).value();
    model::InputBinding in;
    for (const auto& s : e->active_slots(false)) {
      if (s.slot_key == model::slot_key("camera_intrinsics", {cam})) in.name = "intrinsics", in.source = "active", in.slot_key = s.slot_key, in.run_id = s.run.id, in.validation_id = s.validation.id;
    }
    in_use(*e, mscal::testing::pose_run("camera_imu"), {cam, imu}, {in});
  }
  window(ws);
  page().choose(CollectKind::CameraImu);
  EXPECT_EQ(headline(), "Out of date");
  EXPECT_EQ(page().findChild<QLabel*>("simple_hint")->text(), "Do step 1 again first, then this step.");
  EXPECT_FALSE(b("simple_start")->isEnabled());
  look("34_step_1_again");
  w_.reset();
  {  // its stored files changed as well: the graver headline, and still what can be done first
    auto e = Engine::open_workspace(ws).value();
    for (const auto& s : e->active_slots(false)) {
      if (s.slot_key == model::slot_key("camera_imu", {cam, imu})) change_a_digit(e->store().run_dir(s.run.id) / "run.json");
    }
  }
  window(ws);
  page().choose(CollectKind::CameraImu);
  EXPECT_EQ(headline(), "Do not use this result");
  EXPECT_EQ(page().findChild<QLabel*>("simple_hint")->text(), "Do step 1 again first, then this step.");
}

// "Checked by an older program" is not out of date: step 2 can start.
TEST_F(GuiLook, ACameraCheckedByAnOlderProgramIsStillTaken) {
  const fs::path ws = workspace([&](Engine& e, CollectSettings&) {
    const std::string cam = e.add_sensor("cam0", model::SensorRole::Camera).value().id;
    e.add_sensor("imu0", model::SensorRole::Imu).value();
    in_use(e, intrinsics(), {cam}, {}, [&](model::Validation& v) {
      const auto algo = e.registry().algorithm("camera_intrinsics.opencv");
      v.validator_id = algo->info().validator_id, v.validator_version = "0.0.1";
    });
    ASSERT_EQ(e.active_slots(false).size(), 1u);
    EXPECT_FALSE(e.active_slots(false).front().notices.empty());
    EXPECT_TRUE(engine::usable_as_input(e.active_slots(false).front()));
  });
  window(ws);
  page().choose(CollectKind::CameraImu);
  EXPECT_EQ(headline(), "Not calibrated yet");
  EXPECT_TRUE(b("simple_start")->isEnabled());
}

// A stored result that is not what was saved: more than out of date.
TEST_F(GuiLook, AStoredResultThatWasChangedIsNotToBeUsed) {
  fs::path file;
  const fs::path ws = workspace([&](Engine& e, CollectSettings&) {
    const std::string cam = e.add_sensor("cam0", model::SensorRole::Camera).value().id, imu = e.add_sensor("imu0", model::SensorRole::Imu).value().id;
    const auto in = in_use(e, intrinsics(), {cam}, {});
    const auto of = in_use(e, mscal::testing::pose_run("camera_imu"), {cam, imu}, {in});
    file = e.store().run_dir(of.run_id) / "run.json";
  });
  change_a_digit(file);
  window(ws);
  page().choose(CollectKind::CameraImu);
  EXPECT_EQ(headline(), "Do not use this result");
  EXPECT_TRUE(page().findChild<QLabel*>("simple_notes")->text().contains("Do not use this result."));
  EXPECT_TRUE(b("simple_camera_imu")->text().contains("do not use"));
  EXPECT_TRUE(b("simple_save")->isVisible() && !b("simple_save")->isEnabled());  // not handed on, and it says why
  EXPECT_TRUE(b("simple_save")->toolTip().contains("not as they were saved"));
  look("35_do_not_use");
}

// KI-23: the note about a bent board, right after the check and with the result in use; its numbers stand under Details both times.
TEST_F(GuiLook, ABentBoardIsSaidAndItsNumbersStayUnderDetails) {
  put_on_look();
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);  // what is in view in a low window depends on it (KI-33)
  SCOPED_TRACE("type " + type.text());
  ASSERT_EQ(type.height, ui_test::kDesktopType);
  window(workspace());
  // Ends by itself and is in step: the same recording on every computer. At its own pace, until ENOUGH, a slow one took too few pictures
  // and recorded thousands meanwhile.
  source([this](ScriptedDevice& d) {
    d.images = bent_board_images(4.5, false);
    for (auto& img : bent_board_images(4.5, true)) d.images.push_back(img);
    d.repeats = 4, d.looked_at = &looked_at_;
  });
  const auto notes = [&] { return page().findChild<QLabel*>("simple_notes")->text(); };
  const auto details = [&] { return page().findChild<QLabel*>("simple_details_text")->text(); };
  b("simple_start")->click();
  ASSERT_TRUE(collected("19"));
  ASSERT_EQ(headline(), "ENOUGH") << page().findChild<QLabel*>("simple_hint")->text().toStdString();
  b("simple_compute")->click();
  ASSERT_TRUE(computed("19"));
  ASSERT_EQ(headline(), "Passed") << details().toStdString();  // a note never decides
  const auto warned = [&] {  // the short sentence, without the marks that hold its numbers together
    const auto* x = page().findChild<QLabel*>("simple_caution");
    return x ? QString(x->text()).replace(QChar(0xa0), ' ') : QString();
  };
  const auto whole = [&] { return details().count("The board seems bent: along its rows the two ends lie"); };
  const QString brief = warned();
  EXPECT_TRUE(brief.startsWith("The board seems bent: ") && brief.endsWith(" along its rows, more than 3 mm. The focal length may be wrong.")) << brief.toStdString();
  EXPECT_FALSE(notes().contains("bent")) << notes().toStdString();
  EXPECT_EQ(whole(), 1) << details().toStdString();  // once, and nowhere else
  const auto shape = [&] {
    for (const auto& line : details().split('\n')) if (line.startsWith("• Board shape: ")) return line;
    return QString();
  };
  const QString numbers = shape();
  EXPECT_FALSE(numbers.isEmpty());
  look("19_bent_passed");
  // The smallest the window gets, and a low screen: nobody puts it into use without having had the warning in view.
  const QSize was = w_->size();
  for (const auto& [name, size] : {std::pair{"19_bent_passed_low", QSize(1280, 640)}, {"19_bent_passed_small", QSize(1016, 436)}}) {
    w_->resize(size), look(name);
    warnings_in_view(1, "simple_use");
  }
  w_->resize(was);
  b("simple_use")->click();
  EXPECT_EQ(headline(), "Calibrated");
  EXPECT_EQ(warned(), brief);
  EXPECT_FALSE(notes().contains("bent"));
  EXPECT_EQ(whole(), 1);
  EXPECT_EQ(shape(), numbers);
  look("19_bent_in_use");
  for (const auto& [name, size] : {std::pair{"19_bent_low", QSize(1280, 640)}, {"19_bent_small", QSize(1016, 436)}}) {
    w_->resize(size), look(name);
    warnings_in_view(1, "simple_save");
  }
  w_->resize(was);
  b("simple_details")->click();
  look("19_bent_in_use_details");
  w_.reset();
}

// Bent so much that the result does not pass: the warning is there too.
TEST_F(GuiLook, ABentBoardIsSaidWithAResultThatDidNotPass) {
  window(workspace());
  source([](ScriptedDevice& d) { d.images = bent_board_images(12, false), d.repeats = 4; });
  b("simple_start")->click();
  ASSERT_TRUE(collected("19f"));
  ASSERT_TRUE(b("simple_compute")->isEnabled()) << headline();
  b("simple_compute")->click();
  ASSERT_TRUE(computed("19f"));
  EXPECT_EQ(headline(), "Did not pass");
  const auto* words = page().findChild<QLabel*>("simple_caution");
  ASSERT_NE(words, nullptr);
  EXPECT_TRUE(words->isVisible() && words->text().startsWith("The board seems bent: ")) << words->text().toStdString();
  look("19_bent_did_not_pass");
}

// With nothing to warn of too, and when the check could not tell; a validation from before the check has nothing to show.
TEST_F(GuiLook, TheBoardsNumbersStandUnderDetailsInEveryState) {
  struct Case {
    const char *name, *reason;
    model::CheckStatus status;
  };
  for (const auto& c : {Case{"quiet", "along the rows +0.4 mm: no bend above 3 mm found.", model::CheckStatus::Passed},
                        Case{"unsure", "not checked: fewer than 8 pictures.", model::CheckStatus::Skipped}, Case{"before", "", model::CheckStatus::Passed}}) {
    SCOPED_TRACE(c.name);
    window(workspace([&](Engine& e, CollectSettings&) {
      in_use(e, intrinsics(), {e.add_sensor("cam0", model::SensorRole::Camera).value().id}, {}, [&](model::Validation& v) {
        v.validator_id = e.registry().algorithm("camera_intrinsics.opencv")->info().validator_id;
        v.validator_version = e.registry().validator(v.validator_id)->version();
        v.checks.clear();
        if (!*c.reason) return;
        model::CheckResult r;
        r.id = "board_shape", r.check_class = model::CheckClass::Advisory, r.status = c.status, r.reason = c.reason;
        v.checks = {r};
      });
    }, c.name));
    EXPECT_EQ(headline(), "Calibrated");
    const auto* text = page().findChild<QLabel*>("simple_details_text");
    if (*c.reason) EXPECT_EQ(text->text(), QString("• Board shape: ") + c.reason);
    else EXPECT_TRUE(text->text().isEmpty()) << text->text().toStdString();
    EXPECT_EQ(b("simple_details")->isVisible(), *c.reason != 0);
    EXPECT_EQ(page().findChild<QLabel*>("simple_caution"), nullptr);
  }
}

// A warning stays with a result that is out of date, and goes with one whose stored files were changed: its numbers may not be its own.
TEST_F(GuiLook, AWarningStaysWithAResultThatIsOutOfDate) {
  put_on_look();
  const ui_test::TypeOfHeight type(ui_test::kDesktopType);  // what is in view in a low window depends on it (KI-33)
  SCOPED_TRACE("type " + type.text());
  ASSERT_EQ(type.height, ui_test::kDesktopType);
  model::InputBinding of;
  const fs::path ws = workspace([&](Engine& e, CollectSettings&) {
    model::Run r = intrinsics();
    r.result["translation"] = {1.5};  // something to change below
    of = in_use(e, r, {e.add_sensor("cam0", model::SensorRole::Camera).value().id}, {}, [&](model::Validation& v) {
      v.validator_id = e.registry().algorithm("camera_intrinsics.opencv")->info().validator_id;
      v.validator_version = e.registry().validator(v.validator_id)->version();
      v.data["board_shape"] = {{"state", "bent"}, {"limit_mm", 3}, {"sentence", "The board seems bent: along its columns the middle lies so."}, {"columns_mm", -4.2}, {"columns_u_mm", 0.6}};
    });
  });
  const auto in_details = [&] { return page().findChild<QLabel*>("simple_details_text")->text().count("The board seems bent: along its columns"); };
  window(ws);
  EXPECT_EQ(headline(), "Calibrated");
  warnings_in_view(1, "simple_save");
  EXPECT_EQ(in_details(), 1);  // here no other line has it
  w_.reset();
  { no_longer_passes(*Engine::open_workspace(ws).value(), of); }
  window(ws);
  EXPECT_EQ(headline(), "Out of date");
  w_->resize(1016, 436);
  look("39_bent_and_out_of_date");
  warnings_in_view(1, "simple_save");
  EXPECT_EQ(in_details(), 1);
  w_.reset();
  change_a_digit(ws / "runs" / of.run_id / "run.json");
  window(ws);
  EXPECT_EQ(headline(), "Do not use this result");
  EXPECT_EQ(page().findChild<QLabel*>("simple_caution"), nullptr);
  w_.reset();
}

// KI-32: a stored result that is not valid any more is said first, whatever else there is to say.
TEST_F(GuiLook, AResultThatIsNotValidIsSaidBeforeAnythingElse) {
  std::string cam, imu;
  const auto notes = [&] { return page().findChild<QLabel*>("simple_notes")->text(); };
  const auto hint = [&] { return page().findChild<QLabel*>("simple_hint")->text(); };
  const QString limits = "This result did not pass with the limits that now apply to it.";
  const fs::path ws = workspace([&](Engine& e, CollectSettings& s) {
    s.live = true;
    cam = e.add_sensor("cam0", model::SensorRole::Camera).value().id, imu = e.add_sensor("imu0", model::SensorRole::Imu).value().id;
    const std::string lidar = e.add_sensor("lidar0", model::SensorRole::Lidar).value().id;
    const auto in = in_use(e, intrinsics(), {cam}, {});
    in_use(e, mscal::testing::pose_run("camera_imu"), {cam, imu}, {in});
    no_longer_passes(e, in), no_longer_passes(e, in_use(e, mscal::testing::pose_run("lidar_imu"), {lidar, imu}, {}));
  });
  // Live sensors are chosen, which a LiDAR cannot be collected from yet.
  window(ws);
  page().choose(CollectKind::LidarImu);
  EXPECT_EQ(headline(), "Out of date");
  EXPECT_TRUE(notes().startsWith(limits)) << notes().toStdString();
  EXPECT_EQ(hint(), "Choose a recording in Settings, then collect and compute again.");  // what can be done now, once
  EXPECT_TRUE(notes().contains("LiDAR from live sensors is not available yet.") && !notes().contains("Settings")) << notes().toStdString();
  EXPECT_FALSE(b("simple_start")->isEnabled());
  EXPECT_TRUE(b("simple_save")->isEnabled());  // out of date, but what was saved
  look("36_candidate_out_of_date");
  w_.reset();
  // A collection of the same step was cut off: still offered, below.
  cut_off(ws, "camera_intrinsics"), cut_off(ws, "camera_imu");
  window(ws);
  page().choose(CollectKind::CameraIntrinsics);
  EXPECT_EQ(headline(), "Out of date");
  EXPECT_TRUE(notes().startsWith(limits)) << notes().toStdString();
  EXPECT_TRUE(notes().contains("was cut off. It is checked with the board in Settings.") && !notes().contains("Check it”")) << notes().toStdString();
  EXPECT_TRUE(b("simple_check")->isVisible() && b("simple_leave")->isVisible());
  // The line under the headline and the blue button say the same.
  EXPECT_TRUE(hint().startsWith("Press “Check it” to see whether the collection of 2026-12-22") && hint().endsWith(" is enough, or collect again.")) << hint().toStdString();
  EXPECT_EQ(b("simple_check")->property("role").toString(), "main");
  look("37_out_of_date_and_not_finished");
  // Step 2 cannot be checked before step 1 is done: no word of a button that is not there.
  page().choose(CollectKind::CameraImu);
  EXPECT_EQ(headline(), "Out of date");
  EXPECT_FALSE(b("simple_check")->isVisible());
  EXPECT_TRUE(notes().contains("was cut off. It can be checked after that.") && !notes().contains("Check it”")) << notes().toStdString();
  EXPECT_EQ(hint(), "Do step 1 again first, then this step.");
}

// With a valid result the order is as it was, and it is said that the result stays. Its warnings are left out here on purpose: they would
// be read as said of the collection, which may be of another board. They are back once the collection is checked or left.
TEST_F(GuiLook, NotFinishedLeavesTheResultInUse) {
  const fs::path ws = workspace([&](Engine& e, CollectSettings&) { in_use(e, intrinsics(), {e.add_sensor("cam0", model::SensorRole::Camera).value().id}, {}); });
  cut_off(ws, "camera_intrinsics");
  window(ws);
  EXPECT_EQ(headline(), "Not finished");
  EXPECT_TRUE(page().findChild<QLabel*>("simple_notes")->text().contains("The result in use stays in use."));
  look("38_not_finished_with_a_result");
}

// Every code of the engine has words here, for whatever the result rests on; the engine's own stand under Details.
TEST(NotValidWords, EveryReasonIsSaidPlainly) {
  using engine::SlotIssue;
  for (const auto i : {SlotIssue::Unreadable, SlotIssue::Changed, SlotIssue::NotReevaluated, SlotIssue::FailedReevaluation, SlotIssue::StaleUpstream,
                       SlotIssue::DatasetMissing, SlotIssue::DatasetChanged, SlotIssue::BlockedByUpstream}) {
    for (const char* slot : {"camera_intrinsics:snr_a", "lidar_camera:snr_a,snr_b", "made_up:snr_c", ""}) {
      const auto w = not_valid(i, slot);
      EXPECT_FALSE(w.why.isEmpty() || w.to_do.isEmpty());
      for (const char* raw : {"stale", "invalid", "upstream", "snr_", "_", ":snr"}) EXPECT_FALSE((w.why + w.to_do).contains(raw)) << w.why.toStdString();
      EXPECT_EQ(w.unusable, i == SlotIssue::Unreadable || i == SlotIssue::Changed);
      if (std::string(slot).rfind("camera_intrinsics", 0) != 0) EXPECT_FALSE((w.why + w.to_do).contains("step 1")) << w.why.toStdString();
    }
  }
  EXPECT_FALSE(not_valid(SlotIssue::StaleUpstream, "made_up:snr_c").why.contains("camera", Qt::CaseInsensitive));
}

TEST_F(GuiLook, ACandidateFromStartToUse) {
  mscal::testing::LidarImuScene scene;
  scene.duration_s = 30;  // 16 beams of 512: a quarter of the points of GuiSimple's. Shorter ones pass only just, or not at all.
  scene.write(root_ / "seq", 7);
  const fs::path seq = root_ / "seq";
  window(workspace([&](Engine&, CollectSettings& s) { s.live = false, s.recording = seq.string(); }));
  page().set_source([seq](CollectKind) -> Result<std::unique_ptr<devices::Device>> {
    devices::ReplayOptions ro;
    ro.speed = 0, ro.streams = {"lidar0", "imu0"};
    ro.clocks["lidar0"] = {0, 0, 0, 0.012, 0.002};
    ro.clocks["imu0"] = {0, 0, 0, 0.001, 0.0002};
    return devices::make_replay_device(seq, "auto", ro);
  });
  page().choose(CollectKind::LidarImu);
  EXPECT_TRUE(page().findChild<CollectView*>()->rig_tour().isVisible() && page().findChild<CollectView*>()->rig_tour().lidar());
  look("40_lidar_start");
  b("simple_start")->click();
  ASSERT_TRUE(collected("41"));
  look("41_lidar_collected");
  b("simple_compute")->click();
  ASSERT_TRUE(computed("42"));
  ASSERT_EQ(headline(), "Passed, as a candidate");
  look("43_lidar_candidate");
  EXPECT_EQ(b("simple_use")->property("role").toString(), "careful");
  ui_test::on_modal([&](QWidget* m) { keep("44_adopt", m), m->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Cancel)->click(); });
  b("simple_use")->click();
  advanced("62_candidate");
}

// The board's form is as high as the board that is chosen; "Advanced settings" keeps its tick box when it is closed.
TEST_F(GuiLook, FormsHaveNoHolesAndKeepTheirTickBox) {
  window(workspace());
  w_->show_simple(false);
  w_->resize(1400, 1100);  // all of a page in view: on a lower screen it scrolls
  TargetEditor board;
  board.set_value({{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}});
  const int three = board.sizeHint().height();
  board.set_value({{"type", "aprilgrid"}, {"tag_rows", 6}, {"tag_cols", 6}, {"tag_size_m", 0.088}, {"tag_spacing", 0.3}});
  const int six = board.sizeHint().height();
  EXPECT_GT(six, three + 60);
  board.set_value({{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}});
  EXPECT_EQ(board.sizeHint().height(), three);
  int found = 0;
  for (int i = 0; i < w_->tabs()->count(); ++i) {
    w_->tabs()->setCurrentIndex(i);
    QApplication::processEvents();
    for (auto* x : w_->tabs()->currentWidget()->findChildren<QGroupBox*>()) {
      if (x->title() != "Advanced settings") continue;
      ++found;
      for (const bool open : {true, false}) {
        x->setChecked(open);
        QApplication::processEvents();
        // Out of the whole window: a see-through part grabbed alone is black.
        const QImage at = w_->grab().toImage().copy(QRect(x->mapTo(w_.get(), QPoint(0, 0)), x->size()));
        int dark = 255;  // left of the words
        for (int y = 0; y < 20; ++y) for (int c = 0; c < 14; ++c) dark = std::min(dark, qGray(at.pixel(c, y)));
        EXPECT_LT(dark, 215) << (open ? "open" : "closed");
      }
    }
  }
  EXPECT_EQ(found, 1);
}

// On a low screen the Advanced pages scroll: the window fits, every page keeps the height it needs, and the wheel changes no setting.
TEST_F(GuiLook, AdvancedFitsALowScreen) {
  window(workspace());
  w_->show_simple(false);
  w_->resize(1280, 640);
  auto* scroll = w_->findChild<QScrollArea*>("advanced_scroll");
  ASSERT_NE(scroll, nullptr);
  int spins = 0;
  for (int i = 0; i < w_->tabs()->count(); ++i) {
    w_->tabs()->setCurrentIndex(i);
    for (int k = 0; k < 9; ++k) QApplication::processEvents();
    EXPECT_EQ(w_->height(), 640);
    keep("70_low_screen_" + std::to_string(i), w_.get());
    for (int k = 0; k < 9; ++k) QApplication::processEvents();  // a picture lays the pages out anew
    // The page on show has the height it needs. (A hidden page may come to need more; it gets it when shown.)
    const auto* page = w_->tabs()->currentWidget();
    EXPECT_GE(page->height(), page->minimumSizeHint().height()) << i;
    EXPECT_GE(w_->tabs()->width(), w_->tabs()->minimumSizeHint().width());
    for (auto* x : w_->tabs()->currentWidget()->findChildren<QSpinBox*>()) {
      if (!x->isVisible() || !x->isEnabled()) continue;
      ++spins;
      x->clearFocus();
      const int was = x->value(), top = scroll->verticalScrollBar()->value();
      QWheelEvent down(QPointF(5, 5), x->mapToGlobal(QPointF(5, 5).toPoint()), QPoint(), QPoint(0, -120), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QSpontaneKeyEvent::from_the_window_system(&down);
      qApp->notify(x, &down);
      EXPECT_EQ(x->value(), was);
      EXPECT_GT(scroll->verticalScrollBar()->value(), top);
      scroll->verticalScrollBar()->setValue(0);
      // After a click into it the wheel changes it, and the page stays.
      w_->activateWindow(), QApplication::setActiveWindow(w_.get());
      x->setFocus(Qt::MouseFocusReason);
      ASSERT_TRUE(x->hasFocus());
      QWheelEvent turn(QPointF(5, 5), x->mapToGlobal(QPointF(5, 5).toPoint()), QPoint(), QPoint(0, was > x->minimum() ? -120 : 120), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QSpontaneKeyEvent::from_the_window_system(&turn);
      qApp->notify(x, &turn);
      EXPECT_NE(x->value(), was);
      EXPECT_EQ(scroll->verticalScrollBar()->value(), 0);
      x->setValue(was);
    }
  }
  EXPECT_GT(spins, 0);
}

// Settings: the fields of both groups begin on one line, whichever board is chosen.
TEST_F(GuiLook, SettingsFieldsLineUp) {
  for (const char* type : {"checkerboard", "aprilgrid"}) {
    CollectSettings s;
    s.target = {{"type", type}};
    CollectSettingsDialog d(s);
    put_on_look(), d.show();
    for (int k = 0; k < 9; ++k) QApplication::processEvents();
    std::set<int> begin;
    for (auto* form : d.findChildren<QFormLayout*>()) {
      for (int i = 0; i < form->rowCount(); ++i) {
        auto *label = form->itemAt(i, QFormLayout::LabelRole), *field = form->itemAt(i, QFormLayout::FieldRole);
        if (label && label->widget() && field && field->widget() && field->widget()->isVisible()) begin.insert(field->widget()->mapTo(&d, QPoint(0, 0)).x());
      }
    }
    EXPECT_EQ(begin.size(), 1u) << type;
  }
}

// The tick of a box that cannot be changed is clearly lighter than that of one that can.
TEST_F(GuiLook, ALockedTickLooksLocked) {
  window();
  QCheckBox box(w_.get());
  box.setChecked(true);
  box.resize(40, 40);
  const auto darkest = [&](bool enabled) {
    box.setEnabled(enabled);
    const QImage at = box.grab().toImage();
    int dark = 255;
    for (int y = 0; y < at.height(); ++y) for (int x = 0; x < at.width(); ++x) dark = std::min(dark, qGray(at.pixel(x, y)));
    return dark;
  };
  EXPECT_GT(darkest(false), darkest(true) + 60);
}

TEST_F(GuiLook, Euroc) {
  const char* data = std::getenv("MSCAL_LOOK_EUROC");
  if (!data) GTEST_SKIP() << "MSCAL_LOOK_EUROC";
  const fs::path cam(data);
  auto board = engine::target_settings_from_kalibr_yaml((fs::exists(cam / "april_6x6.yaml") ? cam : cam.parent_path()) / "april_6x6.yaml");
  ASSERT_TRUE(board.ok()) << board.error().message;
  window(workspace([&](Engine&, CollectSettings& s) { s.target = board.value(), s.live = false, s.recording = cam.string(); }));
  b("simple_start")->click();
  ASSERT_TRUE(until("50", [&] { return page().stage() == Stage::Collected; }));
  b("simple_compute")->click();
  ASSERT_TRUE(computed("51"));
  look("52_euroc_result");
  if (page().stage() != Stage::Passed) return;
  b("simple_use")->click();
  if (const fs::path imu = cam.parent_path() / "imu_april"; fs::exists(imu)) {  // turned enough for the second step
    const fs::path ws = root_ / "demo";
    w_.reset();
    {
      auto e = Engine::open_workspace(ws).value();
      auto s = CollectSettings::load(*e);
      s.recording = imu.string();
      ASSERT_TRUE(s.save(*e).ok());
    }
    window(ws);
  }
  page().choose(CollectKind::CameraImu);
  look("53_euroc_step2");
  b("simple_start")->click();
  // Until the turning picture is there (docs/evidence/camera_imu_live.md), or the recording is over.
  wait_until([&] { return page().findChild<CollectView*>()->turn_picture().isVisible() || page().stage() != Stage::Collecting; }, kHang);
  look("54_euroc_step2_collecting");
  ASSERT_TRUE(until("54", [&] { return page().stage() == Stage::Collected; }));
  look("55_euroc_step2_after_stop");
  b("simple_compute")->click();
  ASSERT_TRUE(computed("56"));
  look("57_euroc_step2_result");
}

}  // namespace
}  // namespace mscal::gui
