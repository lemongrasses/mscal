// Complete GUI flows on real datasets (dataset runs, not synthetic). Skipped unless MSCAL_DATASETS is set
// and MSCAL_GUI_DATASET_FLOWS=1 (minutes per dataset; run before a release, not on every commit).
// Each flow is led by the Workflow page's Next button, as a user would do it:
// - EuRoC: intrinsics -> camera-IMU adopted and exported; IMU noise explained as unsuitable (72 s), "not now".
// - TUM-VI: IMU noise on the static recording: suitable, run, validated, adopted.
// - KITTI 0119: intrinsics adopted; LiDAR-camera validation fails (documented single-shot effect): explained,
//   not adoptable, caution shown.
// - Hilti 2021: LiDAR-IMU validation fails (KI-4): explained, not adoptable, caution shown.
// Numbers are not asserted here beyond pass/fail of the validation; the dataset tests do that.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <fstream>

#include <QComboBox>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QTableWidget>

#include "gui.hpp"
#include "gui_test_util.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::gui {
namespace {

using ui_test::button;
using ui_test::on_modal;
using ui_test::open_tab;
using ui_test::wait_until;

fs::path datasets_root() {
  const char* root = std::getenv("MSCAL_DATASETS");
  const char* on = std::getenv("MSCAL_GUI_DATASET_FLOWS");
  return root && on && std::string(on) == "1" ? fs::path(root) : fs::path();
}

class DatasetFlow : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = datasets_root();
    if (root_.empty()) GTEST_SKIP() << "dataset GUI flows: set MSCAL_DATASETS and MSCAL_GUI_DATASET_FLOWS=1";
    base_ = fs::temp_directory_path() / ("mscal_gui_ds_" + new_id("t"));
    t0_ = std::chrono::steady_clock::now();
    app_ = std::make_unique<ui_test::App>();
  }
  void TearDown() override {
    if (w_) w_->close();
    w_.reset();
    app_.reset();  // after the window
    if (!base_.empty()) fs::remove_all(base_);
    if (!root_.empty()) {
      std::printf("[flow time] %.0f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count());
    }
  }
  // Workspace with these sensors and datasets (imported through the engine; the import dialog itself is
  // covered by the synthetic flow).
  void workspace(const std::vector<std::pair<std::string, model::SensorRole>>& sensors,
                 const std::vector<engine::DatasetImport>& imports) {
    auto e = Engine::create_workspace(base_ / "ws", "dataset flow", model::WorkspaceKind::Project).value();
    for (const auto& [name, role] : sensors) ASSERT_TRUE(e->add_sensor(name, role).ok());
    for (const auto& imp : imports) {
      auto d = e->import_dataset(imp);
      ASSERT_TRUE(d.ok()) << d.error().to_string();
    }
  }
  void open() {
    w_ = std::make_unique<MainWindow>();
    w_->resize(1400, 900);
    w_->show();
    ASSERT_TRUE(w_->open_workspace(QString::fromStdString((base_ / "ws").string())));
    wf_ = qobject_cast<WorkflowPage*>(open_tab(*w_, "Workflow"));
    next_ = wf_->findChild<QPushButton*>("next_button");
  }
  // Imports a recording folder through the dialog with its default stream bindings, as a user would.
  void import_dialog(const fs::path& path) {
    QWidget* setup = open_tab(*w_, "Sensors");
    auto* table = setup->findChildren<QTableWidget*>()[1];
    const int before = table->rowCount();
    on_modal([path](QWidget* m) {
      m->findChildren<QLineEdit*>()[0]->setText(QString::fromStdString(path.string()));
      button(m, "Inspect streams")->click();
      button(m, "Import")->click();
    });
    button(setup, "Import dataset…")->click();
    ASSERT_TRUE(wait_until([&] { return table->rowCount() > before; }, 600000)) << "import of " << path;
  }
  const engine::WorkflowStep* step(const std::string& kind) {
    open_tab(*w_, "Workflow");
    for (const auto& s : wf_->plan().steps) {
      if (s.kind == kind) return &s;
    }
    return nullptr;
  }
  QString next_text() {
    open_tab(*w_, "Workflow");
    return next_->text();
  }
  // Next "Create task…", optional edit of the prefilled form, Create task, then Open task and Run.
  void create_and_run(const std::function<void(QWidget*)>& edit, int run_ms) {
    ASSERT_EQ(next_text(), "Create task…");
    next_->click();
    QWidget* tasks = w_->tabs()->currentWidget();
    if (edit) edit(tasks);
    button(tasks, "Create task")->click();
    ASSERT_EQ(next_text(), "Open task");
    next_->click();
    QPushButton* run = button(tasks, "Run");
    run->click();
    ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, run_ms)) << "run did not finish";
  }
  // Next "Validate"; waits for the validation.
  void validate() {
    ASSERT_EQ(next_text(), "Validate");
    next_->click();
    auto* v = w_->tabs()->currentWidget()->findChild<QTableWidget*>("validations");
    const int before = v->rowCount();
    ASSERT_TRUE(wait_until([&] { return v->rowCount() > before || v->rowCount() >= 1; }, 600000));
  }
  void adopt() {
    ASSERT_EQ(next_text(), "Adopt…");
    bool enabled = false;
    on_modal([&](QWidget* m) {
      enabled = button(m, "Adopt")->isEnabled();
      qobject_cast<QDialog*>(m)->accept();
    });
    next_->click();
    EXPECT_TRUE(enabled);
  }
  const engine::ResultEvidence& view_result(const std::string& kind) {
    wf_->select_step(step(kind)->slot_key);
    button(wf_, "View result")->click();
    return w_->tabs()->currentWidget()->findChild<ResultView*>()->evidence();
  }
  // The newest validation cannot be adopted: the dialog says why and its Adopt button is disabled.
  void expect_not_adoptable() {
    QWidget* history = open_tab(*w_, "History");
    auto* v = history->findChild<QTableWidget*>("validations");
    ASSERT_GE(v->rowCount(), 1);
    v->selectRow(v->rowCount() - 1);
    bool enabled = true;
    on_modal([&](QWidget* m) {
      enabled = button(m, "Adopt")->isEnabled();
      qobject_cast<QDialog*>(m)->reject();
    });
    button(history, "Adopt selected validation…")->click();
    EXPECT_FALSE(enabled);
  }
  bool hint_contains(const engine::ResultEvidence& ev, const std::string& part) {
    for (const auto& h : ev.hints) {
      if (h.text.find(part) != std::string::npos) return true;
    }
    return false;
  }

  fs::path root_, base_;
  std::chrono::steady_clock::time_point t0_;
  std::unique_ptr<ui_test::App> app_;
  std::unique_ptr<MainWindow> w_;
  WorkflowPage* wf_ = nullptr;
  QPushButton* next_ = nullptr;
};

TEST_F(DatasetFlow, EurocIntrinsicsCameraImuAndUnsuitableImuNoise) {
  const fs::path e = root_ / "euroc" / "calibration_datasets";
  if (!fs::exists(e / "cam_april" / "april_6x6.yaml") || !fs::exists(e / "imu_april")) GTEST_SKIP() << "EuRoC calibration sets";
  workspace({{"cam0", model::SensorRole::Camera}, {"imu0", model::SensorRole::Imu}}, {});
  open();
  import_dialog(e / "cam_april");  // default bindings: cam0 -> cam0, imu0 -> imu0 (cam1 left unbound)
  import_dialog(e / "imu_april");
  const auto* noise = step("imu_noise");
  EXPECT_EQ(noise->label, "Needs suitable data");
  ASSERT_FALSE(noise->unsuitable.empty());
  EXPECT_NE(noise->unsuitable[0].find("needs 2.0 h or more"), std::string::npos) << noise->unsuitable[0];
  const Json april = targets::to_json(targets::load_kalibr_yaml(e / "cam_april" / "april_6x6.yaml").value());
  create_and_run([&](QWidget* tasks) { tasks->findChild<TargetEditor*>()->set_value(april); }, 600000);
  validate();
  adopt();
  EXPECT_EQ(step("camera_intrinsics")->label, "Adopted");
  // Camera-IMU: the target is copied from the camera's task; review the recording (target in view,
  // rotation per axis), Calibrate creates the task and runs it; validate, look at the result, adopt.
  ASSERT_EQ(next_text(), "Create task…");
  next_->click();
  QWidget* tasks = w_->tabs()->currentWidget();
  EXPECT_EQ(tasks->findChild<TargetEditor*>()->value().value("type", ""), "aprilgrid");
  bool review_enough = false;
  double review_weakest = 0;
  on_modal([&](QWidget* m) {
    auto* win = qobject_cast<CameraImuCaptureWindow*>(m);
    ASSERT_NE(win, nullptr);
    // A third of the frames, two neighbours at a time: the rotation is counted between neighbours, as the run does.
    for (std::size_t i = 0; i < win->session().frame_count(); ++i) if (i % 6 < 2) win->show_frame(i);
    review_enough = win->session().status().enough;
    review_weakest = win->session().status().excitation[0];
    if (const char* shots = std::getenv("MSCAL_SHOT_DIR")) {
      QApplication::processEvents();
      m->grab().save(QString::fromStdString((fs::path(shots) / "camera_imu_review_euroc.png").string()));
    }
    win->calibrate();
  });
  button(tasks, "Review recording…")->click();
  EXPECT_TRUE(review_enough);
  QPushButton* run = button(tasks, "Run");
  ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 900000)) << "run did not finish";
  validate();
  const auto& ev = view_result("camera_imu");
  EXPECT_EQ(ev.validation_outcome, "passed");
  {  // The window's weakest direction measures what the rotational_excitation check measures, before
     // solving, by the same functions but from a third of the pairs. Regression guard, not an acceptance tolerance.
    std::ifstream f(base_ / "ws" / "runs" / ev.run_id / "run.json");
    const Json run = Json::parse(f);
    const double run_weakest = run["diagnostics"]["excitation_rad_s"][0].get<double>();
    std::printf("[excitation] review %.3f rad/s, run %.3f rad/s (run kept %d of %d pose pairs)\n", review_weakest, run_weakest,
                run["diagnostics"].value("inliers", 0), run["diagnostics"].value("pairs", 0));
    EXPECT_NEAR(review_weakest, run_weakest, 0.15 * run_weakest);
  }
  bool corr = false;
  for (const auto& p : ev.plots) corr = corr || p.title == "Rate correlation against time shift";
  EXPECT_TRUE(corr);
  adopt();
  EXPECT_EQ(step("camera_imu")->label, "Adopted");
  // Export the camera-IMU result.
  const fs::path out = base_ / "export";
  wf_->select_step(step("camera_imu")->slot_key);
  on_modal([&](QWidget* m) {
    fs::create_directories(out);
    qobject_cast<QFileDialog*>(m)->setDirectory(QString::fromStdString(out.string()));
    on_modal([](QWidget* box) { qobject_cast<QDialog*>(box)->accept(); });
    static_cast<QDialog*>(m)->accept();
  });
  button(wf_, "Export…")->click();
  EXPECT_TRUE(fs::exists(out / "camera_imu.yaml"));
  // Only IMU noise is left; EuRoC cannot satisfy it. "Not now" ends the loop.
  ASSERT_EQ(next_text(), "Import data…");
  wf_->select_step(step("imu_noise")->slot_key);
  button(wf_, "Not now")->click();
  EXPECT_EQ(wf_->plan().next, -1);
  EXPECT_TRUE(step("imu_noise")->deferred);
}

TEST_F(DatasetFlow, TumViStaticImuNoise) {
  const fs::path npy = root_ / "tum_vi" / "raw" / "imu_static" / "dataset-calib-imu-static2.npy";
  if (!fs::exists(npy)) GTEST_SKIP() << "TUM-VI imu-static2";
  workspace({{"imu0", model::SensorRole::Imu}}, {});
  open();
  // Import the single-file recording through the dialog (the path a user picks with "File…").
  ASSERT_EQ(next_text(), "Import data…");
  on_modal([&](QWidget* m) {
    m->findChildren<QLineEdit*>()[0]->setText(QString::fromStdString(npy.string()));
    button(m, "Inspect streams")->click();
    button(m, "Import")->click();
  });
  next_->click();
  ASSERT_TRUE(wait_until([&] { return step("imu_noise")->state != engine::StepState::NeedsData; }, 600000)) << "import";
  const auto* noise = step("imu_noise");
  EXPECT_EQ(noise->state, engine::StepState::NoTask) << noise->summary;  // long enough
  EXPECT_TRUE(noise->unsuitable.empty());
  create_and_run(nullptr, 1800000);
  // The review window on the real recording: long enough and at rest (screenshot with MSCAL_SHOT_DIR).
  bool enough = false;
  on_modal([&](QWidget* m) {
    auto* win = qobject_cast<ImuCaptureWindow*>(m);
    ASSERT_NE(win, nullptr);
    win->show_position(win->session().length_s());
    enough = win->session().status().enough;
    if (const char* shots = std::getenv("MSCAL_SHOT_DIR")) {
      QApplication::processEvents();
      m->grab().save(QString::fromStdString((fs::path(shots) / "imu_review_tumvi.png").string()));
    }
    qobject_cast<QDialog*>(m)->reject();
  });
  button(open_tab(*w_, "Tasks"), "Review recording…")->click();
  EXPECT_TRUE(enough);
  validate();
  const auto& ev = view_result("imu_noise");
  EXPECT_EQ(ev.validation_outcome, "passed");
  EXPECT_TRUE(hint_contains(ev, "Recording length"));
  adopt();
  EXPECT_EQ(step("imu_noise")->label, "Adopted");
}

TEST_F(DatasetFlow, KittiLidarCameraFailedValidationIsExplained) {
  const fs::path drive = root_ / "kitti_raw" / "extracted" / "2011_09_26" / "2011_09_26_drive_0119_extract";
  if (!fs::exists(drive / "velodyne_points")) GTEST_SKIP() << "KITTI drive 0119";
  workspace({{"cam0", model::SensorRole::Camera}, {"velo", model::SensorRole::Lidar}}, {});
  open();
  import_dialog(drive);  // default bindings: image_00 -> cam0, velodyne_points -> velo
  const Json boards = {{"type", "checkerboard_set"}, {"square_size_m", 0.0995}};
  create_and_run([&](QWidget* tasks) { tasks->findChild<TargetEditor*>()->set_value(boards); }, 600000);
  validate();
  // Corrected expectation (validator 1.1, KI-5, 2026-10-29): the static scene is one distinct image;
  // its board views are one frame, so the intrinsics fail validation (explained) and cannot be adopted.
  EXPECT_EQ(step("camera_intrinsics")->label, "Validation failed");
  const auto& iev = view_result("camera_intrinsics");
  bool frames_explained = false;
  for (const auto& f : iev.failed_checks) frames_explained = frames_explained || f.advice.find("distinct images") != std::string::npos;
  EXPECT_TRUE(frames_explained);
  // KITTI's own K_00/D_00 as external intrinsics (the parameters dialog), then the LiDAR-camera task.
  QWidget* setup = open_tab(*w_, "Sensors");
  on_modal([&](QWidget* m) {
    for (auto* c : m->findChildren<QComboBox*>()) {
      if (c->findText("kitti_cam_to_cam") >= 0) c->setCurrentText("kitti_cam_to_cam");
      if (c->findText("lidar_imu") >= 0) c->setCurrentText("camera_intrinsics");
    }
    QApplication::processEvents();
    auto edits = m->findChildren<QLineEdit*>();
    edits[0]->setText(QString::fromStdString((drive.parent_path() / "calib_cam_to_cam.txt").string()));
    edits[1]->setText("00");
    qobject_cast<QDialog*>(m)->accept();
  });
  button(setup, "Import parameters…")->click();
  ASSERT_EQ(setup->findChildren<QTableWidget*>()[2]->rowCount(), 1);
  // LiDAR-camera with the external intrinsics: review the recording (boards posed in the searched
  // frames, the LiDAR drawn in); Calibrate creates the task and runs it.
  QWidget* tasks = open_tab(*w_, "Tasks");
  button(tasks, "New task")->click();
  QComboBox* algorithm = nullptr;  // changing it rebuilds the form's widgets: find first, then change
  for (auto* c : tasks->findChildren<QComboBox*>()) {
    if (c->findText("LiDAR–camera extrinsic (calibration boards)") >= 0) algorithm = c;
  }
  ASSERT_NE(algorithm, nullptr);
  algorithm->setCurrentIndex(algorithm->findText("LiDAR–camera extrinsic (calibration boards)"));
  QApplication::processEvents();
  for (auto* c : tasks->findChildren<QComboBox*>()) {
    if (c->count() > 1 && c->itemText(0) == "Active result") c->setCurrentIndex(1);  // external: KITTI K_00
  }
  tasks->findChild<TargetEditor*>()->set_value(boards);
  engine::LidarCameraCaptureStatus review;
  bool calibrated = false;
  on_modal([&](QWidget* m) {
    auto* win = qobject_cast<LidarCameraCaptureWindow*>(m);
    ASSERT_NE(win, nullptr);
    for (std::size_t i = 0; i < win->session().frame_count(); ++i) win->show_frame(i);
    review = win->session().status();
    win->show_frame(review.best_frame);
    auto* caution = m->findChild<QLabel*>("lidar_camera_caution");
    ASSERT_NE(caution, nullptr);
    EXPECT_TRUE(caution->text().contains("KI-2"));
    if (const char* shots = std::getenv("MSCAL_SHOT_DIR")) {
      QApplication::processEvents();
      m->grab().save(QString::fromStdString((fs::path(shots) / "lidar_camera_review_kitti.png").string()));
    }
    calibrated = button(m, "Calibrate")->isEnabled();
    if (calibrated) win->calibrate();
    else qobject_cast<QDialog*>(m)->reject();
  });
  button(tasks, "Review recording…")->click();
  std::printf("[review] frame %zu, %zu boards detected, %zu posed (needs %zu), diversity %.3f (needs %.2f), best any %zu, enough %d\n",
              review.best_frame, review.boards_detected, review.boards, review.required_boards, review.diversity,
              review.required_diversity, review.best_any_boards, review.enough ? 1 : 0);
  QPushButton* run = button(tasks, "Run");
  if (!calibrated) {
    button(tasks, "Create task")->click();
    ASSERT_EQ(next_text(), "Open task");
    next_->click();
    run->click();
  }
  ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 600000)) << "run did not finish";
  validate();
  const auto* lc = step("lidar_camera");
  EXPECT_EQ(lc->label, "Validation failed") << lc->summary;
  const auto& ev = view_result("lidar_camera");
  {  // The window picked the frame the run used, with the same boards detected.
    std::ifstream f(base_ / "ws" / "runs" / ev.run_id / "run.json");
    const Json d = Json::parse(f)["diagnostics"];
    std::printf("[run] frame %zu, %zu boards detected, %d with points, diversity %.3f\n", d["camera_frame"].get<std::size_t>(),
                d["boards_detected"].get<std::size_t>(), d.value("boards_with_points", 0), d.value("normal_diversity", 0.0));
    EXPECT_EQ(d["camera_frame"].get<std::size_t>(), review.best_frame);
    EXPECT_EQ(d["boards_detected"].get<std::size_t>(), review.boards_detected);
  }
  EXPECT_FALSE(ev.caution.empty());
  // With KITTI's K_00 (no longer mscal's single-image intrinsics) the distance scale passes; the run
  // still fails other checks (KI-2), each explained.
  ASSERT_FALSE(ev.failed_checks.empty());
  for (const auto& f : ev.failed_checks) EXPECT_FALSE(f.advice.empty()) << f.title;
  expect_not_adoptable();
  // The failed step does not trap the user: "not now" moves on.
  open_tab(*w_, "Workflow");
  wf_->select_step(step("lidar_camera")->slot_key);
  button(wf_, "Not now")->click();
  EXPECT_NE(wf_->plan().next, static_cast<int>(1));
}

TEST_F(DatasetFlow, HiltiLidarImuFailedValidationIsExplained) {
  const fs::path seq = root_ / "hilti_2021" / "converted" / "uzh_run2_10s_60s";
  if (!fs::exists(seq / "mav0" / "lidar0")) GTEST_SKIP() << "Hilti converted window";
  workspace({{"ouster", model::SensorRole::Lidar}, {"imu0", model::SensorRole::Imu}},
            {{seq, "euroc_asl", "uzh_run2", {{"lidar0", "ouster"}, {"imu0", "imu0"}}}});
  open();
  EXPECT_EQ(step("lidar_imu")->state, engine::StepState::NoTask);
  // Review the recording (scans from above, excitation bars, the KI-4 caution); Calibrate when the bars
  // meet their checks at the end of the replay, else create the task from the form.
  ASSERT_EQ(next_text(), "Create task…");
  next_->click();
  QWidget* tasks = w_->tabs()->currentWidget();
  engine::LidarImuCaptureStatus review;
  bool calibrated = false;
  on_modal([&](QWidget* m) {
    auto* win = qobject_cast<LidarImuCaptureWindow*>(m);
    ASSERT_NE(win, nullptr);
    for (std::size_t i = 0; i < win->session().scan_count(); i += 25) win->show_scan(i);
    win->show_scan(win->session().scan_count() - 1);
    review = win->session().status(win->session().scan_count() - 1);
    auto* caution = m->findChild<QLabel*>("lidar_imu_caution");
    ASSERT_NE(caution, nullptr);
    EXPECT_TRUE(caution->text().contains("KI-4"));
    if (const char* shots = std::getenv("MSCAL_SHOT_DIR")) {
      QApplication::processEvents();
      m->grab().save(QString::fromStdString((fs::path(shots) / "lidar_imu_review_hilti.png").string()));
    }
    calibrated = button(m, "Calibrate")->isEnabled();
    if (calibrated) win->calibrate();
    else qobject_cast<QDialog*>(m)->reject();
  });
  button(tasks, "Review recording…")->click();
  std::printf("[review] %zu scans, %zu pairs, weakest %.3f rad/s, angular acceleration %.3f rad/s^2, enough %d\n", review.scans,
              review.pairs, review.excitation[0], review.angular_acceleration[0], review.enough ? 1 : 0);
  QPushButton* run = button(tasks, "Run");
  if (calibrated) {
    ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 1800000)) << "run did not finish";
  } else {
    button(tasks, "Create task")->click();
    ASSERT_EQ(next_text(), "Open task");
    next_->click();
    run->click();
    ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 1800000)) << "run did not finish";
  }
  validate();
  const auto* li = step("lidar_imu");
  EXPECT_EQ(li->label, "Validation failed") << li->summary;
  const auto& ev = view_result("lidar_imu");
  {  // The window measures what the excitation checks measure: the angular acceleration from the same
     // samples; the rotation before odometry (all scan pairs, bias not removed). Regression guards.
    std::ifstream f(base_ / "ws" / "runs" / ev.run_id / "run.json");
    const Json d = Json::parse(f)["diagnostics"];
    const double rot = d["excitation_rad_s"][0].get<double>(), acc = d["angular_acceleration_excitation_rad_s2"][0].get<double>();
    std::printf("[excitation] review %.3f rad/s, run %.3f rad/s; angular acceleration review %.3f, run %.3f rad/s^2\n",
                review.excitation[0], rot, review.angular_acceleration[0], acc);
    EXPECT_NEAR(review.angular_acceleration[0], acc, 1e-6 * acc);
    EXPECT_NEAR(review.excitation[0], rot, 0.15 * rot);
  }
  EXPECT_NE(ev.caution.find("KI-4"), std::string::npos);
  bool trajectory = false;
  for (const auto& p : ev.plots) trajectory = trajectory || p.title == "LiDAR trajectory (top view)";
  EXPECT_TRUE(trajectory);
  EXPECT_FALSE(ev.failed_checks.empty());
  expect_not_adoptable();
}

}  // namespace
}  // namespace mscal::gui
