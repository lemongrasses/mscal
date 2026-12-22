// Drives the real Qt widgets (offscreen): select a task, click Run, wait for the poller,
// then Validate from the History page. Verifies GUI wiring, not algorithm quality.

#include <gtest/gtest.h>

#include <fstream>

#include <QApplication>
#include <QComboBox>
#include <QElapsedTimer>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenuBar>
#include <QMessageBox>
#include <QProgressBar>
#include <QSpinBox>
#include <QFileDialog>
#include <QDialog>
#include <QPushButton>
#include <QTabWidget>
#include <QTableWidget>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>

#include <opencv2/imgcodecs.hpp>

#include "build_info.hpp"
#include "gui.hpp"
#include "look.hpp"
#include "gui_test_util.hpp"
#include "lidar_imu_scene.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/targets/target.hpp"
#include "synthetic.hpp"

namespace mscal::gui {
namespace {

using ui_test::button;
using ui_test::on_modal;
using ui_test::open_tab;
using ui_test::wait_until;

TEST(Gui, RunAndValidateThroughWidgets) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);

  const fs::path root = fs::temp_directory_path() / ("mscal_gui_" + new_id("t"));
  const fs::path images = root / "images";
  fs::create_directories(images);
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  auto poses = testing::random_poses(24, 8 * 0.03, 5 * 0.03, 9);
  testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, K, {640, 480});  // corners reach the image edges (radial_coverage)
  for (std::size_t i = 0; i < poses.size(); ++i) {
    char f[32];
    std::snprintf(f, sizeof(f), "%04zu.png", i);
    cv::imwrite((images / f).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
  }
  {
    auto e = Engine::create_workspace(root / "ws", "gui test", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    engine::DatasetImport imp;
    imp.path = images;
    imp.reader = "image_folder";
    imp.bindings["images"] = "cam0";
    const auto d = e->import_dataset(imp).value();
    engine::TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.name = "gui task";
    spec.sensors = {"cam0"};
    spec.dataset_ids = {d.id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    ASSERT_TRUE(e->create_task(spec).ok());
  }  // release the workspace lock

  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));

  // Tasks page: the existing task is selected automatically; click Run.
  QWidget* tasks = open_tab(w, "Tasks");
  auto* list = tasks->findChild<QListWidget*>();
  ASSERT_NE(list, nullptr);
  ASSERT_EQ(list->count(), 1);
  EXPECT_EQ(list->currentRow(), 0);
  QPushButton* run = button(tasks, "Run");
  ASSERT_NE(run, nullptr);
  run->click();
  EXPECT_FALSE(run->isEnabled());  // one solver at a time
  ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 60000)) << "run did not finish";

  // History page: newest run succeeded; validate it.
  QWidget* history = open_tab(w, "History");
  auto* runs = history->findChild<QTableWidget*>("runs");
  auto* validations = history->findChild<QTableWidget*>("validations");
  ASSERT_NE(runs, nullptr);
  ASSERT_NE(validations, nullptr);
  ASSERT_EQ(runs->rowCount(), 1);
  EXPECT_EQ(runs->item(0, 1)->text(), "succeeded");
  QPushButton* validate = button(history, "Validate (acceptance)");
  ASSERT_NE(validate, nullptr);
  validate->click();
  ASSERT_TRUE(wait_until([&] { return validations->rowCount() == 1; }, 30000));
  auto* checks = history->findChild<QTableWidget*>("checks");
  ASSERT_NE(checks, nullptr);
  ASSERT_TRUE(wait_until([&] { return checks->rowCount() > 0; }, 5000));
  QString table;
  for (int r = 0; r < checks->rowCount(); ++r) {
    for (int c = 0; c < checks->columnCount(); ++c) table += (checks->item(r, c) ? checks->item(r, c)->text() : "") + " | ";
    table += "\n";
  }
  EXPECT_EQ(validations->item(0, 2)->text(), "passed") << table.toStdString();

  w.close();
  if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(root);
  else std::printf("kept %s\n", root.c_str());
}

TEST(Gui, AboutSaysWhichBuildItIs) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  MainWindow w;
  QAction* about = nullptr;
  for (auto* a : w.menuBar()->findChildren<QAction*>()) {
    if (a->text() == "About") about = a;
  }
  ASSERT_NE(about, nullptr);
  QString said;
  on_modal([&](QWidget* m) {
    if (auto* box = qobject_cast<QMessageBox*>(m)) said = box->text();
    m->close();
  });
  about->trigger();
  EXPECT_EQ(said.section('\n', 0, 0).toStdString(), version_line("mscal"));
}

// The Workflow page lists the rig's steps and its Next button leads through one calibration:
// create (prefilled task) -> run -> validate -> adopt, then on to the next open step.
TEST(Gui, WorkflowPageLeadsThroughACalibration) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  const fs::path root = fs::temp_directory_path() / ("mscal_gui_wf_" + new_id("t"));
  const fs::path images = root / "board";
  fs::create_directories(images);
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  auto poses = testing::random_poses(24, 8 * 0.03, 5 * 0.03, 9);
  testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, K, {640, 480});  // corners reach the image edges (radial_coverage)
  for (std::size_t i = 0; i < poses.size(); ++i) {
    char f[32];
    std::snprintf(f, sizeof(f), "%04zu.png", i);
    cv::imwrite((images / f).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
  }
  {
    auto e = Engine::create_workspace(root / "ws", "rig", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("imu0", model::SensorRole::Imu).ok());
    engine::DatasetImport imp;
    imp.path = images;
    imp.reader = "image_folder";
    imp.name = "board";
    imp.bindings["images"] = "cam0";
    ASSERT_TRUE(e->import_dataset(imp).ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
  auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
  ASSERT_NE(wf, nullptr);
  EXPECT_EQ(w.tabs()->currentIndex(), 0);  // the first page
  auto* next = wf->findChild<QPushButton*>("next_button");
  ASSERT_NE(next, nullptr);
  // cam0 intrinsics (data, no task), imu0 noise (no data), camera-IMU (waits for intrinsics).
  ASSERT_EQ(wf->plan().steps.size(), 3u);
  EXPECT_EQ(wf->plan().next, 0);
  EXPECT_EQ(wf->plan().steps[2].state, engine::StepState::WaitingForUpstream);
  EXPECT_EQ(next->text(), "Create task…");

  // Create: the Tasks page holds a prefilled new task, kept across a tab switch.
  next->click();
  QWidget* tasks = w.tabs()->currentWidget();
  EXPECT_TRUE(w.tabs()->tabText(w.tabs()->currentIndex()).startsWith("Tasks"));
  auto name_field = [&] { return tasks->findChild<QLineEdit*>("task_name")->text(); };
  EXPECT_EQ(name_field(), "cam0 camera intrinsics");
  QStringList combos;
  for (auto* c : tasks->findChildren<QComboBox*>()) combos << c->currentText();
  EXPECT_TRUE(combos.contains("cam0")) << combos.join(",").toStdString();
  EXPECT_TRUE(combos.contains("board")) << combos.join(",").toStdString();
  open_tab(w, "Workflow");
  open_tab(w, "Tasks");
  EXPECT_EQ(name_field(), "cam0 camera intrinsics");
  QPushButton* create = button(tasks, "Create task");
  ASSERT_NE(create, nullptr);
  // One main button at a time, and it is the next step: create, run, then none here.
  const auto role = [](QPushButton* b) { return b->property("role").toString(); };
  EXPECT_EQ(role(create), "main");
  EXPECT_NE(role(button(tasks, "Run")), "main");
  create->click();

  // Run: Open task, then Run there.
  open_tab(w, "Workflow");
  EXPECT_EQ(wf->plan().steps[0].state, engine::StepState::NotRun);
  EXPECT_EQ(next->text(), "Open task");
  next->click();
  QPushButton* run = button(tasks, "Run");
  ASSERT_NE(run, nullptr);
  EXPECT_EQ(role(run), "main");
  EXPECT_NE(role(create), "main");
  run->click();
  ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 60000)) << "run did not finish";
  EXPECT_NE(role(run), "main");

  // Validate: done from the Next button (History page, acceptance validation).
  open_tab(w, "Workflow");
  EXPECT_EQ(wf->plan().steps[0].state, engine::StepState::NeedsValidation);
  EXPECT_EQ(next->text(), "Validate");
  next->click();
  auto* validations = w.tabs()->currentWidget()->findChild<QTableWidget*>("validations");
  ASSERT_NE(validations, nullptr);
  ASSERT_TRUE(wait_until([&] { return validations->rowCount() == 1; }, 30000));

  // Adopt: the dialog shows the proposed values; accept it.
  open_tab(w, "Workflow");
  EXPECT_EQ(wf->plan().steps[0].state, engine::StepState::ReadyToAdopt);
  EXPECT_EQ(next->text(), "Adopt…");
  bool dialog_seen = false;
  on_modal([&](QWidget* m) {
    dialog_seen = qobject_cast<AdoptDialog*>(m) != nullptr;
    EXPECT_EQ(role(button(m, "Adopt")), "main");
    qobject_cast<QDialog*>(m)->accept();
  });
  next->click();
  EXPECT_TRUE(dialog_seen);

  // Done; the camera-IMU step no longer waits but needs data, and the next step asks for data.
  open_tab(w, "Workflow");
  EXPECT_EQ(wf->plan().steps[0].state, engine::StepState::Active);
  EXPECT_EQ(wf->plan().steps[2].state, engine::StepState::NeedsData);
  EXPECT_EQ(next->text(), "Import data…");

  // View result: History opens on the Result tab with the intrinsics viewer (plots, views, hints).
  wf->select_step(wf->plan().steps[0].slot_key);
  button(wf, "View result")->click();
  auto* result = w.tabs()->currentWidget()->findChild<ResultView*>();
  ASSERT_NE(result, nullptr);
  EXPECT_TRUE(result->isVisible());
  EXPECT_EQ(result->evidence().kind, "camera_intrinsics");
  EXPECT_GE(result->evidence().plots.size(), 3u);
  EXPECT_FALSE(result->evidence().views.empty());
  EXPECT_NE(result->findChild<PlotWidget*>(), nullptr);
  w.close();
  if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(root);
}

// An Active LiDAR-camera result never reads as plainly done: Workflow state, header and Status row all
// say the accuracy is not formally accepted (hand-built adopted run; the owner's KI-2/3 constraint).
TEST(Gui, AdoptedLidarResultShowsCaution) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  const fs::path root = fs::temp_directory_path() / ("mscal_gui_caution_" + new_id("t"));
  {
    auto e = Engine::create_workspace(root, "lidar rig", model::WorkspaceKind::Project).value();
    const auto cam = e->add_sensor("cam0", model::SensorRole::Camera).value().id;
    const auto velo = e->add_sensor("velo", model::SensorRole::Lidar).value().id;
    auto& st = e->store();
    model::Run r;
    r.id = new_id("run");
    r.kind = "lidar_camera";
    r.algorithm_id = "lidar_camera.target_planes";
    r.sensors = {cam, velo};
    r.status = model::RunStatus::Succeeded;
    ASSERT_TRUE(st.begin_run(r).ok());
    r = st.seal_run(r).value();
    model::Validation v;
    v.run_id = r.id;
    v.mode = model::ValidationMode::Acceptance;
    v.outcome = model::Outcome::Passed;
    v = st.add_validation(v).value();
    model::AdoptionEvent ev;
    ev.type = "adopt";
    ev.slot_key = model::slot_key(r.kind, r.sensors);
    ev.run_id = r.id;
    ev.validation_id = v.id;
    ASSERT_TRUE(st.append_event(ev).ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString(root.string())));
  auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
  ASSERT_NE(wf, nullptr);
  QStringList states;
  auto* steps = wf->findChild<QTreeWidget*>("steps");
  for (QTreeWidgetItemIterator it(steps); *it; ++it) states << (*it)->text(2);
  EXPECT_TRUE(states.contains("✓ Adopted as candidate — accuracy not formally accepted")) << states.join(" | ").toStdString();
  bool header = false;
  for (auto* l : wf->findChildren<QLabel*>()) header = header || l->text().contains("1 without formal accuracy acceptance");
  EXPECT_TRUE(header);
  auto* status = open_tab(w, "Status");
  auto* table = status->findChild<QTableWidget*>();
  ASSERT_TRUE(table && table->rowCount() == 1);
  EXPECT_EQ(table->item(0, 4)->text(), "Adopted as candidate — accuracy not formally accepted");
  w.close();
  fs::remove_all(root);
}

// A LiDAR-IMU task (no target, LiDAR + IMU sensor slots) runs and validates through the widgets.
// Short sparse recording: the run must succeed and the validation report its checks; the outcome
// itself is not asserted (16 beams over 8 s do not pin the lever arm).
TEST(Gui, LidarImuTaskRunsThroughWidgets) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  const fs::path root = fs::temp_directory_path() / ("mscal_gui_li_" + new_id("t"));
  testing::LidarImuScene scene;
  scene.duration_s = 8;
  scene.write(root / "seq", 5);
  {
    auto e = Engine::create_workspace(root / "ws", "gui lidar imu", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("ouster", model::SensorRole::Lidar).ok());
    ASSERT_TRUE(e->add_sensor("imu", model::SensorRole::Imu).ok());
    engine::DatasetImport imp;
    imp.path = root / "seq";
    imp.reader = "euroc_asl";
    imp.bindings["lidar0"] = "ouster";
    imp.bindings["imu0"] = "imu";
    const auto d = e->import_dataset(imp);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    engine::TaskSpec spec;
    spec.kind = "lidar_imu";
    spec.name = "lidar imu";
    spec.sensors = {"ouster", "imu"};
    spec.dataset_ids = {d.value().id};
    ASSERT_TRUE(e->create_task(spec).ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
  QWidget* tasks = open_tab(w, "Tasks");
  // Sensor slots follow the algorithm: a LiDAR and an IMU combo with the task's sensors.
  QStringList chosen;
  for (auto* c : tasks->findChildren<QComboBox*>()) chosen << c->currentText();
  EXPECT_TRUE(chosen.contains("ouster")) << chosen.join(",").toStdString();
  EXPECT_TRUE(chosen.contains("imu")) << chosen.join(",").toStdString();
  QPushButton* run = button(tasks, "Run");
  ASSERT_NE(run, nullptr);
  run->click();
  ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 120000)) << "run did not finish";
  QWidget* history = open_tab(w, "History");
  auto* runs = history->findChild<QTableWidget*>("runs");
  ASSERT_NE(runs, nullptr);
  ASSERT_EQ(runs->rowCount(), 1);
  EXPECT_EQ(runs->item(0, 1)->text(), "succeeded");
  QPushButton* validate = button(history, "Validate (acceptance)");
  ASSERT_NE(validate, nullptr);
  validate->click();
  auto* validations = history->findChild<QTableWidget*>("validations");
  ASSERT_TRUE(wait_until([&] { return validations->rowCount() == 1; }, 30000));
  auto* checks = history->findChild<QTableWidget*>("checks");
  ASSERT_TRUE(wait_until([&] { return checks->rowCount() >= 13; }, 5000));  // every lidar_imu check listed
  w.close();
  if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(root);
}

// Capture window (ADR-0006) over rendered frames: auto-accept fills the coverage bars, Calibrate creates a
// camera_intrinsics task over exactly the accepted frames. MSCAL_GUI_SHOT=<dir> saves screenshots.
TEST(Gui, CaptureWindowAcceptsAndCalibrates) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  put_on_look();
  const fs::path root = fs::temp_directory_path() / ("mscal_gui_cap_" + new_id("t"));
  fs::create_directories(root / "images");
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  auto poses = testing::random_poses(40, 8 * 0.03, 5 * 0.03, 21);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    poses[i].tvec += cv::Vec3d(0.3 * (static_cast<double>(i % 5) - 2.0) / 2.0, 0.18 * (static_cast<double>((i / 5) % 3) - 1.0),
                               0.25 * static_cast<double>((i / 15) % 3));
    char f[32];
    std::snprintf(f, sizeof(f), "%04zu.png", i);
    cv::imwrite((root / "images" / f).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
  }
  auto e = Engine::create_workspace(root / "ws", "gui capture", model::WorkspaceKind::Project).value();
  ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
  engine::DatasetImport imp;
  imp.path = root / "images";
  imp.reader = "image_folder";
  imp.bindings["images"] = "cam0";
  const auto d = e->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  std::string cam;
  for (const auto& sn : e->store().workspace().sensors) cam = sn.id;
  const Json target = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  auto session = engine::CaptureSession::open(*e, d.value().id, "", target);
  ASSERT_TRUE(session.ok()) << session.error().to_string();
  CaptureWindow w(*e, std::move(session).value(), cam, {{"camera_model", "pinhole-radtan"}, {"target", target}});
  w.show();
  QPushButton* calibrate = button(&w, "Calibrate");
  ASSERT_NE(calibrate, nullptr);
  EXPECT_FALSE(calibrate->isEnabled());  // at most frame 0 accepted so far (needs 10)
  const char* shots = std::getenv("MSCAL_GUI_SHOT");
  for (int i = 0; i < 39; ++i) {
    w.step();
    if (shots && i == 12) w.grab().save(QString::fromStdString((fs::path(shots) / "capture_mid.png").string()));
  }
  if (shots) w.grab().save(QString::fromStdString((fs::path(shots) / "capture_end.png").string()));
  const auto cov = w.session().coverage();
  EXPECT_GE(cov.accepted, 10u);
  EXPECT_GT(cov.x, 0.3);
  EXPECT_TRUE(calibrate->isEnabled());
  auto bars = w.findChildren<QProgressBar*>();
  ASSERT_EQ(bars.size(), 5);  // X, Y, Size, Skew, radial reach
  int filled = 0;
  for (auto* b : bars) filled += b->objectName() != "radial_reach" && b->value() > 0 ? 1 : 0;
  EXPECT_GE(filled, 3);
  // Radial reach (KI-7): the bar and text follow the session; these frames stop short of the lit corners.
  auto* reach = w.findChild<QProgressBar*>("radial_reach");
  auto* reach_text = w.findChild<QLabel*>("radial_reach_text");
  auto* area = w.findChild<QSpinBox*>("area_of_use");
  ASSERT_TRUE(reach && reach_text && area);
  // Orange until the check would pass; a pass with a caution never looks like one without; the mark is where the check's limit is.
  const auto drawn = [&](Bar::State state) {
    const auto now = w.session().radial_reach();
    const auto* b = static_cast<Bar*>(reach);
    EXPECT_EQ(static_cast<int>(b->state()), static_cast<int>(state));
    EXPECT_NEAR(b->limit_at(), (now.area_px - now.cell_px) / now.area_px, 1e-9);
  };
  drawn(Bar::State::Open);
  const auto r = w.session().radial_reach();
  ASSERT_EQ(r.state, engine::RadialReach::State::Short) << engine::to_string(r.state);
  EXPECT_EQ(reach->text().toStdString(), QString("%1 of %2 px").arg(r.supported_px, 0, 'f', 0).arg(r.area_px, 0, 'f', 0).toStdString());
  EXPECT_TRUE(reach_text->text().contains("radial_coverage will fail")) << reach_text->text().toStdString();
  EXPECT_TRUE(reach_text->text().contains("Estimate before calibration")) << reach_text->text().toStdString();
  // An area that ends inside the data: nothing is extrapolated.
  area->setValue(static_cast<int>(r.supported_px));
  EXPECT_EQ(w.session().radial_reach().state, engine::RadialReach::State::Reached);
  drawn(Bar::State::Met);
  if (shots) w.grab().save(QString::fromStdString((fs::path(shots) / "capture_reach_full.png").string()));
  // A declared area just beyond the data: passes, but the extrapolated band is named.
  const int declared = static_cast<int>(r.supported_px + 0.5 * r.cell_px);
  area->setValue(declared);
  EXPECT_EQ(w.session().radial_reach().state, engine::RadialReach::State::Tolerated);
  drawn(Bar::State::Caution);
  EXPECT_TRUE(reach_text->text().contains("radial_coverage will pass")) << reach_text->text().toStdString();
  EXPECT_TRUE(reach_text->text().contains("extrapolated")) << reach_text->text().toStdString();
  if (shots) w.grab().save(QString::fromStdString((fs::path(shots) / "capture_reach_declared.png").string()));
  const std::size_t accepted = cov.accepted;
  w.calibrate();
  ASSERT_FALSE(w.created_task().empty());
  const auto task = e->store().task(w.created_task()).value();
  EXPECT_EQ(task.kind, "camera_intrinsics");
  EXPECT_EQ(task.settings["frames"].size(), accepted);
  // The declared area of use becomes the task's radial_coverage threshold.
  EXPECT_EQ(task.acceptance.thresholds.value("radial_coverage", 0.0), static_cast<double>(declared));
  // Reviewed: opens at a used picture with nothing taken by itself, says what shows no board any more, and keeps what
  // the task had, here the area, the name and a setting.
  engine::TaskSpec edited;
  edited.name = "by hand", edited.kind = task.kind, edited.sensors = task.sensors, edited.dataset_ids = task.dataset_ids;
  edited.settings = task.settings, edited.thresholds = task.acceptance.thresholds;
  edited.settings["outlier_factor"] = 4.0;
  edited.settings["selection"]["rule"]["min_corners"] = 54;  // the whole board: every picture still has it
  const auto base = e->create_task(edited).value();
  auto review = CaptureWindow::review(*e, base.id, Json::object(), nullptr);
  ASSERT_NE(review, nullptr);
  EXPECT_EQ(review->session().accepted().size(), accepted);
  EXPECT_EQ(review->findChild<QSpinBox*>("area_of_use")->value(), declared);
  for (int i = 0; i < 5; ++i) review->step_shown(1);
  EXPECT_EQ(review->session().accepted().size(), accepted);
  EXPECT_FALSE(review->findChild<QLabel*>("review_hint")->text().contains("no board now"));
  if (shots) review->grab().save(QString::fromStdString((fs::path(shots) / "review.png").string()));
  review->reject_current();
  review->calibrate();
  const auto again = e->store().task(review->created_task()).value();
  EXPECT_EQ(again.name, "by hand (changed)");
  EXPECT_EQ(again.settings["outlier_factor"], 4.0);
  EXPECT_EQ(again.settings["frames"].size(), accepted - 1);
  EXPECT_EQ(again.settings["selection"]["based_on"], base.id);
  EXPECT_EQ(again.acceptance.thresholds, base.acceptance.thresholds);
  edited.settings["selection"]["rule"]["min_corners"] = 55;
  auto none = CaptureWindow::review(*e, e->create_task(edited).value().id, Json::object(), nullptr);
  ASSERT_NE(none, nullptr);
  EXPECT_TRUE(none->findChild<QLabel*>("review_hint")->text().contains(QString("%1 pictures of the earlier choice show no board now").arg(accepted)))
      << none->findChild<QLabel*>("review_hint")->text().toStdString();
  EXPECT_FALSE(button(none.get(), "Calculate again")->isEnabled());
  if (shots) none->grab().save(QString::fromStdString((fs::path(shots) / "review_lost.png").string()));
  review.reset(), none.reset();
  e.reset();
  if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(root);
}

// Manual visual check only (skipped unless MSCAL_DATASETS and MSCAL_GUI_SHOT are set): the capture
// window on EuRoC cam_april, screenshots after scrubbing.
TEST(Gui, CaptureWindowEurocScreenshot) {
  const char* root = std::getenv("MSCAL_DATASETS");
  const char* shots = std::getenv("MSCAL_GUI_SHOT");
  const fs::path cam = fs::path(root ? root : "") / "euroc" / "calibration_datasets" / "cam_april";
  if (!root || !shots || !fs::exists(cam / "april_6x6.yaml")) GTEST_SKIP() << "manual: MSCAL_DATASETS and MSCAL_GUI_SHOT";
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  const fs::path ws = fs::temp_directory_path() / ("mscal_gui_euroc_" + new_id("t"));
  auto e = Engine::create_workspace(ws, "euroc capture", model::WorkspaceKind::Project).value();
  ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
  engine::DatasetImport imp;
  imp.path = cam;
  imp.reader = "euroc_asl";
  imp.bindings["cam0"] = "cam0";
  const auto d = e->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  const Json target = targets::to_json(targets::load_kalibr_yaml(cam / "april_6x6.yaml").value());
  auto session = engine::CaptureSession::open(*e, d.value().id, "cam0", target);
  ASSERT_TRUE(session.ok()) << session.error().to_string();
  CaptureWindow w(*e, std::move(session).value(), e->store().workspace().sensors.front().id,
                  {{"camera_model", "pinhole-radtan"}, {"target", target}});
  w.show();
  for (std::size_t i = 0; i < 600; i += 5) w.show_frame(i);
  w.grab().save(QString::fromStdString((fs::path(shots) / "capture_euroc_600.png").string()));
  w.show_frame(603);  // between accepted frames: shows a detected-not-accepted state
  w.grab().save(QString::fromStdString((fs::path(shots) / "capture_euroc_603.png").string()));
  e.reset();
  fs::remove_all(ws);
}

// Run the visible flow once to make the user guide (skipped unless MSCAL_GUIDE_DIR is set), led by the
// Workflow page: Next "Create task…" (prefilled) -> Capture frames… -> Calibrate -> run -> Next "Validate"
// -> Next "Adopt…" -> View result -> Export, every step through the real widgets, one screenshot (JPEG)
// per step. The rig is cam0 (with data) and imu0 (no data yet), so the stages and dependencies show.
// Data: EuRoC cam_april when MSCAL_DATASETS is set and MSCAL_GUIDE_SYNTHETIC is not (screenshots then
// contain EuRoC frames: keep them out of the repository), else rendered checkerboard frames (docs/guide).
TEST(Gui, GuideFirstCalibration) {
  const char* root = std::getenv("MSCAL_DATASETS");
  const char* guide = std::getenv("MSCAL_GUIDE_DIR");
  if (!guide) GTEST_SKIP() << "guide: MSCAL_GUIDE_DIR";
  const fs::path cam = fs::path(root ? root : "") / "euroc" / "calibration_datasets" / "cam_april";
  const bool euroc = root && !std::getenv("MSCAL_GUIDE_SYNTHETIC") && fs::exists(cam / "april_6x6.yaml");
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  const fs::path out(guide);
  fs::create_directories(out);
  const fs::path ws = fs::temp_directory_path() / ("mscal_guide_" + new_id("t"));
  const fs::path rendered = ws.string() + "_images";
  if (!euroc) {  // 240 rendered frames: the board swept over the image, near and far, tilted
    fs::create_directories(rendered);
    const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
    auto poses = testing::random_poses(240, 8 * 0.03, 5 * 0.03, 5);
    for (std::size_t i = 0; i < poses.size(); ++i) {
      poses[i].tvec += cv::Vec3d(0.3 * (static_cast<double>(i % 5) - 2.0) / 2.0, 0.18 * (static_cast<double>((i / 5) % 3) - 1.0),
                                 0.25 * static_cast<double>((i / 15) % 3));
      char f[32];
      std::snprintf(f, sizeof(f), "%04zu.png", i);
      cv::imwrite((rendered / f).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
    }
  }
  {
    auto e = Engine::create_workspace(ws, "my rig", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("imu0", model::SensorRole::Imu).ok());
    engine::DatasetImport imp;
    imp.path = euroc ? cam : rendered;
    imp.reader = euroc ? "euroc_asl" : "image_folder";
    imp.bindings[euroc ? "cam0" : "images"] = "cam0";
    imp.name = euroc ? "cam_april" : "board_sweep";
    const auto d = e->import_dataset(imp);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
  }
  const auto shot = [&](QWidget* wdg, const char* file) {
    QApplication::processEvents();
    wdg->grab().save(QString::fromStdString((out / file).string()), "JPG", 85);
    std::printf("saved %s\n", file);
  };
  setenv("USER", "operator", 1);  // the adoption records the user name; keep the local one off screen
  MainWindow w;
  w.resize(1400, 900);
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString(ws.string())));
  auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
  ASSERT_NE(wf, nullptr);
  auto* next = wf->findChild<QPushButton*>("next_button");
  shot(&w, "01_workflow_start.jpg");
  open_tab(w, "Sensors");
  shot(&w, "02_sensors_datasets.jpg");
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Create task…");
  next->click();  // the Tasks page with a new, prefilled task
  QWidget* tasks = w.tabs()->currentWidget();
  if (euroc) {  // what "Load Kalibr YAML…" does with april_6x6.yaml
    tasks->findChild<TargetEditor*>()->set_value(targets::to_json(targets::load_kalibr_yaml(cam / "april_6x6.yaml").value()));
  }
  shot(&w, "03_task_prefilled.jpg");
  // Capture window: scrub the recording (every 5th frame) with auto-accept, then Calibrate.
  on_modal([&](QWidget* m) {
    auto* cw = qobject_cast<CaptureWindow*>(m);
    ASSERT_NE(cw, nullptr);
    cw->resize(1300, 760);
    cw->show_frame(0);
    shot(cw, "04_capture_start.jpg");
    const std::size_t n = cw->session().frame_count(), stride = euroc ? 5 : 1;
    for (std::size_t i = 0; i < n / 2; i += stride) cw->show_frame(i);
    shot(cw, "05_capture_scrubbing.jpg");
    for (std::size_t i = n / 2; i < n; i += stride) cw->show_frame(i);
    const bool was = true;  // show the last accepted frame (auto-accept off while jumping back)
    cw->set_auto_accept(false);
    cw->show_frame(cw->session().accepted().back());
    cw->set_auto_accept(was);
    shot(cw, "06_capture_ready.jpg");
    cw->calibrate();
  });
  QPushButton* capture = button(tasks, "Capture frames…");
  ASSERT_NE(capture, nullptr);
  capture->click();  // returns after Calibrate; the task page then runs the new task
  QPushButton* run = button(tasks, "Run");
  ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, 600000)) << "run did not finish";
  shot(&w, "07_run_finished.jpg");
  // Back on the Workflow page: Next validates (History page, checks shown).
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Validate");
  shot(&w, "08_workflow_validate.jpg");
  next->click();
  QWidget* history = w.tabs()->currentWidget();
  auto* validations = history->findChild<QTableWidget*>("validations");
  ASSERT_TRUE(wait_until([&] { return validations->rowCount() >= 1; }, 60000));
  QApplication::processEvents();
  shot(&w, "09_validation.jpg");
  // Next adopts: the dialog shows the proposed values.
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Adopt…");
  on_modal([&](QWidget* m) {
    shot(m, "10_adopt_dialog.jpg");
    qobject_cast<QDialog*>(m)->accept();
  });
  next->click();
  open_tab(w, "Workflow");
  wf->select_step(wf->plan().steps[0].slot_key);
  shot(&w, "11_workflow_done.jpg");
  // View result: the intrinsics viewer (whole scrollable content).
  button(wf, "View result")->click();
  auto* result = w.tabs()->currentWidget()->findChild<ResultView*>();
  ASSERT_NE(result, nullptr);
  shot(&w, "12_result_top.jpg");
  QWidget* content = result->findChild<QScrollArea*>()->widget();
  content->resize(1360, content->sizeHint().height());
  shot(content, "13_result_full.jpg");
  // Export the Active result from the Workflow page: choose the folder, confirm.
  open_tab(w, "Workflow");  // the camera intrinsics step stays selected
  const fs::path exp = ws.string() + "_export";  // outside the guide folder: no machine-local path on screen
  on_modal([&](QWidget* m) {
    auto* fd = qobject_cast<QFileDialog*>(m);
    ASSERT_NE(fd, nullptr);
    fs::create_directories(exp);
    fd->setDirectory(QString::fromStdString(exp.string()));  // directory mode returns the current folder
    on_modal([&](QWidget* box) {
      shot(box, "14_export_done.jpg");
      qobject_cast<QDialog*>(box)->accept();
    });
    static_cast<QDialog*>(fd)->accept();
  });
  button(wf, "Export…")->click();
  for (const auto& f : fs::directory_iterator(exp)) std::printf("exported %s\n", f.path().filename().c_str());
  w.close();
  fs::remove_all(ws);
  fs::remove_all(rendered);
  fs::remove_all(exp);
}

// Visual check (skipped unless MSCAL_SHOT_WORKSPACE and MSCAL_SHOT_DIR are set): opens a copy-free view
// of an existing workspace and saves one PNG per tab. Screenshots of non-redistributable datasets stay local.
TEST(Gui, ScreenshotWorkspaceTabs) {
  const char* ws = std::getenv("MSCAL_SHOT_WORKSPACE");
  const char* out = std::getenv("MSCAL_SHOT_DIR");
  if (!ws || !out) GTEST_SKIP() << "visual check: MSCAL_SHOT_WORKSPACE, MSCAL_SHOT_DIR";
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  fs::create_directories(out);
  MainWindow w;
  w.resize(1400, 900);
  w.show();
  ASSERT_TRUE(w.open_workspace(ws));
  for (int i = 0; i < w.tabs()->count(); ++i) {
    w.tabs()->setCurrentIndex(i);
    QApplication::processEvents();
    const QString file = QString("%1/tab%2_%3.png").arg(out).arg(i).arg(w.tabs()->tabText(i).section(' ', 0, 0).toLower());
    w.grab().save(file);
    std::printf("saved %s\n", file.toStdString().c_str());
  }
  // The Result view of every run (whole scrollable content).
  QWidget* history = open_tab(w, "History");
  auto* runs = history->findChild<QTableWidget*>("runs");
  auto* result = history->findChild<ResultView*>();
  for (int r = 0; runs && result && r < runs->rowCount(); ++r) {
    runs->selectRow(r);
    QApplication::processEvents();
    QWidget* content = result->findChild<QScrollArea*>()->widget();
    content->resize(1360, content->sizeHint().height());
    QApplication::processEvents();
    const QString file = QString("%1/result_%2_%3.png").arg(out).arg(r).arg(runs->item(r, 4)->text().section('.', 0, 0));
    content->grab().save(file);
    std::printf("saved %s\n", file.toStdString().c_str());
  }
  w.close();
}

// A raw Bayer recording is shown in colour, an ordinary image as it is, and a file that does not match its stream's
// stated format not at all.
TEST(Gui, DatasetImagesAreShownByTheirPixelFormat) {
  const fs::path dir = fs::temp_directory_path() / ("mscal_gui_fmt_" + new_id("t"));
  fs::create_directories(dir / "cam0" / "data");
  cv::Mat raw(16, 20, CV_16UC1);  // rggb, 12 bit, colour R 220 G 60 B 20
  for (int y = 0; y < raw.rows; ++y) {
    for (int x = 0; x < raw.cols; ++x) raw.at<std::uint16_t>(y, x) = static_cast<std::uint16_t>((y % 2 + x % 2 == 0 ? 220 : y % 2 + x % 2 == 1 ? 60 : 20) << 4);
  }
  const fs::path f = dir / "cam0" / "data" / "1.png";
  cv::imwrite(f.string(), raw);
  std::ofstream(dir / "cam0" / "sensor.yaml") << "pixel_format: bayer_rggb12\n";
  EXPECT_EQ(gui::load_dataset_image(f.string()).pixelColor(8, 8), QColor(220, 60, 20));
  std::ofstream(dir / "cam0" / "sensor.yaml") << "pixel_format: bayer_rggb8\n";
  EXPECT_TRUE(gui::load_dataset_image(f.string()).isNull());
  std::ofstream(dir / "cam0" / "sensor.yaml") << "sensor_type: camera\n";
  cv::imwrite(f.string(), cv::Mat(16, 20, CV_8UC3, cv::Scalar(10, 20, 30)));
  EXPECT_EQ(gui::load_dataset_image(f.string()).pixelColor(8, 8), QColor(30, 20, 10));
  fs::remove_all(dir);
}

TEST(Gui, TargetEditorRoundTrips) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  TargetEditor ed;
  // Board set (KITTI-style): shown and saved unchanged.
  const Json set = {{"type", "checkerboard_set"}, {"square_size_m", 0.0995}, {"min_corners", 12}};
  ed.set_value(set);
  EXPECT_EQ(ed.value(), set);
  EXPECT_TRUE(targets::from_json(ed.value()).ok());
  // AprilGrid fields without a widget survive a save.
  const Json grid = {{"type", "aprilgrid"}, {"tag_rows", 6}, {"tag_cols", 6}, {"tag_size_m", 0.088}, {"tag_spacing", 0.3},
                     {"tag_border_bits", 2}, {"separate_corners", 1}, {"subpix_window", 3}};
  ed.set_value(grid);
  const Json v = ed.value();
  EXPECT_EQ(v["separate_corners"], 1);
  EXPECT_EQ(v["subpix_window"], 3);
  EXPECT_EQ(v["tag_border_bits"], 2);
  // How the board is printed: shown, stated by choosing it, and only then no longer marked as the program's.
  auto* corners = ed.findChild<QComboBox*>("target_corners");
  ASSERT_NE(corners, nullptr);
  EXPECT_EQ(corners->currentData().toInt(), 1);
  Json decided = grid;
  decided["print_decided"] = {"tag_border_bits", "separate_corners"};
  ed.set_value(decided);
  EXPECT_EQ(ed.value()["print_decided"], decided["print_decided"]);
  corners->setCurrentIndex(corners->findData(0));
  EXPECT_EQ(ed.value()["separate_corners"], 0);
  EXPECT_EQ(ed.value()["print_decided"], Json::array({"tag_border_bits"}));
  corners->setCurrentIndex(corners->findData(-1));
  EXPECT_EQ(ed.value()["separate_corners"], -1);
  Json unsaid = grid;
  unsaid.erase("separate_corners");
  ed.set_value(unsaid);
  EXPECT_EQ(corners->currentData().toInt(), -1);
  // Changing the type starts from a clean target of that type.
  ed.findChild<QComboBox*>()->setCurrentIndex(0);
  const Json cb = ed.value();
  EXPECT_EQ(cb["type"], "checkerboard");
  EXPECT_FALSE(cb.contains("separate_corners"));
  EXPECT_TRUE(targets::from_json(cb).ok());
}

// A task whose intrinsics input is bound to an external parameter set shows it on the task page;
// switching back to the Active result and saving clears the binding.
TEST(Gui, ExternalParameterInputSelection) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  const fs::path root = fs::temp_directory_path() / ("mscal_gui_params_" + new_id("t"));
  fs::create_directories(root / "data" / "image_00" / "data");
  fs::create_directories(root / "data" / "velodyne_points" / "data");
  cv::imwrite((root / "data" / "image_00" / "data" / "0000000000.png").string(), cv::Mat(48, 64, CV_8U, cv::Scalar(128)));
  {
    std::ofstream bin(root / "data" / "velodyne_points" / "data" / "0000000000.bin", std::ios::binary);
    const float pt[4] = {5.f, 0.f, 0.f, 0.f};
    bin.write(reinterpret_cast<const char*>(pt), sizeof(pt));
  }
  std::ofstream(root / "calib.txt") << "S_00: 64 48\nK_00: 50 0 32 0 50 24 0 0 1\nD_00: 0 0 0 0 0\n";
  std::string task_id, par_id;
  {
    auto e = Engine::create_workspace(root / "ws", "gui params", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("velo", model::SensorRole::Lidar).ok());
    engine::DatasetImport imp;
    imp.path = root / "data";
    imp.reader = "kitti_raw";
    imp.bindings["image_00"] = "cam0";
    imp.bindings["velodyne_points"] = "velo";
    const auto d = e->import_dataset(imp);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    engine::ParameterImport pi;
    pi.kind = "camera_intrinsics";
    pi.sensors = {"cam0"};
    pi.file = root / "calib.txt";
    pi.format = "kitti_cam_to_cam";
    pi.source_type = "datasheet";
    pi.name = "vendor K";
    auto par = e->import_parameters(pi);
    ASSERT_TRUE(par.ok()) << par.error().to_string();
    par_id = par.value().id;
    engine::TaskSpec spec;
    spec.kind = "lidar_camera";
    spec.sensors = {"cam0", "velo"};
    spec.dataset_ids = {d.value().id};
    spec.settings["target"] = {{"type", "checkerboard_set"}, {"square_size_m", 0.1}};
    spec.input_sources["intrinsics"] = par_id;
    auto t = e->create_task(spec);
    ASSERT_TRUE(t.ok()) << t.error().to_string();
    task_id = t.value().id;
  }
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    QWidget* tasks = open_tab(w, "Tasks");
    QComboBox* input = nullptr;
    for (auto* c : tasks->findChildren<QComboBox*>()) {
      if (c->count() > 0 && c->itemText(0) == "Active result") input = c;
    }
    ASSERT_NE(input, nullptr);
    EXPECT_EQ(input->currentData().toString().toStdString(), par_id);
    EXPECT_TRUE(input->currentText().startsWith("external: vendor K"));
    input->setCurrentIndex(0);  // back to the Active result
    QPushButton* save = button(tasks, "Save task");
    ASSERT_NE(save, nullptr);
    save->click();
  }
  auto e = Engine::open_workspace(root / "ws").value();
  EXPECT_TRUE(e->store().task(task_id).value().input_sources.empty());
  e.reset();
  if (!std::getenv("MSCAL_KEEP_TEST_DIR")) fs::remove_all(root);
}

// Camera-IMU review window: the intrinsics' area of use shown with the frames (benchmark_plan.md addendum 3).
// No intrinsics adopted -> said; external intrinsics with a declared area -> "declared, not validated" and the
// Inconclusive hint; the declared area is centred on the external set's principal point, as the run does.
TEST(Gui, CameraImuReviewShowsTheIntrinsicsAreaOfUse) {
  int argc = 1;
  char name[] = "test_gui";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);
  const fs::path root = fs::temp_directory_path() / ("mscal_gui_ci_review_" + new_id("t"));
  const fs::path m = root / "rig" / "mav0";
  fs::create_directories(m / "cam0" / "data");
  fs::create_directories(m / "imu0");
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  const auto poses = testing::random_poses(30, 8 * 0.03, 5 * 0.03, 4);
  {
    std::ofstream cams(m / "cam0" / "data.csv");
    cams << "#timestamp [ns],filename\n";
    const long long t0 = 1'000'000'000;
    for (int i = 0; i < 30; ++i) {
      const long long t = t0 + i * 100'000'000LL;
      cv::imwrite((m / "cam0" / "data" / (std::to_string(t) + ".png")).string(),
                  testing::render_checkerboard(K, poses[static_cast<std::size_t>(i)], 6, 9, 0.03, {640, 480}));
      cams << t << "," << t << ".png\n";
    }
    std::ofstream imu(m / "imu0" / "data.csv");
    imu << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
    for (int k = 0; k <= 600; ++k) {
      const double t = k * 0.005;
      imu << t0 + k * 5'000'000LL << "," << 0.6 * std::sin(3 * t) << "," << 0.6 * std::sin(2.3 * t + 1) << ","
          << 0.6 * std::sin(1.7 * t + 2) << "," << 0.5 * std::sin(7 * t) << ",0,9.81\n";
    }
  }
  std::ofstream(root / "camchain.yaml") << "cam0:\n  camera_model: pinhole\n  intrinsics: [500.0, 500.0, 300.0, 250.0]\n"
                                           "  distortion_model: radtan\n  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n"
                                           "  resolution: [640, 480]\n";
  {
    auto e = Engine::create_workspace(root / "ws", "ci review", model::WorkspaceKind::Project).value();
    const auto cam = e->add_sensor("cam0", model::SensorRole::Camera).value().id;
    const auto imu = e->add_sensor("imu0", model::SensorRole::Imu).value().id;
    engine::DatasetImport imp;
    imp.path = root / "rig";
    imp.reader = "euroc_asl";
    imp.bindings = {{"cam0", cam}, {"imu0", imu}};
    const auto d = e->import_dataset(imp).value().id;
    engine::ParameterImport pi;
    pi.kind = "camera_intrinsics";
    pi.sensors = {cam};
    pi.file = root / "camchain.yaml";
    pi.source_type = "datasheet";
    const auto ext = e->import_parameters(pi).value().id;
    const Json target = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    const char* shots = std::getenv("MSCAL_GUI_SHOT");
    auto summary_of = [](QWidget& w) {
      QString all;
      for (auto* l : w.findChildren<QLabel*>()) all += l->text() + "\n";
      return all;
    };
    {  // No intrinsics adopted for the camera.
      auto s = engine::CameraImuCaptureSession::open(*e, d, "cam0", "imu0", target);
      ASSERT_TRUE(s.ok()) << s.error().to_string();
      CameraImuCaptureWindow w(*e, std::move(s).value(), {cam, imu}, {{"target", target}}, Json::object(), {});
      w.show();
      for (std::size_t i = 0; i < 30; ++i) w.show_frame(i);
      const auto st = w.session().status();
      EXPECT_EQ(st.area_source, "none");
      EXPECT_FALSE(st.intrinsics_adopted);
      EXPECT_EQ(st.frames_in_area, st.frames_detected);
      EXPECT_TRUE(summary_of(w).contains("no intrinsics adopted yet")) << summary_of(w).toStdString();
      EXPECT_TRUE(summary_of(w).contains("No intrinsics adopted for this camera yet"));
      if (shots) w.grab().save(QString::fromStdString((fs::path(shots) / "camera_imu_review_none.png").string()));
    }
    {  // External intrinsics with a declared area: counted within it, never formal.
      engine::CameraImuReviewOptions opt;
      opt.input_sources = {{"intrinsics", ext}};
      opt.intrinsics_area_px = 120;
      auto s = engine::CameraImuCaptureSession::open(*e, d, "cam0", "imu0", target, nullptr, opt);
      ASSERT_TRUE(s.ok()) << s.error().to_string();
      CameraImuCaptureWindow w(*e, std::move(s).value(), {cam, imu}, {{"target", target}, {"intrinsics_area_px", 120}},
                               Json::object(), opt.input_sources);
      w.show();
      for (std::size_t i = 0; i < 30; ++i) w.show_frame(i);
      const auto st = w.session().status();
      EXPECT_EQ(st.area_source, "declared");
      EXPECT_TRUE(st.intrinsics_external);
      EXPECT_EQ(st.area_centre_px[0], 300.0);  // the external set's principal point, as the run centres it
      EXPECT_EQ(st.area_centre_px[1], 250.0);
      EXPECT_GT(st.corners_beyond, 0u);
      EXPECT_LT(st.frames_in_area, st.frames_detected);
      const QString text = summary_of(w);
      EXPECT_TRUE(text.contains("declared, not validated")) << text.toStdString();
      EXPECT_TRUE(text.contains("Inconclusive")) << text.toStdString();
      EXPECT_TRUE(text.contains("will not be used")) << text.toStdString();
      if (shots) w.grab().save(QString::fromStdString((fs::path(shots) / "camera_imu_review_declared.png").string()));
    }
  }
  fs::remove_all(root);
}

}  // namespace
}  // namespace mscal::gui
