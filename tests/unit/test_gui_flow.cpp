// Complete user flows through the real widgets (offscreen, synthetic data): what a user does from an
// empty workspace to an export, and what they see when something goes wrong (wrong target, failed
// validation, cancelled or interrupted run, outdated result after recalibrating upstream). The Workflow
// page's Next button leads; every step is a click on the real GUI.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <random>

#include <QComboBox>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QDoubleSpinBox>
#include <QTableWidget>
#include <QTextBrowser>
#include <QTreeWidget>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "gui.hpp"
#include "gui_test_util.hpp"
#include "lidar_camera_scene.hpp"
#include "lidar_imu_scene.hpp"
#include "mscal/algorithms/algorithm.hpp"
#include "mscal/core/ids.hpp"
#include "synthetic.hpp"

namespace mscal::gui {
namespace {

using ui_test::button;
using ui_test::on_modal;
using ui_test::open_tab;
using ui_test::wait_until;

void render_board_frames(const fs::path& dir, int n, const cv::Matx33d& K, cv::Size size, unsigned seed) {
  fs::create_directories(dir);
  auto poses = mscal::testing::random_poses(n, 8 * 0.03, 5 * 0.03, seed);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (size.width > 640) {  // spread over a wide image
      poses[i].tvec += cv::Vec3d(0.35 * (static_cast<double>(i % 5) - 2.0) / 2.0, 0.2 * (static_cast<double>((i / 5) % 3) - 1.0), 0.1);
    }
  }
  mscal::testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, K, size);  // corners reach the image edges (radial_coverage)
  for (std::size_t i = 0; i < poses.size(); ++i) {
    char f[32];
    std::snprintf(f, sizeof(f), "%019zu.png", 1000000000 + i * 50000000);
    cv::imwrite((dir / f).string(), mscal::testing::render_checkerboard(K, poses[i], 6, 9, 0.03, size));
  }
}

const engine::WorkflowStep* step_of(WorkflowPage* wf, const std::string& kind) {
  for (const auto& s : wf->plan().steps) {
    if (s.kind == kind) return &s;
  }
  return nullptr;
}

std::string status_row_label(MainWindow& w, const std::string& slot_prefix) {
  auto* table = open_tab(w, "Status")->findChild<QTableWidget*>();
  for (int r = 0; table && r < table->rowCount(); ++r) {
    if (table->item(r, 0)->text().startsWith(QString::fromStdString(slot_prefix))) return table->item(r, 4)->text().toStdString();
  }
  return "";
}

// Wait for a run started from the Tasks page to finish (its Run button comes back).
void wait_run(QWidget* tasks, int ms = 120000) {
  QPushButton* run = button(tasks, "Run");
  ASSERT_NE(run, nullptr);
  ASSERT_TRUE(wait_until([&] { return run->isEnabled(); }, ms)) << "run did not finish";
}

TEST(GuiFlow, EmptyWorkspaceToExportAndReopen) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_" + new_id("t"));
  render_board_frames(root / "board", 24, {500, 0, 320, 0, 500, 240, 0, 0, 1}, {640, 480}, 9);
  { auto e = Engine::create_workspace(root / "ws", "flow", model::WorkspaceKind::Project).value(); }
  const fs::path exp = root / "export";
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
    auto* next = wf->findChild<QPushButton*>("next_button");
    // No sensors: the Next button leads to Sensors & datasets; add cam0 there.
    EXPECT_EQ(next->text(), "Sensors && data…");
    next->click();
    QWidget* setup = w.tabs()->currentWidget();
    QLineEdit* sensor_name = nullptr;
    for (auto* l : setup->findChildren<QLineEdit*>()) {
      if (l->placeholderText().startsWith("name")) sensor_name = l;
    }
    ASSERT_NE(sensor_name, nullptr);
    sensor_name->setText("cam0");
    button(setup, "Add sensor")->click();
    // Import through the dialog: folder, inspect, the stream is bound to cam0, Import.
    open_tab(w, "Workflow");
    ASSERT_EQ(next->text(), "Import data…");
    on_modal([&](QWidget* m) {
      auto edits = m->findChildren<QLineEdit*>();
      ASSERT_FALSE(edits.empty());
      edits[0]->setText(QString::fromStdString((root / "board").string()));
      button(m, "Inspect streams")->click();
      QStringList bound;
      for (auto* c : m->findChildren<QComboBox*>()) bound << c->currentText();
      EXPECT_TRUE(bound.contains("cam0")) << bound.join(",").toStdString();
      button(m, "Import")->click();
    });
    next->click();
    auto* datasets = setup->findChildren<QTableWidget*>()[1];
    ASSERT_TRUE(wait_until([&] { return datasets->rowCount() == 1; }, 30000)) << "import did not finish";
    // Create (prefilled), run, validate, look at the result, adopt.
    open_tab(w, "Workflow");
    ASSERT_EQ(next->text(), "Create task…");
    next->click();
    QWidget* tasks = w.tabs()->currentWidget();
    button(tasks, "Create task")->click();
    open_tab(w, "Workflow");
    EXPECT_EQ(step_of(wf, "camera_intrinsics")->label, "Not started — run the task");
    ASSERT_EQ(next->text(), "Open task");
    next->click();
    button(tasks, "Run")->click();
    wait_run(tasks);
    open_tab(w, "Workflow");
    EXPECT_EQ(step_of(wf, "camera_intrinsics")->label, "Not validated");
    ASSERT_EQ(next->text(), "Validate");
    next->click();
    QWidget* history = w.tabs()->currentWidget();
    auto* validations = history->findChild<QTableWidget*>("validations");
    ASSERT_TRUE(wait_until([&] { return validations->rowCount() == 1; }, 30000));
    open_tab(w, "Workflow");
    EXPECT_EQ(step_of(wf, "camera_intrinsics")->label, "Validated — ready to adopt");
    button(wf, "View result")->click();
    auto* result = w.tabs()->currentWidget()->findChild<ResultView*>();
    EXPECT_EQ(result->evidence().validation_outcome, "passed");
    EXPECT_FALSE(result->evidence().plots.empty());
    open_tab(w, "Workflow");
    ASSERT_EQ(next->text(), "Adopt…");
    bool can_adopt = false;
    int proposed_rows = 0;
    on_modal([&](QWidget* m) {  // the user confirms in the dialog; nothing is adopted without it
      can_adopt = button(m, "Adopt") && button(m, "Adopt")->isEnabled();
      proposed_rows = m->findChild<QTableWidget*>()->rowCount();
      qobject_cast<QDialog*>(m)->accept();
    });
    next->click();
    EXPECT_TRUE(can_adopt);
    EXPECT_GT(proposed_rows, 0);
    open_tab(w, "Workflow");
    EXPECT_EQ(step_of(wf, "camera_intrinsics")->label, "Adopted");
    EXPECT_EQ(status_row_label(w, "camera_intrinsics"), "Adopted");
    // History records the adoption.
    auto* hist = open_tab(w, "History");
    bool adopted_line = false;
    for (auto* l : hist->findChildren<QLabel*>()) {
      if (!l->text().contains("adopted #1")) continue;
      adopted_line = true;  // the time as it is shown, and behind it as it is stored
      ASSERT_TRUE(l->toolTip().startsWith("#1: ") && l->toolTip().endsWith("Z")) << l->toolTip().toStdString();
      EXPECT_TRUE(l->text().contains(" at " + local_time(ss(l->toolTip().mid(4))) + " by ")) << l->text().toStdString();
    }
    int times = 0;
    for (const char* tab : {"History", "Status"}) {
      for (auto* t : open_tab(w, tab)->findChildren<QTableWidget*>()) {
        for (int c = 0; c < t->columnCount(); ++c) {
          const QString head = t->horizontalHeaderItem(c) ? t->horizontalHeaderItem(c)->text() : "";
          if (head != "Started" && head != "Created" && head != "Adopted") continue;
          for (int r = 0; r < t->rowCount(); ++r) {
            ++times;
            const QString stored = t->item(r, c)->toolTip();
            EXPECT_TRUE(stored.endsWith("Z")) << head.toStdString() << ": " << stored.toStdString();
            EXPECT_EQ(t->item(r, c)->text(), local_time(ss(stored)));
          }
        }
      }
    }
    EXPECT_GE(times, 3);  // a run, its validation, what is in use
    EXPECT_TRUE(adopted_line);
    // Export from the Workflow page.
    open_tab(w, "Workflow");
    wf->select_step(step_of(wf, "camera_intrinsics")->slot_key);
    const auto* details = wf->findChild<QTextBrowser*>("details");
    ASSERT_TRUE(details->toolTip().endsWith("Z")) << details->toolTip().toStdString();
    EXPECT_TRUE(details->toPlainText().contains("Adopted on " + local_time(ss(details->toolTip())) + ".")) << details->toPlainText().toStdString();
    on_modal([&](QWidget* m) {
      auto* fd = qobject_cast<QFileDialog*>(m);
      ASSERT_NE(fd, nullptr);
      fs::create_directories(exp);
      fd->setDirectory(QString::fromStdString(exp.string()));
      on_modal([](QWidget* box) { qobject_cast<QDialog*>(box)->accept(); });
      static_cast<QDialog*>(fd)->accept();
    });
    button(wf, "Export…")->click();
    w.close();
  }
  ASSERT_TRUE(fs::exists(exp / "calibration.json"));
  std::ifstream in(exp / "calibration.json");
  const auto doc = model::Json::parse(in);
  EXPECT_EQ(doc["status"], "formal");
  EXPECT_EQ(doc["state"], "Adopted");
  // Reopening the project shows the same state.
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
    EXPECT_EQ(step_of(wf, "camera_intrinsics")->label, "Adopted");
    EXPECT_EQ(status_row_label(w, "camera_intrinsics"), "Adopted");
    // The recording changes on disk (one frame replaced): "Check data" shows the adopted result as outdated.
    const fs::path frame = *fs::directory_iterator(root / "board");
    cv::imwrite(frame.string(), cv::Mat(480, 640, CV_8U, cv::Scalar(77)));
    open_tab(w, "Workflow");
    button(wf, "Check data")->click();
    const auto* s = step_of(wf, "camera_intrinsics");
    EXPECT_EQ(s->label, "Outdated — data changed or missing");
    EXPECT_EQ(s->action, engine::StepAction::CheckData);
    EXPECT_EQ(wf->findChild<QPushButton*>("next_button")->text(), "Check the data");
    w.close();
  }
  fs::remove_all(root);
}

TEST(GuiFlow, WrongTargetAndFailedValidationAreExplainedAndNotAdoptable) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_fail_" + new_id("t"));
  render_board_frames(root / "board", 24, {500, 0, 320, 0, 500, 240, 0, 0, 1}, {640, 480}, 9);
  {
    auto e = Engine::create_workspace(root / "ws", "failures", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    engine::DatasetImport imp;
    imp.path = root / "board";
    imp.reader = "image_folder";
    imp.bindings["images"] = "cam0";
    ASSERT_TRUE(e->import_dataset(imp).ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
  auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
  auto* next = wf->findChild<QPushButton*>("next_button");
  next->click();  // Create task…
  QWidget* tasks = w.tabs()->currentWidget();
  auto* target = tasks->findChild<TargetEditor*>();
  // Two square sizes with as many rows as columns: refused before a task is made of it.
  target->set_value({{"type", "checkerboard"}, {"rows", 6}, {"cols", 6}, {"col_spacing_m", 0.03}, {"row_spacing_m", 0.031}});
  QString refused;
  on_modal([&](QWidget* m) { refused = qobject_cast<QMessageBox*>(m)->text(), m->close(); });
  button(tasks, "Create task")->click();
  EXPECT_TRUE(refused.contains("as many rows as columns")) << refused.toStdString();
  EXPECT_TRUE(fs::is_empty(root / "ws" / "tasks"));
  // Wrong board (5 x 7 inner corners on a 6 x 9 board): no view is detected, the run fails.
  target->set_value({{"type", "checkerboard"}, {"rows", 5}, {"cols", 7}, {"square_size_m", 0.03}});
  button(tasks, "Create task")->click();
  button(tasks, "Run")->click();
  wait_run(tasks);
  open_tab(w, "Workflow");
  const auto* s = step_of(wf, "camera_intrinsics");
  EXPECT_EQ(s->label, "Run failed");
  EXPECT_EQ(s->phase, engine::StepPhase::RunFailed);
  EXPECT_NE(s->summary.find("failed"), std::string::npos) << s->summary;
  EXPECT_FALSE(s->details.empty());  // ways forward
  button(wf, "View result")->click();
  auto* result = w.tabs()->currentWidget()->findChild<ResultView*>();
  EXPECT_EQ(result->evidence().status, "failed");
  EXPECT_EQ(result->evidence().state, "Run failed");
  // Why: the message, what the run recorded and the checklist for intrinsics (target settings first).
  ASSERT_GE(result->evidence().run_failure.size(), 2u);
  EXPECT_NE(result->evidence().run_failure.back().find("inner corners"), std::string::npos);
  EXPECT_NE(result->findChild<QLabel*>("why_failed"), nullptr);

  // Fix the target, run again (a second run of the same task): it succeeds.
  open_tab(w, "Tasks");
  target->set_value({{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}});
  button(tasks, "Save task")->click();
  button(tasks, "Run")->click();
  wait_run(tasks);
  // Formally stricter acceptance (RMS limit 0.0001 px): the validation fails.
  auto* acc = tasks->findChildren<QTableWidget*>().front();
  for (int r = 0; r < acc->rowCount(); ++r) {
    if (acc->item(r, 0)->text() == "Reprojection RMS (calibration views)") {
      qobject_cast<QDoubleSpinBox*>(acc->cellWidget(r, 2))->setValue(0.0001);
    }
  }
  on_modal([](QWidget* m) { qobject_cast<QMessageBox*>(m)->button(QMessageBox::Yes)->click(); });
  button(tasks, "Apply acceptance settings (formal)")->click();
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Validate");
  next->click();
  auto* history = w.tabs()->currentWidget();
  auto* validations = history->findChild<QTableWidget*>("validations");
  ASSERT_TRUE(wait_until([&] { return validations->rowCount() == 1; }, 30000));
  open_tab(w, "Workflow");
  s = step_of(wf, "camera_intrinsics");
  EXPECT_EQ(s->label, "Validation failed");
  const auto details = std::accumulate(s->details.begin(), s->details.end(), std::string());
  EXPECT_NE(details.find("Reprojection RMS (calibration views)"), std::string::npos) << details;
  // The result viewer names the failed check with its advice.
  button(wf, "View result")->click();
  result = w.tabs()->currentWidget()->findChild<ResultView*>();
  bool named = false;
  for (const auto& f : result->evidence().failed_checks) {
    named = named || (f.title == "Reprojection RMS (calibration views)" && f.limit == "<= 0.0001 px" && !f.advice.empty());
  }
  EXPECT_TRUE(named);
  auto* why_box = result->findChild<QLabel*>("why_failed");  // shown at the top of the viewer
  ASSERT_NE(why_box, nullptr);
  EXPECT_TRUE(why_box->text().contains("&lt;= 0.0001 px")) << why_box->text().toStdString();  // the limit is visible
  EXPECT_EQ(result->evidence().state, "Validation failed");
  // Adopting is not possible: the dialog explains why and its Adopt button is disabled.
  history = open_tab(w, "History");
  validations->selectRow(0);
  bool adopt_enabled = true;
  QString why;
  on_modal([&](QWidget* m) {
    adopt_enabled = button(m, "Adopt")->isEnabled();
    for (auto* l : m->findChildren<QLabel*>()) why += l->text();
    qobject_cast<QDialog*>(m)->reject();
  });
  button(history, "Adopt selected validation…")->click();
  EXPECT_FALSE(adopt_enabled);
  EXPECT_TRUE(why.contains("cannot be adopted")) << why.toStdString();
  // Both runs are in the history; the newest one decides the state.
  EXPECT_EQ(history->findChild<QTableWidget*>("runs")->rowCount(), 2);
  w.close();
  fs::remove_all(root);
}

TEST(GuiFlow, CancelledAndInterruptedRuns) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_cancel_" + new_id("t"));
  mscal::testing::LidarImuScene scene;
  scene.duration_s = 8;
  scene.write(root / "seq", 5);
  std::string task_id;
  {
    auto e = Engine::create_workspace(root / "ws", "cancel", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("lidar", model::SensorRole::Lidar).ok());
    ASSERT_TRUE(e->add_sensor("imu", model::SensorRole::Imu).ok());
    engine::DatasetImport imp;
    imp.path = root / "seq";
    imp.reader = "euroc_asl";
    imp.bindings = {{"lidar0", "lidar"}, {"imu0", "imu"}};
    const auto d = e->import_dataset(imp).value();
    engine::TaskSpec spec;
    spec.kind = "lidar_imu";
    spec.sensors = {"lidar", "imu"};
    spec.dataset_ids = {d.id};
    task_id = e->create_task(spec).value().id;
  }
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    QWidget* tasks = open_tab(w, "Tasks");
    button(tasks, "Run")->click();
    button(tasks, "Cancel run")->click();  // stops at the next safe point
    wait_run(tasks);
    auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
    const auto* s = step_of(wf, "lidar_imu");
    EXPECT_EQ(s->label, "Run cancelled");
    EXPECT_EQ(wf->findChild<QPushButton*>("next_button")->text(), "Run again");
    w.close();
  }
  // A run interrupted by a crash (left unsealed) is recorded as aborted when the project is reopened.
  {
    auto e = Engine::open_workspace(root / "ws").value();
    model::Run r;
    r.id = new_id("run");
    r.task_id = task_id;
    r.kind = "lidar_imu";
    r.sensors = e->store().task(task_id).value().sensors;
    r.status = model::RunStatus::Running;
    ASSERT_TRUE(e->store().begin_run(r).ok());
  }
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
    EXPECT_EQ(step_of(wf, "lidar_imu")->label, "Run aborted");
    EXPECT_EQ(wf->findChild<QPushButton*>("next_button")->text(), "Run again");
    w.close();
  }
  fs::remove_all(root);
}

TEST(GuiFlow, ExternalParametersThroughTheDialogAsTaskInput) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_params_" + new_id("t"));
  mscal::testing::LidarCameraScene scene;
  scene.write_kitti_raw(root / "scene", 0.01, 7);
  // Vendor-style intrinsics of the scene camera (Kalibr camchain).
  std::ofstream(root / "camchain.yaml") << "cam0:\n  camera_model: pinhole\n  intrinsics: [600.0, 600.0, 640.0, 360.0]\n"
                                           "  distortion_model: radtan\n  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n"
                                           "  resolution: [1280, 720]\n";
  {
    auto e = Engine::create_workspace(root / "ws", "params", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("lidar0", model::SensorRole::Lidar).ok());
    ASSERT_TRUE(e->add_sensor("imu0", model::SensorRole::Imu).ok());
    engine::DatasetImport ds;
    ds.path = root / "scene";
    ds.reader = "kitti_raw";
    ds.name = "scene";
    ds.bindings = {{"image_00", "cam0"}, {"velodyne_points", "lidar0"}};
    ASSERT_TRUE(e->import_dataset(ds).ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
  QWidget* setup = open_tab(w, "Sensors");
  // The dialog: format "auto" by default; the sensor slots follow the kind.
  int slots_lidar_imu = 0;
  QString format_shown;
  on_modal([&](QWidget* m) {
    auto combos = m->findChildren<QComboBox*>();
    QComboBox *format = nullptr, *kind = nullptr;
    for (auto* c : combos) {
      if (c->findText("kalibr_camchain") >= 0) format = c;
      if (c->findText("lidar_imu") >= 0) kind = c;
    }
    ASSERT_TRUE(format && kind);
    format_shown = format->currentText();
    kind->setCurrentText("lidar_imu");
    QApplication::processEvents();
    slots_lidar_imu = 0;
    for (auto* c : m->findChildren<QComboBox*>()) slots_lidar_imu += (c->findText("lidar0") >= 0 || c->findText("imu0") >= 0) ? 1 : 0;
    kind->setCurrentText("camera_intrinsics");
    QApplication::processEvents();
    m->findChildren<QLineEdit*>()[0]->setText(QString::fromStdString((root / "camchain.yaml").string()));
    qobject_cast<QDialog*>(m)->accept();
  });
  button(setup, "Import parameters…")->click();
  EXPECT_EQ(format_shown, "auto");
  EXPECT_EQ(slots_lidar_imu, 2);
  auto* params = setup->findChildren<QTableWidget*>()[2];
  ASSERT_EQ(params->rowCount(), 1);
  EXPECT_TRUE(params->item(0, 3)->text().contains("kalibr_camchain")) << params->item(0, 3)->text().toStdString();
  // A LiDAR-camera task that takes the imported intrinsics instead of an adopted result.
  QWidget* tasks = open_tab(w, "Tasks");
  button(tasks, "New task")->click();
  QComboBox* algorithm = nullptr;  // changing it rebuilds the form's widgets: find first, then change
  for (auto* c : tasks->findChildren<QComboBox*>()) {
    if (c->findText("LiDAR–camera extrinsic (calibration boards)") >= 0) algorithm = c;
  }
  ASSERT_NE(algorithm, nullptr);
  algorithm->setCurrentIndex(algorithm->findText("LiDAR–camera extrinsic (calibration boards)"));
  QApplication::processEvents();
  for (auto* c : tasks->findChildren<QComboBox*>()) {
    if (c->count() > 1 && c->itemText(0) == "Active result") c->setCurrentIndex(1);  // external: …
  }
  tasks->findChild<TargetEditor*>()->set_value({{"type", "checkerboard_set"}, {"square_size_m", scene.square}});
  tasks->findChild<QLineEdit*>("task_name")->setText("lidar camera (vendor K)");
  button(tasks, "Create task")->click();
  button(tasks, "Run")->click();
  wait_run(tasks);
  auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
  const auto* lc = step_of(wf, "lidar_camera");
  EXPECT_TRUE(lc->upstream_missing.empty());  // not waiting for adopted intrinsics
  EXPECT_EQ(lc->label, "Not validated") << lc->summary;
  auto* history = open_tab(w, "History");
  QString record;
  for (auto* t : history->findChildren<QPlainTextEdit*>()) record += t->toPlainText();
  EXPECT_TRUE(record.contains("\"source\": \"external\"")) << "run does not record the external input";
  w.close();
  fs::remove_all(root);
}

TEST(GuiFlow, StricterAcceptanceMakesTheAdoptedResultOutdated) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_acc_" + new_id("t"));
  render_board_frames(root / "board", 24, {500, 0, 320, 0, 500, 240, 0, 0, 1}, {640, 480}, 9);
  {
    auto e = Engine::create_workspace(root / "ws", "acceptance", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    engine::DatasetImport imp;
    imp.path = root / "board";
    imp.reader = "image_folder";
    imp.bindings["images"] = "cam0";
    const auto d = e->import_dataset(imp).value();
    engine::TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.sensors = {"cam0"};
    spec.dataset_ids = {d.id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    const auto t = e->create_task(spec).value();
    const auto r = e->start_run(t.id).value()->wait().value();
    ASSERT_TRUE(e->adopt(e->validate(r.id, model::ValidationMode::Acceptance).value().id, "t").ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
  QWidget* tasks = open_tab(w, "Tasks");
  auto* acc = tasks->findChildren<QTableWidget*>().front();
  for (int r = 0; r < acc->rowCount(); ++r) {
    if (acc->item(r, 0)->text() == "Reprojection RMS (calibration views)") qobject_cast<QDoubleSpinBox*>(acc->cellWidget(r, 2))->setValue(0.0001);
  }
  on_modal([](QWidget* m) {
    auto* q = qobject_cast<QMessageBox*>(m);
    // It says whose result can change: that of this task, never that of another.
    EXPECT_TRUE(q->text().contains("If the Active result comes from this task") && q->text().contains("may become invalid") && q->text().contains("A result of another task is not affected"))
        << q->text().toStdString();
    q->button(QMessageBox::Yes)->click();
  });
  button(tasks, "Apply acceptance settings (formal)")->click();
  auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
  const auto* s = step_of(wf, "camera_intrinsics");
  EXPECT_EQ(s->label, "Outdated — acceptance settings changed");
  EXPECT_EQ(wf->findChild<QPushButton*>("next_button")->text(), "Run again");
  EXPECT_EQ(status_row_label(w, "camera_intrinsics"), "Outdated — acceptance settings changed");
  w.close();
  fs::remove_all(root);
}

TEST(GuiFlow, ImuRecordingReviewCalibratesOverTheSegmentAtRest) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_imu_" + new_id("t"));
  {  // 100 Hz: 120 s still, 10 s moving, 300 s still
    const fs::path m = root / "imu" / "mav0" / "imu0";
    fs::create_directories(m);
    std::ofstream f(m / "data.csv");
    f << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],"
         "a_RS_S_z [m s^-2]\n";
    std::mt19937 rng(2);
    std::normal_distribution<double> gn(0, 0.002), an(0, 0.01);
    for (int k = 0; k < 43000; ++k) {
      const double t = k * 0.01;
      const bool moving = t >= 120 && t < 130;
      const double w = moving ? std::sin(2 * M_PI * 0.8 * t) : 0.0;
      f << 1000000000LL + static_cast<long long>(k) * 10000000LL << "," << (k == 6000 ? "nan" : std::to_string(w + gn(rng))) << ","
        << gn(rng) << "," << gn(rng) << "," << (moving ? 1.5 * w : 0.0) + an(rng) << "," << an(rng) << "," << 9.81 + an(rng) << "\n";
    }
  }
  {
    auto e = Engine::create_workspace(root / "ws", "imu review", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("imu0", model::SensorRole::Imu).ok());
    engine::DatasetImport imp;
    imp.path = root / "imu";
    imp.reader = "euroc_asl";
    imp.bindings["imu0"] = "imu0";
    const auto d = e->import_dataset(imp).value();
    engine::TaskSpec spec;
    spec.kind = "imu_noise";
    spec.name = "imu0 noise";
    spec.sensors = {"imu0"};
    spec.dataset_ids = {d.id};
    spec.thresholds = {{"duration_s", 200.0}};  // formally lowered for this short recording
    ASSERT_TRUE(e->create_task(spec).ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
  QWidget* tasks = open_tab(w, "Tasks");
  QPushButton* review = button(tasks, "Review recording…");
  ASSERT_NE(review, nullptr);
  bool disabled_before_end = false, enabled_at_end = false;
  QString bars, hints;
  on_modal([&](QWidget* m) {
    auto* win = qobject_cast<ImuCaptureWindow*>(m);
    ASSERT_NE(win, nullptr);
    disabled_before_end = !button(m, "Calibrate")->isEnabled();
    win->show_position(win->session().length_s());
    enabled_at_end = button(m, "Calibrate")->isEnabled();
    for (auto* b : m->findChildren<QProgressBar*>()) bars += b->text() + "|";
    hints = m->findChild<QLabel*>("imu_hints")->text();
    win->calibrate();
  });
  review->click();  // returns after Calibrate; the task page then runs the new task
  wait_run(tasks);
  EXPECT_TRUE(disabled_before_end);
  EXPECT_TRUE(enabled_at_end);
  EXPECT_TRUE(bars.contains("of 200 s")) << bars.toStdString();
  EXPECT_TRUE(hints.contains("Motion or vibration")) << hints.toStdString();
  EXPECT_TRUE(hints.contains("1 IMU rows hold no usable sample")) << hints.toStdString();  // KI-11
  // The new task covers the segment at rest; its run analysed only that segment.
  auto* history = open_tab(w, "History");
  QString record;
  for (auto* t : history->findChildren<QPlainTextEdit*>()) record += t->toPlainText();
  EXPECT_TRUE(record.contains("\"status\": \"succeeded\"")) << "run did not succeed";
  EXPECT_TRUE(record.contains("\"start_s\": 130") || record.contains("\"start_s\": 131")) << "segment start";
  w.close();
  fs::remove_all(root);
}

TEST(GuiFlow, CameraImuRecordingReviewCreatesTheTask) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_ci_" + new_id("t"));
  {  // 80 frames at 20 Hz with the board in view, and a 200 Hz IMU turning with the camera about every axis
    const fs::path m = root / "rec" / "mav0";
    fs::create_directories(m / "cam0" / "data");
    fs::create_directories(m / "imu0");
    const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
    const auto turned = [](double t) {
      cv::Matx33d R;
      cv::Rodrigues(cv::Vec3d(0.2 * std::sin(2 * M_PI * 0.8 * t), 0.2 * std::sin(2 * M_PI * 0.6 * t + 1), 0.25 * std::sin(2 * M_PI * 0.5 * t + 2)), R);
      return R;
    };
    std::ofstream cams(m / "cam0" / "data.csv");
    cams << "#timestamp [ns],filename\n";
    for (int i = 0; i < 80; ++i) {
      const long long t = 1'000'000'000LL + i * 50'000'000LL;
      mscal::testing::Pose pose;
      cv::Rodrigues(turned(i * 0.05).t(), pose.rvec);
      pose.tvec = turned(i * 0.05).t() * cv::Vec3d(-0.12, -0.075, 0.6);  // turning about the camera
      cv::imwrite((m / "cam0" / "data" / (std::to_string(t) + ".png")).string(),
                  mscal::testing::render_checkerboard(K, pose, 6, 9, 0.03, {640, 480}));
      cams << t << "," << t << ".png\n";
    }
    std::ofstream imu(m / "imu0" / "data.csv");
    imu << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
    for (int k = 0; k <= 800; ++k) {
      const double t = k * 0.005, h = 1e-4;
      cv::Vec3d w;
      cv::Rodrigues(turned(t - h).t() * turned(t + h), w);
      w *= 1 / (2 * h);
      imu << 1'000'000'000LL + k * 5'000'000LL << "," << w[0] << "," << w[1] << "," << w[2] << "," << 2.0 * std::sin(7 * t) << ",0,9.81\n";
    }
  }
  {
    auto e = Engine::create_workspace(root / "ws", "camera imu review", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("imu0", model::SensorRole::Imu).ok());
    engine::DatasetImport imp;
    imp.path = root / "rec";
    imp.reader = "euroc_asl";
    imp.bindings = {{"cam0", "cam0"}, {"imu0", "imu0"}};
    const auto d = e->import_dataset(imp).value();
    engine::TaskSpec spec;
    spec.kind = "camera_imu";
    spec.name = "cam0 imu0";
    spec.sensors = {"cam0", "imu0"};
    spec.dataset_ids = {d.id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    // The camera's intrinsics come from an external file (no adopted intrinsics in this workspace).
    std::ofstream(root / "camchain.yaml") << "cam0:\n  camera_model: pinhole\n  intrinsics: [500.0, 500.0, 320.0, 240.0]\n"
                                             "  distortion_model: radtan\n  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n"
                                             "  resolution: [640, 480]\n";
    engine::ParameterImport pi;
    pi.kind = "camera_intrinsics";
    pi.sensors = {"cam0"};
    pi.file = root / "camchain.yaml";
    pi.source_type = "datasheet";
    spec.input_sources["intrinsics"] = e->import_parameters(pi).value().id;
    ASSERT_TRUE(e->create_task(spec).ok());
  }
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    QWidget* tasks = open_tab(w, "Tasks");
    QPushButton* review = button(tasks, "Review recording…");
    ASSERT_NE(review, nullptr);
    bool disabled_at_start = false, enabled_after = false;
  QString weakest;
  on_modal([&](QWidget* m) {
    auto* win = qobject_cast<CameraImuCaptureWindow*>(m);
    ASSERT_NE(win, nullptr);
    disabled_at_start = !button(m, "Calibrate")->isEnabled();
    // Turning that is missing is drawn; its words stand behind the drawing, not beside the bars as well.
    const auto* turns = m->findChild<CollectView*>("camera_imu_turns");
    const auto* hints = m->findChild<QLabel*>("camera_imu_hints");
    ASSERT_TRUE(turns && hints);
    EXPECT_FALSE(turns->isHidden());
    EXPECT_TRUE(turns->toolTip().contains("rotate more about x")) << turns->toolTip().toStdString();
    EXPECT_FALSE(hints->text().contains("rotate more about")) << hints->text().toStdString();
    EXPECT_TRUE(hints->text().contains("external intrinsics")) << hints->text().toStdString();  // no picture for this: said
    for (std::size_t i = 0; i < win->session().frame_count(); ++i) win->show_frame(i);
    EXPECT_TRUE(turns->isHidden());  // every axis turned: nothing is asked for
    enabled_after = button(m, "Calibrate")->isEnabled();
    weakest = m->findChildren<QProgressBar*>()[3]->text();
    qobject_cast<QDialog*>(m)->reject();  // the new task is checked below through Calibrate in a second pass
  });
  review->click();
  EXPECT_TRUE(disabled_at_start);
  EXPECT_TRUE(enabled_after);
  EXPECT_TRUE(weakest.contains("needs 0.20")) << weakest.toStdString();
  // Calibrate creates the task (sensors, recording, target); the task page then runs it.
  on_modal([&](QWidget* m) {
    auto* win = qobject_cast<CameraImuCaptureWindow*>(m);
    for (std::size_t i = 0; i < win->session().frame_count(); ++i) win->show_frame(i);
    win->calibrate();
  });
  review->click();
  wait_run(tasks);
  auto* list = tasks->findChild<QListWidget*>();
  ASSERT_EQ(list->count(), 2);
  EXPECT_TRUE(list->item(1)->text().startsWith("camera-IMU (reviewed)"));
  w.close();
  }
  // The created task keeps the external intrinsics input and the target.
  auto e = Engine::open_workspace(root / "ws").value();
  const auto ts = e->store().tasks();
  ASSERT_EQ(ts.size(), 2u);
  EXPECT_EQ(ts[1].input_sources.count("intrinsics"), 1u);
  EXPECT_EQ(ts[1].settings["target"]["type"], "checkerboard");
  e.reset();
  fs::remove_all(root);
}

TEST(GuiFlow, LidarImuRecordingReviewShowsTheCautionAndCreatesTheTask) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_li_" + new_id("t"));
  mscal::testing::LidarImuScene scene, flat;
  scene.duration_s = flat.duration_s = 8;
  flat.single_axis = true;  // rotation about the IMU z axis only
  scene.write(root / "seq", 5);
  flat.write(root / "seq_z", 5);
  {
    auto e = Engine::create_workspace(root / "ws", "lidar imu review", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("lidar", model::SensorRole::Lidar).ok());
    ASSERT_TRUE(e->add_sensor("imu", model::SensorRole::Imu).ok());
    for (const char* name : {"seq_z", "seq"}) {
      engine::DatasetImport imp;
      imp.path = root / name;
      imp.reader = "euroc_asl";
      imp.bindings = {{"lidar0", "lidar"}, {"imu0", "imu"}};
      const auto d = e->import_dataset(imp).value();
      engine::TaskSpec spec;
      spec.kind = "lidar_imu";
      spec.name = name;
      spec.sensors = {"lidar", "imu"};
      spec.dataset_ids = {d.id};
      ASSERT_TRUE(e->create_task(spec).ok());
    }
  }
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    QWidget* tasks = open_tab(w, "Tasks");
    auto* list = tasks->findChild<QListWidget*>();
    ASSERT_EQ(list->count(), 2);
    QPushButton* review = button(tasks, "Review recording…");
    ASSERT_NE(review, nullptr);
    // Rotation about z only: the x and y bars stay short, Calibrate stays disabled at the end.
    list->setCurrentRow(0);
    bool flat_enabled = true;
    QString flat_hints, caution;
    on_modal([&](QWidget* m) {
      auto* win = qobject_cast<LidarImuCaptureWindow*>(m);
      ASSERT_NE(win, nullptr);
      win->show_scan(win->session().scan_count() - 1);
      flat_enabled = button(m, "Calibrate")->isEnabled();
      flat_hints = m->findChild<QLabel*>("lidar_imu_hints")->text();
      caution = m->findChild<QLabel*>("lidar_imu_caution")->text();
      qobject_cast<QDialog*>(m)->reject();
    });
    review->click();
    EXPECT_FALSE(flat_enabled);
    EXPECT_TRUE(flat_hints.contains("rotate more about x")) << flat_hints.toStdString();
    EXPECT_TRUE(caution.contains("KI-4")) << caution.toStdString();
    // Rotation about every axis: disabled at the start, enabled at the end; Calibrate creates the task.
    list->setCurrentRow(1);
    bool disabled_at_start = false, enabled_at_end = false;
    on_modal([&](QWidget* m) {
      auto* win = qobject_cast<LidarImuCaptureWindow*>(m);
      ASSERT_NE(win, nullptr);
      disabled_at_start = !button(m, "Calibrate")->isEnabled();
      for (std::size_t i = 0; i < win->session().scan_count(); i += 7) win->show_scan(i);
      win->show_scan(win->session().scan_count() - 1);
      enabled_at_end = button(m, "Calibrate")->isEnabled();
      win->calibrate();
    });
    review->click();
    EXPECT_TRUE(disabled_at_start);
    EXPECT_TRUE(enabled_at_end);
    button(tasks, "Cancel run")->click();  // the run itself is tested elsewhere
    wait_run(tasks);
    ASSERT_EQ(list->count(), 3);
    EXPECT_TRUE(list->item(2)->text().startsWith("LiDAR-IMU (reviewed)"));
    w.close();
  }
  auto e = Engine::open_workspace(root / "ws").value();
  const auto ts = e->store().tasks();
  ASSERT_EQ(ts.size(), 3u);
  EXPECT_EQ(ts[2].kind, "lidar_imu");
  EXPECT_EQ(ts[2].sensors, ts[1].sensors);
  e.reset();
  fs::remove_all(root);
}

TEST(GuiFlow, LidarCameraRecordingReviewPicksTheFrameTheRunUses) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_lcr_" + new_id("t"));
  mscal::testing::LidarCameraScene scene;
  render_board_frames(root / "intrinsics", 30, scene.K, scene.size, 11);
  scene.write_kitti_raw(root / "scene", 0.01, 7);
  {
    auto e = Engine::create_workspace(root / "ws", "lidar rig", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("lidar0", model::SensorRole::Lidar).ok());
    engine::DatasetImport di;
    di.path = root / "intrinsics";
    di.reader = "image_folder";
    di.name = "board";
    di.bindings["images"] = "cam0";
    const auto d = e->import_dataset(di).value();
    engine::TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.name = "cam0 intrinsics";
    spec.sensors = {"cam0"};
    spec.dataset_ids = {d.id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    spec.settings["max_detect_frames"] = 0;
    const auto t = e->create_task(spec).value();
    const auto r = e->start_run(t.id).value()->wait().value();
    ASSERT_TRUE(e->adopt(e->validate(r.id, model::ValidationMode::Acceptance).value().id, "t").ok());
    engine::DatasetImport ds;
    ds.path = root / "scene";
    ds.reader = "kitti_raw";
    ds.name = "scene";
    ds.bindings = {{"image_00", "cam0"}, {"velodyne_points", "lidar0"}};
    ASSERT_TRUE(e->import_dataset(ds).ok());
  }
  engine::LidarCameraCaptureStatus review;
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
    auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
    auto* next = wf->findChild<QPushButton*>("next_button");
    ASSERT_EQ(next->text(), "Create task…");
    next->click();
    QWidget* tasks = w.tabs()->currentWidget();
    tasks->findChild<TargetEditor*>()->set_value({{"type", "checkerboard_set"}, {"square_size_m", scene.square}});
    bool disabled_at_start = false, enabled_after = false;
    QString caution, hints;
    std::size_t lidar_px = 0;
    on_modal([&](QWidget* m) {
      auto* win = qobject_cast<LidarCameraCaptureWindow*>(m);
      ASSERT_NE(win, nullptr);
      disabled_at_start = !button(m, "Calibrate")->isEnabled();
      button(m, "Next searched frame")->click();
      enabled_after = button(m, "Calibrate")->isEnabled();
      review = win->session().status();
      lidar_px = win->session().frame(0).value().lidar_px.size();
      caution = m->findChild<QLabel*>("lidar_camera_caution")->text();
      hints = m->findChild<QLabel*>("lidar_camera_hints")->text();
      win->calibrate();
    });
    button(tasks, "Review recording…")->click();
    EXPECT_TRUE(disabled_at_start);  // one of the two searched frames looked at
    EXPECT_TRUE(enabled_after);
    EXPECT_GE(review.boards, review.required_boards);
    EXPECT_GE(review.diversity, review.required_diversity);
    EXPECT_GT(lidar_px, 0u);  // the scan is drawn in under the default prior
    EXPECT_TRUE(caution.contains("KI-2")) << caution.toStdString();
    EXPECT_TRUE(hints.contains("show only in the run")) << hints.toStdString();
    EXPECT_EQ(review.area_source, "validated");  // the adopted intrinsics' area of use, as the run binds it
    EXPECT_TRUE(hints.contains("Intrinsics area of use: r ≤")) << hints.toStdString();
    wait_run(tasks);
    w.close();
  }
  // The window picked the frame the run used, with the same boards.
  auto e = Engine::open_workspace(root / "ws").value();
  const auto runs = e->store().runs();
  const auto it = std::find_if(runs.begin(), runs.end(), [](const model::Run& r) { return r.kind == "lidar_camera"; });
  ASSERT_NE(it, runs.end());
  ASSERT_EQ(it->status, model::RunStatus::Succeeded) << it->message;
  EXPECT_EQ(it->diagnostics["camera_frame"].get<std::size_t>(), review.best_frame);
  EXPECT_EQ(it->diagnostics["boards_detected"].get<std::size_t>(), review.boards_detected);
  EXPECT_EQ(it->settings["target"]["type"], "checkerboard_set");
  e.reset();
  fs::remove_all(root);
}

TEST(GuiFlow, LidarCameraAdoptedWithCautionThenOutdatedByRecalibration) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_lc_" + new_id("t"));
  mscal::testing::LidarCameraScene scene;
  render_board_frames(root / "intrinsics", 30, scene.K, scene.size, 11);
  scene.write_kitti_raw(root / "scene", 0.01, 7);
  {
    auto e = Engine::create_workspace(root / "ws", "lidar rig", model::WorkspaceKind::Project).value();
    ASSERT_TRUE(e->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(e->add_sensor("lidar0", model::SensorRole::Lidar).ok());
    engine::DatasetImport di;
    di.path = root / "intrinsics";
    di.reader = "image_folder";
    di.name = "board";
    di.bindings["images"] = "cam0";
    const auto d = e->import_dataset(di).value();
    engine::TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.name = "cam0 intrinsics";
    spec.sensors = {"cam0"};
    spec.dataset_ids = {d.id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    spec.settings["max_detect_frames"] = 0;
    const auto t = e->create_task(spec).value();
    const auto r = e->start_run(t.id).value()->wait().value();
    ASSERT_TRUE(e->adopt(e->validate(r.id, model::ValidationMode::Acceptance).value().id, "t").ok());
    engine::DatasetImport ds;
    ds.path = root / "scene";
    ds.reader = "kitti_raw";
    ds.name = "scene";
    ds.bindings = {{"image_00", "cam0"}, {"velodyne_points", "lidar0"}};
    ASSERT_TRUE(e->import_dataset(ds).ok());
  }
  MainWindow w;
  w.show();
  ASSERT_TRUE(w.open_workspace(QString::fromStdString((root / "ws").string())));
  auto* wf = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
  auto* next = wf->findChild<QPushButton*>("next_button");
  // The LiDAR-camera step: create (the boards of the scene, not the intrinsics board), run, validate, adopt.
  ASSERT_EQ(next->text(), "Create task…");
  next->click();
  QWidget* tasks = w.tabs()->currentWidget();
  tasks->findChild<TargetEditor*>()->set_value({{"type", "checkerboard_set"}, {"square_size_m", scene.square}});
  button(tasks, "Create task")->click();
  open_tab(w, "Workflow");
  next->click();  // Open task
  button(tasks, "Run")->click();
  wait_run(tasks);
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Validate") << step_of(wf, "lidar_camera")->summary;
  next->click();
  auto* validations = w.tabs()->currentWidget()->findChild<QTableWidget*>("validations");
  ASSERT_TRUE(wait_until([&] { return validations->rowCount() == 1; }, 60000));
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Adopt…") << step_of(wf, "lidar_camera")->summary;
  on_modal([](QWidget* m) { qobject_cast<QDialog*>(m)->accept(); });
  next->click();
  open_tab(w, "Workflow");
  // Adopted, but never shown as plainly done: Workflow, header, Status and the viewer carry the caution.
  EXPECT_EQ(step_of(wf, "lidar_camera")->label, "Adopted as candidate — accuracy not formally accepted");
  bool header = false;
  for (auto* l : wf->findChildren<QLabel*>()) header = header || l->text().contains("without formal accuracy acceptance");
  EXPECT_TRUE(header);
  EXPECT_EQ(status_row_label(w, "lidar_camera"), "Adopted as candidate — accuracy not formally accepted");
  open_tab(w, "Workflow");
  wf->select_step(step_of(wf, "lidar_camera")->slot_key);
  button(wf, "View result")->click();
  EXPECT_NE(w.tabs()->currentWidget()->findChild<ResultView*>()->evidence().caution.find("not formally accepted"), std::string::npos);

  // Recalibrate the intrinsics (run, validate, adopt): the LiDAR-camera result becomes outdated.
  open_tab(w, "Workflow");
  wf->select_step(step_of(wf, "camera_intrinsics")->slot_key);
  button(wf, "Open task")->click();
  button(tasks, "Run")->click();
  wait_run(tasks);
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Validate");
  next->click();
  ASSERT_TRUE(wait_until([&] {
    return w.tabs()->currentWidget()->findChild<QTableWidget*>("validations")->rowCount() >= 1;
  }, 30000));
  open_tab(w, "Workflow");
  ASSERT_EQ(next->text(), "Adopt…");
  on_modal([](QWidget* m) { qobject_cast<QDialog*>(m)->accept(); });
  next->click();
  open_tab(w, "Workflow");
  const auto* lc = step_of(wf, "lidar_camera");
  EXPECT_EQ(lc->label, "Outdated — upstream result changed");
  EXPECT_EQ(lc->action, engine::StepAction::Rerun);
  EXPECT_EQ(next->text(), "Run again");
  EXPECT_EQ(status_row_label(w, "lidar_camera"), "Outdated — upstream result changed");
  w.close();
  fs::remove_all(root);
}

// A made-up second method of a kind, to see which one a new task is given. It is never run.
class OtherMethod final : public algorithms::Algorithm {
 public:
  OtherMethod() {
    info_.id = "test.other_camera_imu", info_.version = "1.0.0", info_.kind = "camera_imu", info_.title = "Other method";
    info_.sensors = {{model::SensorRole::Camera, "camera"}, {model::SensorRole::Imu, "imu"}};
  }
  const algorithms::AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const Json&) const override { return ok_status(); }
  algorithms::RunOutput run(const algorithms::RunContext&) override { return {}; }

 private:
  algorithms::AlgorithmInfo info_;
};

// Last in this file: the method stays registered for what runs after it in the same process.
TEST(GuiFlow, ANewTaskGetsTheDefaultMethodOfItsKind) {
  ui_test::App app;
  algorithms::Registry::builtin().add(std::make_shared<OtherMethod>());
  const auto def = algorithms::Registry::builtin().default_for("camera_imu");
  ASSERT_NE(def, nullptr);
  const fs::path root = fs::temp_directory_path() / ("mscal_flow_default_" + new_id("t"));
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_or_create(QString::fromStdString(root.string())));
    QWidget* tasks = open_tab(w, "Tasks");
    QComboBox* method = nullptr;
    for (auto* c : tasks->findChildren<QComboBox*>()) if (c->findData("test.other_camera_imu") >= 0) method = c;
    ASSERT_NE(method, nullptr);
    method->setCurrentIndex(method->findData("test.other_camera_imu"));  // as after a look at a task with this method
    button(tasks, "New task")->click();
    EXPECT_EQ(method->currentData().toString(), qs(def->info().id));
    method->setCurrentIndex(method->findData("test.other_camera_imu"));  // the other one can still be chosen
    tasks->findChild<QLineEdit*>("task_name")->setText("kept");
    open_tab(w, "Workflow"), open_tab(w, "Tasks");
    EXPECT_EQ(method->currentData().toString(), "test.other_camera_imu");
  }
  fs::remove_all(root);
}

}  // namespace
}  // namespace mscal::gui
