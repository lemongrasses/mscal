// The GUI on a workspace with an adopted result of a method that this program does not have (KI-43): History, Status, the
// Workflow page and the simple page say "candidate" and why, in the engine's words. Offscreen; see test_unknown_method.cpp.

#include <gtest/gtest.h>

#include <cstdlib>

#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QTreeWidget>

#include "gui.hpp"
#include "gui_test_util.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/workflow.hpp"
#include "input_scene.hpp"
#include "pose_scene.hpp"
#include "tree_path.hpp"

namespace mscal::gui {
namespace {

namespace fs = std::filesystem;
using ui_test::open_tab;

TEST(GuiUnknownMethod, ItsAdoptedResultIsACandidateOnEveryPage) {
  ui_test::App app;
  const fs::path root = fs::temp_directory_path() / ("mscal_gui_unknown_" + new_id("t"));
  ASSERT_EQ(std::system(("'" + mscal::testing::tree_path(MSCAL_FOREIGN_WORKSPACE) + "' '" + root.string() + "' adopt").c_str()), 0);
  ASSERT_EQ(algorithms::Registry::builtin().algorithm("foreign.camera_imu"), nullptr);
  const QString expected = QString("Adopted as candidate — ") + engine::kMethodNotKnown;
  {
    MainWindow w;
    w.show();
    ASSERT_TRUE(w.open_or_create(QString::fromStdString(root.string())));
    auto* runs = open_tab(w, "History")->findChild<QTableWidget*>("runs");
    ASSERT_NE(runs, nullptr);
    ASSERT_EQ(runs->rowCount(), 1);
    EXPECT_EQ(runs->item(0, 2)->text(), expected);
    EXPECT_EQ(runs->item(0, 2)->foreground().color(), QColor(phase_color(engine::StepPhase::Adopted, true)));
    EXPECT_NE(runs->item(0, 2)->foreground().color(), QColor(phase_color(engine::StepPhase::Adopted, false)));
    auto* in_use = open_tab(w, "Status")->findChild<QTableWidget*>();
    ASSERT_NE(in_use, nullptr);
    ASSERT_EQ(in_use->rowCount(), 1);
    EXPECT_EQ(in_use->item(0, 4)->text(), expected);
    EXPECT_TRUE(in_use->item(0, 4)->toolTip().contains("not known to this version")) << in_use->item(0, 4)->toolTip().toStdString();
    auto* workflow = qobject_cast<WorkflowPage*>(open_tab(w, "Workflow"));
    ASSERT_NE(workflow, nullptr);
    QStringList states;
    for (QTreeWidgetItemIterator it(workflow->findChild<QTreeWidget*>("steps")); *it; ++it) states << (*it)->text(2);
    EXPECT_TRUE(states.contains("✓ " + expected)) << states.join(" | ").toStdString();
  }
  {
    auto e = engine::Engine::open_workspace(root).value();
    SimplePage page;
    page.set_engine(e.get());
    page.choose(engine::CollectKind::CameraImu);
    EXPECT_TRUE(page.findChild<QPushButton*>("simple_camera_imu")->text().contains("✓ candidate"));  // the step, not "✓ done"
    EXPECT_EQ(page.findChild<QLabel*>("simple_headline")->text(), "Candidate in use");
    EXPECT_TRUE(page.findChild<QLabel*>("simple_hint")->text().startsWith(expected)) << page.findChild<QLabel*>("simple_hint")->text().toStdString();
  }
  fs::remove_all(root);
  fs::remove_all(root.string() + "_recording");
}

// The candidate this version does know (KI-46): the simple page says of an adopted camera + IMU result what Status says, for each of its methods.
TEST(GuiKnownCandidate, TheSimplePageSaysCandidateWhenTheMethodIsOne) {
  ui_test::App app;
  int candidates = 0, accepted = 0;
  for (const auto& method : algorithms::Registry::builtin().algorithms_for("camera_imu")) {
    SCOPED_TRACE(method->info().id);
    const bool candidate = !method->info().caution.empty();
    ++(candidate ? candidates : accepted);
    const fs::path root = fs::temp_directory_path() / ("mscal_gui_known_" + new_id("t"));
    {
      auto e = engine::Engine::create_workspace(root, "known", model::WorkspaceKind::Project).value();
      const std::string cam = e->add_sensor("cam0", model::SensorRole::Camera).value().id, imu = e->add_sensor("imu0", model::SensorRole::Imu).value().id;
      model::Run r = testing::pose_run("camera_imu");
      r.id = new_id("run"), r.algorithm_id = method->info().id, r.sensors = {cam, imu};
      ASSERT_TRUE(e->store().begin_run(r).ok());
      r = e->store().seal_run(r).value();
      model::Validation v = testing::pose_validation(model::Outcome::Passed);
      v.run_id = r.id;
      v = e->store().add_validation(v).value();
      model::AdoptionEvent ev;
      ev.type = "adopt", ev.slot_key = model::slot_key(r.kind, r.sensors), ev.run_id = r.id, ev.validation_id = v.id;
      ASSERT_TRUE(e->store().append_event(ev).ok());
      SimplePage page;
      page.set_engine(e.get());
      page.choose(engine::CollectKind::CameraImu);
      const QString step = page.findChild<QPushButton*>("simple_camera_imu")->text(), hint = page.findChild<QLabel*>("simple_hint")->text();
      EXPECT_TRUE(step.contains(candidate ? "✓ candidate" : "✓ done")) << step.toStdString();
      EXPECT_EQ(page.findChild<QLabel*>("simple_headline")->text(), candidate ? "Candidate in use" : "Calibrated");
      EXPECT_TRUE(hint.startsWith(candidate ? "Adopted as candidate — accuracy not formally accepted" : "This result is in use")) << hint.toStdString();
    }
    fs::remove_all(root);
  }
  EXPECT_GE(candidates, 1);  // the turning from the gyro
  EXPECT_GE(accepted, 1);
}

// A result of an accepted method on a camera calibration that is not accepted, and on our own: the pages follow the engine.
TEST(GuiKnownCandidate, AResultOnAnUnacceptedCameraCalibrationIsACandidateOnThePages) {
  ui_test::App app;
  for (const auto from : {testing::CameraFrom::Ours, testing::CameraFrom::Kalibr, testing::CameraFrom::UnknownMethod, testing::CameraFrom::CandidateExport}) {
    SCOPED_TRACE(static_cast<int>(from));
    const bool candidate = from == testing::CameraFrom::UnknownMethod || from == testing::CameraFrom::CandidateExport;
    const QString expected = candidate ? "Adopted as candidate — accuracy not formally accepted" : "Adopted";
    const fs::path root = fs::temp_directory_path() / ("mscal_gui_input_" + new_id("t"));
    const auto scene = testing::input_scene(root, from);
    {
      MainWindow w;
      w.show();
      ASSERT_TRUE(w.open_or_create(QString::fromStdString((root / "ws").string())));
      auto* runs = open_tab(w, "History")->findChild<QTableWidget*>("runs");
      ASSERT_NE(runs, nullptr);
      QStringList states;
      for (int i = 0; i < runs->rowCount(); ++i) states << runs->item(i, 2)->text();
      EXPECT_TRUE(states.contains(expected)) << states.join(" | ").toStdString();
      auto* in_use = open_tab(w, "Status")->findChild<QTableWidget*>();
      ASSERT_NE(in_use, nullptr);
      int cautions = 0;
      for (int i = 0; i < in_use->rowCount(); ++i) cautions += in_use->item(i, 4)->toolTip().contains("Uses a camera calibration") ? 1 : 0;
      EXPECT_EQ(cautions, candidate ? 1 : 0);
    }
    {
      auto e = engine::Engine::open_workspace(root / "ws").value();
      SimplePage page;
      page.set_engine(e.get());
      page.choose(engine::CollectKind::CameraImu);
      EXPECT_TRUE(page.findChild<QPushButton*>("simple_camera_imu")->text().contains(candidate ? "✓ candidate" : "✓ done"));
      EXPECT_EQ(page.findChild<QLabel*>("simple_headline")->text(), candidate ? "Candidate in use" : "Calibrated");
      // The dialog that takes it into use names the calibration too.
      const auto preview = e->preview_adopt(scene.validation_id);
      ASSERT_TRUE(preview.ok()) << preview.error().to_string();
      AdoptDialog dialog(preview.value());
      const auto* caution = dialog.findChild<QLabel*>("adopt_caution");
      ASSERT_EQ(caution != nullptr, candidate);
      if (caution) EXPECT_TRUE(caution->text().contains("Uses a camera calibration whose accuracy is not accepted")) << caution->text().toStdString();
      if (caution) EXPECT_TRUE(caution->text().contains("computed with a calibration that is not accepted itself")) << caution->text().toStdString();
    }
    fs::remove_all(root);
  }
}

// The adopt dialog says why: the method has a caution of its own (word for word as before), or only what it was computed with is
// not accepted. With both, the method's sentence stands and both cautions follow.
TEST(GuiKnownCandidate, TheAdoptDialogSaysWhetherItIsTheMethodOrOnlyAnInput) {
  ui_test::App app;
  int own = 0, only_input = 0;
  for (const auto& method : algorithms::Registry::builtin().algorithms_for("camera_imu")) {
    for (const auto from : {testing::CameraFrom::Ours, testing::CameraFrom::UnknownMethod}) {
      SCOPED_TRACE(method->info().id + " " + std::to_string(static_cast<int>(from)));
      const std::string& of_method = method->info().caution;
      const bool input = from == testing::CameraFrom::UnknownMethod;
      const fs::path root = fs::temp_directory_path() / ("mscal_gui_adopt_" + new_id("t"));
      const auto scene = testing::input_scene(root, from, false, method->info().id);
      {
        auto e = engine::Engine::open_workspace(root / "ws").value();
        const auto p = e->preview_adopt(scene.validation_id);
        ASSERT_TRUE(p.ok()) << p.error().to_string();
        EXPECT_EQ(p.value().only_inputs, input && of_method.empty());
        AdoptDialog dialog(p.value());
        const auto* label = dialog.findChild<QLabel*>("adopt_caution");
        ASSERT_EQ(label != nullptr, input || !of_method.empty());
        if (label) {
          const QString why = of_method.empty() ? "The checks passed, but the result was computed with a calibration that is not accepted itself. "
                                                : "The checks passed; they cannot detect this kind's known accuracy problems. ";
          EXPECT_TRUE(label->text().endsWith("<b>Accuracy not formally accepted.</b> " + why + "Adopting makes the result Active (exports carry the limitation).<br>" +
                                             QString::fromStdString(p.value().caution).toHtmlEscaped() + "</p>"))
              << label->text().toStdString();
          EXPECT_EQ(label->text().contains("Uses a camera calibration whose accuracy is not accepted"), input);
          ++(of_method.empty() ? only_input : own);
        }
      }
      fs::remove_all(root);
    }
  }
  EXPECT_GE(own, 1);
  EXPECT_GE(only_input, 1);
}

}  // namespace
}  // namespace mscal::gui
