#include <QApplication>
#include <QDir>
#include <QFileDialog>
#include <QInputDialog>
#include <QMenuBar>
#include <QMessageBox>
#include <QStatusBar>
#include <QTabWidget>

#include "gui.hpp"
#include "mscal/core/version.hpp"

namespace mscal::gui {

MainWindow::MainWindow() {
  setWindowTitle("mscal");
  resize(1280, 860);
  tabs_ = new QTabWidget;
  auto* status_page = new StatusPage;
  auto* setup = new SetupPage;
  auto* tasks = new TaskPage;
  auto* history = new HistoryPage;
  pages_ = {status_page, setup, tasks, history};
  tabs_->addTab(status_page, "Status");
  tabs_->addTab(setup, "Sensors && datasets");
  tabs_->addTab(tasks, "Tasks && runs");
  tabs_->addTab(history, "History");
  setCentralWidget(tabs_);
  for (auto* p : pages_) {
    connect(p, &Page::changed, this, &MainWindow::refresh_all);
    connect(p, &Page::status, this, [this](const QString& m) { statusBar()->showMessage(m, 8000); });
    p->setEnabled(false);
  }
  connect(tabs_, &QTabWidget::currentChanged, this, [this](int i) {
    if (i >= 0 && i < static_cast<int>(pages_.size()) && engine_) pages_[static_cast<std::size_t>(i)]->refresh();
  });

  auto* file = menuBar()->addMenu("&File");
  file->addAction("New project…", this, &MainWindow::new_project);
  file->addAction("New standalone calibration", this, &MainWindow::new_standalone);
  file->addSeparator();
  file->addAction("Open workspace…", this, &MainWindow::open_dialog);
  file->addAction("Open standalone…", this, &MainWindow::open_standalone);
  file->addSeparator();
  file->addAction("Quit", qApp, &QApplication::quit);
  auto* help = menuBar()->addMenu("&Help");
  help->addAction("About", this, [this] {
    QMessageBox::about(this, "mscal", QString("mscal %1\nMulti-sensor calibration workbench").arg(kVersion));
  });
  pages_.front()->refresh();
  statusBar()->showMessage("Open or create a workspace (File menu).");
}

MainWindow::~MainWindow() = default;

void MainWindow::set_engine(std::unique_ptr<Engine> e) {
  engine_ = std::move(e);
  for (auto* p : pages_) {
    p->set_engine(engine_.get());
    p->setEnabled(engine_ != nullptr);
  }
  if (engine_) {
    const auto ws = engine_->store().workspace();
    setWindowTitle("mscal — " + qs(ws.name) + " (" + qs(model::to_string(ws.kind)) + ")");
    statusBar()->showMessage("Opened " + qs(engine_->store().root().string()), 8000);
    for (const auto& r : engine_->store().open_report().aborted_runs) {
      statusBar()->showMessage("Run " + qs(r) + " was interrupted earlier and is recorded as aborted", 10000);
    }
  }
  refresh_all();
}

void MainWindow::refresh_all() {
  for (auto* p : pages_) p->refresh();
}

bool MainWindow::open_workspace(const QString& dir) {
  auto e = Engine::open_workspace(ss(dir));
  if (!e.ok()) {
    show_error(this, e.error());
    return false;
  }
  set_engine(std::move(e).value());
  return true;
}

void MainWindow::new_project() {
  const QString dir = QFileDialog::getExistingDirectory(this, "Choose an empty folder for the project");
  if (dir.isEmpty()) return;
  bool ok = false;
  const QString name = QInputDialog::getText(this, "New project", "Project name", QLineEdit::Normal, QDir(dir).dirName(), &ok);
  if (!ok) return;
  auto e = Engine::create_workspace(ss(dir), ss(name), model::WorkspaceKind::Project);
  if (!e.ok()) return show_error(this, e.error());
  set_engine(std::move(e).value());
}

void MainWindow::new_standalone() {
  auto e = Engine::create_standalone("");
  if (!e.ok()) return show_error(this, e.error());
  set_engine(std::move(e).value());
  statusBar()->showMessage("Standalone workspace kept at " + qs(engine_->store().root().string()), 10000);
}

void MainWindow::open_dialog() {
  const QString dir = QFileDialog::getExistingDirectory(this, "Open workspace folder");
  if (!dir.isEmpty()) open_workspace(dir);
}

void MainWindow::open_standalone() {
  const QString base = qs(store::WorkspaceStore::default_standalone_dir().string());
  const QString dir = QFileDialog::getExistingDirectory(this, "Open standalone workspace", base);
  if (!dir.isEmpty()) open_workspace(dir);
}

}  // namespace mscal::gui
