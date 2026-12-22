#include <QAbstractSpinBox>
#include <QApplication>
#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QGuiApplication>
#include <QInputDialog>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QScreen>
#include <QStackedWidget>
#include <QStatusBar>
#include <QTabWidget>
#include <QVBoxLayout>

#include "build_info.hpp"
#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {

namespace {
// Turning the wheel scrolls the page. A number or a choice under the pointer is changed by it only after a click into it: else a
// setting would be changed by scrolling past it, without a word.
class WheelScrolls : public QObject {
 public:
  using QObject::QObject;
  bool eventFilter(QObject* o, QEvent* e) override {
    if (e->type() != QEvent::Wheel && e->type() != QEvent::Polish) return false;
    auto* w = qobject_cast<QWidget*>(o);
    if (!w || !(qobject_cast<QAbstractSpinBox*>(o) || qobject_cast<QComboBox*>(o))) return false;
    if (e->type() == QEvent::Polish) {  // Qt gives them the focus at the first turn of the wheel, before the turn is looked at
      if (w->focusPolicy() == Qt::WheelFocus) w->setFocusPolicy(Qt::StrongFocus);
      return false;
    }
    if (w->hasFocus()) return false;
    e->ignore();  // it goes on to what lies around it
    return true;
  }
};
}  // namespace

MainWindow::MainWindow() {
  put_on_look();
  setWindowTitle("mscal");
  resize(1280, 860);
  qApp->installEventFilter(new WheelScrolls(this));
  tabs_ = new QTabWidget;
  auto* workflow = new WorkflowPage;
  auto* status_page = new StatusPage;
  auto* setup = new SetupPage;
  auto* tasks = new TaskPage;
  auto* history = new HistoryPage;
  pages_ = {workflow, status_page, setup, tasks, history};
  tabs_->addTab(workflow, "Workflow");
  tabs_->addTab(status_page, "Status");
  tabs_->addTab(setup, "Sensors && datasets");
  tabs_->addTab(tasks, "Tasks && runs");
  tabs_->addTab(history, "History");
  auto* back = new QPushButton("‹ Simple view");
  back->setObjectName("simple_button");
  back->setFlat(true);
  connect(back, &QPushButton::clicked, this, [this] { show_simple(true); });
  tabs_->setCornerWidget(back, Qt::TopRightCorner);
  simple_ = new SimplePage;
  connect(simple_, &SimplePage::advanced, this, [this] { show_simple(false); });
  stack_ = new QStackedWidget;
  low_ = new QScrollArea;  // the tables and forms of Advanced need more height than a laptop has: there they scroll
  low_->setObjectName("advanced_scroll");
  low_->setFrameShape(QFrame::NoFrame);
  low_->setWidgetResizable(true);
  auto* around = new QWidget;  // its layout tells the scroll area when the tabs need more height; the tabs by themselves do not
  auto* all = new QVBoxLayout(around);
  all->setContentsMargins(0, 0, 0, 0);
  all->addWidget(tabs_);
  low_->setWidget(around);
  stack_->addWidget(low_);
  stack_->addWidget(simple_);
  setCentralWidget(stack_);
  // The Workflow page leads to the page that does a step: switch tab (which refreshes it), then act.
  Navigator nav;
  nav.open_setup = [this, setup] { tabs_->setCurrentWidget(setup); };
  nav.import_data = [this, setup] {
    tabs_->setCurrentWidget(setup);
    setup->import_dataset();
  };
  nav.new_task = [this, tasks](const engine::TaskSpec& spec) {
    tabs_->setCurrentWidget(tasks);
    tasks->prefill(spec);
  };
  nav.open_task = [this, tasks](const std::string& id, bool run) {
    tabs_->setCurrentWidget(tasks);
    tasks->open_task(id, run);
  };
  nav.open_run = [this, history](const std::string& run_id, const std::string& validation_id, Navigator::RunAction a) {
    tabs_->setCurrentWidget(history);
    history->focus(run_id, validation_id);
    if (a == Navigator::RunAction::Validate) history->validate(model::ValidationMode::Acceptance);
    if (a == Navigator::RunAction::Adopt) history->adopt();
  };
  workflow->set_navigator(std::move(nav));
  connect(simple_, &Page::changed, this, &MainWindow::refresh_all);
  connect(simple_, &Page::status, this, [this](const QString& m) { statusBar()->showMessage(m, 8000); });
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
    QMessageBox::about(this, "mscal", qs(version_line("mscal")) + "\nMulti-sensor calibration workbench");
  });
  pages_.front()->refresh();
  statusBar()->showMessage("Open or create a workspace (File menu).");
}

MainWindow::~MainWindow() { simple_->release(); }  // it records into the engine, which goes first

void MainWindow::show_simple(bool on) {
  if (on) simple_->refresh();
  else if (auto* p = tabs_->currentIndex() >= 0 ? pages_[static_cast<std::size_t>(tabs_->currentIndex())] : nullptr; p && engine_) p->refresh();
  stack_->setCurrentWidget(on ? static_cast<QWidget*>(simple_) : low_);
  if (on || isMaximized() || isFullScreen()) return;
  // Advanced opens as large as it needs, as far as the screen goes; its title bar stays on the screen.
  const QSize around = size() - stack_->size(), room = QGuiApplication::primaryScreen()->availableSize() - QSize(0, 40);
  resize(size().expandedTo((tabs_->minimumSizeHint() + around).boundedTo(room)));
}

bool MainWindow::open_or_create(const QString& dir) {
  if (QDir(dir).exists() && !QDir(dir).isEmpty()) return open_workspace(dir);
  auto e = Engine::create_workspace(ss(dir), ss(QDir(dir).dirName()), model::WorkspaceKind::Project);
  if (!e.ok()) {
    show_error(this, e.error());
    return false;
  }
  set_engine(std::move(e).value());
  return true;
}

void MainWindow::set_engine(std::unique_ptr<Engine> e) {
  simple_->release();
  engine_ = std::move(e);
  simple_->set_engine(engine_.get());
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
  simple_->refresh();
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
