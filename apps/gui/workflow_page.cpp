// Workflow page: the rig's sensors, the calibrations they need (in dependency order, with state) and
// the next step. The plan comes from engine::plan_workflow; this page only presents it and sends the
// user to the page that does a step (Navigator).

#include <QApplication>
#include <QFileDialog>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QSplitter>
#include <QTextBrowser>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {
namespace {

using engine::StepAction;
using engine::StepState;
using engine::WorkflowStep;

struct StateLook {
  QString text;
  QString color;
};

QString phase_icon(engine::StepPhase p) {
  switch (p) {
    case engine::StepPhase::NotStarted: return "○";
    case engine::StepPhase::NeedsData: return "○";
    case engine::StepPhase::Waiting: return "◌";
    case engine::StepPhase::Running: return "…";
    case engine::StepPhase::RunFailed: return "✗";
    case engine::StepPhase::Cancelled: return "■";
    case engine::StepPhase::NotValidated: return "●";
    case engine::StepPhase::ValidationFailed: return "✗";
    case engine::StepPhase::Validated: return "●";
    case engine::StepPhase::Adopted: return "✓";
    case engine::StepPhase::Outdated: return "↻";
  }
  return "?";
}

// How a step's state reads (label from the engine) and looks; a deferred step keeps its state.
StateLook look(const WorkflowStep& s) {
  QString text = phase_icon(s.phase) + " " + qs(s.label);
  if (s.deferred) text += "  · not now";
  return {text, phase_color(s.phase, !s.caution.empty())};
}

QString action_label(StepAction a) {
  switch (a) {
    case StepAction::None: return {};
    case StepAction::ImportData: return "Import data…";
    case StepAction::DoUpstream: return "Show the step it needs";
    case StepAction::CreateTask: return "Create task…";
    case StepAction::RunTask: return "Open task";
    case StepAction::ReviewRun: return "Review the run";
    case StepAction::Validate: return "Validate";
    case StepAction::ReviewValidation: return "Review the validation";
    case StepAction::Adopt: return "Adopt…";
    case StepAction::Rerun: return "Run again";
    case StepAction::Revalidate: return "Validate again";
    case StepAction::CheckData: return "Check the data";
  }
  return {};
}

QString stage_title(int stage) {
  return stage == 0 ? QString("Stage 1 — no prerequisites")
                    : QString("Stage %1 — uses results of the stages above").arg(stage + 1);
}

}  // namespace

QString phase_color(engine::StepPhase phase, bool caution) {
  switch (phase) {
    case engine::StepPhase::NotStarted: return ink::kPlain;
    case engine::StepPhase::NeedsData:
    case engine::StepPhase::Waiting:
    case engine::StepPhase::Cancelled: return ink::kQuiet;
    case engine::StepPhase::Running:
    case engine::StepPhase::NotValidated:
    case engine::StepPhase::Validated: return ink::kStep;
    case engine::StepPhase::RunFailed:
    case engine::StepPhase::ValidationFailed:
    case engine::StepPhase::Outdated: return ink::kBad;
    case engine::StepPhase::Adopted: return caution ? ink::kCareful : ink::kGood;
  }
  return ink::kPlain;
}

WorkflowPage::WorkflowPage(QWidget* parent) : Page(parent) {
  auto* lay = new QVBoxLayout(this);
  header_ = new QLabel;
  header_->setTextFormat(Qt::RichText);
  lay->addWidget(header_);

  auto* next_box = new QGroupBox("Next step");
  next_box->setObjectName("next_box");
  auto* nl = new QHBoxLayout(next_box);
  auto* ntext = new QVBoxLayout;
  next_title_ = new QLabel;
  next_title_->setTextFormat(Qt::RichText);
  next_text_ = new QLabel;
  next_text_->setWordWrap(true);
  ntext->addWidget(next_title_);
  ntext->addWidget(next_text_);
  nl->addLayout(ntext, 1);
  next_btn_ = new QPushButton;
  next_btn_->setObjectName("next_button");
  next_btn_->setMinimumHeight(36);
  set_role(next_btn_, "main");
  nl->addWidget(next_btn_, 0, Qt::AlignVCenter);
  lay->addWidget(next_box);

  auto* split = new QSplitter(Qt::Horizontal);
  auto* left = new QWidget;
  auto* ll = new QVBoxLayout(left);
  ll->setContentsMargins(0, 0, 0, 0);
  auto* sensors_title = new QLabel("<b>Sensors</b>");
  ll->addWidget(sensors_title);
  sensors_ = new QListWidget;
  sensors_->setObjectName("sensors");
  sensors_->setWordWrap(true);
  sensors_->setSpacing(2);
  left->setMinimumWidth(240);
  ll->addWidget(sensors_, 1);
  auto* setup_btn = new QPushButton("Sensors && data…");
  setup_btn->setToolTip("Add sensors and import recordings (Sensors & datasets tab)");
  ll->addWidget(setup_btn);
  notes_ = new QLabel;
  notes_->setWordWrap(true);
  notes_->setTextFormat(Qt::RichText);
  ll->addWidget(notes_);
  split->addWidget(left);

  auto* right = new QWidget;
  auto* rl = new QVBoxLayout(right);
  rl->setContentsMargins(0, 0, 0, 0);
  auto* top = new QHBoxLayout;
  top->addWidget(new QLabel("<b>Calibrations</b> (order follows the sensors and what each calibration needs)"), 1);
  auto* check_btn = new QPushButton("Check data");
  check_btn->setToolTip("Re-check the dataset fingerprints (reads the files)");
  top->addWidget(check_btn);
  sensors_title->setMinimumHeight(check_btn->sizeHint().height());  // both titles, and what is below them, on one line
  rl->addLayout(top);
  steps_ = new QTreeWidget;
  steps_->setObjectName("steps");
  steps_->setColumnCount(3);
  steps_->setHeaderLabels({"Calibration", "Sensors", "State"});
  steps_->setRootIsDecorated(false);
  steps_->header()->setStretchLastSection(true);
  rl->addWidget(steps_, 3);
  details_ = new QTextBrowser;
  details_->setObjectName("details");
  details_->setOpenLinks(false);
  rl->addWidget(details_, 2);
  auto* btns = new QHBoxLayout;
  action_btn_ = new QPushButton;
  task_btn_ = new QPushButton("Open task");
  result_btn_ = new QPushButton("View result");
  export_btn_ = new QPushButton("Export…");
  defer_btn_ = new QPushButton("Not now");
  defer_btn_->setObjectName("defer_button");
  for (auto* b : {action_btn_, task_btn_, result_btn_, export_btn_}) btns->addWidget(b);
  btns->addStretch(1);
  btns->addWidget(defer_btn_);
  connect(defer_btn_, &QPushButton::clicked, this, [this] {
    for (const auto& s : plan_.steps) {
      if (s.slot_key != selected_slot_ || !engine_) continue;
      if (auto st = engine::set_deferred(*engine_, s.slot_key, !s.deferred); !st.ok()) return show_error(this, st.error());
      emit status(s.deferred ? "Step back in the plan" : "Step set to \"not now\"");
      return refresh();
    }
  });
  rl->addLayout(btns);
  split->addWidget(right);
  split->setStretchFactor(0, 1);
  split->setStretchFactor(1, 3);
  split->setSizes({280, 1000});
  lay->addWidget(split, 1);

  connect(next_btn_, &QPushButton::clicked, this, &WorkflowPage::do_next);
  connect(action_btn_, &QPushButton::clicked, this, &WorkflowPage::do_selected);
  connect(check_btn, &QPushButton::clicked, this, &WorkflowPage::check_data);
  connect(export_btn_, &QPushButton::clicked, this, &WorkflowPage::export_selected);
  connect(setup_btn, &QPushButton::clicked, this, [this] {
    if (nav_.open_setup) nav_.open_setup();
  });
  connect(task_btn_, &QPushButton::clicked, this, [this] {
    for (const auto& s : plan_.steps) {
      if (s.slot_key == selected_slot_ && !s.task_id.empty() && nav_.open_task) nav_.open_task(s.task_id, false);
    }
  });
  connect(result_btn_, &QPushButton::clicked, this, [this] {
    for (const auto& s : plan_.steps) {
      if (s.slot_key == selected_slot_ && !s.run_id.empty() && nav_.open_run) {
        nav_.open_run(s.run_id, s.validation_id, Navigator::RunAction::View);
      }
    }
  });
  connect(sensors_, &QListWidget::currentItemChanged, this, [this](QListWidgetItem* it) {
    sensor_filter_ = it ? ss(it->data(Qt::UserRole).toString()) : "";
    rebuild();
  });
  connect(steps_, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem* it) {
    if (!it || it->data(0, Qt::UserRole).isNull()) return;
    show_step(it->data(0, Qt::UserRole).toInt());
  });
}

void WorkflowPage::refresh() {
  if (!engine_) {
    header_->setText("No workspace open. Use File → New project, New standalone or Open.");
    return;
  }
  plan_ = engine::plan_workflow(*engine_, false);
  rebuild();
}

void WorkflowPage::check_data() {
  if (!engine_) return;
  QApplication::setOverrideCursor(Qt::WaitCursor);
  plan_ = engine::plan_workflow(*engine_, true);
  QApplication::restoreOverrideCursor();
  rebuild();
  emit status("Dataset fingerprints checked");
}

void WorkflowPage::rebuild() {
  if (!engine_) return;
  const auto ws = engine_->store().workspace();
  std::map<std::string, std::string> names;
  for (const auto& s : plan_.sensors) names[s.id] = s.name;
  auto sensor_text = [&](const std::vector<std::string>& ids) {
    QStringList l;
    for (const auto& id : ids) l << qs(names.count(id) ? names[id] : id);
    return l.join(" + ");
  };

  // Header: how far the rig is.
  int suggested = 0, done = 0, cautioned = 0;
  for (const auto& s : plan_.steps) {
    if (!s.suggested) continue;
    ++suggested;
    if (s.state == StepState::Active) (s.caution.empty() ? done : cautioned)++;
  }
  QString progress = QString("%1 of %2 calibrations adopted").arg(done + cautioned).arg(suggested);
  if (cautioned) progress += QString(" (%1 without formal accuracy acceptance)").arg(cautioned);
  header_->setText(QString("<b>%1</b> — %2").arg(qs(ws.name).toHtmlEscaped(), progress));

  // Next step.
  next_btn_->setVisible(true);
  if (plan_.next >= 0) {
    const auto& s = plan_.steps[static_cast<std::size_t>(plan_.next)];
    next_title_->setText(QString("<b>%1</b> — %2").arg(qs(s.title).toHtmlEscaped(), sensor_text(s.sensors)));
    next_text_->setText(qs(s.summary));
    next_btn_->setText(action_label(s.action));
    next_btn_->setVisible(s.action != StepAction::None);
  } else if (plan_.sensors.empty()) {
    next_title_->setText("<b>Add the rig's sensors</b>");
    next_text_->setText("Name each camera, IMU and LiDAR, then import recordings and bind their streams to the sensors.");
    next_btn_->setText("Sensors && data…");
  } else if (suggested > 0 && done + cautioned == suggested) {
    next_title_->setText("<b>All suggested calibrations are adopted</b>");
    next_text_->setText("Export them from the Status tab, or select a step to look at its result.");
    next_btn_->setVisible(false);
  } else if (std::any_of(plan_.steps.begin(), plan_.steps.end(), [](const WorkflowStep& s) { return s.deferred; })) {
    next_title_->setText("<b>Only steps set to \"not now\" remain</b>");
    next_text_->setText("Select one and click \"Back in the plan\" when you have the data for it.");
    next_btn_->setVisible(false);
  } else {
    next_title_->setText("<b>Nothing to do right now</b>");
    next_text_->setText("The remaining steps wait for data or for earlier steps; see the list below.");
    next_btn_->setVisible(false);
  }

  // Sensors, with how many of their calibrations are done.
  sensors_->blockSignals(true);
  sensors_->clear();
  auto* all = new QListWidgetItem("All sensors");
  all->setData(Qt::UserRole, QString());
  sensors_->addItem(all);
  for (const auto& s : plan_.sensors) {
    QString text = qs(s.name) + "  ·  " + qs(model::to_string(s.role));
    if (!s.model.empty()) text += "  ·  " + qs(s.model);
    text += s.calibratable ? QString("\n%1 of %2 calibrations adopted · %3 data stream(s)").arg(s.active).arg(s.steps).arg(s.streams)
                           : QString("\nno calibration for this sensor type");
    auto* it = new QListWidgetItem(text);
    it->setData(Qt::UserRole, qs(s.id));
    if (s.calibratable && s.steps > 0 && s.active == s.steps) it->setForeground(QColor(ink::kGood));
    if (!s.calibratable) it->setForeground(QColor(ink::kQuiet));
    sensors_->addItem(it);
    if (s.id == sensor_filter_) sensors_->setCurrentItem(it);
  }
  if (!sensors_->currentItem()) sensors_->setCurrentRow(0);
  sensors_->blockSignals(false);

  // Steps grouped by stage; covered kinds with records at the end.
  steps_->blockSignals(true);
  steps_->clear();
  QTreeWidgetItem* select = nullptr;
  std::map<int, QTreeWidgetItem*> groups;
  QTreeWidgetItem* other = nullptr;
  for (std::size_t i = 0; i < plan_.steps.size(); ++i) {
    const auto& s = plan_.steps[i];
    if (!sensor_filter_.empty() && std::find(s.sensors.begin(), s.sensors.end(), sensor_filter_) == s.sensors.end()) continue;
    QTreeWidgetItem* parent = nullptr;
    if (!s.suggested) {
      if (!other) {
        other = new QTreeWidgetItem(steps_, {"Other calibrations with records (not suggested)"});
      }
      parent = other;
    } else {
      auto& g = groups[s.stage];
      if (!g) g = new QTreeWidgetItem(steps_, {stage_title(s.stage)});
      parent = g;
    }
    QFont bold = parent->font(0);
    bold.setBold(true);
    parent->setFont(0, bold);
    parent->setFlags(Qt::ItemIsEnabled);
    parent->setFirstColumnSpanned(true);
    const auto lk = look(s);
    auto* item = new QTreeWidgetItem(parent, {QString("%1. %2").arg(i + 1).arg(qs(s.title)), sensor_text(s.sensors), lk.text});
    item->setData(0, Qt::UserRole, static_cast<int>(i));
    item->setForeground(2, QColor(lk.color));
    if (static_cast<int>(i) == plan_.next) {
      QFont f = item->font(0);
      f.setBold(true);
      for (int c = 0; c < 3; ++c) item->setFont(c, f);
      item->setText(0, "▶ " + item->text(0));
    }
    if (s.slot_key == selected_slot_ || (!select && selected_slot_.empty() && static_cast<int>(i) == plan_.next)) select = item;
  }
  steps_->expandAll();
  for (int c = 0; c < 3; ++c) steps_->resizeColumnToContents(c);
  steps_->blockSignals(false);
  if (!select) {  // first step in view
    for (int g = 0; g < steps_->topLevelItemCount() && !select; ++g) {
      if (steps_->topLevelItem(g)->childCount() > 0) select = steps_->topLevelItem(g)->child(0);
    }
  }
  if (select) {
    steps_->setCurrentItem(select);
    show_step(select->data(0, Qt::UserRole).toInt());
  } else {
    show_step(-1);
  }

  QStringList notes;
  for (const auto& n : plan_.notes) notes << "• " + qs(n).toHtmlEscaped();
  notes_->setText(notes.isEmpty() ? QString() : QString("<span style='color:%1'>").arg(ink::kQuiet) + notes.join("<br>") + "</span>");
  notes_->setVisible(!notes.isEmpty());  // an empty line would lift the button above it off the row of the others
}

void WorkflowPage::show_step(int index) {
  const bool valid = index >= 0 && index < static_cast<int>(plan_.steps.size());
  action_btn_->setVisible(false);
  defer_btn_->setVisible(false);
  task_btn_->setEnabled(false);
  result_btn_->setEnabled(false);
  export_btn_->setEnabled(false);
  details_->setToolTip({});
  if (!valid) {
    selected_slot_.clear();
    details_->setHtml(plan_.steps.empty() ? "<p>No calibration steps yet.</p>" : "<p>Select a calibration.</p>");
    return;
  }
  const auto& s = plan_.steps[static_cast<std::size_t>(index)];
  selected_slot_ = s.slot_key;
  std::map<std::string, std::string> names;
  for (const auto& x : plan_.sensors) names[x.id] = x.name;
  std::map<std::string, const WorkflowStep*> by_slot;
  for (const auto& x : plan_.steps) by_slot[x.slot_key] = &x;
  QStringList sensors;
  for (const auto& id : s.sensors) sensors << qs(names.count(id) ? names[id] : id);
  const auto lk = look(s);
  // The engine's sentences hold times as they are stored; they are shown as on the other pages, the stored ones behind the text.
  QStringList stored;
  const auto words = [&](const std::string& said) {
    static const QRegularExpression time("\\b\\d{4}-\\d\\d-\\d\\dT\\d\\d:\\d\\d:\\d\\d(\\.\\d+)?Z");
    QString text = qs(said);
    for (auto all = time.globalMatch(qs(said)); all.hasNext();) {
      const QString t = all.next().captured();
      text.replace(t, local_time(ss(t)));
      stored << t;
    }
    return text.toHtmlEscaped();
  };

  QString h = QString("<h3 style='margin:0'>%1</h3><p style='margin:2px 0'>%2 &nbsp; <span style='color:%3'><b>%4</b></span></p>")
                  .arg(qs(s.title).toHtmlEscaped(), sensors.join(" + "), lk.color, lk.text);
  h += "<p>" + words(s.summary) + "</p>";
  if (!s.caution.empty()) {
    h += QString("<p style='%1padding:4px'><b>Caution:</b> ").arg(kCautionBox) + qs(s.caution).toHtmlEscaped() + "</p>";
  }
  h += "<table cellspacing='0' cellpadding='2'>";
  if (!s.upstream.empty()) {
    QStringList ups;
    for (const auto& u : s.upstream) {
      const bool missing = std::find(s.upstream_missing.begin(), s.upstream_missing.end(), u) != s.upstream_missing.end();
      const auto it = by_slot.find(u);
      QString name = it != by_slot.end() ? qs(it->second->title) : qs(u);
      if (it != by_slot.end()) {
        QStringList us;
        for (const auto& id : it->second->sensors) us << qs(names.count(id) ? names[id] : id);
        name += " (" + us.join(" + ") + ")";
      }
      ups << QString("<span style='color:%1'>%2</span> %3").arg(missing ? ink::kBad : ink::kGood, missing ? "✗" : "✓", name.toHtmlEscaped());
    }
    h += "<tr><td valign='top'><b>Needs</b></td><td>" + ups.join("<br>") + "</td></tr>";
  }
  QStringList recordings;
  for (const auto& id : s.datasets) {
    auto d = engine_->store().dataset(id);
    recordings << (d.ok() ? qs(d.value().name) : qs(id)).toHtmlEscaped();
  }
  h += "<tr><td valign='top'><b>Data</b></td><td>" + (recordings.isEmpty() ? QString("no suitable recording yet") : recordings.join(", ")) +
       "</td></tr>";
  if (!s.unsuitable.empty()) {
    QStringList why;
    for (const auto& u : s.unsuitable) why << QString("<span style='color:%1'>✗</span> ").arg(ink::kBad) + qs(u).toHtmlEscaped();
    h += "<tr><td valign='top'><b>Not suitable</b></td><td>" + why.join("<br>") + "</td></tr>";
  }
  if (!s.recording.empty()) h += "<tr><td valign='top'><b>Recording</b></td><td>" + qs(s.recording).toHtmlEscaped() + "</td></tr>";
  QStringList tasks;
  for (const auto& id : s.tasks) {
    auto t = engine_->store().task(id);
    tasks << (t.ok() ? qs(t.value().name) : qs(id)).toHtmlEscaped();
  }
  if (!tasks.isEmpty()) h += "<tr><td valign='top'><b>Tasks</b></td><td>" + tasks.join(", ") + "</td></tr>";
  h += "</table>";
  if (!s.details.empty()) {
    h += "<ul style='margin-top:4px'>";
    for (const auto& d : s.details) h += "<li>" + words(d) + "</li>";
    h += "</ul>";
  }
  details_->setHtml(h);
  details_->setToolTip(stored.join("\n"));

  action_btn_->setText(action_label(s.action));
  action_btn_->setVisible(s.action != StepAction::None);
  defer_btn_->setText(s.deferred ? "Back in the plan" : "Not now");
  defer_btn_->setToolTip(s.deferred ? "Consider this step again when choosing the next step"
                                    : "Skip this step when choosing the next step (its state is still shown)");
  defer_btn_->setVisible(s.suggested && s.state != StepState::Active);
  task_btn_->setEnabled(!s.task_id.empty());
  result_btn_->setEnabled(!s.run_id.empty());
  export_btn_->setEnabled(s.state == StepState::Active || s.state == StepState::ActiveNotValid);
}

void WorkflowPage::select_step(const std::string& slot_key) {
  selected_slot_ = slot_key;
  sensor_filter_.clear();
  rebuild();
}

void WorkflowPage::do_next() {
  if (plan_.next >= 0) return perform(plan_.next);
  if (plan_.sensors.empty() && nav_.open_setup) nav_.open_setup();
}

void WorkflowPage::do_selected() {
  for (std::size_t i = 0; i < plan_.steps.size(); ++i) {
    if (plan_.steps[i].slot_key == selected_slot_) return perform(static_cast<int>(i));
  }
}

void WorkflowPage::perform(int index) {
  if (!engine_ || index < 0 || index >= static_cast<int>(plan_.steps.size())) return;
  const WorkflowStep s = plan_.steps[static_cast<std::size_t>(index)];  // copy: navigation may refresh the plan
  switch (s.action) {
    case StepAction::None: return;
    case StepAction::ImportData:
      if (nav_.import_data) nav_.import_data();
      return;
    case StepAction::CheckData:
      if (nav_.open_setup) nav_.open_setup();
      return;
    case StepAction::DoUpstream:
      if (!s.upstream_missing.empty()) select_step(s.upstream_missing.front());
      else if (!s.upstream.empty()) select_step(s.upstream.front());
      return;
    case StepAction::CreateTask:
      if (nav_.new_task) nav_.new_task(engine::suggest_task(*engine_, s));
      return;
    case StepAction::RunTask:
      if (nav_.open_task) nav_.open_task(s.task_id, false);
      return;
    case StepAction::Rerun:
      if (nav_.open_task && !s.task_id.empty()) nav_.open_task(s.task_id, true);
      return;
    case StepAction::ReviewRun:
    case StepAction::ReviewValidation:
      if (nav_.open_run) nav_.open_run(s.run_id, s.validation_id, Navigator::RunAction::View);
      return;
    case StepAction::Validate:
    case StepAction::Revalidate:
      if (nav_.open_run) nav_.open_run(s.run_id, s.validation_id, Navigator::RunAction::Validate);
      return;
    case StepAction::Adopt:
      if (nav_.open_run) nav_.open_run(s.run_id, s.validation_id, Navigator::RunAction::Adopt);
      return;
  }
}

void WorkflowPage::export_selected() {
  if (!engine_ || selected_slot_.empty()) return;
  const QString dir = QFileDialog::getExistingDirectory(this, "Export to folder");
  if (dir.isEmpty()) return;
  engine::ExportOptions opts;
  opts.out_dir = ss(dir);
  auto r = engine_->export_slot(selected_slot_, opts);
  if (!r.ok()) return show_error(this, r.error());
  QString msg = export_heading(r.value()) + qs(r.value().dir.string());
  for (const auto& reason : r.value().reasons) msg += "\n• " + qs(reason);
  QMessageBox::information(this, "Export", msg);
}

}  // namespace mscal::gui
