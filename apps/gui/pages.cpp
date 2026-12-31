#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFutureWatcher>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTableWidget>
#include <QTabWidget>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrent>

#include <optional>

#include "gui.hpp"
#include "look.hpp"

namespace mscal::gui {
namespace {

QTableWidget* make_table(const QStringList& headers) {
  auto* t = new QTableWidget(0, headers.size());
  t->setHorizontalHeaderLabels(headers);
  t->horizontalHeader()->setStretchLastSection(true);
  t->setSelectionBehavior(QAbstractItemView::SelectRows);
  t->setSelectionMode(QAbstractItemView::SingleSelection);
  t->setEditTriggers(QAbstractItemView::NoEditTriggers);
  t->verticalHeader()->setVisible(false);
  return t;
}

void set_row(QTableWidget* t, int r, const QStringList& cells, const QString& key = {}) {
  for (int c = 0; c < cells.size(); ++c) {
    auto* item = new QTableWidgetItem(cells[c]);
    if (c == 0 && !key.isEmpty()) item->setData(Qt::UserRole, key);
    t->setItem(r, c, item);
  }
}

// The stored time stands behind the shown one: so it can be found in an export or in what `mscal` prints.
void show_time(QTableWidget* t, int r, int c, const std::string& stored) {
  t->item(r, c)->setText(local_time(stored));
  t->item(r, c)->setToolTip(qs(stored));
}

QString color_for(const std::string& outcome) {
  if (outcome == "passed" || outcome == "succeeded" || outcome == "valid") return ink::kGood;
  if (outcome == "failed" || outcome == "not_converged" || outcome == "aborted") return ink::kBad;
  if (outcome == "information") return ink::kQuiet;  // a reported figure is neither good nor bad news
  return ink::kCareful;
}

// Runs `fn` on a worker thread and calls `done` on the GUI thread with its result.
// (Result<T> has no default constructor, so the value travels in a shared optional.)
template <class R>
void in_background(QObject* owner, std::function<R()> fn, std::function<void(const R&)> done) {
  auto out = std::make_shared<std::optional<R>>();
  auto* watcher = new QFutureWatcher<void>(owner);
  QObject::connect(watcher, &QFutureWatcher<void>::finished, owner, [watcher, done, out] {
    done(**out);
    watcher->deleteLater();
  });
  watcher->setFuture(QtConcurrent::run([fn, out] { out->emplace(fn()); }));
}

std::string sensor_name(Engine& e, const std::string& id) {
  auto s = e.find_sensor(id);
  return s.ok() ? s.value().name : id;
}

}  // namespace

// ================================================================ SetupPage

SetupPage::SetupPage(QWidget* parent) : Page(parent) {
  auto* lay = new QVBoxLayout(this);
  auto* sbox = new QGroupBox("Sensors");
  auto* sl = new QVBoxLayout(sbox);
  sensors_ = make_table({"Name", "Role", "Frame", "Model", "ID"});
  sl->addWidget(sensors_);
  auto* add = new QHBoxLayout;
  sensor_name_ = new QLineEdit;
  sensor_name_->setPlaceholderText("name, e.g. cam0");
  sensor_role_ = new QComboBox;
  sensor_role_->addItems({"camera", "imu", "lidar", "gnss"});
  sensor_model_ = new QLineEdit;
  sensor_model_->setPlaceholderText("hardware model (optional)");
  auto* add_btn = new QPushButton("Add sensor");
  add->addWidget(sensor_name_);
  add->addWidget(sensor_role_);
  add->addWidget(sensor_model_, 1);
  add->addWidget(add_btn);
  sl->addLayout(add);
  lay->addWidget(sbox, 1);

  auto* dbox = new QGroupBox("Datasets (referenced in place)");
  auto* dl = new QVBoxLayout(dbox);
  datasets_ = make_table({"Name", "Reader", "Streams", "Files", "Path", "ID"});
  dl->addWidget(datasets_);
  auto* dbtn = new QHBoxLayout;
  auto* imp = new QPushButton("Import dataset…");
  auto* chk = new QPushButton("Check fingerprint");
  dbtn->addWidget(imp);
  dbtn->addWidget(chk);
  dbtn->addStretch(1);
  dl->addLayout(dbtn);
  lay->addWidget(dbox, 2);

  auto* pbox = new QGroupBox("External parameters (not solved by mscal; usable as task inputs, never Active)");
  auto* pl = new QVBoxLayout(pbox);
  params_ = make_table({"Name", "Kind", "Sensors", "Source", "File", "ID"});
  pl->addWidget(params_);
  auto* pbtn = new QHBoxLayout;
  auto* pimp = new QPushButton("Import parameters…");
  pbtn->addWidget(pimp);
  pbtn->addStretch(1);
  pl->addLayout(pbtn);
  lay->addWidget(pbox, 1);
  connect(pimp, &QPushButton::clicked, this, &SetupPage::import_parameters);

  connect(add_btn, &QPushButton::clicked, this, &SetupPage::add_sensor);
  connect(imp, &QPushButton::clicked, this, &SetupPage::import_dataset);
  connect(chk, &QPushButton::clicked, this, &SetupPage::check_dataset);
}

void SetupPage::refresh() {
  sensors_->setRowCount(0);
  datasets_->setRowCount(0);
  params_->setRowCount(0);
  if (!engine_) return;
  for (const auto& p : engine_->parameter_sets()) {
    QStringList sensors;
    for (const auto& id : p.sensors) sensors << qs(sensor_name(*engine_, id));
    const int r = params_->rowCount();
    params_->insertRow(r);
    set_row(params_, r, {qs(p.name), qs(p.kind), sensors.join(", "),
                         qs(p.source.type + ": " + p.source.format + (p.source.selector.empty() ? "" : " " + p.source.selector)),
                         qs(p.source.file), qs(p.id)}, qs(p.id));
  }
  params_->resizeColumnsToContents();
  for (const auto& s : engine_->store().workspace().sensors) {
    const int r = sensors_->rowCount();
    sensors_->insertRow(r);
    set_row(sensors_, r, {qs(s.name), qs(model::to_string(s.role)), qs(s.frame_id), qs(s.model), qs(s.id)}, qs(s.id));
  }
  for (const auto& d : engine_->store().datasets()) {
    QStringList streams;
    for (const auto& b : d.streams) streams << qs(b.stream + " → " + sensor_name(*engine_, b.sensor_id));
    const int r = datasets_->rowCount();
    datasets_->insertRow(r);
    set_row(datasets_, r, {qs(d.name), qs(d.reader), streams.join(", "), QString::number(d.fingerprint.file_count),
                           qs(d.path), qs(d.id)}, qs(d.id));
  }
  sensors_->resizeColumnsToContents();
  datasets_->resizeColumnsToContents();
}

void SetupPage::add_sensor() {
  if (!engine_ || sensor_name_->text().isEmpty()) return;
  model::SensorRole role;
  model::parse_role(ss(sensor_role_->currentText()), &role);
  auto s = engine_->add_sensor(ss(sensor_name_->text()), role, "", ss(sensor_model_->text()));
  if (!s.ok()) return show_error(this, s.error());
  sensor_name_->clear();
  sensor_model_->clear();
  emit changed();
}

void SetupPage::import_dataset() {
  if (!engine_) return;
  ImportDialog dlg(*engine_, this);
  if (dlg.exec() != QDialog::Accepted) return;
  const auto spec = dlg.spec();
  emit status("Importing dataset (computing fingerprint)…");
  setEnabled(false);
  Engine* e = engine_;
  in_background<Result<model::Dataset>>(this, [e, spec] { return e->import_dataset(spec); },
                                        [this](const Result<model::Dataset>& d) {
                                          setEnabled(true);
                                          if (!d.ok()) return show_error(this, d.error());
                                          emit status("Imported " + qs(d.value().name));
                                          emit changed();
                                        });
}

void SetupPage::import_parameters() {
  if (!engine_) return;
  ParamsDialog dlg(*engine_, this);
  if (dlg.exec() != QDialog::Accepted) return;
  auto p = engine_->import_parameters(dlg.spec());
  if (!p.ok()) return show_error(this, p.error());
  emit status("Imported external parameters " + qs(p.value().name));
  emit changed();
}

void SetupPage::check_dataset() {
  if (!engine_ || datasets_->currentRow() < 0) return;
  const std::string id = ss(datasets_->item(datasets_->currentRow(), 0)->data(Qt::UserRole).toString());
  auto c = engine_->check_dataset(id);
  if (!c.ok()) return show_error(this, c.error());
  QMessageBox::information(this, "Fingerprint", !c.value().path_exists ? "Dataset path is missing."
                                                 : c.value().unchanged  ? "Unchanged since import."
                                                                        : "CHANGED since import: runs on it are blocked; re-import it.");
}

// ================================================================ TaskPage

TaskPage::TaskPage(QWidget* parent) : Page(parent) {
  auto* lay = new QHBoxLayout(this);
  auto* left = new QVBoxLayout;
  tasks_ = new QListWidget;
  auto* new_btn = new QPushButton("New task");
  left->addWidget(new QLabel("<b>Tasks</b>"));
  left->addWidget(tasks_, 1);
  left->addWidget(new_btn);
  lay->addLayout(left, 1);

  auto* right = new QVBoxLayout;
  auto* form = new QFormLayout;
  name_ = new QLineEdit;
  name_->setObjectName("task_name");
  sensors_host_ = new QWidget;
  new QHBoxLayout(sensors_host_);
  sensors_host_->layout()->setContentsMargins(0, 0, 0, 0);
  inputs_host_ = new QWidget;
  new QVBoxLayout(inputs_host_);
  inputs_host_->layout()->setContentsMargins(0, 0, 0, 0);
  dataset_ = new QComboBox;
  algorithm_ = new QComboBox;
  form->addRow("Name", name_);
  form->addRow("Sensors", sensors_host_);
  form->addRow("Inputs", inputs_host_);
  form->addRow("Dataset", dataset_);
  form->addRow("Algorithm", algorithm_);
  target_ = new TargetEditor;
  form->addRow("Target", target_);
  basic_host_ = new QWidget;
  new QVBoxLayout(basic_host_);
  basic_host_->layout()->setContentsMargins(0, 0, 0, 0);
  form->addRow("Settings", basic_host_);
  auto* vrow = new QHBoxLayout;
  vmode_ = new QComboBox;
  vmode_->addItems({"holdout", "none", "dataset"});
  holdout_ = new QDoubleSpinBox;
  holdout_->setRange(0.05, 0.5);
  holdout_->setSingleStep(0.05);
  holdout_->setValue(0.2);
  vdataset_ = new QComboBox;
  vrow->addWidget(vmode_);
  vrow->addWidget(new QLabel("fraction"));
  vrow->addWidget(holdout_);
  vrow->addWidget(vdataset_, 1);
  form->addRow("Validation data", vrow);
  right->addLayout(form);

  advanced_box_ = new QGroupBox("Advanced settings");
  advanced_box_->setCheckable(true);
  advanced_box_->setChecked(false);
  auto* adv_lay = new QVBoxLayout(advanced_box_);
  advanced_host_ = new QWidget;
  new QVBoxLayout(advanced_host_);
  advanced_host_->layout()->setContentsMargins(0, 0, 0, 0);
  adv_lay->addWidget(advanced_host_);
  const auto unfold = [this, adv_lay, open = adv_lay->contentsMargins()](bool on) {  // closed it is only its tick box, not an empty frame
    advanced_host_->setVisible(on);
    adv_lay->setContentsMargins(on ? open : QMargins());
    set_role(advanced_box_, on ? "" : "closed");
  };
  connect(advanced_box_, &QGroupBox::toggled, advanced_box_, unfold);
  unfold(false);
  right->addWidget(advanced_box_);

  auto* acc_box = new QGroupBox("Acceptance checks (declared by the algorithm)");
  auto* acc_lay = new QVBoxLayout(acc_box);
  acceptance_ = new QTableWidget(0, 5);
  acceptance_->setHorizontalHeaderLabels({"Check", "Class", "Threshold", "Enabled", "Unit"});
  acceptance_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  acceptance_->verticalHeader()->setVisible(false);
  acceptance_->setMinimumHeight(220);
  acc_lay->addWidget(acceptance_);
  apply_acc_ = new QPushButton("Apply acceptance settings (formal)");
  apply_acc_->setToolTip("Bumps the acceptance revision and re-evaluates the Active result without re-solving");
  acc_lay->addWidget(apply_acc_);
  right->addWidget(acc_box, 1);

  auto* actions = new QHBoxLayout;
  save_ = new QPushButton("Save task");
  capture_ = new QPushButton("Capture frames…");
  capture_->setToolTip("Review the recording frame by frame (corners, coverage), accept frames, then calibrate");
  run_btn_ = new QPushButton("Run");
  cancel_ = new QPushButton("Cancel run");
  cancel_->setEnabled(false);
  actions->addWidget(save_);
  actions->addWidget(capture_);
  actions->addStretch(1);
  actions->addWidget(run_btn_);
  actions->addWidget(cancel_);
  right->addLayout(actions);
  run_state_ = new QLabel("No run in progress.");
  progress_ = new QProgressBar;
  progress_->setRange(0, 1);
  progress_->setValue(0);
  right->addWidget(run_state_);
  right->addWidget(progress_);
  lay->addLayout(right, 3);

  connect(tasks_, &QListWidget::currentItemChanged, this, [this](QListWidgetItem* it) {
    if (it) load_task(ss(it->data(Qt::UserRole).toString()));
  });
  connect(new_btn, &QPushButton::clicked, this, &TaskPage::new_task);
  connect(save_, &QPushButton::clicked, this, &TaskPage::save_task);
  connect(run_btn_, &QPushButton::clicked, this, &TaskPage::run_task);
  connect(capture_, &QPushButton::clicked, this, &TaskPage::open_capture);
  connect(apply_acc_, &QPushButton::clicked, this, &TaskPage::apply_acceptance);
  connect(cancel_, &QPushButton::clicked, this, [this] {
    if (run_ && !run_->finished()) {
      run_->cancel();
      cancel_->setEnabled(false);
      run_state_->setText("Cancellation requested — stopping at the next safe point…");
    }
  });
  connect(algorithm_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
    rebuild_forms(ss(algorithm_->currentData().toString()));
    rebuild_sensor_slots(ss(algorithm_->currentData().toString()), {});
    fill_acceptance(nullptr);
  });
  connect(&poll_, &QTimer::timeout, this, &TaskPage::poll_run);
  poll_.setInterval(150);
}

void TaskPage::rebuild_forms(const std::string& algorithm_id) {
  if (!engine_) return;
  auto algo = engine_->registry().algorithm(algorithm_id);
  if (!algo) return;
  delete basic_;
  delete advanced_;
  basic_ = new SettingsForm(algo->info().settings, false);
  advanced_ = new SettingsForm(algo->info().settings, true);
  // Capture windows per kind (ADR-0006 principles, each with its own indicators).
  const std::string kind = algo->info().kind;
  capture_->setVisible(kind == "camera_intrinsics" || kind == "imu_noise" || kind == "camera_imu" || kind == "lidar_imu" ||
                       kind == "lidar_camera");
  capture_->setText(kind == "camera_intrinsics" ? "Capture frames…" : "Review recording…");
  capture_->setToolTip(kind == "imu_noise"    ? "Replay the IMU recording: how much of it is at rest, against the duration check"
                       : kind == "camera_imu" ? "Replay camera and IMU: target in view, rotation per axis against the excitation check"
                       : kind == "lidar_imu"  ? "Replay LiDAR and IMU: scans from above, rotation and angular acceleration against the excitation checks"
                       : kind == "lidar_camera" ? "Replay the board scene: boards posed in the frame the run uses and their orientations, LiDAR drawn in"
                                              : "Review the recording frame by frame (corners, coverage), accept frames, then calibrate");
  basic_host_->layout()->addWidget(basic_);
  advanced_host_->layout()->addWidget(advanced_);
  bool has_target = false;
  for (const auto& sp : algo->info().settings) has_target = has_target || sp.key == "target";
  target_->setVisible(has_target);
}

void TaskPage::rebuild_sensor_slots(const std::string& algorithm_id, const std::vector<std::string>& selected) {
  if (!engine_) return;
  auto algo = engine_->registry().algorithm(algorithm_id);
  if (!algo) return;
  for (auto* c : sensor_combos_) c->deleteLater();
  sensor_combos_.clear();
  while (auto* item = sensors_host_->layout()->takeAt(0)) {
    if (auto* w = item->widget()) w->deleteLater();
    delete item;
  }
  const auto sensors = engine_->store().workspace().sensors;
  for (std::size_t i = 0; i < algo->info().sensors.size(); ++i) {
    const auto& slot = algo->info().sensors[i];
    auto* combo = new QComboBox;
    for (const auto& s : sensors) {
      if (s.role == slot.role) combo->addItem(qs(s.name), qs(s.id));
    }
    if (i < selected.size()) combo->setCurrentIndex(std::max(0, combo->findData(qs(selected[i]))));
    sensors_host_->layout()->addWidget(new QLabel(qs(slot.name) + " (" + qs(model::to_string(slot.role)) + ")"));
    sensors_host_->layout()->addWidget(combo);
    sensor_combos_.push_back(combo);
  }
  for (auto* combo : sensor_combos_) {  // matching parameter sets depend on the chosen sensors
    connect(combo, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this, algorithm_id] { rebuild_inputs(algorithm_id, selected_inputs()); });
  }
  rebuild_inputs(algorithm_id, {});
}

void TaskPage::rebuild_inputs(const std::string& algorithm_id, const std::map<std::string, std::string>& sources) {
  input_combos_.clear();
  while (auto* item = inputs_host_->layout()->takeAt(0)) {
    if (auto* w = item->widget()) w->deleteLater();
    delete item;
  }
  if (!engine_) return;
  auto algo = engine_->registry().algorithm(algorithm_id);
  if (!algo || algo->info().inputs.empty()) {
    inputs_host_->layout()->addWidget(new QLabel("none"));
    return;
  }
  const auto sets = engine_->parameter_sets();
  for (const auto& in : algo->info().inputs) {
    const std::string slot = in.sensor_index < algo->info().sensors.size() ? algo->info().sensors[in.sensor_index].name : "?";
    const std::string sensor =
        in.sensor_index < sensor_combos_.size() ? ss(sensor_combos_[in.sensor_index]->currentData().toString()) : "";
    auto* row = new QWidget;
    auto* h = new QHBoxLayout(row);
    h->setContentsMargins(0, 0, 0, 0);
    h->addWidget(new QLabel(qs(in.name + ": " + in.kind + " of the " + slot + (in.required ? "" : " (optional)"))));
    auto* combo = new QComboBox;
    combo->addItem("Active result", QString());
    for (const auto& p : sets) {
      if (p.kind == in.kind && p.sensors == std::vector<std::string>{sensor}) {
        combo->addItem(qs("external: " + p.name + " [" + p.source.type + "]"), qs(p.id));
      }
    }
    if (const auto it = sources.find(in.name); it != sources.end()) {
      const int idx = combo->findData(qs(it->second));
      if (idx >= 0) {
        combo->setCurrentIndex(idx);
      } else {  // bound set no longer matches the sensors: show it, the engine will refuse it
        combo->addItem(qs("external (other sensors): " + it->second), qs(it->second));
        combo->setCurrentIndex(combo->count() - 1);
      }
    }
    h->addWidget(combo, 1);
    inputs_host_->layout()->addWidget(row);
    input_combos_.emplace_back(in.name, combo);
  }
}

std::map<std::string, std::string> TaskPage::selected_inputs() const {
  std::map<std::string, std::string> out;
  for (const auto& [name, combo] : input_combos_) {
    const std::string id = ss(combo->currentData().toString());
    if (!id.empty()) out[name] = id;
  }
  return out;
}

void TaskPage::fill_acceptance(const model::Task* task) {
  acceptance_->setRowCount(0);
  if (!engine_) return;
  auto algo = engine_->registry().algorithm(task ? task->algorithm_id : ss(algorithm_->currentData().toString()));
  if (!algo) return;
  for (const auto& c : algo->info().checks) {
    const int r = acceptance_->rowCount();
    acceptance_->insertRow(r);
    auto* name = new QTableWidgetItem(qs(c.title));
    name->setData(Qt::UserRole, qs(c.id));
    name->setFlags(name->flags() & ~Qt::ItemIsEditable);
    acceptance_->setItem(r, 0, name);
    acceptance_->setItem(r, 1, new QTableWidgetItem(qs(model::to_string(c.check_class))));
    acceptance_->item(r, 1)->setFlags(Qt::ItemIsEnabled);
    if (!c.default_threshold.is_null()) {
      auto* spin = new QDoubleSpinBox;
      spin->setDecimals(4);
      spin->setRange(0, 1e6);
      double v = c.default_threshold.get<double>();
      if (task && task->acceptance.thresholds.contains(c.id)) v = task->acceptance.thresholds[c.id].get<double>();
      spin->setValue(v);
      spin->setEnabled(c.threshold_adjustable && c.check_class != model::CheckClass::Advisory);
      acceptance_->setCellWidget(r, 2, spin);
    } else if (c.threshold_adjustable && !c.comparator.empty()) {
      // Threshold computed by the validator unless declared, e.g. intrinsics radial_coverage: 0 = automatic
      // (the valid image radius); a value declares a smaller area of use, recorded in the validation.
      auto* spin = new QDoubleSpinBox;
      spin->setDecimals(0);
      spin->setRange(0, 1e5);
      spin->setSpecialValueText("auto");
      double v = 0;
      if (task && task->acceptance.thresholds.contains(c.id) && task->acceptance.thresholds[c.id].is_number()) {
        v = task->acceptance.thresholds[c.id].get<double>();
      }
      spin->setValue(v);
      spin->setToolTip("auto: computed by the validator; a value declares the area of use (" + qs(c.unit) + ")");
      spin->setEnabled(c.check_class != model::CheckClass::Advisory);
      acceptance_->setCellWidget(r, 2, spin);
    }
    auto* enabled = new QCheckBox;
    const bool optional = c.check_class == model::CheckClass::Optional;
    bool on = !optional || c.enabled_by_default;
    if (task && optional) {
      const auto& en = task->acceptance.enabled_optional_checks;
      on = std::find(en.begin(), en.end(), c.id) != en.end();
    }
    enabled->setChecked(on);
    enabled->setEnabled(optional);  // mandatory/required cannot be disabled
    acceptance_->setCellWidget(r, 3, enabled);
    acceptance_->setItem(r, 4, new QTableWidgetItem(qs(c.comparator + " " + c.unit)));
    acceptance_->item(r, 4)->setFlags(Qt::ItemIsEnabled);
  }
}

void TaskPage::refresh() {
  if (!engine_) return;
  const std::string keep = task_id_;
  tasks_->blockSignals(true);
  tasks_->clear();
  for (const auto& t : engine_->store().tasks()) {
    auto* it = new QListWidgetItem(qs(t.name + "  (rev " + std::to_string(t.revision) + ")"));
    it->setData(Qt::UserRole, qs(t.id));
    tasks_->addItem(it);
    if (t.id == keep) tasks_->setCurrentItem(it);
  }
  tasks_->blockSignals(false);
  std::vector<std::string> cur_sensors;
  for (auto* c : sensor_combos_) cur_sensors.push_back(ss(c->currentData().toString()));
  const QString cur_ds = dataset_->currentData().toString();
  dataset_->clear();
  vdataset_->clear();
  vdataset_->addItem("(validation dataset)", QString());
  for (const auto& d : engine_->store().datasets()) {
    dataset_->addItem(qs(d.name), qs(d.id));
    vdataset_->addItem(qs(d.name), qs(d.id));
  }
  if (algorithm_->count() == 0) {
    for (const auto& a : engine_->registry().algorithms()) algorithm_->addItem(qs(a->info().title), qs(a->info().id));
    choose_default_method();
  }
  if (draft_) {  // an unsaved new task stays in the form
    dataset_->setCurrentIndex(std::max(0, dataset_->findData(cur_ds)));
    return;
  }
  if (keep.empty() && tasks_->count() > 0) {
    tasks_->setCurrentRow(0);  // loads the first task via currentItemChanged
  } else if (!keep.empty()) {
    load_task(keep);
  } else {
    rebuild_sensor_slots(ss(algorithm_->currentData().toString()), cur_sensors);
    dataset_->setCurrentIndex(std::max(0, dataset_->findData(cur_ds)));
    if (!basic_) rebuild_forms(ss(algorithm_->currentData().toString()));
    fill_acceptance(nullptr);
  }
}

void TaskPage::load_task(const std::string& id) {
  auto t = engine_->store().task(id);
  if (!t.ok()) return;
  const auto& task = t.value();
  task_id_ = id;
  draft_ = false;
  name_->setText(qs(task.name));
  if (!task.dataset_ids.empty()) dataset_->setCurrentIndex(dataset_->findData(qs(task.dataset_ids.front())));
  algorithm_->setCurrentIndex(algorithm_->findData(qs(task.algorithm_id)));
  rebuild_forms(task.algorithm_id);
  rebuild_sensor_slots(task.algorithm_id, task.sensors);
  rebuild_inputs(task.algorithm_id, task.input_sources);
  basic_->set_values(task.settings);
  advanced_->set_values(task.settings);
  if (task.settings.contains("target")) target_->set_value(task.settings["target"]);
  vmode_->setCurrentText(qs(task.validation_data.mode));
  holdout_->setValue(task.validation_data.holdout_fraction);
  vdataset_->setCurrentIndex(std::max(0, vdataset_->findData(qs(task.validation_data.dataset_id))));
  fill_acceptance(&task);
  save_->setText("Save task");
  mark_next();
}

// Blue is the next step only: create what is not a task yet, then run what has no result yet.
void TaskPage::mark_next() {
  bool has_result = false;
  if (engine_ && !task_id_.empty()) {
    for (const auto& r : engine_->store().runs()) has_result |= r.task_id == task_id_ && r.status == model::RunStatus::Succeeded;
  }
  set_role(save_, draft_ && save_->isEnabled() ? "main" : "");
  set_role(run_btn_, !task_id_.empty() && !has_result && run_btn_->isEnabled() ? "main" : "");
}

void TaskPage::choose_default_method() {
  const auto chosen = engine_->registry().algorithm(ss(algorithm_->currentData().toString()));
  const auto def = chosen ? engine_->registry().default_for(chosen->info().kind) : nullptr;
  if (!def) return;  // none is marked: nothing is guessed, the choice stays
  const QSignalBlocker quiet(algorithm_);  // the caller builds the forms
  algorithm_->setCurrentIndex(algorithm_->findData(qs(def->info().id)));
}

void TaskPage::new_task() {
  task_id_.clear();
  draft_ = true;
  if (engine_) choose_default_method();
  tasks_->clearSelection();
  name_->setText("camera intrinsics");
  rebuild_forms(ss(algorithm_->currentData().toString()));
  rebuild_sensor_slots(ss(algorithm_->currentData().toString()), {});
  fill_acceptance(nullptr);
  save_->setText("Create task");
  mark_next();
}

void TaskPage::prefill(const engine::TaskSpec& spec) {
  if (!engine_) return;
  task_id_.clear();
  draft_ = true;
  tasks_->blockSignals(true);
  tasks_->setCurrentRow(-1);
  tasks_->clearSelection();
  tasks_->blockSignals(false);
  // Algorithm first with its signal blocked: its handler would rebuild the sensor slots empty.
  algorithm_->blockSignals(true);
  algorithm_->setCurrentIndex(std::max(0, algorithm_->findData(qs(spec.algorithm_id))));
  algorithm_->blockSignals(false);
  rebuild_forms(spec.algorithm_id);
  rebuild_sensor_slots(spec.algorithm_id, spec.sensors);
  name_->setText(qs(spec.name));
  if (!spec.dataset_ids.empty()) dataset_->setCurrentIndex(std::max(0, dataset_->findData(qs(spec.dataset_ids.front()))));
  basic_->set_values(spec.settings);
  advanced_->set_values(spec.settings);
  target_->set_value(spec.settings.contains("target") ? spec.settings["target"] : Json{{"type", "checkerboard"}});
  vmode_->setCurrentText("holdout");
  fill_acceptance(nullptr);
  save_->setText("Create task");
  mark_next();
  run_state_->setText("New task suggested by the workflow: check the target and settings, then Create task.");
}

void TaskPage::open_task(const std::string& id, bool run) {
  if (!engine_) return;
  task_id_ = id;
  draft_ = false;
  refresh();  // selects and loads the task
  if (run) run_task();
}

void TaskPage::open_capture() {
  if (!engine_) return;
  const std::string dataset = ss(dataset_->currentData().toString());
  const std::string sensor = sensor_combos_.empty() ? "" : ss(sensor_combos_.front()->currentData().toString());
  if (dataset.empty() || sensor.empty()) {
    return show_error(this, make_error("gui.input", "choose a dataset and the sensor first"));
  }
  std::optional<model::Task> current_task;
  if (!task_id_.empty()) {
    if (auto t = engine_->store().task(task_id_); t.ok()) current_task = t.value();
  }
  if (auto a = engine_->registry().algorithm(ss(algorithm_->currentData().toString())); a && a->info().kind == "camera_imu") {
    if (sensor_combos_.size() < 2) return;
    const std::string imu = ss(sensor_combos_[1]->currentData().toString());
    std::string cam_stream, imu_stream;
    if (auto d = engine_->store().dataset(dataset); d.ok()) {
      for (const auto& b : d.value().streams) {
        if (b.sensor_id == sensor && b.kind == "images") cam_stream = b.stream;
        if (b.sensor_id == imu && b.kind == "imu") imu_stream = b.stream;
      }
    }
    if (cam_stream.empty() || imu_stream.empty()) {
      return show_error(this, make_error("gui.input", "the dataset needs an image stream of the camera and an IMU stream of the IMU"));
    }
    Json base = basic_->values();
    const Json advanced = advanced_->values();  // items() only references it
    for (auto& [k, v] : advanced.items()) base[k] = v;
    engine::CameraImuReviewOptions review;  // what the task will bind: its inputs and declared area
    review.input_sources = selected_inputs();
    review.intrinsics_area_px = base.value("intrinsics_area_px", 0.0);
    auto session = engine::CameraImuCaptureSession::open(*engine_, dataset, cam_stream, imu_stream, target_->value(),
                                                         current_task ? &*current_task : nullptr, review);
    if (!session.ok()) return show_error(this, session.error());
    CameraImuCaptureWindow dlg(*engine_, std::move(session).value(), {sensor, imu}, base,
                               current_task ? current_task->acceptance.thresholds : Json::object(), selected_inputs(), this);
    if (dlg.exec() != QDialog::Accepted || dlg.created_task().empty()) return;
    emit changed();
    task_id_ = dlg.created_task();
    draft_ = false;
    refresh();
    run_task();
    return;
  }
  if (auto a = engine_->registry().algorithm(ss(algorithm_->currentData().toString())); a && a->info().kind == "lidar_camera") {
    if (sensor_combos_.size() < 2) return;
    const std::string lidar = ss(sensor_combos_[1]->currentData().toString());
    std::string cam_stream, lidar_stream;
    if (auto d = engine_->store().dataset(dataset); d.ok()) {
      for (const auto& b : d.value().streams) {
        if (b.sensor_id == sensor && b.kind == "images") cam_stream = b.stream;
        if (b.sensor_id == lidar && b.kind == "lidar") lidar_stream = b.stream;
      }
    }
    if (cam_stream.empty() || lidar_stream.empty()) {
      return show_error(this, make_error("gui.input", "the dataset needs an image stream of the camera and a LiDAR stream of the LiDAR"));
    }
    Json base = basic_->values();
    const Json advanced = advanced_->values();  // items() only references it
    for (auto& [k, v] : advanced.items()) base[k] = v;
    base["target"] = target_->value();
    const auto inputs = selected_inputs();
    auto session = engine::LidarCameraCaptureSession::open(*engine_, dataset, cam_stream, lidar_stream, base, sensor, inputs,
                                                           current_task ? &*current_task : nullptr);
    if (!session.ok()) return show_error(this, session.error());
    LidarCameraCaptureWindow dlg(*engine_, std::move(session).value(), {sensor, lidar}, base,
                                 current_task ? current_task->acceptance.thresholds : Json::object(), inputs, this);
    if (dlg.exec() != QDialog::Accepted || dlg.created_task().empty()) return;
    emit changed();
    task_id_ = dlg.created_task();
    draft_ = false;
    refresh();
    run_task();
    return;
  }
  if (auto a = engine_->registry().algorithm(ss(algorithm_->currentData().toString())); a && a->info().kind == "lidar_imu") {
    if (sensor_combos_.size() < 2) return;
    const std::string imu = ss(sensor_combos_[1]->currentData().toString());
    std::string lidar_stream, imu_stream;
    if (auto d = engine_->store().dataset(dataset); d.ok()) {
      for (const auto& b : d.value().streams) {
        if (b.sensor_id == sensor && b.kind == "lidar") lidar_stream = b.stream;
        if (b.sensor_id == imu && b.kind == "imu") imu_stream = b.stream;
      }
    }
    if (lidar_stream.empty() || imu_stream.empty()) {
      return show_error(this, make_error("gui.input", "the dataset needs a LiDAR stream of the LiDAR and an IMU stream of the IMU"));
    }
    Json base = basic_->values();
    const Json advanced = advanced_->values();  // items() only references it
    for (auto& [k, v] : advanced.items()) base[k] = v;
    auto session = engine::LidarImuCaptureSession::open(*engine_, dataset, lidar_stream, imu_stream, base,
                                                        current_task ? &*current_task : nullptr);
    if (!session.ok()) return show_error(this, session.error());
    LidarImuCaptureWindow dlg(*engine_, std::move(session).value(), {sensor, imu}, base,
                              current_task ? current_task->acceptance.thresholds : Json::object(), this);
    if (dlg.exec() != QDialog::Accepted || dlg.created_task().empty()) return;
    emit changed();
    task_id_ = dlg.created_task();
    draft_ = false;
    refresh();
    run_task();
    return;
  }
  if (auto a = engine_->registry().algorithm(ss(algorithm_->currentData().toString())); a && a->info().kind == "imu_noise") {
    std::string imu_stream;
    if (auto d = engine_->store().dataset(dataset); d.ok()) {
      for (const auto& b : d.value().streams) {
        if (b.sensor_id == sensor && b.kind == "imu") imu_stream = b.stream;
      }
    }
    if (imu_stream.empty()) return show_error(this, make_error("gui.input", "the dataset has no IMU stream bound to this sensor"));
    std::optional<model::Task> task;
    if (!task_id_.empty()) {
      if (auto t = engine_->store().task(task_id_); t.ok()) task = t.value();
    }
    auto session = engine::ImuCaptureSession::open(*engine_, dataset, imu_stream, task ? &*task : nullptr);
    if (!session.ok()) return show_error(this, session.error());
    ImuCaptureWindow dlg(*engine_, std::move(session).value(), sensor, task ? task->acceptance.thresholds : Json::object(), this);
    if (dlg.exec() != QDialog::Accepted || dlg.created_task().empty()) return;
    emit changed();
    task_id_ = dlg.created_task();
    draft_ = false;
    refresh();
    run_task();
    return;
  }
  // The image stream of the dataset bound to the chosen camera.
  std::string stream;
  if (auto d = engine_->store().dataset(dataset); d.ok()) {
    for (const auto& b : d.value().streams) {
      if (b.sensor_id == sensor && b.kind == "images") stream = b.stream;
    }
  }
  if (stream.empty()) return show_error(this, make_error("gui.input", "the dataset has no image stream bound to this camera"));
  Json base = basic_->values();
  const Json advanced = advanced_->values();
  for (auto& [k, v] : advanced.items()) base[k] = v;
  base["target"] = target_->value();
  // A task with chosen pictures, over the same recording, camera and board: its choice is opened, not begun anew.
  const bool chosen = current_task && !draft_ && current_task->kind == "camera_intrinsics" && !current_task->settings.value("frames", Json::array()).empty() &&
                      !current_task->dataset_ids.empty() && current_task->dataset_ids.front() == dataset &&
                      !current_task->sensors.empty() && current_task->sensors.front() == sensor && [&] {
                        const Json was = current_task->settings.value("target", Json::object());
                        for (const auto& [k, v] : base["target"].items()) {
                          if (!was.contains(k) || was[k] != v) return false;
                        }
                        return true;
                      }();
  std::unique_ptr<CaptureWindow> dlg;
  if (chosen) {
    base.erase("target");  // the task's own, with how it is printed
    dlg = CaptureWindow::review(*engine_, current_task->id, base, this);
    if (!dlg) return;
  } else {
    auto session = engine::CaptureSession::open(*engine_, dataset, stream, base["target"]);
    if (!session.ok()) return show_error(this, session.error());
    dlg = std::make_unique<CaptureWindow>(*engine_, std::move(session).value(), sensor, base, this);
  }
  if (dlg->exec() != QDialog::Accepted || dlg->created_task().empty()) return;
  emit changed();
  const std::string id = dlg->created_task();
  for (int i = 0; i < tasks_->count(); ++i) {
    if (ss(tasks_->item(i)->data(Qt::UserRole).toString()) == id) tasks_->setCurrentRow(i);
  }
  load_task(id);
  run_task();
}

void TaskPage::save_task() {
  if (!engine_) return;
  if (const QString why = target_->refused(); target_->isVisibleTo(this) && !why.isEmpty()) return show_error(this, make_error("gui.input", ss(why)));
  // Start from the task's settings so ones without a form field (e.g. frames from the capture window)
  // are kept; the forms overwrite what they show.
  Json settings = Json::object();
  if (!task_id_.empty()) {
    if (auto t = engine_->store().task(task_id_); t.ok()) settings = t.value().settings;
  }
  const Json basic = basic_->values(), advanced = advanced_->values();  // items() only references them
  for (auto& [k, v] : basic.items()) settings[k] = v;
  for (auto& [k, v] : advanced.items()) settings[k] = v;
  if (target_->isVisibleTo(this)) settings["target"] = target_->value();
  if (task_id_.empty()) {
    engine::TaskSpec spec;
    spec.name = ss(name_->text());
    spec.algorithm_id = ss(algorithm_->currentData().toString());
    for (auto* c : sensor_combos_) spec.sensors.push_back(ss(c->currentData().toString()));
    if (dataset_->currentIndex() >= 0) spec.dataset_ids = {ss(dataset_->currentData().toString())};
    spec.settings = settings;
    spec.validation_data.mode = ss(vmode_->currentText());
    spec.validation_data.holdout_fraction = holdout_->value();
    spec.validation_data.dataset_id = ss(vdataset_->currentData().toString());
    spec.input_sources = selected_inputs();
    auto t = engine_->create_task(spec);
    if (!t.ok()) return show_error(this, t.error());
    task_id_ = t.value().id;
    draft_ = false;
    emit status("Created task " + qs(t.value().name));
  } else {
    auto t = engine_->update_task_settings(task_id_, settings);
    if (!t.ok()) return show_error(this, t.error());
    int revision = t.value().revision;
    const auto wanted = selected_inputs();
    for (const auto& [name, combo] : input_combos_) {
      const auto have = t.value().input_sources.find(name);
      const std::string current = have == t.value().input_sources.end() ? "" : have->second;
      const auto w = wanted.find(name);
      const std::string desired = w == wanted.end() ? "" : w->second;
      if (desired == current) continue;
      auto u = engine_->set_task_input_source(task_id_, name, desired);
      if (!u.ok()) return show_error(this, u.error());
      revision = u.value().revision;
    }
    emit status("Saved task revision " + QString::number(revision));
  }
  emit changed();
}

void TaskPage::apply_acceptance() {
  if (!engine_ || task_id_.empty()) return;
  Json thresholds = Json::object();
  std::vector<std::string> optional;
  auto algo = engine_->registry().algorithm(engine_->store().task(task_id_).value().algorithm_id);
  for (int r = 0; r < acceptance_->rowCount(); ++r) {
    const std::string id = ss(acceptance_->item(r, 0)->data(Qt::UserRole).toString());
    const auto* spec = algorithms::find_check(algo->info(), id);
    if (auto* spin = qobject_cast<QDoubleSpinBox*>(acceptance_->cellWidget(r, 2)); spin && spin->isEnabled()) {
      if (spec && spec->threshold_adjustable) thresholds[id] = spin->value();
    }
    auto* en = qobject_cast<QCheckBox*>(acceptance_->cellWidget(r, 3));
    if (spec && spec->check_class == model::CheckClass::Optional && en && en->isChecked()) optional.push_back(id);
  }
  if (QMessageBox::question(this, "Apply acceptance settings",
                            "Formally apply these acceptance settings? If the Active result comes from this task, it is re-evaluated "
                            "(no re-solve) and may become invalid. A result of another task is not affected.") != QMessageBox::Yes) {
    return;
  }
  auto t = engine_->apply_acceptance(task_id_, thresholds, optional);
  if (!t.ok()) return show_error(this, t.error());
  emit status("Acceptance revision " + QString::number(t.value().acceptance.revision) + " applied");
  emit changed();
}

void TaskPage::run_task() {
  if (!engine_ || task_id_.empty()) {
    QMessageBox::information(this, "Run", "Create or select a task first.");
    return;
  }
  auto h = engine_->start_run(task_id_);
  if (!h.ok()) return show_error(this, h.error());
  run_ = h.value();
  run_state_->setText("Run " + qs(run_->run_id()) + " started");
  cancel_->setEnabled(true);
  save_->setEnabled(false);
  run_btn_->setEnabled(false);
  mark_next();
  poll_.start();
}

void TaskPage::poll_run() {
  if (!run_) return;
  const auto p = run_->progress();
  if (p.fraction < 0) {
    progress_->setRange(0, 0);  // busy indicator: no invented percentages
  } else {
    progress_->setRange(0, 1000);
    progress_->setValue(static_cast<int>(p.fraction * 1000));
  }
  if (!run_->finished()) {
    run_state_->setText(run_->cancel_requested() ? "Cancelling… [" + qs(p.stage) + "] " + qs(p.message)
                                                 : "[" + qs(p.stage) + "] " + qs(p.message));
    return;
  }
  poll_.stop();
  cancel_->setEnabled(false);
  save_->setEnabled(true);
  run_btn_->setEnabled(true);
  progress_->setRange(0, 1);
  progress_->setValue(1);
  auto r = run_->wait();
  run_.reset();
  mark_next();
  if (!r.ok()) return show_error(this, r.error());
  const auto& run = r.value();
  run_state_->setText(QString("<span style='color:%1'><b>%2</b></span> — %3")
                          .arg(color_for(model::to_string(run.status)), qs(model::to_string(run.status)), qs(run.message)));
  emit status("Run " + qs(run.id) + ": " + qs(model::to_string(run.status)));
  emit changed();
}

// ================================================================ HistoryPage

HistoryPage::HistoryPage(QWidget* parent) : Page(parent) {
  auto* lay = new QVBoxLayout(this);
  auto* top = new QHBoxLayout;
  task_filter_ = new QComboBox;
  top->addWidget(new QLabel("Task"));
  top->addWidget(task_filter_, 1);
  lay->addLayout(top);
  // A record that cannot be read is missing from the table below, so say so here rather than let the
  // table look complete (KI-9; the CLI prints the same sentence).
  unreadable_ = new QLabel;
  unreadable_->setObjectName("unreadable");
  unreadable_->setWordWrap(true);
  unreadable_->setStyleSheet(QString("color:") + ink::kCareful);
  unreadable_->hide();
  lay->addWidget(unreadable_);
  auto* split = new QSplitter(Qt::Vertical);
  runs_ = make_table({"Run", "Status", "State", "Started", "Algorithm", "Message"});
  runs_->setObjectName("runs");
  split->addWidget(runs_);

  auto* detail = new QWidget;
  auto* dl = new QVBoxLayout(detail);
  summary_ = new QLabel("Select a run.");
  summary_->setTextFormat(Qt::RichText);
  dl->addWidget(summary_);
  auto* btns = new QHBoxLayout;
  validate_ = new QPushButton("Validate (acceptance)");
  explore_ = new QPushButton("Validate (exploratory)");
  adopt_ = new QPushButton("Adopt selected validation…");
  export_ = new QPushButton("Export…");
  for (auto* b : {validate_, explore_, adopt_, export_}) btns->addWidget(b);
  btns->addStretch(1);
  dl->addLayout(btns);
  auto* tabs = new QTabWidget;
  detail_tabs_ = tabs;
  result_ = new ResultView;
  tabs->addTab(result_, "Result");
  auto* vtab = new QWidget;
  auto* vl = new QVBoxLayout(vtab);
  validations_ = make_table({"Validation", "Mode", "Outcome", "Acceptance rev", "Validator", "Created"});
  validations_->setObjectName("validations");
  checks_ = make_table({"Check", "Class", "Value", "Threshold", "Status", "Note"});
  checks_->setObjectName("checks");
  vl->addWidget(validations_, 1);
  vl->addWidget(checks_, 2);
  tabs->addTab(vtab, "Validations");
  evidence_ = new EvidenceView;
  tabs->addTab(evidence_, "Evidence");
  details_ = new QPlainTextEdit;
  details_->setReadOnly(true);
  tabs->addTab(details_, "Run record");
  dl->addWidget(tabs, 1);
  split->addWidget(detail);
  split->setStretchFactor(1, 3);
  lay->addWidget(split, 1);

  connect(task_filter_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] { refresh(); });
  connect(runs_, &QTableWidget::itemSelectionChanged, this, [this] {
    const int r = runs_->currentRow();
    if (r >= 0) show_run(ss(runs_->item(r, 0)->data(Qt::UserRole).toString()));
  });
  connect(validations_, &QTableWidget::itemSelectionChanged, this, [this] {
    checks_->setRowCount(0);
    const std::string vid = selected_validation();
    if (vid.empty() || !engine_) return;
    auto v = engine_->store().validation(vid);
    if (!v.ok()) return;
    auto fmt = [](const Json& j) { return j.is_null() ? QString("—") : (j.is_number() ? QString::number(j.get<double>(), 'g', 5) : qs(j.dump())); };
    for (const auto& c : v.value().checks) {
      const int r = checks_->rowCount();
      checks_->insertRow(r);
      set_row(checks_, r, {qs(c.title), qs(model::to_string(c.check_class)) + (c.enabled ? "" : " (off)"),
                           fmt(c.value) + " " + qs(c.unit), qs(c.comparator) + " " + fmt(c.threshold),
                           qs(model::status_text(c)), qs(c.reason)});
      checks_->item(r, 4)->setForeground(QColor(color_for(model::status_text(c))));
    }
    checks_->resizeColumnsToContents();
  });
  connect(validate_, &QPushButton::clicked, this, [this] { validate(model::ValidationMode::Acceptance); });
  connect(explore_, &QPushButton::clicked, this, [this] { validate(model::ValidationMode::Exploratory); });
  connect(adopt_, &QPushButton::clicked, this, &HistoryPage::adopt);
  connect(export_, &QPushButton::clicked, this, &HistoryPage::export_run);
}

void HistoryPage::refresh() {
  if (!engine_) return;
  const QString keep_task = task_filter_->currentData().toString();
  task_filter_->blockSignals(true);
  task_filter_->clear();
  task_filter_->addItem("(all tasks)", QString());
  for (const auto& t : engine_->store().tasks()) task_filter_->addItem(qs(t.name), qs(t.id));
  task_filter_->setCurrentIndex(std::max(0, task_filter_->findData(keep_task)));
  task_filter_->blockSignals(false);
  const auto unreadable = engine_->store().unreadable_records();
  QStringList why;
  for (const auto& u : unreadable) why << qs(u).toHtmlEscaped();
  unreadable_->setText(why.isEmpty() ? QString()
                                     : "A record in this workspace could not be read, so it is missing from the list "
                                       "below:<br>" + why.join("<br>"));
  unreadable_->setVisible(!why.isEmpty());
  const std::string filter = ss(task_filter_->currentData().toString());
  const std::string keep_run = run_id_;
  runs_->blockSignals(true);
  runs_->setRowCount(0);
  auto runs = engine_->store().runs();
  std::reverse(runs.begin(), runs.end());  // newest first
  const auto records = engine::read_run_list_records(*engine_);  // once for all rows, not for each (KI-48)
  for (const auto& r : runs) {
    if (!filter.empty() && r.task_id != filter) continue;
    const int row = runs_->rowCount();
    runs_->insertRow(row);
    const auto state = engine::describe_run(*engine_, r, records);  // same label as the Workflow and Status pages
    set_row(runs_, row, {qs(r.id), qs(model::to_string(r.status)), qs(state.label), "",
                         qs(r.algorithm_id + " " + r.algorithm_version), qs(r.message)}, qs(r.id));
    show_time(runs_, row, 3, r.started_at);
    runs_->item(row, 1)->setForeground(QColor(color_for(model::to_string(r.status))));
    runs_->item(row, 2)->setForeground(QColor(phase_color(state.phase, !state.caution.empty())));
    if (r.id == keep_run) runs_->selectRow(row);
  }
  runs_->blockSignals(false);
  runs_->resizeColumnsToContents();
  if (!keep_run.empty()) show_run(keep_run);
  else if (runs_->rowCount() > 0) runs_->selectRow(0);
}

void HistoryPage::show_run(const std::string& run_id) {
  run_id_ = run_id;
  auto r = engine_->store().run(run_id);
  if (!r.ok()) return;
  const auto& run = r.value();
  QString text = QString("<b>%1</b> — <span style='color:%2'>%3</span> — %4")
                     .arg(qs(run.id), color_for(model::to_string(run.status)), qs(model::to_string(run.status)), qs(run.message).toHtmlEscaped());
  if (run.result.contains("gyro") && run.result.contains("accel")) {
    const Json& k = run.result["kalibr"];
    text += QString("<br>gyro N %1 rad/s/√Hz, K %2 rad/s²/√Hz &nbsp; accel N %3 m/s²/√Hz, K %4 m/s³/√Hz (max over axes)")
                .arg(k.value("gyroscope_noise_density", 0.0), 0, 'g', 4)
                .arg(k.value("gyroscope_random_walk", 0.0), 0, 'g', 4)
                .arg(k.value("accelerometer_noise_density", 0.0), 0, 'g', 4)
                .arg(k.value("accelerometer_random_walk", 0.0), 0, 'g', 4);
  }
  if (run.result.contains("intrinsics")) {
    const Json& in = run.result["intrinsics"];
    text += QString("<br>%1 %2×%3 &nbsp; fx %4 &nbsp; fy %5 &nbsp; cx %6 &nbsp; cy %7 &nbsp; RMS %8 px")
                .arg(qs(run.result.value("model", "")))
                .arg(run.result.value("width", 0))
                .arg(run.result.value("height", 0))
                .arg(in["fx"].get<double>(), 0, 'f', 3)
                .arg(in["fy"].get<double>(), 0, 'f', 3)
                .arg(in["cx"].get<double>(), 0, 'f', 3)
                .arg(in["cy"].get<double>(), 0, 'f', 3)
                .arg(run.result.value("rms_reprojection_px", 0.0), 0, 'f', 3);
    text += "<br>distortion " + qs(run.result["distortion"].value("model", "")) + " " + qs(run.result["distortion"]["coefficients"].dump());
  }
  QStringList stored;  // for the whole label: a part of a text has no tooltip of its own
  for (const auto& e : engine_->store().events()) {
    if (e.run_id != run.id) continue;
    text += QString("<br>adopted #%1 at %2 by %3").arg(e.seq).arg(local_time(e.at), qs(e.actor));
    stored << QString("#%1: %2").arg(e.seq).arg(qs(e.at));
  }
  summary_->setText(text);
  summary_->setToolTip(stored.join("\n"));
  validations_->setRowCount(0);
  for (const auto& v : engine_->store().validations()) {
    if (v.run_id != run.id) continue;
    const int row = validations_->rowCount();
    validations_->insertRow(row);
    set_row(validations_, row, {qs(v.id), qs(model::to_string(v.mode)), qs(engine::outcome_text(*engine_, v)),
                                QString::number(v.acceptance_revision), qs(v.validator_id + " " + v.validator_version),
                                ""}, qs(v.id));
    show_time(validations_, row, 5, v.created_at);
    validations_->item(row, 2)->setForeground(QColor(color_for(model::to_string(v.outcome))));
  }
  validations_->resizeColumnsToContents();
  if (validations_->rowCount() > 0) validations_->selectRow(validations_->rowCount() - 1);
  else checks_->setRowCount(0);
  std::vector<std::pair<QString, QString>> images;
  const auto dir = engine_->store().run_dir(run.id);
  for (const auto& a : run.artifacts) {
    if (a.path.size() > 4 && a.path.substr(a.path.size() - 4) == ".png") images.emplace_back(qs(a.description), qs((dir / a.path).string()));
  }
  evidence_->set_images(images);
  if (auto ev = engine::result_evidence(*engine_, run.id); ev.ok()) result_->set_evidence(std::move(ev).value());
  else result_->show_message(qs(ev.error().message));
  details_->setPlainText(qs(Json(run).dump(2)));
  const bool sealed = !run.content_sha256.empty();
  validate_->setEnabled(sealed);
  explore_->setEnabled(sealed);
}

void HistoryPage::focus(const std::string& run_id, const std::string& validation_id) {
  if (!engine_ || run_id.empty()) return;
  task_filter_->blockSignals(true);
  task_filter_->setCurrentIndex(0);  // all tasks
  task_filter_->blockSignals(false);
  run_id_ = run_id;
  refresh();
  detail_tabs_->setCurrentWidget(result_);
  for (int r = 0; r < validations_->rowCount(); ++r) {
    if (ss(validations_->item(r, 0)->data(Qt::UserRole).toString()) == validation_id) validations_->selectRow(r);
  }
}

std::string HistoryPage::selected_validation() const {
  const int r = validations_->currentRow();
  return r < 0 ? std::string() : ss(validations_->item(r, 0)->data(Qt::UserRole).toString());
}

void HistoryPage::validate(model::ValidationMode mode) {
  if (!engine_ || run_id_.empty()) return;
  setEnabled(false);
  emit status("Validating…");
  Engine* e = engine_;
  const std::string id = run_id_;
  in_background<Result<model::Validation>>(this, [e, id, mode] { return e->validate(id, mode); },
                                           [this](const Result<model::Validation>& v) {
                                             setEnabled(true);
                                             if (!v.ok()) return show_error(this, v.error());
                                             emit status("Validation " + qs(engine::outcome_text(*engine_, v.value())));
                                             emit changed();
                                             detail_tabs_->setCurrentIndex(1);  // Validations: the checks
                                           });
}

void HistoryPage::adopt() {
  const std::string vid = selected_validation();
  if (!engine_ || vid.empty()) return;
  auto p = engine_->preview_adopt(vid);
  if (!p.ok()) return show_error(this, p.error());
  AdoptDialog dlg(p.value(), this);
  if (dlg.exec() != QDialog::Accepted) return;
  const char* user = std::getenv("USER");
  auto e = engine_->adopt(vid, user ? user : "unknown", ss(dlg.note()));
  if (!e.ok()) return show_error(this, e.error());
  emit status("Adopted (event " + QString::number(e.value().seq) + ")");
  emit changed();
}

void HistoryPage::export_run() {
  if (!engine_ || run_id_.empty()) return;
  const QString dir = QFileDialog::getExistingDirectory(this, "Export to folder");
  if (dir.isEmpty()) return;
  engine::ExportOptions opts;
  opts.out_dir = ss(dir);
  auto r = engine_->export_run(run_id_, selected_validation(), opts);
  if (!r.ok()) return show_error(this, r.error());
  QString msg = export_heading(r.value()) + qs(r.value().dir.string());
  for (const auto& reason : r.value().reasons) msg += "\n• " + qs(reason);
  QMessageBox::information(this, "Export", msg);
}

// ================================================================ StatusPage

StatusPage::StatusPage(QWidget* parent) : Page(parent) {
  auto* lay = new QVBoxLayout(this);
  header_ = new QLabel;
  header_->setTextFormat(Qt::RichText);
  lay->addWidget(header_);
  slots_ = make_table({"Slot", "Sensor", "Active run", "Adopted", "State", "Reasons"});
  lay->addWidget(slots_, 1);
  auto* btn = new QPushButton("Export selected Active result…");
  auto* row = new QHBoxLayout;
  row->addWidget(btn);
  row->addStretch(1);
  lay->addLayout(row);
  connect(btn, &QPushButton::clicked, this, &StatusPage::export_active);
}

void StatusPage::refresh() {
  slots_->setRowCount(0);
  if (!engine_) {
    header_->setText("No workspace open. Use File → New project, New standalone or Open.");
    return;
  }
  const auto ws = engine_->store().workspace();
  header_->setText(QString("<b>%1</b> (%2)<br><code>%3</code>")
                       .arg(qs(ws.name).toHtmlEscaped(), qs(model::to_string(ws.kind)), qs(engine_->store().root().string())));
  for (const auto& s : engine_->active_slots(false)) {
    QStringList sensors;
    for (const auto& id : s.run.sensors) sensors << qs(sensor_name(*engine_, id));
    QStringList reasons;
    for (const auto& r : s.reasons) reasons << qs(r);
    for (const auto& n : s.notices) reasons << "note: " + qs(n);
    // Same label as the Workflow page, `mscal status` and exports (e.g. LiDAR: accuracy not formally accepted).
    const auto label = engine::describe_slot(*engine_, s);
    const int row = slots_->rowCount();
    slots_->insertRow(row);
    set_row(slots_, row, {qs(s.slot_key), sensors.join(", "), qs(s.active.run_id), "", qs(label.label),
                          reasons.join("; ")}, qs(s.slot_key));
    show_time(slots_, row, 3, s.active.at);
    slots_->item(row, 4)->setForeground(QColor(phase_color(label.phase, !label.caution.empty())));
    if (!label.caution.empty()) slots_->item(row, 4)->setToolTip(qs(label.caution));
  }
  slots_->resizeColumnsToContents();
}

void StatusPage::export_active() {
  if (!engine_ || slots_->currentRow() < 0) return;
  const QString dir = QFileDialog::getExistingDirectory(this, "Export to folder");
  if (dir.isEmpty()) return;
  engine::ExportOptions opts;
  opts.out_dir = ss(dir);
  auto r = engine_->export_slot(ss(slots_->item(slots_->currentRow(), 0)->data(Qt::UserRole).toString()), opts);
  if (!r.ok()) return show_error(this, r.error());
  QMessageBox::information(this, "Export", export_heading(r.value()) + qs(r.value().dir.string()));
}

}  // namespace mscal::gui
