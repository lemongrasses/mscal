#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QTableWidget>
#include <QVBoxLayout>

#include <functional>
#include <set>

#include "gui.hpp"
#include "look.hpp"
#include "mscal/data/pixel_format.hpp"

namespace mscal::gui {

QString qs(const std::string& s) { return QString::fromStdString(s); }
std::string ss(const QString& s) { return s.toStdString(); }

QString local_time(const std::string& stored) {
  const QDateTime t = QDateTime::fromString(qs(stored), Qt::ISODateWithMs);
  return t.isValid() ? t.toLocalTime().toString("yyyy-MM-dd HH:mm:ss") : qs(stored);
}

QImage load_dataset_image(const std::string& path) {
  const std::string stated = data::stated_pixel_format(path);
  const auto format = data::parse_pixel_format(stated);
  if (stated.empty() || (format && format->plain())) return QImage(qs(path));
  const cv::Mat bgr = data::read_bgr(path);  // empty for an unknown format or a file that does not match it
  if (bgr.empty()) return {};
  return QImage(bgr.data, bgr.cols, bgr.rows, static_cast<int>(bgr.step), QImage::Format_RGB888).rgbSwapped();  // copies
}

void show_error(QWidget* parent, const Error& e) {
  QMessageBox::warning(parent, "mscal", qs(e.message) + "\n\n[" + qs(e.code) + "]");
}

namespace {

// As many digits as the number has, up to its decimals, but at least `least_`: "0.300", "0.30303".
class ShortSpinBox : public QDoubleSpinBox {
 public:
  explicit ShortSpinBox(int least) : least_(least) {}
  QString textFromValue(double value) const override {
    QString s = QDoubleSpinBox::textFromValue(value);
    for (int more = decimals() - least_; more > 0 && s.endsWith(locale().zeroDigit()); --more) s.chop(1);
    return s;
  }

 private:
  int least_;
};

QDoubleSpinBox* dspin(double lo, double hi, int decimals, double step, int least = 100) {
  auto* s = new ShortSpinBox(least);
  s->setRange(lo, hi);
  s->setDecimals(decimals);
  s->setSingleStep(step);
  return s;
}

QSpinBox* ispin(int lo, int hi) {
  auto* s = new QSpinBox;
  s->setRange(lo, hi);
  return s;
}

}  // namespace

// ---------------------------------------------------------------- TargetEditor

TargetEditor::TargetEditor(QWidget* parent) : QWidget(parent) {
  auto* lay = new QVBoxLayout(this);
  lay->setContentsMargins(0, 0, 0, 0);
  auto* top = new QHBoxLayout;
  type_ = new QComboBox;
  type_->addItems({"checkerboard", "aprilgrid", "checkerboard_set"});
  auto* load = new QPushButton("Load Kalibr YAML…");
  top->addWidget(type_, 1);
  top->addWidget(load);
  lay->addLayout(top);

  stack_ = new QStackedWidget;
  auto* cb = new QWidget;
  auto* cbf = new QFormLayout(cb);
  cb_rows_ = ispin(2, 100);
  cb_cols_ = ispin(2, 100);
  cb_rows_->setObjectName("target_rows"), cb_cols_->setObjectName("target_cols");
  cb_square_ = dspin(0.001, 1.0, 5, 0.005, 4);
  cbf->addRow("Inner corners (rows)", cb_rows_);
  cbf->addRow("Inner corners (cols)", cb_cols_);
  cbf->addRow("Square size [m]", cb_square_);
  two_sizes_ = new QLabel;
  two_sizes_->setObjectName("target_two_sizes");
  two_sizes_->setWordWrap(true);
  two_sizes_->hide();
  cbf->addRow(two_sizes_);
  auto* ag = new QWidget;
  auto* agf = new QFormLayout(ag);
  ag_rows_ = ispin(1, 50);
  ag_cols_ = ispin(1, 50);
  ag_size_ = dspin(0.001, 1.0, 5, 0.005, 4);
  ag_spacing_ = dspin(0.0, 2.0, 5, 0.05, 3);
  ag_border_ = ispin(0, 2);
  ag_border_->setSpecialValueText("auto");
  agf->addRow("Tag rows", ag_rows_);
  agf->addRow("Tag cols", ag_cols_);
  agf->addRow("Tag size [m]", ag_size_);
  agf->addRow("Tag spacing (ratio)", ag_spacing_);
  agf->addRow("Tag border bits", ag_border_);
  ag_corners_ = new QComboBox;
  ag_corners_->setObjectName("target_corners");
  ag_corners_->addItem("the program decides", -1);
  ag_corners_->addItem("separate them from the tags", 1);
  ag_corners_->addItem("do not separate them", 0);
  ag_corners_->setToolTip("The small black squares between the tags touch the tags' corners on most boards. In a picture where the tags are large,\n"
                          "or not quite sharp, they run together: \"separate\" finds the corners better there. Small tags: \"do not separate\".\n"
                          "The program compares both on the pictures. Choose one only when you know which is right for this board and camera:\n"
                          "every result says which was used.");
  agf->addRow("Small black squares", ag_corners_);
  auto* set = new QWidget;  // several boards of unknown size in one image (e.g. KITTI)
  auto* setf = new QFormLayout(set);
  set_square_ = dspin(0.001, 1.0, 5, 0.005, 4);
  set_min_corners_ = ispin(9, 10000);
  setf->addRow("Square size [m]", set_square_);
  setf->addRow("Smallest board (corners)", set_min_corners_);
  stack_->addWidget(cb);
  stack_->addWidget(ag);
  stack_->addWidget(set);
  lay->addWidget(stack_);
  for (auto* form : {cbf, agf, setf}) form->setContentsMargins(0, 0, 0, 0);
  const auto show_form = [this](int k) {  // as high as the form that is shown, not as the longest one
    for (int i = 0; i < stack_->count(); ++i) stack_->widget(i)->setSizePolicy(QSizePolicy::Preferred, i == k ? QSizePolicy::Preferred : QSizePolicy::Ignored);
    stack_->setCurrentIndex(k);
    stack_->updateGeometry();
  };
  stack_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
  connect(type_, qOverload<int>(&QComboBox::currentIndexChanged), stack_, show_form);
  show_form(0);
  connect(load, &QPushButton::clicked, this, [this] {
    const QString f = QFileDialog::getOpenFileName(this, "Kalibr target YAML", {}, "YAML (*.yaml *.yml)");
    if (f.isEmpty()) return;
    auto j = engine::target_settings_from_kalibr_yaml(ss(f));
    if (!j.ok()) return show_error(this, j.error());
    set_value(j.value());
  });
  const auto tell = [this] {
    if (!loading_) emit changed();
  };
  for (auto* x : {type_, ag_corners_}) connect(x, qOverload<int>(&QComboBox::currentIndexChanged), this, tell);
  for (auto* x : {cb_rows_, cb_cols_, ag_rows_, ag_cols_, ag_border_, set_min_corners_}) connect(x, qOverload<int>(&QSpinBox::valueChanged), this, tell);
  for (auto* x : {cb_square_, ag_size_, ag_spacing_, set_square_}) connect(x, qOverload<double>(&QDoubleSpinBox::valueChanged), this, tell);
  set_value(Json{{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}});
}

void TargetEditor::set_value(const Json& j) {
  if (!j.is_object()) return;
  loading_ = true;
  loaded_ = j;
  if (j.value("type", "") == "checkerboard_set") {
    type_->setCurrentIndex(2);
    set_square_->setValue(j.value("square_size_m", 0.1));
    set_min_corners_->setValue(j.value("min_corners", 12));
  } else if (j.value("type", "") == "aprilgrid") {
    type_->setCurrentIndex(1);
    ag_rows_->setValue(j.value("tag_rows", 6));
    ag_cols_->setValue(j.value("tag_cols", 6));
    ag_size_->setValue(j.value("tag_size_m", 0.088));
    ag_spacing_->setValue(j.value("tag_spacing", 0.3));
    ag_border_->setValue(j.value("tag_border_bits", 0));
    ag_corners_->setCurrentIndex(std::max(0, ag_corners_->findData(j.value("separate_corners", -1))));
  } else {
    type_->setCurrentIndex(0);
    cb_rows_->setValue(j.value("rows", 6));
    cb_cols_->setValue(j.value("cols", 9));
    cb_square_->setValue(j.value("square_size_m", 0.03));
  }
  const bool two = two_sizes();
  if (two) two_sizes_->setText(BoardLook::two_sizes(j) + "; load a board file to change it");
  two_sizes_->setVisible(two);
  cb_rows_->setEnabled(!two), cb_cols_->setEnabled(!two);
  cb_square_->setVisible(!two);
  static_cast<QFormLayout*>(stack_->widget(0)->layout())->labelForField(cb_square_)->setVisible(!two);
  loading_ = false;
  emit changed();
}

bool TargetEditor::two_sizes() const { return !BoardLook::two_sizes(loaded_).isEmpty(); }

Json TargetEditor::value() const {
  if (type_->currentIndex() == 0 && two_sizes()) return loaded_;
  Json edited;
  if (type_->currentIndex() == 2) {
    edited = {{"type", "checkerboard_set"}, {"square_size_m", set_square_->value()},
              {"min_corners", set_min_corners_->value()}};
  } else if (type_->currentIndex() == 1) {
    edited = {{"type", "aprilgrid"}, {"tag_rows", ag_rows_->value()}, {"tag_cols", ag_cols_->value()},
              {"tag_size_m", ag_size_->value()}, {"tag_spacing", ag_spacing_->value()},
              {"tag_border_bits", ag_border_->value()}, {"separate_corners", ag_corners_->currentData().toInt()}};
  } else {
    edited = {{"type", "checkerboard"}, {"rows", cb_rows_->value()}, {"cols", cb_cols_->value()},
              {"square_size_m", cb_square_->value()}};
  }
  if (loaded_.value("type", "") != edited["type"]) return edited;
  Json out = loaded_;  // keep fields this editor does not show
  if (out.contains("print_decided")) {  // by the program; not any more what is changed here
    Json still = Json::array();
    for (const auto& field : out["print_decided"]) {
      const auto key = field.get<std::string>();
      if (edited.contains(key) && loaded_.contains(key) && edited[key] == loaded_[key]) still.push_back(field);
    }
    if (still.empty()) out.erase("print_decided");
    else out["print_decided"] = still;
  }
  out.update(edited);
  return out;
}

// ---------------------------------------------------------------- SettingsForm

SettingsForm::SettingsForm(const std::vector<algorithms::SettingSpec>& specs, bool advanced, QWidget* parent)
    : QWidget(parent) {
  auto* form = new QFormLayout(this);
  form->setContentsMargins(0, 0, 0, 0);
  for (const auto& s : specs) {
    if (s.advanced != advanced || s.type == "object") continue;  // objects have dedicated editors
    QWidget* w = nullptr;
    if (s.type == "enum") {
      auto* c = new QComboBox;
      for (const auto& choice : s.choices) c->addItem(qs(choice));
      w = c;
    } else if (s.type == "int") {
      w = ispin(0, 100000);
    } else if (s.type == "number") {
      w = dspin(-1e6, 1e6, 3, 0.1);
    } else if (s.type == "bool") {
      w = new QCheckBox;
    } else {
      w = new QLineEdit;
    }
    w->setToolTip(qs(s.description));
    form->addRow(qs(s.key), w);
    fields_.push_back({s, w});
  }
  Json defaults = Json::object();
  for (const auto& s : specs) defaults[s.key] = s.default_value;
  set_values(defaults);
}

void SettingsForm::set_values(const Json& settings) {
  for (auto& f : fields_) {
    if (!settings.contains(f.spec.key)) continue;
    const Json& v = settings[f.spec.key];
    if (auto* c = qobject_cast<QComboBox*>(f.widget)) c->setCurrentText(qs(v.get<std::string>()));
    else if (auto* i = qobject_cast<QSpinBox*>(f.widget)) i->setValue(v.get<int>());
    else if (auto* d = qobject_cast<QDoubleSpinBox*>(f.widget)) d->setValue(v.get<double>());
    else if (auto* b = qobject_cast<QCheckBox*>(f.widget)) b->setChecked(v.get<bool>());
    else if (auto* l = qobject_cast<QLineEdit*>(f.widget)) l->setText(v.is_string() ? qs(v.get<std::string>()) : qs(v.dump()));
  }
}

Json SettingsForm::values() const {
  Json j = Json::object();
  for (const auto& f : fields_) {
    if (auto* c = qobject_cast<QComboBox*>(f.widget)) j[f.spec.key] = ss(c->currentText());
    else if (auto* i = qobject_cast<QSpinBox*>(f.widget)) j[f.spec.key] = i->value();
    else if (auto* d = qobject_cast<QDoubleSpinBox*>(f.widget)) j[f.spec.key] = d->value();
    else if (auto* b = qobject_cast<QCheckBox*>(f.widget)) j[f.spec.key] = b->isChecked();
    else if (auto* l = qobject_cast<QLineEdit*>(f.widget)) j[f.spec.key] = ss(l->text());
  }
  return j;
}

// ---------------------------------------------------------------- EvidenceView

EvidenceView::EvidenceView(QWidget* parent) : QWidget(parent) {
  auto* lay = new QHBoxLayout(this);
  list_ = new QListWidget;
  list_->setMaximumWidth(260);
  image_ = new QLabel("No evidence images");
  image_->setAlignment(Qt::AlignCenter);
  image_->setMinimumSize(320, 240);
  auto* scroll = new QScrollArea;
  scroll->setWidget(image_);
  scroll->setWidgetResizable(true);
  lay->addWidget(list_);
  lay->addWidget(scroll, 1);
  connect(list_, &QListWidget::currentRowChanged, this, &EvidenceView::show_index);
}

void EvidenceView::set_images(const std::vector<std::pair<QString, QString>>& images) {
  images_ = images;
  list_->clear();
  for (const auto& im : images_) list_->addItem(im.first);
  if (images_.empty()) {
    image_->setPixmap({});
    image_->setText("No evidence images");
  } else {
    list_->setCurrentRow(0);
  }
}

void EvidenceView::show_index(int i) {
  if (i < 0 || i >= static_cast<int>(images_.size())) return;
  QPixmap pm(images_[static_cast<std::size_t>(i)].second);
  if (pm.width() > 900) pm = pm.scaledToWidth(900, Qt::SmoothTransformation);
  image_->setPixmap(pm);
}

// ---------------------------------------------------------------- ParamsDialog

ParamsDialog::ParamsDialog(Engine& engine, QWidget* parent) : QDialog(parent), engine_(engine) {
  setWindowTitle("Import external parameters");
  resize(640, 360);
  auto* lay = new QVBoxLayout(this);
  lay->addWidget(new QLabel("A calibration not solved by mscal (vendor, datasheet, another tool). It keeps its source and "
                            "frames, can be used as a task input, and never becomes Active."));
  auto* form = new QFormLayout;
  auto* row = new QHBoxLayout;
  file_ = new QLineEdit;
  auto* browse = new QPushButton("Browse…");
  row->addWidget(file_, 1);
  row->addWidget(browse);
  form->addRow("File", row);
  format_ = new QComboBox;
  for (const auto& f : engine::parameter_formats()) format_->addItem(qs(f));  // "auto" first
  format_->setToolTip("auto: recognised from the file (mscal export, Kalibr, OpenCV, ROS camera_info, KITTI)");
  form->addRow("Format", format_);
  kind_ = new QComboBox;
  for (const auto& [k, roles] : engine::parameter_kinds()) kind_->addItem(qs(k));
  kind_->setCurrentText("camera_intrinsics");
  form->addRow("Kind", kind_);
  sensors_host_ = new QWidget;
  new QHBoxLayout(sensors_host_);
  sensors_host_->layout()->setContentsMargins(0, 0, 0, 0);
  form->addRow("Sensors", sensors_host_);
  selector_ = new QLineEdit;
  selector_->setPlaceholderText("part of the file: 00 (KITTI camera), cam0 (Kalibr), camera=<frame>,imu=<frame> (ROS tf); empty = default");
  form->addRow("Select", selector_);
  source_type_ = new QComboBox;
  source_type_->addItems({"vendor_certificate", "datasheet", "document", "prior_system", "reference_dataset", "manual"});
  source_type_->setCurrentText("document");
  form->addRow("Source type", source_type_);
  description_ = new QLineEdit;
  description_->setPlaceholderText("where the values come from");
  form->addRow("Description", description_);
  name_ = new QLineEdit;
  form->addRow("Name", name_);
  lay->addLayout(form);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  lay->addWidget(buttons);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  connect(browse, &QPushButton::clicked, this, [this] {
    const QString f = QFileDialog::getOpenFileName(this, "Calibration file");
    if (!f.isEmpty()) file_->setText(f);
  });
  connect(kind_, &QComboBox::currentTextChanged, this, [this] { rebuild_sensors(); });
  rebuild_sensors();
}

void ParamsDialog::rebuild_sensors() {
  for (auto* c : sensor_combos_) c->deleteLater();
  sensor_combos_.clear();
  while (auto* item = sensors_host_->layout()->takeAt(0)) {
    if (auto* w = item->widget()) w->deleteLater();
    delete item;
  }
  const std::string kind = ss(kind_->currentText());
  const auto it = engine::parameter_kinds().find(kind);
  const std::vector<model::SensorRole> roles = it == engine::parameter_kinds().end() ? std::vector<model::SensorRole>{} : it->second;
  for (const auto role : roles) {
    auto* combo = new QComboBox;
    for (const auto& s : engine_.store().workspace().sensors) {
      if (s.role == role) combo->addItem(qs(s.name), qs(s.id));
    }
    sensors_host_->layout()->addWidget(new QLabel(qs(model::to_string(role))));
    sensors_host_->layout()->addWidget(combo);
    sensor_combos_.push_back(combo);
  }
}

engine::ParameterImport ParamsDialog::spec() const {
  engine::ParameterImport p;
  p.file = ss(file_->text());
  p.format = ss(format_->currentText());
  p.kind = ss(kind_->currentText());
  for (auto* c : sensor_combos_) p.sensors.push_back(ss(c->currentData().toString()));
  p.selector = ss(selector_->text());
  p.source_type = ss(source_type_->currentText());
  p.description = ss(description_->text());
  p.name = ss(name_->text());
  return p;
}

// ---------------------------------------------------------------- ImportDialog

ImportDialog::ImportDialog(Engine& engine, QWidget* parent) : QDialog(parent), engine_(engine) {
  setWindowTitle("Import dataset");
  resize(640, 420);
  auto* lay = new QVBoxLayout(this);
  auto* form = new QFormLayout;
  auto* row = new QHBoxLayout;
  path_ = new QLineEdit;
  auto* browse = new QPushButton("Folder…");
  auto* browse_file = new QPushButton("File…");
  browse_file->setToolTip("A single-file recording: TUM-VI IMU .npy, or an IMU .csv");
  row->addWidget(path_, 1);
  row->addWidget(browse);
  row->addWidget(browse_file);
  form->addRow("Recording", row);
  reader_ = new QComboBox;
  reader_->addItems({"auto", "euroc_asl", "image_folder", "kitti_raw", "tum_vi_npy", "imu_csv"});
  form->addRow("Reader", reader_);
  name_ = new QLineEdit;
  form->addRow("Name", name_);
  lay->addLayout(form);
  auto* inspect_btn = new QPushButton("Inspect streams");
  lay->addWidget(inspect_btn);
  streams_ = new QTableWidget(0, 4);
  streams_->setHorizontalHeaderLabels({"Stream", "Kind", "Items", "Bind to sensor"});
  streams_->horizontalHeader()->setStretchLastSection(true);
  lay->addWidget(streams_, 1);
  lay->addWidget(new QLabel("Data is referenced in place (not copied); a fingerprint is recorded."));
  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  ok_ = box->button(QDialogButtonBox::Ok);
  ok_->setText("Import");
  ok_->setEnabled(false);
  lay->addWidget(box);
  connect(box, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(box, &QDialogButtonBox::rejected, this, &QDialog::reject);
  connect(browse, &QPushButton::clicked, this, [this] {
    const QString d = QFileDialog::getExistingDirectory(this, "Dataset folder");
    if (!d.isEmpty()) {
      path_->setText(d);
      inspect();
    }
  });
  connect(browse_file, &QPushButton::clicked, this, [this] {
    const QString f = QFileDialog::getOpenFileName(this, "Recording file", QString(), "IMU recordings (*.npy *.csv);;All files (*)");
    if (!f.isEmpty()) {
      path_->setText(f);
      inspect();
    }
  });
  connect(inspect_btn, &QPushButton::clicked, this, &ImportDialog::inspect);
}

void ImportDialog::inspect() {
  auto p = engine::inspect_dataset(ss(path_->text()), ss(reader_->currentText()));
  streams_->setRowCount(0);
  ok_->setEnabled(false);
  if (!p.ok()) return show_error(this, p.error());
  if (name_->text().isEmpty()) name_->setText(qs(p.value().root.filename().string()));
  const auto sensors = engine_.store().workspace().sensors;
  for (const auto& s : p.value().streams) {
    const int r = streams_->rowCount();
    streams_->insertRow(r);
    streams_->setItem(r, 0, new QTableWidgetItem(qs(s.name)));
    streams_->setItem(r, 1, new QTableWidgetItem(qs(s.kind)));
    streams_->setItem(r, 2, new QTableWidgetItem(QString::number(s.count)));
    auto* combo = new QComboBox;
    combo->addItem("(not bound)", QString());
    for (const auto& sensor : sensors) {
      const bool fits = (s.kind == "images" && sensor.role == model::SensorRole::Camera) ||
                        (s.kind == "imu" && sensor.role == model::SensorRole::Imu) ||
                        (s.kind == "lidar" && sensor.role == model::SensorRole::Lidar);
      if (fits) combo->addItem(qs(sensor.name), qs(sensor.id));
    }
    if (combo->count() == 2 && s.name.rfind("cam0", 0) == 0) combo->setCurrentIndex(1);
    // The first stream of a kind goes to the only sensor of that role (EuRoC cam0/imu0/lidar0, image folders,
    // TUM-VI .npy, KITTI image_00/velodyne_points); other streams stay unbound for the user to choose.
    static const std::vector<std::string> first = {"images", "imu", "image_00", "velodyne_points"};
    const bool is_first = std::find(first.begin(), first.end(), s.name) != first.end() || s.name.rfind("imu0", 0) == 0 ||
                          s.name.rfind("lidar0", 0) == 0;
    if (combo->count() == 2 && is_first) combo->setCurrentIndex(1);
    streams_->setCellWidget(r, 3, combo);
  }
  ok_->setEnabled(true);
}

engine::DatasetImport ImportDialog::spec() const {
  engine::DatasetImport s;
  s.path = ss(path_->text());
  s.reader = ss(reader_->currentText());
  s.name = ss(name_->text());
  for (int r = 0; r < streams_->rowCount(); ++r) {
    auto* combo = qobject_cast<QComboBox*>(streams_->cellWidget(r, 3));
    const QString sensor = combo ? combo->currentData().toString() : QString();
    if (!sensor.isEmpty()) s.bindings[ss(streams_->item(r, 0)->text())] = ss(sensor);
  }
  return s;
}

// ---------------------------------------------------------------- AdoptDialog

QString export_heading(const engine::ExportResult& r) {
  if (!r.formal) return "DIAGNOSTIC export written to\n";
  return r.accuracy_limitation.empty() ? "Formal export written to\n"
                                       : "CANDIDATE export (checks passed — accuracy not formally accepted) written to\n";
}

AdoptDialog::AdoptDialog(const engine::AdoptPreview& p, QWidget* parent) : QDialog(parent) {
  setWindowTitle("Adopt result");
  resize(620, 460);
  auto* lay = new QVBoxLayout(this);
  lay->addWidget(new QLabel("<b>Slot</b> " + qs(p.slot_key)));
  if (!p.caution.empty()) {  // adopting makes the result Active for research use; it does not accept its accuracy
    auto* caution = new QLabel(QString("<p style='%1padding:4px'>").arg(kCautionBox) + "<b>Accuracy not formally accepted.</b> " +
                               (p.only_inputs ? "The checks passed, but the result was computed with a calibration that is not accepted itself. "
                                              : "The checks passed; they cannot detect this kind's known accuracy problems. ") +
                               "Adopting makes the result Active (exports carry the limitation).<br>" +
                               qs(p.caution).toHtmlEscaped() + "</p>");
    caution->setObjectName("adopt_caution");
    caution->setWordWrap(true);
    lay->addWidget(caution);
  }
  if (!p.allowed) {
    QString text = "<b>This result cannot be adopted:</b><ul>";
    for (const auto& b : p.blockers) text += "<li>" + qs(b).toHtmlEscaped() + "</li>";
    lay->addWidget(new QLabel(text + "</ul>"));
  } else {
    lay->addWidget(new QLabel(p.current.is_null() ? "No current Active result." : "Changes against the current Active result:"));
  }
  auto* table = new QTableWidget(0, 4);
  table->setHorizontalHeaderLabels({"Field", "Current", "Proposed", "Δ"});
  table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  auto fmt = [](const Json& j) { return j.is_null() ? QString("—") : (j.is_number_float() ? QString::number(j.get<double>(), 'g', 7) : qs(j.dump())); };
  std::map<std::string, Json> proposed;
  if (p.changes.empty()) {
    // No current result: list the proposed values of any kind (numbers, short vectors and matrices, texts),
    // without convention notes and unit labels.
    std::function<void(const Json&, const std::string&, int)> flatten = [&](const Json& j, const std::string& prefix, int depth) {
      static const std::set<std::string> skip = {"conventions", "estimated", "weighting", "order", "units", "note"};
      for (auto it = j.begin(); it != j.end(); ++it) {
        if (skip.count(it.key())) continue;
        const std::string key = prefix.empty() ? it.key() : prefix + "." + it.key();
        const Json& v = it.value();
        if (v.is_object() && depth < 3) flatten(v, key, depth + 1);
        else if (v.is_number() || v.is_string() || v.is_boolean() || (v.is_array() && v.dump().size() < 200)) proposed[key] = v;
      }
    };
    if (p.proposed.is_object()) flatten(p.proposed, "", 0);
    for (const auto& [k, v] : proposed) {
      const int r = table->rowCount();
      table->insertRow(r);
      table->setItem(r, 0, new QTableWidgetItem(qs(k)));
      table->setItem(r, 1, new QTableWidgetItem("—"));
      table->setItem(r, 2, new QTableWidgetItem(fmt(v)));
    }
  }
  for (const auto& c : p.changes) {
    const int r = table->rowCount();
    table->insertRow(r);
    table->setItem(r, 0, new QTableWidgetItem(qs(c["field"].get<std::string>())));
    table->setItem(r, 1, new QTableWidgetItem(fmt(c["current"])));
    table->setItem(r, 2, new QTableWidgetItem(fmt(c["proposed"])));
    table->setItem(r, 3, new QTableWidgetItem(fmt(c.value("delta", Json()))));
  }
  lay->addWidget(table, 1);
  note_ = new QLineEdit;
  note_->setPlaceholderText("Note (optional)");
  lay->addWidget(note_);
  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  box->button(QDialogButtonBox::Ok)->setText("Adopt");
  box->button(QDialogButtonBox::Ok)->setEnabled(p.allowed);
  if (p.allowed) set_role(box->button(QDialogButtonBox::Ok), p.caution.empty() ? "main" : "careful");
  lay->addWidget(box);
  connect(box, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(box, &QDialogButtonBox::rejected, this, &QDialog::reject);
}

QString AdoptDialog::note() const { return note_->text(); }

}  // namespace mscal::gui
