#pragma once

// mscal-gui: Qt Widgets front end over mscal::engine (ADR-0005).
// All calibration logic lives in the engine; this layer only presents and edits.

#include <QDialog>
#include <QFont>
#include <QImage>
#include <QMainWindow>
#include <QPixmap>
#include <QScrollArea>
#include <QTimer>
#include <QWidget>

#include <array>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>

#include "mscal/engine/camera_imu_capture.hpp"
#include "mscal/engine/capture.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "mscal/engine/guide_circle.hpp"
#include "mscal/engine/imu_capture.hpp"
#include "mscal/engine/lidar_camera_capture.hpp"
#include "mscal/engine/lidar_imu_capture.hpp"
#include "mscal/engine/focal_twice.hpp"
#include "mscal/engine/loop_closure.hpp"
#include "mscal/engine/page_board.hpp"
#include "mscal/engine/sensor_pose.hpp"
#include "mscal/engine/workflow.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QFormLayout;
class QGroupBox;
class QLabel;
class QVBoxLayout;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QScrollArea;
class QRadioButton;
class QSlider;
class QSpinBox;
class QStackedWidget;
class QTableWidget;
class QToolButton;
class QTabWidget;
class QTextBrowser;
class QTreeWidget;

namespace mscal::gui {

class CollectView;  // below
class Bar;  // look.hpp, as are the next two
class StatePanel;
class Cautions;
class StateSign;
enum class Tone;

using engine::Engine;
using model::Json;

QString qs(const std::string& s);
std::string ss(const QString& s);
// A stored time (UTC, "2026-12-22T14:56:54.242Z") as it is shown: this computer's time, as the recording folders are named, to the
// second. What cannot be read as a time is shown as it is.
QString local_time(const std::string& stored);
void show_error(QWidget* parent, const Error& e);
// An image of a dataset for display, converted from its stream's pixel format (a raw Bayer recording in colour);
// null when it cannot be read. Dataset images are never opened with QImage(path) directly.
QImage load_dataset_image(const std::string& path);
// Colour of a state as shown everywhere (labels come from the engine; `caution`: adopted with a caution).
QString phase_color(engine::StepPhase phase, bool caution = false);

// ---------------------------------------------------------------- widgets

// Edits a calibration target ({"type": "checkerboard"|"aprilgrid", ...}).
class TargetEditor : public QWidget {
  Q_OBJECT
 public:
  explicit TargetEditor(QWidget* parent = nullptr);
  void set_value(const Json& j);
  Json value() const;
  // Whether the board is typed by its two distances between the outermost inner corners, not by the size of a square.
  bool by_distances() const;
  // Why what is typed cannot be used: value() is that board all the same, not another one. Empty: it can.
  QString refused() const;

 signals:
  void changed();  // value() is another one now, or typed another way: typed, chosen or loaded

 private:
  QComboBox* type_;
  QStackedWidget* stack_;
  QSpinBox *cb_rows_, *cb_cols_, *ag_rows_, *ag_cols_, *ag_border_, *set_min_corners_;
  QComboBox* ag_corners_;  // separate_corners
  QDoubleSpinBox *cb_square_, *ag_size_, *ag_spacing_, *set_square_;
  // The target as loaded: fields without a widget (e.g. AprilGrid separate_corners) are kept on
  // save as long as the type is unchanged.
  Json loaded_ = Json::object();
  bool loading_ = false;  // one changed() for all the fields
  // A checkerboard with two square sizes (ADR-0013). One way over the board: until its distance is typed it follows the square size.
  // Once typed it stays when the count is corrected, for it is what the ruler said.
  struct Side {
    bool typed = false;
    double along_m = 0;    // between the outermost inner corners
    int corners = 0;       // ... `corners` of them, which is
    double spacing_m = 0;  // from one to the next, with the digits it was loaded with
  };
  double spacing(const Side& s, int corners) const;
  void type_distance(Side& s, int corners, double mm);
  void show_sizes();
  Side across_, down_;
  QToolButton* two_;  // opens the second size
  QDoubleSpinBox *along_cols_, *along_rows_;
  QLabel *size_label_, *rows_label_, *refused_;
};

// A calibration board as it is set, for every picture that shows one. For drawing only: the engine checks what is set.
struct BoardLook {
  enum class Kind { Squares, Tags, Several };
  Kind kind = Kind::Squares;
  int across = 6, down = 4;  // squares or tags, along the picture's width and height
  double unit_mm = 0;        // the side of one, along the width
  double tall = 1;           // the height of a square by its width; not 1: a checkerboard with two square sizes
  double gap = 0;            // between two tags, by the side of one
  int border = 0;            // of a tag [bits]; 0: not stated
  int least = 0;             // of Several: the fewest inner corners of a board
  bool stated = false;       // false: an example, for no board is set, or what is set cannot be one
  QString why;               // ... why not
  static BoardLook of(const Json& target);
  // "8 × 9 inner corners, 60 mm squares" or "..., 478 mm along the 9 and 420 mm along the 8": one board told from another in a sentence.
  static QString words(const Json& target);
  // The print from its first black edge to its last, by the side of a square or tag, and the paper left around it.
  double wide() const;
  double high() const;
  double margin() const;
  QString count() const;  // "6 × 9 inner corners", "6 × 6 tags": as the form asks for them, rows first; empty where no count is set
  QString size() const;   // "210 × 300 mm", of the print, in the same order: what a ruler finds. Empty with two sizes: measured is between the corners
  QString along_cols() const;  // "478 mm": from the first inner corner to the last, along the width of a checkerboard
  QString along_rows() const;  // ... and along its height
  // The board with its paper. `on`: where a point of it is drawn, from the middle of the print, by the side of a square or tag.
  using Paper = std::function<QPointF(double, double)>;
  void draw(QPainter& g, const Paper& on, bool pattern = true) const;  // `pattern`: something in the tags; not in what moves
  // "6 × 9 inner corners" on a ground of its own, its lower edge in the middle at `foot`; with the size where `room` is wide enough.
  void draw_caption(QPainter& g, const QPointF& foot, double room, const QFont& type) const;
};

// The board as it is typed beside the form, with what can be counted and measured on the real one. It says nothing about right or wrong.
class TargetPicture : public QWidget {
  Q_OBJECT
 public:
  explicit TargetPicture(QWidget* parent = nullptr);
  // `by_distances`: a square board is measured between its corners too, as one with two sizes always is.
  void set_target(const Json& target, bool by_distances = false);
  const BoardLook& look() const { return look_; }
  QString question() const;  // what to do with it, as the title above it
  struct Written {
    QRectF at;
    QString text;
    QFont type;
    QColor colour;
  };
  std::vector<Written> written() const;  // all that is written, and where; also used by tests
  QRectF board_at() const;
  QSize sizeHint() const override;
  QSize minimumSizeHint() const override { return sizeHint(); }

 protected:
  void paintEvent(QPaintEvent* e) override;

 private:
  static constexpr double kMeasure = 16;  // [px] between the board and its count, for the line of the measure
  struct Places {
    QRectF board;
    double unit = 1;  // [px] of the side of a square or tag
    std::vector<Written> written;
  };
  Places places() const;
  struct Line {
    QString text;
    QColor colour;
    bool strong = false;  // one of the most telling
  };
  std::vector<Line> lines() const;  // below the drawing
  bool between_corners() const { return look_.kind == BoardLook::Kind::Squares && (by_distances_ || look_.tall != 1); }
  BoardLook look_;
  bool by_distances_ = false;
};

// Form generated from an algorithm's declared settings.
class SettingsForm : public QWidget {
  Q_OBJECT
 public:
  SettingsForm(const std::vector<algorithms::SettingSpec>& specs, bool advanced, QWidget* parent = nullptr);
  void set_values(const Json& settings);
  Json values() const;  // only the keys this form edits

 private:
  struct Field {
    algorithms::SettingSpec spec;
    QWidget* widget = nullptr;
  };
  std::vector<Field> fields_;
};

// Scaled image with a caption list of evidence images to choose from.
class EvidenceView : public QWidget {
  Q_OBJECT
 public:
  explicit EvidenceView(QWidget* parent = nullptr);
  void set_images(const std::vector<std::pair<QString, QString>>& images);  // (caption, path)

 private:
  void show_index(int i);
  QListWidget* list_;
  QLabel* image_;
  std::vector<std::pair<QString, QString>> images_;
};

// ---------------------------------------------------------------- result viewer

// An engine::Plot drawn with QPainter: lines, points or bars; log axes, equal aspect, image frame
// (y down), reference lines, legend.
class PlotWidget : public QWidget {
  Q_OBJECT
 public:
  explicit PlotWidget(engine::Plot plot, QWidget* parent = nullptr);
  QSize sizeHint() const override { return {560, 340}; }
  void set_plot(engine::Plot plot) {
    plot_ = std::move(plot);
    update();
  }

 protected:
  void paintEvent(QPaintEvent* e) override;

 private:
  engine::Plot plot_;
};

// A camera frame with the detected corners (green circles) and the corners reprojected with the
// result (red crosses); residuals drawn magnified so small errors are visible.
class ViewOverlayWidget : public QWidget {
  Q_OBJECT
 public:
  explicit ViewOverlayWidget(QWidget* parent = nullptr);
  void set_view(const engine::ViewOverlay* view);
  QSize sizeHint() const override { return {640, 420}; }

 protected:
  void paintEvent(QPaintEvent* e) override;

 private:
  const engine::ViewOverlay* view_ = nullptr;
  QImage image_;
};

// Result viewer of one run (engine::result_evidence): summary, quality hints, the kind's plots and
// tables, views to inspect (camera intrinsics) and evidence images. Each kind brings its own content.
class ResultView : public QWidget {
  Q_OBJECT
 public:
  explicit ResultView(QWidget* parent = nullptr);
  void set_evidence(engine::ResultEvidence ev);
  void show_message(const QString& text);
  const engine::ResultEvidence& evidence() const { return ev_; }

 private:
  engine::ResultEvidence ev_;
  QScrollArea* scroll_;
};

class ImportDialog : public QDialog {
  Q_OBJECT
 public:
  ImportDialog(Engine& engine, QWidget* parent = nullptr);
  engine::DatasetImport spec() const;

 private:
  void inspect();
  Engine& engine_;
  QLineEdit *path_, *name_;
  QComboBox* reader_;
  QTableWidget* streams_;
  QPushButton* ok_;
};

// Import of an external calibration file (source and frames are kept; never a Run).
class ParamsDialog : public QDialog {
  Q_OBJECT
 public:
  ParamsDialog(Engine& engine, QWidget* parent = nullptr);
  engine::ParameterImport spec() const;

 private:
  void rebuild_sensors();
  Engine& engine_;
  QLineEdit *file_, *selector_, *description_, *name_;
  QComboBox *format_, *kind_, *source_type_;
  QWidget* sensors_host_;
  std::vector<QComboBox*> sensor_combos_;
};

// "Formal export written to" / "CANDIDATE export (checks passed — accuracy not formally accepted) written to" /
// "DIAGNOSTIC export written to", followed by a newline.
QString export_heading(const engine::ExportResult& r);

class AdoptDialog : public QDialog {
  Q_OBJECT
 public:
  AdoptDialog(const engine::AdoptPreview& preview, QWidget* parent = nullptr);
  QString note() const;

 private:
  QLineEdit* note_;
};

// ---------------------------------------------------------------- capture window (ADR-0006)

// ROS camera_calibration-style frame review over a replayed image stream: frame with the detected
// corners, X / Y / Size / Skew coverage of the accepted frames, accept / reject, then Calibrate, which
// creates a camera_intrinsics task over exactly the accepted frames (engine::CaptureSession holds the
// logic; this window only draws and forwards).
class CaptureWindow : public QDialog {
  Q_OBJECT
 public:
  // `base_settings`: task settings to start from (camera_model, target, ...); `sensor_id`: the camera.
  CaptureWindow(Engine& engine, std::unique_ptr<engine::CaptureSession> session, std::string sensor_id,
                Json base_settings, QWidget* parent = nullptr);
  ~CaptureWindow() override;
  // The selection of `task_id`, to look at and change; nullptr when there is none to show (said to the user) or the
  // user stopped the search. Calibrate creates a new task; the old one stays as it is.
  static std::unique_ptr<CaptureWindow> review(Engine& engine, const std::string& task_id, Json base_settings, QWidget* parent);
  const std::string& created_task() const { return created_task_; }
  // Also used by tests.
  void show_frame(std::size_t index);
  void step();
  void step_shown(int direction);  // review: the next (1) or previous (-1) of the pictures chosen under "Show"
  void accept_current();
  void reject_current();
  void set_auto_accept(bool on);
  void calibrate();
  engine::CaptureSession& session() { return *session_; }

 private:
  void refresh_bars();
  bool reviewing() const { return !session_->based_on().empty(); }
  Engine& engine_;
  std::unique_ptr<engine::CaptureSession> session_;
  std::string sensor_id_, created_task_;
  Json base_;
  std::size_t current_ = 0;
  QLabel *image_, *frame_label_, *accepted_label_, *hint_, *reach_label_;
  QSlider* slider_;
  Bar *bar_x_, *bar_y_, *bar_size_, *bar_skew_, *bar_reach_;
  StateSign* reach_sign_;
  QSpinBox* area_;
  QCheckBox* auto_;
  QPushButton *play_, *calibrate_;
  QComboBox* show_;
  QLineEdit* name_;
  QTimer timer_;
};

// IMU noise capture window (ADR-0006 principles, its own indicators): replays an IMU recording and shows
// how much of it is at rest, against the duration check; Calibrate creates an imu_noise task over the
// longest segment at rest (engine::ImuCaptureSession holds the logic).
class ImuCaptureWindow : public QDialog {
  Q_OBJECT
 public:
  ImuCaptureWindow(Engine& engine, std::unique_ptr<engine::ImuCaptureSession> session, std::string sensor_id,
                   Json thresholds, QWidget* parent = nullptr);
  ~ImuCaptureWindow() override;
  const std::string& created_task() const { return created_task_; }
  // Also used by tests.
  void show_position(double t_s);
  void calibrate();
  engine::ImuCaptureSession& session() { return *session_; }

 private:
  Engine& engine_;
  std::unique_ptr<engine::ImuCaptureSession> session_;
  std::string sensor_id_, created_task_;
  Json thresholds_;
  double position_ = 0;
  PlotWidget *gyro_plot_, *accel_plot_;
  Bar *bar_length_, *bar_rest_, *bar_timing_;
  QLabel *summary_, *hints_;
  QSlider* slider_;
  QPushButton *play_, *calibrate_;
  QLineEdit* name_;
  QTimer timer_;
};

// Camera-IMU capture window (ADR-0006 principles, its own indicators): replays a camera + IMU recording
// and shows the target in view and the rotation per IMU axis and in the weakest direction against the
// excitation check; Calibrate creates a camera_imu task (engine::CameraImuCaptureSession holds the logic).
class CameraImuCaptureWindow : public QDialog {
  Q_OBJECT
 public:
  // `inputs`: the task form's input sources (e.g. external intrinsics), kept by the created task.
  CameraImuCaptureWindow(Engine& engine, std::unique_ptr<engine::CameraImuCaptureSession> session,
                         std::vector<std::string> sensors, Json base, Json thresholds,
                         std::map<std::string, std::string> inputs, QWidget* parent = nullptr);
  ~CameraImuCaptureWindow() override;
  const std::string& created_task() const { return created_task_; }
  // Also used by tests.
  void show_frame(std::size_t index);
  void calibrate();
  engine::CameraImuCaptureSession& session() { return *session_; }

 private:
  Engine& engine_;
  std::unique_ptr<engine::CameraImuCaptureSession> session_;
  std::vector<std::string> sensors_;
  std::string created_task_;
  Json base_, thresholds_;
  std::map<std::string, std::string> inputs_;
  std::size_t current_ = 0;
  QLabel *image_, *frame_label_, *summary_, *hints_;
  Bar* bars_[4];
  Bar* visible_;
  CollectView* turns_;  // what turning is asked for, drawn
  QSlider* slider_;
  QPushButton *play_, *calibrate_;
  QLineEdit* name_;
  QTimer timer_;
};

// LiDAR-IMU capture window (ADR-0006 principles, its own indicators): replays a LiDAR + IMU recording
// with each scan from above, the rotation between scans per IMU axis and in the weakest direction, the
// angular acceleration and the scan pairs against their checks, and the kind's caution (KI-4); Calibrate
// creates a lidar_imu task over the whole recording (engine::LidarImuCaptureSession holds the logic).
class LidarImuCaptureWindow : public QDialog {
  Q_OBJECT
 public:
  LidarImuCaptureWindow(Engine& engine, std::unique_ptr<engine::LidarImuCaptureSession> session,
                        std::vector<std::string> sensors, Json base, Json thresholds, QWidget* parent = nullptr);
  ~LidarImuCaptureWindow() override;
  const std::string& created_task() const { return created_task_; }
  // Also used by tests.
  void show_scan(std::size_t index);
  void calibrate();
  engine::LidarImuCaptureSession& session() { return *session_; }

 private:
  Engine& engine_;
  std::unique_ptr<engine::LidarImuCaptureSession> session_;
  std::vector<std::string> sensors_;
  std::string created_task_;
  Json base_, thresholds_;
  std::size_t current_ = 0;
  QLabel *view_, *scan_label_, *summary_, *hints_;
  Bar* bars_[4];
  Bar *angular_, *pairs_;
  QSlider* slider_;
  QPushButton *play_, *calibrate_;
  QLineEdit* name_;
  QTimer timer_;
};

// LiDAR-camera capture window (ADR-0006 principles, its own indicators): replays a static multi-board
// scene with the boards posed in the frame the run would use and their camera normal diversity against
// the checks, the frames the run searches, the nearest LiDAR scan drawn under the coarse prior, and the
// kind's caution (KI-2, KI-3); Calibrate creates a lidar_camera task (engine::LidarCameraCaptureSession
// holds the logic).
class LidarCameraCaptureWindow : public QDialog {
  Q_OBJECT
 public:
  // `inputs`: the task form's input sources (e.g. external intrinsics), kept by the created task.
  LidarCameraCaptureWindow(Engine& engine, std::unique_ptr<engine::LidarCameraCaptureSession> session,
                           std::vector<std::string> sensors, Json base, Json thresholds,
                           std::map<std::string, std::string> inputs, QWidget* parent = nullptr);
  ~LidarCameraCaptureWindow() override;
  const std::string& created_task() const { return created_task_; }
  // Also used by tests.
  void show_frame(std::size_t index);
  void calibrate();
  engine::LidarCameraCaptureSession& session() { return *session_; }

 private:
  Engine& engine_;
  std::unique_ptr<engine::LidarCameraCaptureSession> session_;
  std::vector<std::string> sensors_;
  std::string created_task_;
  Json base_, thresholds_;
  std::map<std::string, std::string> inputs_;
  std::size_t current_ = 0;
  QLabel *image_, *frame_label_, *summary_, *hints_;
  Bar *boards_, *diversity_, *searched_;
  QSlider* slider_;
  QPushButton *play_, *calibrate_;
  QLineEdit* name_;
  QTimer timer_;
};

// ---------------------------------------------------------------- pages

class Page : public QWidget {
  Q_OBJECT
 public:
  using QWidget::QWidget;
  virtual void set_engine(Engine* e) { engine_ = e; }
  virtual void refresh() = 0;
 signals:
  void changed();  // workspace content changed; other pages should refresh
  void status(const QString& message);

 protected:
  Engine* engine_ = nullptr;
};

// Where the Workflow page sends the user; set by the main window (switches tab, then acts).
struct Navigator {
  enum class RunAction { View, Validate, Adopt };
  std::function<void()> open_setup;
  std::function<void()> import_data;
  std::function<void(const engine::TaskSpec&)> new_task;  // prefilled, not yet created
  std::function<void(const std::string& task_id, bool run)> open_task;
  std::function<void(const std::string& run_id, const std::string& validation_id, RunAction)> open_run;
};

// Overview of the rig (ADR-0006 §5): sensors, the calibrations they need in dependency order with their
// state, and the next step, from engine::plan_workflow. Buttons lead to the page that does the step.
class WorkflowPage : public Page {
  Q_OBJECT
 public:
  explicit WorkflowPage(QWidget* parent = nullptr);
  void refresh() override;
  void set_navigator(Navigator n) { nav_ = std::move(n); }
  const engine::WorkflowPlan& plan() const { return plan_; }
  // Also used by tests.
  void select_step(const std::string& slot_key);
  void do_next();      // the recommended next step
  void do_selected();  // the selected step's action

 private:
  void rebuild();
  void show_step(int index);
  void perform(int index);
  void check_data();
  void export_selected();
  engine::WorkflowPlan plan_;
  Navigator nav_;
  QLabel *header_, *next_title_, *next_text_, *notes_;
  QPushButton *next_btn_, *action_btn_, *task_btn_, *result_btn_, *export_btn_, *defer_btn_;
  QListWidget* sensors_;
  QTreeWidget* steps_;
  QTextBrowser* details_;
  std::string sensor_filter_;
  std::string selected_slot_;
};

class SetupPage : public Page {
  Q_OBJECT
 public:
  explicit SetupPage(QWidget* parent = nullptr);
  void refresh() override;
  void import_dataset();

 private:
  void add_sensor();
  void check_dataset();
  void import_parameters();
  QTableWidget *sensors_, *datasets_, *params_;
  QLineEdit* sensor_name_;
  QComboBox* sensor_role_;
  QLineEdit* sensor_model_;
};

class TaskPage : public Page {
  Q_OBJECT
 public:
  explicit TaskPage(QWidget* parent = nullptr);
  void refresh() override;
  // A new task with these values in the form (not created until the user clicks Create task).
  void prefill(const engine::TaskSpec& spec);
  void open_task(const std::string& id, bool run);

 private:
  void load_task(const std::string& id);
  void new_task();
  void choose_default_method();  // of the kind that is chosen; for a new task, never for one that has its method
  void save_task();
  void run_task();
  void mark_next();
  void apply_acceptance();
  void poll_run();
  void rebuild_forms(const std::string& algorithm_id);
  void rebuild_sensor_slots(const std::string& algorithm_id, const std::vector<std::string>& selected);
  // One combo per declared input: the Active result or a matching external parameter set.
  void rebuild_inputs(const std::string& algorithm_id, const std::map<std::string, std::string>& sources);
  std::map<std::string, std::string> selected_inputs() const;
  void fill_acceptance(const model::Task* task);

  QListWidget* tasks_;
  QLineEdit* name_;
  QComboBox *dataset_, *algorithm_, *vmode_, *vdataset_;
  QWidget* sensors_host_;
  std::vector<QComboBox*> sensor_combos_;  // one per sensor slot the algorithm declares
  QWidget* inputs_host_;
  std::vector<std::pair<std::string, QComboBox*>> input_combos_;  // input name, source combo
  QDoubleSpinBox* holdout_;
  QWidget* basic_host_;
  QGroupBox* advanced_box_;
  QWidget* advanced_host_;
  TargetEditor* target_;
  SettingsForm* basic_ = nullptr;
  SettingsForm* advanced_ = nullptr;
  QTableWidget* acceptance_;
  QPushButton *save_, *run_btn_, *cancel_, *apply_acc_, *capture_;
  void open_capture();
  QLabel* run_state_;
  QProgressBar* progress_;
  QTimer poll_;
  std::string task_id_;
  bool draft_ = false;  // an unsaved new task is in the form; refresh() keeps it
  std::shared_ptr<engine::RunHandle> run_;
};

class HistoryPage : public Page {
  Q_OBJECT
 public:
  explicit HistoryPage(QWidget* parent = nullptr);
  void refresh() override;
  // Shows this run (all tasks) and selects the validation, if given.
  void focus(const std::string& run_id, const std::string& validation_id);
  void validate(model::ValidationMode mode);
  void adopt();

 private:
  void show_run(const std::string& run_id);
  void export_run();
  std::string selected_validation() const;

  QComboBox* task_filter_;
  QLabel* unreadable_;  // record files this build could not read (KI-9); hidden when there are none
  QTableWidget* runs_;
  QLabel* summary_;
  QTableWidget* validations_;
  QTableWidget* checks_;
  QPlainTextEdit* details_;
  EvidenceView* evidence_;
  ResultView* result_;
  QTabWidget* detail_tabs_;
  QPushButton *validate_, *explore_, *adopt_, *export_;
  std::string run_id_;
};

class StatusPage : public Page {
  Q_OBJECT
 public:
  explicit StatusPage(QWidget* parent = nullptr);
  void refresh() override;

 private:
  void export_active();
  QLabel* header_;
  QTableWidget* slots_;
};

// ---------------------------------------------------------------- simple page (ADR-0008)

// What the simple page records from and with; kept in the workspace's settings ("collect").
struct CollectSettings {
  Json target;  // null until the user said which board
  engine::PageBoard ask;  // what is stored of a board when it does not say which: `both` or `unreadable`
  bool live = true;
  std::string recording;  // dataset folder, when not live
  engine::RosSource ros;
  static CollectSettings load(Engine& engine);
  Status save(Engine& engine) const;
};

class CollectSettingsDialog : public QDialog {
  Q_OBJECT
 public:
  explicit CollectSettingsDialog(const CollectSettings& s, QWidget* parent = nullptr);
  CollectSettings value() const;

 private:
  CollectSettings start_;
  TargetEditor* target_;
  TargetPicture* picture_;
  QRadioButton *live_, *recorded_;
  QLineEdit *camera_topic_, *imu_topic_, *folder_;
  QSpinBox* domain_;
  QCheckBox* localhost_;
};

// What to do with the rig while collecting with an IMU, as a moving picture beside the drawing of the turning so far: the camera seen from
// its front and a little from above, or, with a LiDAR, the IMU's axes only, for how they lie on the rig is not known. It draws what the
// engine asks for and measures nothing. A widget of its own, so that its movement repaints nothing else; it moves only while it is seen.
class TurnPicture : public QWidget {
  Q_OBJECT
 public:
  enum class Does {
    Nothing,        // no picture
    Turn,           // to and fro about one axis; the camera's as far and as fast as the guide has it (engine/step2_recipe.hpp)
    LessFar,        // the same, and beside it the swing that is too wide, crossed out. Never slower: that is too weak (docs/evidence/turning_words.md)
    Faster,
    OneByOne,       // about one axis, a rest, about the next
    EveryAxis,      // about each axis, without a rest
    StopsAndTurns,  // about each axis, now fast, now slow, with stops
    BoardInMiddle,  // the guide's circle on the board, then a tilt
    Push,           // along each axis of the camera before the board, a turn after each push; which way is missing is not known
  };
  struct What {
    Does does = Does::Nothing;
    bool axes_only = false;                          // the IMU's axes, not the camera
    engine::RigTurn turn = engine::RigTurn::Unknown;  // of Turn and LessFar
    int axis = 0;                                    // of the IMU, of Turn, LessFar and Faster
    std::array<int, 3> letter{-1, -1, -1};           // which of the IMU's axes a nod, a left-right turn and a sideways tilt are; -1: not known
    bool operator==(const What&) const = default;
  };
  // Ask::Other: only the turn that `t` names, when it is known what that is on the rig. `short_of`: CollectVerdict::short_of; it is drawn
  // only when nothing else is asked for.
  static What what(const engine::CollectTurns& t, engine::Ask ask, engine::CollectKind kind, engine::Missing short_of = engine::Missing::Nothing);
  explicit TurnPicture(QWidget* parent = nullptr);
  void show_what(const What& w);  // the same again: the movement goes on
  void set_place(const engine::GuidePlace& p);  // the camera's turns are as wide on the board as they are from there
  const What& shown() const { return what_; }
  engine::RigTurn turn() const { return what_.turn; }
  bool moving() const { return timer_.isActive(); }
  double phase() const { return phase_; }
  double seconds() const;      // the whole movement
  void show_at(double phase);  // [0, 1) of it. Also used by tests.
  QString now() const;         // what is written under it at this moment
  static QString name(engine::RigTurn turn);
  static int width_for(const QFont& f);  // enough for all that is written, so that nothing moves when the picture changes

 protected:
  void paintEvent(QPaintEvent* e) override;
  void showEvent(QShowEvent* e) override;
  void hideEvent(QHideEvent* e) override;

 private:
  What what_;
  engine::GuidePlace place_;
  double phase_ = 0;
  QTimer timer_;
};

// The small moving picture of what to do with the board: as TurnPicture, it draws what the engine named, and moves only while it is seen.
class BoardPicture : public QWidget {
  Q_OBJECT
 public:
  explicit BoardPicture(QWidget* parent = nullptr);
  static bool draws(const engine::Instruction& i);  // false: there is no picture for it, the words are shown
  static QString caption(const engine::Instruction& i);
  void set_board(const BoardLook& b);  // the one that is set: it is what moves
  const BoardLook& board() const { return board_; }
  void show_instruction(const engine::Instruction& i);
  void show_tour(const QString& words);  // the whole collecting, before it begins
  const engine::Instruction& instruction() const { return ask_; }
  bool moving() const { return timer_.isActive(); }
  void show_at(double phase);  // [0, 1) of the whole movement. Also used by tests.
  QRectF frame_at() const;     // the camera's picture in it
  bool beside() const;         // low: the words are beside the frame, not below it
  QRectF words_at() const;     // the room for the words ...
  bool words_fit() const;      // ... and whether all of them are in it
  static bool all_words_fit(const QSize& size, const QFont& type);  // of every instruction there is a picture for

 protected:
  void paintEvent(QPaintEvent* e) override;
  void showEvent(QShowEvent* e) override;
  void hideEvent(QHideEvent* e) override;

 private:
  double seconds() const;
  QFont words_font() const;
  BoardLook board_;
  engine::Instruction ask_;
  bool tour_ = false;
  QString words_;
  double phase_ = 0;
  QTimer timer_;
};

// How to collect with an IMU, before it begins: the camera turned in front of a board that stands, or the LiDAR turned between walls, with
// stops. As BoardPicture it moves only while it is seen.
class RigTour : public QWidget {
  Q_OBJECT
 public:
  explicit RigTour(QWidget* parent = nullptr);
  void set_board(const BoardLook& b);  // the one that is set: it is what stands before the camera
  const BoardLook& board() const { return board_; }
  void set_place(const std::optional<engine::GuidePlace>& p);  // for the camera and the board in use; none: the guide's example, without its distance
  // `exposure`: what is said of the camera's exposure, under the words, with a sharp and a blurred board beside it where there is room.
  void show_tour(bool lidar, const QString& words, const QString& exposure = {});
  bool lidar() const { return lidar_; }
  bool moving() const { return timer_.isActive(); }
  void show_at(double phase);  // [0, 1) of the whole movement. Also used by tests.
  QString now() const;         // what is done at this moment, as it is written under the drawing
  bool words_fit() const;
  bool boards_shown() const { return !places().boards.isEmpty(); }

 protected:
  void paintEvent(QPaintEvent* e) override;
  void showEvent(QShowEvent* e) override;
  void hideEvent(QHideEvent* e) override;

 private:
  struct Places {
    QFont type;  // as large as leaves room for the movement
    QRectF words, exposure, boards;
    bool fit = true;
  };
  Places places() const;
  BoardLook board_;
  std::optional<engine::GuidePlace> place_;
  bool lidar_ = false;
  QString words_, exposure_;
  QPixmap boards_;  // they stand still: drawn once for each size
  double phase_ = 0;
  QTimer timer_;
};

// The sensor whose clock failed or is being checked, beside the sentence that says so, never instead of it. Failed: the clock is orange and
// struck through. Being checked: its ring is grey and dashed, and two arrows say to keep turning.
class ClockSign : public QWidget {
  Q_OBJECT
 public:
  explicit ClockSign(QWidget* parent = nullptr);
  struct What {
    bool camera = true;  // else the IMU
    bool failed = false;
    bool operator==(const What&) const = default;
  };
  static std::optional<What> what(engine::Ask a);  // none: the instruction is not about a clock
  void show_for(engine::Ask a);                    // hidden when there is none
  const std::optional<What>& shown() const { return what_; }

 protected:
  void paintEvent(QPaintEvent* e) override;
  void changeEvent(QEvent* e) override;  // it is as large as the words beside it

 private:
  void fit();
  std::optional<What> what_;
  double unit_ = 1;
};

// How bright the white of the board is in a picture, where the board was found.
struct BoardLight {
  double white = 0;     // its middle value, 0 to 255
  double at_limit = 0;  // share of it at 250 or more, 0 to 1: there the picture cannot say how bright it is, and white may run into black
  // From the corners' hull: white is what is lighter than halfway between the hull's dark and its light. None without a board or without contrast.
  static std::optional<BoardLight> of(const engine::CollectPreview& p);
};

// Whether there is light to spare for a shorter exposure: when half or more of the board's white is at the limit in over half of the last 50 pictures with the board,
// 10 at least; until it is so in under a quarter of them. A hint while it is collected; no check reads it.
class LightWatch {
 public:
  void look(const engine::CollectPreview& p);                                          // every new picture, once
  std::optional<BoardLight> to_spare() const { return said_ ? newest_ : std::nullopt; }  // of the newest picture with the board

 private:
  std::deque<bool> at_limit_;
  std::optional<BoardLight> newest_;
  bool said_ = false;
};

// How far this focal length is from the other one, on a scale with the limit as a band; or that the two do not go together.
class FocalScale : public QWidget {
  Q_OBJECT
 public:
  using QWidget::QWidget;
  void show_for(const engine::FocalTwice& f);
  void fit();  // as large as the words beside it

 protected:
  void paintEvent(QPaintEvent* e) override;
  void changeEvent(QEvent* e) override;

 private:
  engine::FocalTwice f_;
};

// Step 1 recorded twice (KI-63): that scale with both numbers and the one sentence that belongs to it. Advice beside a result, no check.
class FocalRow : public QFrame {
  Q_OBJECT
 public:
  explicit FocalRow(QWidget* parent = nullptr);
  void show_for(const std::optional<engine::FocalTwice>& f);  // nothing to compare with: hidden
  const std::optional<engine::FocalTwice>& shown() const { return shown_; }

 protected:
  void changeEvent(QEvent* e) override;

 private:
  void fit();
  std::optional<engine::FocalTwice> shown_;
  StateSign* sign_;
  FocalScale* scale_;
  QLabel *title_, *values_, *advice_;
};

// Step 1, still open, before step 2, which waits: beside the line of "Camera first".
class StepsSign : public QWidget {
  Q_OBJECT
 public:
  explicit StepsSign(QWidget* parent = nullptr);
  void show_for(engine::Ask a);  // hidden for every other instruction

 protected:
  void paintEvent(QPaintEvent* e) override;
  void changeEvent(QEvent* e) override;  // it is as large as the words beside it

 private:
  void fit();
  double unit_ = 1;
};

// What a recording or a result is short of: a still drawing with that part marked in orange, dashed, beside the sentence and never instead
// of it. It draws the engine's name for it (engine::Missing) and says nothing about how much is missing.
class MissingPicture : public QWidget {
  Q_OBJECT
 public:
  explicit MissingPicture(QWidget* parent = nullptr);
  // axis: of the IMU, when one is named; else every axis is marked. Hidden when nothing is to be drawn.
  void show_for(engine::Missing m, std::optional<int> axis = {}, bool lidar = false);
  engine::Missing shown() const { return what_; }
  void set_small(bool on) { if (on != small_) small_ = on, fit(), update(); }  // where there is little room
  bool small() const { return small_; }

 protected:
  void paintEvent(QPaintEvent* e) override;
  void changeEvent(QEvent* e) override;  // it is as large as the words beside it

 private:
  void fit();
  engine::Missing what_ = engine::Missing::Nothing;
  std::optional<int> axis_;
  bool lidar_ = false, small_ = false;
};

// The newest picture with the board's corners, or a text while there is none. Over it, for the camera, the map of the
// places covered (docs/direction.md): drawn from the verdict as it is, nothing is decided here.
class CollectView : public QWidget {
  Q_OBJECT
 public:
  explicit CollectView(QWidget* parent = nullptr);
  void set_text(const QString& text);  // removes the picture
  static constexpr int kLeastHeight = 240;
  bool text_fits() const;  // the text is whole at this size; also when something else is shown
  // How to collect, moving, instead of the text, which becomes its tooltip; until something else is shown.
  void show_tour(engine::CollectKind kind, const QString& words, const QString& exposure = {});
  void set_board(const BoardLook& b) { tour_->set_board(b), rig_tour_->set_board(b); }  // the one that is set, for them
  // Where to stand in step 2 with the camera and the board in use: for the moving pictures, and for the size that the board has from there, which is marked in the
  // picture beside Sign::TooNear. None: not known, and not marked.
  void set_place(const std::optional<engine::GuidePlace>& p);
  bool touring() const { return !tour_->isHidden() || !rig_tour_->isHidden(); }
  const BoardPicture& tour() const { return *tour_; }
  const RigTour& rig_tour() const { return *rig_tour_; }
  void show_turns_only() { turns_only_ = true; }  // the turning guide by itself, beside a picture shown elsewhere
  static int turns_height();
  // The sign before the word of the badge. "✓ taken" has its own.
  enum class Sign { None, NoBoard, Board, PartOfBoard, TooNear, HoldStill, TiltDifferently };
  // At the edges of the picture that the board goes beyond (CollectPreview::board). Near: enough of it is still there. Over: too little of it.
  enum class Edges { Unmarked, Near, Over };
  void set_preview(engine::CollectPreview p, const QString& badge, const QColor& color, Sign sign = Sign::None, Edges edges = Edges::Unmarked);
  const QString& badge() const { return badge_; }
  Edges edges() const { return edges_; }
  Sign sign() const { return sign_; }
  const engine::CollectPreview& preview() const { return p_; }
  // Light to spare: how bright the board's white is, on a scale from black to white, and where it should be. None: not drawn.
  void set_light(const std::optional<BoardLight>& l) { light_ = l, update(); }
  const std::optional<BoardLight>& light() const { return light_; }
  void set_map(const engine::CollectMap& m);  // an empty one removes it
  void settle(const engine::CollectMap& m);  // the collecting is over: the same, and what was said of the last picture goes
  const engine::CollectMap& map() const { return map_; }
  // None: not drawn. `ask`: what is asked for now, while it is collected; Other leaves only the turn that `t` names.
  void set_turns(const std::optional<engine::CollectTurns>& t, engine::Ask ask = engine::Ask::Other, engine::CollectKind kind = engine::CollectKind::CameraImu,
                 engine::Missing short_of = engine::Missing::Nothing);
  const std::optional<engine::CollectTurns>& turns() const { return turns_; }
  const TurnPicture& turn_picture() const { return *device_; }
  bool has_picture() const { return !image_.isNull(); }
  QSize sizeHint() const override { return {760, 500}; }

 protected:
  void paintEvent(QPaintEvent* e) override;
  void resizeEvent(QResizeEvent* e) override;

 private:
  void draw_map(QPainter& g, const QRectF& at) const;
  void draw_edges(QPainter& g, const QRectF& at) const;
  void draw_right_size(QPainter& g, const QRectF& at) const;
  void draw_turns(QPainter& g, const QRectF& panel) const;
  double draw_light(QPainter& g, double left, double right, double middle) const;  // between the two, as much of it as there is room for: where it ends
  QRectF picture_at() const;  // where the picture is drawn
  QRectF turns_at() const;    // and the turning guide under it
  double legend() const;
  bool pictured() const { return device_->shown().does != TurnPicture::Does::Nothing; }
  void place_device();        // the moving picture of what to do, at the right end of the guide
  engine::CollectPreview p_;
  engine::CollectMap map_;
  std::optional<engine::CollectTurns> turns_;
  TurnPicture* device_;
  void end_tour();
  BoardPicture* tour_;
  RigTour* rig_tour_;
  bool turns_only_ = false;
  QImage image_;
  QFont type_of_text(QRect& at) const;  // the usual size, or as much smaller as it takes; `at`: where it is written
  QString text_, badge_;
  QColor color_;
  Sign sign_ = Sign::None;
  Edges edges_ = Edges::Unmarked;
  std::optional<engine::GuidePlace> place_;
  std::optional<BoardLight> light_;
};

// What is said of the newest picture while it is collected. `wanted`: the count of the board that is looked for, while that is worth saying.
struct PictureSaid {
  QString badge;
  QColor color;
  CollectView::Sign sign = CollectView::Sign::None;
  CollectView::Edges edges = CollectView::Edges::Unmarked;
};
PictureSaid said_of(const engine::CollectPreview& p, const engine::CollectStatus& s, engine::CollectKind kind, const QString& wanted = {});

// How far to stand from the board in step 2, as it is said: "2.5 m". And whether the guide's circle is about as big as the board there.
QString metres(double m);
bool as_big_as_the_board(const engine::GuidePlace& p);

// Where one sensor sits relative to the other, in three views along the axes of the latter (docs/direction.md): engine::SensorPose as
// it is. Distances are to scale, the same in every view; the sensors are symbols of a fixed size, and the picture says so.
class PoseView : public QWidget {
  Q_OBJECT
 public:
  explicit PoseView(QWidget* parent = nullptr);
  void set_pose(const std::optional<engine::SensorPose>& pose);
  const std::optional<engine::SensorPose>& pose() const { return pose_; }
  QSize sizeHint() const override { return {760, 500}; }
  // Where a point in the reference's axes [m] is drawn in view `side` of engine::kPoseSides. Also used by tests.
  QPointF place(std::size_t side, const std::array<double, 3>& metres) const;
  // What is written in a view (its title, the measures, the letters of the axes), where nothing lies on anything else.
  struct Written {
    QRectF at;
    QString text;
    QColor colour;
    bool bold = false;
    double size = 1;  // of the type
  };
  std::vector<Written> written(std::size_t side) const;
  // Beside the views: how far to trust it, what the signs mean, and last the scale line with its length. `most`: with every line there can be.
  std::vector<Written> words(bool most = false) const;
  // Whether the drawing would be whole at this size: every view with all that is drawn and written in it, nothing written on anything else
  // written or on a title, and room for the most words there can be.
  bool whole_at(const QSize& size) const;

 protected:
  void paintEvent(QPaintEvent* e) override;

 private:
  QRectF cell(std::size_t side) const;  // the last one, side 3, holds the words
  double left() const;                  // the margin of a view for what is written there
  double scale() const;                 // pixels per metre
  std::array<QPointF, 2> origins(std::size_t side) const;  // of the reference and of the sensor, as drawn
  std::vector<QPolygonF> body(std::size_t side, const QPointF& at) const;  // the outline of the sensor's symbol
  void draw_side(QPainter& g, std::size_t side) const;
  bool whole() const;  // as it is now
  // [px] `symbol`: half of one. Of a view: where its title begins, what is left above and below the two sensors; `measure`: from the lower
  // sensor to the line of its measure, `words`: from there to what is written on it.
  struct Sizes {
    double symbol = 0, title = 0, top = 0, bottom = 0, measure = 0, words = 0;
  };
  Sizes sizes() const;
  QRectF words_at() const;
  std::pair<double, QString> scale_line() const;  // how long it is drawn, and for what
  QFont type_of(const Written& w) const;
  void draw_words(QPainter& g) const;
  std::optional<engine::SensorPose> pose_;
};

// The bars of a collection or of a result, as the engine gives them: how far, the limit, and whether it is met.
class CollectBars : public QWidget {
  Q_OBJECT
 public:
  // `prefix`: of the object names (tests find a bar by it). `judged`: what is not met is said, not only not yet met.
  CollectBars(const QString& title, const QString& prefix, bool judged, QWidget* parent = nullptr);
  void show_bars(const std::vector<engine::CollectBar>& bars);  // none: hidden
  void set_title(const QString& title);  // "": none
  // Folded: only the title, which unfolds it when pressed. Without a title it cannot be folded.
  void set_folded(bool folded);
  void set_foldable(bool on) { foldable_ = on, set_folded(false); }
  bool folded() const { return folded_; }
  static void line_up(const std::vector<CollectBars*>& blocks, int room);  // room: the width there is for a row

 private:
  struct Row {
    std::string id;
    QLabel *label, *text;
    class CollectMeter* meter;
  };
  QString prefix_;
  bool judged_, folded_ = false, foldable_ = false;
  QString title_text_;
  QPushButton* title_;
  QLayout* rows_at_;
  std::vector<Row> rows_;
  std::array<int, 2> columns_{};  // the widest name and value of these rows so far
  int type_ = 0;
};

// Camera, IMU and LiDAR in the IMU's axes, in the three views of PoseView, from engine::LoopClosure as it is: the camera filled where its
// own result has it, and an orange outline where the other two put it. The gap is to scale, never made larger: where it is too small to be
// seen, the number says it. With two results of the three, the rig they give; what is worked out from them is dashed.
class LoopView : public QWidget {
  Q_OBJECT
 public:
  explicit LoopView(QWidget* parent = nullptr);
  void set_loop(const engine::LoopClosure& loop) { loop_ = loop, update(); }
  const engine::LoopClosure& loop() const { return loop_; }
  QPointF place(std::size_t side, const std::array<double, 3>& metres) const;  // as PoseView::place
  // The names in a view, where they lie on no sensor and on no other name; what finds no such place is left out.
  std::vector<std::pair<QRectF, QString>> names(std::size_t side) const;

 protected:
  void paintEvent(QPaintEvent* e) override;

 private:
  QRectF cell(std::size_t side) const;
  double symbol() const;  // [px] half the size of a sensor
  double scale() const;   // pixels per metre
  void draw_side(QPainter& g, std::size_t side) const;
  void draw_words(QPainter& g) const;
  engine::LoopClosure loop_;
};

// One screen for the whole job: choose the calibration, collect, see whether the data is enough, compute, use the
// result. Everything it shows comes from engine::Collector and the same run, validation and adoption as the other
// pages; it holds no calibration logic. The other pages are behind "Advanced".
// What the simple page says about a result that is not valid any more, by the engine's code. The engine's own text stands under Details.
struct NotValid {
  QString why, to_do;
  bool unusable = false;  // the stored result itself is not what was saved: more than out of date
};
NotValid not_valid(engine::SlotIssue issue, const std::string& upstream_slot);

class SimplePage : public Page {
  Q_OBJECT
 public:
  explicit SimplePage(QWidget* parent = nullptr);
  ~SimplePage() override;
  void set_engine(Engine* e) override;
  void refresh() override;
  // Ends what is running and lets go of the engine (before the engine is replaced or destroyed).
  void release();

  enum class Stage { Idle, Collecting, Collected, Computing, Passed, Failed, InUse };
  // Also used by tests.
  Stage stage() const { return stage_; }
  void choose(engine::CollectKind kind);
  void choose_all_three();  // whether the results that hold a mounting agree; offered with two of the three in use
  void start_or_stop();
  void compute();
  void use_result();
  void check_unfinished();  // judges the collection offered; leave_unfinished() does not offer it again
  void leave_unfinished();
  void review();  // the pictures of the calibration shown; a changed choice is calculated at once
  void set_source(std::function<Result<std::unique_ptr<devices::Device>>(engine::CollectKind)> f) { source_ = std::move(f); }
  void show_status(const engine::CollectStatus& s);  // what the page says of a collection
  void show_result(const model::Run& run, const model::Validation& val);  // and of a result that was checked
  std::size_t looked_at() const { return collector_ ? collector_->status().analysed : 0; }  // pictures of this collection

 signals:
  void advanced();

 private:
  void edit_settings();
  bool ask_for_board();
  void save_result();
  void poll();
  void poll_compute();
  void failed(const QString& hint, const QStringList& notes, engine::Missing missing = engine::Missing::Nothing, const QString& also = {},
              engine::Missing also_missing = engine::Missing::Nothing);
  bool make_request(engine::CollectRequest& req);
  const engine::UnfinishedCollection* unfinished() const;  // of the calibration chosen; nullptr: none
  bool make_task();                        // task_id_ over the recording just checked
  void run_task(const std::string& id);
  std::string task_to_review() const;      // "" when there is none
  // Both empty: nothing to show. `collected` empty while there is a result: not from a collection of this session.
  void show_bars(const std::vector<engine::CollectBar>& collected, const std::vector<engine::CollectBar>& result = {});
  void show_pose(const std::optional<engine::SensorPose>& pose);  // in place of the picture; none: the picture
  void fit_pose();  // the drawing whole or, in a low window, not at all: then the page says so
  void set_details(const QStringList& lines);  // behind "Details"; none: no button
  // `details`: lines for behind "Details", below the sentence a picture stands for.
  void say(const QString& headline, Tone tone, const QString& hint, const QStringList& notes = {}, const engine::Instruction& ask = {},
           const QStringList& details = {}, engine::Missing missing = engine::Missing::Nothing);
  // What the engine warns of with a result: the short sentence with a sign right below the headline, above every bar; the whole one goes
  // to the lines for behind "Details", unless it stands there already. After say(), which takes the last ones away.
  void warn(const model::Run& run, const model::Validation& validation, QStringList& details);
  bool eventFilter(QObject* o, QEvent* e) override;
  void fit_side();   // type and columns by the room there is
  void fit_missing();  // the drawing of what is missing, unless it alone would bring the scroll bar
  void fit_picture();  // the moving picture of what to do with the board, as high as there is room
  int too_long() const;
  void free_side();
  void mark_next();  // the one step to take next, of the buttons as they are now
  engine::Ask asked_ = engine::Ask::Other;  // what the page asks for now
  void compare_focal(const model::Run& run, const model::Validation& validation, QStringList& details);
  void show_idle();
  void show_all_three();
  void show_gate(const engine::LiveGate& g);
  void set_stage(Stage s);
  const engine::SlotStatus* slot(engine::CollectKind kind) const;
  bool is_candidate(const engine::SlotStatus& s) const;  // in use, but its accuracy is not accepted
  bool camera_missing() const;  // this step needs the camera's calibration and a run would find none it can take

  engine::CollectKind kind_ = engine::CollectKind::CameraIntrinsics;
  bool all_three_ = false;  // on show instead of a calibration
  Stage stage_ = Stage::Idle;
  CollectSettings settings_;
  std::function<Result<std::unique_ptr<devices::Device>>(engine::CollectKind)> source_;
  std::unique_ptr<engine::Collector> collector_;
  std::size_t shown_ = 0;       // serial of the preview shown
  bool compute_next_ = false;   // Compute was pressed while collecting
  bool was_enough_ = false;
  LightWatch light_watch_;  // of this recording, step 2
  std::shared_ptr<engine::RunHandle> run_;
  struct Validating;
  std::unique_ptr<Validating> validating_;
  std::string validation_id_;
  std::string task_id_;         // of the recording or result shown; "" before there is one
  std::vector<engine::SlotStatus> slots_;
  std::optional<engine::GuidePlace> place_;  // where to stand in step 2, with the camera and the board in use
  std::vector<engine::UnfinishedCollection> unfinished_;

  QPushButton *camera_, *camera_imu_, *lidar_imu_, *together_, *start_, *compute_, *use_, *save_, *review_, *check_, *leave_, *settings_btn_;
  CollectView* view_;
  QStackedWidget* picture_;       // view_, or the drawing of the result
  PoseView* pose_;
  LoopView* loop_;
  QLabel* pose_text_;
  QLabel* pose_low_;              // that there is a drawing, where there is no room for it
  QPushButton* pose_switch_;      // to what the drawing covers, and back
  QVBoxLayout* left_;             // of all these
  StatePanel* panel_;             // the headline, the hint and all below them
  BoardPicture* picture_of_hint_;
  ClockSign* clock_sign_;
  StepsSign* steps_sign_;
  MissingPicture* missing_;
  QWidget* also_row_;  // what else there is to do after a result, with a smaller drawing
  MissingPicture* also_missing_;
  QLabel* also_;
  Cautions* cautions_;
  FocalRow* focal_;               // step 1: this focal length beside the one of another recording
  QScrollArea* side_;             // around it
  QSize side_was_;                // when fit_side() looked last
  std::optional<std::pair<QSize, Stage>> picture_fits_;  // when fit_picture() looked last
  QLabel *headline_, *hint_, *notes_, *source_label_;
  QPlainTextEdit* command_;
  CollectBars *result_bars_, *bars_;
  std::vector<engine::CollectBar> collected_;  // of the recording the result is from; shown beside it
  bool too_short_ = false;                     // that recording
  QPushButton* details_btn_;
  QLabel* details_;
  QTimer timer_;
};

// ---------------------------------------------------------------- main window

class MainWindow : public QMainWindow {
  Q_OBJECT
 public:
  MainWindow();
  ~MainWindow() override;
  bool open_workspace(const QString& dir);
  // The workspace mscal-gui opens when none is named: created when `dir` does not exist yet.
  bool open_or_create(const QString& dir);
  QTabWidget* tabs() { return tabs_; }
  SimplePage* simple() { return simple_; }
  // The simple page, or the other pages ("Advanced"). A new window shows the latter; main() starts with the former.
  void show_simple(bool on);

 private:
  void new_project();
  void new_standalone();
  void open_dialog();
  void open_standalone();
  void set_engine(std::unique_ptr<Engine> e);
  void refresh_all();

  std::unique_ptr<Engine> engine_;
  QStackedWidget* stack_;
  SimplePage* simple_;
  QTabWidget* tabs_;
  QScrollArea* low_;  // around them
  std::vector<Page*> pages_;
};

}  // namespace mscal::gui
