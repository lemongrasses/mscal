// mscal command-line interface: a thin layer over mscal::engine (same services as the GUI).

#include <CLI/CLI.hpp>

#include <atomic>
#include <cmath>
#include <sstream>
#include <csignal>
#include <cstdio>
#include <optional>
#include <iostream>
#include <set>
#include <thread>
#include <utility>
#include <unistd.h>

#include "build_info.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/core/parse.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/devices/gates.hpp"
#include "mscal/devices/native_camera.hpp"
#include "mscal/devices/sources.hpp"
#include "mscal/devices/recording_check.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/focal_twice.hpp"
#include "mscal/engine/loop_closure.hpp"
#include "mscal/engine/sensor_pose.hpp"
#include "mscal/engine/recording.hpp"
#include "mscal/engine/workflow.hpp"
#include "mscal/engine/timing.hpp"
#include "mscal/engine/camera_imu_capture.hpp"
#include "mscal/targets/target.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace {

using mscal::engine::Engine;
using mscal::model::Json;
namespace fs = std::filesystem;
namespace model = mscal::model;

volatile std::sig_atomic_t g_interrupted = 0;
void on_sigint(int) { g_interrupted = 1; }

int fail(const mscal::Error& e) {
  std::cerr << "error: " << e.message << " [" << e.code << "]\n";
  return 1;
}
int fail(const std::string& msg) {
  std::cerr << "error: " << msg << "\n";
  return 1;
}

std::string workspace_dir(const std::string& opt) {
  if (!opt.empty()) return opt;
  if (const char* env = std::getenv("MSCAL_WORKSPACE"); env && *env) return env;
  return ".";
}

std::unique_ptr<Engine> open_or_die(const std::string& dir, int* rc) {
  auto e = Engine::open_workspace(dir);
  if (!e.ok()) {
    *rc = fail(e.error());
    return nullptr;
  }
  for (const auto& r : e.value()->store().open_report().aborted_runs) {
    std::cerr << "note: run " << r << " was interrupted earlier and is now recorded as aborted\n";
  }
  return std::move(e).value();
}

// Record files this workspace holds but could not read. The lists they belong to are printed
// without them, so say so: a record that cannot be read must not simply be absent (KI-9).
void report_unreadable(Engine& eng) {
  for (const auto& why : eng.store().unreadable_records()) {
    std::cerr << "note: a record in this workspace could not be read, so it is missing from the list above: "
              << why << "\n";
  }
}

// Resolves "latest", a full id, or a unique prefix / suffix against candidate ids.
template <class T>
mscal::Result<std::string> resolve_id(const std::vector<T>& items, const std::string& token, const char* what) {
  if (items.empty()) return mscal::make_error("cli.not_found", std::string("no ") + what + " in this workspace");
  if (token == "latest") return items.back().id;
  std::vector<std::string> hits;
  for (const auto& it : items) {
    if (it.id == token) return it.id;
    if (it.id.rfind(token, 0) == 0 || (token.size() >= 4 && it.id.size() >= token.size() &&
                                       it.id.compare(it.id.size() - token.size(), token.size(), token) == 0)) {
      hits.push_back(it.id);
    }
  }
  if (hits.size() == 1) return hits.front();
  if (hits.empty()) return mscal::make_error("cli.not_found", std::string("no ") + what + " matches '" + token + "'");
  return mscal::make_error("cli.ambiguous", std::string("'") + token + "' matches several " + what + "s");
}

std::string fmt(double v, int prec = 4) {
  char b[64];
  std::snprintf(b, sizeof(b), "%.*f", prec, v);
  return b;
}

std::string val_str(const Json& j) {
  if (j.is_null()) return "-";
  if (j.is_number_float()) return fmt(j.get<double>());
  return j.dump();
}

// Where one sensor sits relative to the other, with the numbers and the sentence of the GUI's drawing.
void print_pose(const std::optional<mscal::engine::SensorPose>& pose, bool with_note = false) {
  if (!pose) return;
  std::cout << "  " << pose->sentence << "\n";
  for (const auto& n : pose->numbers) std::cout << "    " << n << "\n";
  if (with_note && !pose->note.empty()) std::cout << "  note: " << pose->note << "\n";
}

// A camera calibration beside the one of another recording, as the GUI's page says it. Not a check: no exit code depends on it.
void print_focal(Engine& eng, const model::Run& run, const model::Validation& validation) {
  const auto f = mscal::engine::focal_twice(eng, run, validation);
  if (!f) return;
  std::cout << "  " << f->title << " (compared with another recording: advice, not a check)\n    " << f->advice << "\n";
  for (const auto& d : f->details) std::cout << "    " << d << "\n";
}

// Whether the results in use that hold a mounting agree round the loop; nothing when there are fewer than two of the three kinds.
void print_loops(Engine& eng, const std::vector<mscal::engine::SlotStatus>& slots) {
  for (const auto& c : mscal::engine::loop_closures(eng, slots)) {
    std::cout << "camera, IMU and LiDAR together (a cross-check, not an acceptance)\n  " << c.sentence << "\n";
    for (const auto& n : c.numbers) std::cout << "    " << n << "\n";
    for (const auto& l : c.limits) std::cout << "  note: " << l << "\n";
  }
}

void print_validation(Engine& eng, const model::Validation& v) {
  std::cout << "validation " << v.id << " (" << model::to_string(v.mode) << ", acceptance rev "
            << v.acceptance_revision << "): " << mscal::engine::outcome_text(eng, v) << "\n";
  for (const auto& c : v.checks) {
    std::printf("  %-14s %-10s %-24s %10s %2s %-8s %s\n", model::status_text(c).c_str(),
                model::to_string(c.check_class).c_str(), c.id.c_str(), val_str(c.value).c_str(),
                c.comparator.c_str(), val_str(c.threshold).c_str(),
                (c.enabled ? c.reason : "(disabled) " + c.reason).c_str());
  }
  if (v.data.contains("area_of_use")) {  // camera intrinsics (validator 1.2 and later): where the result is validated
    const Json& a = v.data["area_of_use"];
    std::printf("area of use: r <= %.0f px of the principal point (%s); data supports %.0f px; valid image radius %.0f px\n",
                a.value("radius_px", 0.0), a.value("source", std::string()).c_str(), a.value("supported_radius_px", 0.0),
                a.value("valid_image_radius_px", 0.0));
  }
  if (v.data.contains("intrinsics_area_of_use")) {  // camera-IMU, LiDAR-camera: the corners used against the intrinsics' area of use
    const Json& a = v.data["intrinsics_area_of_use"];
    const std::string src = a.value("source", std::string("none"));
    if (src == "none") {
      std::printf("intrinsics area of use: none validated; %d corners used out to %.0f px\n", a.value("corners_used", 0),
                  a.value("max_corner_radius_used_px", 0.0));
    } else {
      std::printf("intrinsics area of use: r <= %.0f px (%s%s); %d corners used, %d beyond it left out; %d of %d posed %s kept\n",
                  a.value("radius_px", 0.0), src.c_str(), src == "declared" ? ", not validated" : "", a.value("corners_used", 0),
                  a.value("corners_excluded", 0), a.value("views_posed", 0), a.value("views_posed_without_area", 0),
                  a.value("unit", std::string("views")).c_str());
    }
  }
  if (v.data.contains("quality")) {  // IMU noise: white noise and random walk assessed separately
    const Json& q = v.data["quality"];
    std::cout << "quality: white noise " << (q["white_noise"].value("reliable", false) ? "reliable" : "NOT reliable")
              << "; random walk " << q["random_walk"].value("assessment", std::string("not assessed")) << "\n";
    for (const auto& r : q["random_walk"].value("reasons", Json::array())) std::cout << "  random walk: " << r.get<std::string>() << "\n";
  }
}

void print_result(const Json& r) {
  if (r.contains("gyro") && r.contains("accel")) {  // imu_noise
    std::printf("  %-8s %12s %12s %12s %10s\n", "axis", "N", "K", "B", "tau_B[s]");
    for (const char* sensor : {"gyro", "accel"}) {
      for (const char* a : {"x", "y", "z"}) {
        const Json& ax = r[sensor]["axes"][a];
        auto v = [&](const char* k) { return ax[k].is_number() ? ax[k].get<double>() : std::nan(""); };
        std::printf("  %-5s %s %12.4e %12.4e %12.4e %10.1f\n", sensor, a, v("N"), v("K"), v("B"), v("tau_B_s"));
      }
    }
    std::cout << "  units: gyro N rad/s/sqrt(Hz), K rad/s^2/sqrt(Hz), B rad/s; accel m/s^2/sqrt(Hz), m/s^3/sqrt(Hz), m/s^2\n";
    return;
  }
  if (!r.contains("intrinsics")) {
    std::cout << r.dump(2) << "\n";
    return;
  }
  const Json& in = r["intrinsics"];
  std::cout << "  model       " << r.value("model", "") << "  (" << r.value("width", 0) << "x" << r.value("height", 0) << ")\n"
            << "  fx, fy      " << fmt(in["fx"].get<double>()) << ", " << fmt(in["fy"].get<double>()) << "\n"
            << "  cx, cy      " << fmt(in["cx"].get<double>()) << ", " << fmt(in["cy"].get<double>()) << "\n"
            << "  distortion  " << r["distortion"].value("model", "") << " " << r["distortion"]["coefficients"].dump() << "\n";
  if (r.contains("rms_reprojection_px")) std::cout << "  rms         " << fmt(r["rms_reprojection_px"].get<double>()) << " px\n";
}

bool parse_kv(const std::string& kv, std::string* k, Json* v) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) return false;
  *k = kv.substr(0, eq);
  const std::string raw = kv.substr(eq + 1);
  *v = Json::parse(raw, nullptr, false);
  if (v->is_discarded()) *v = raw;  // plain string
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  CLI::App app{"mscal: multi-sensor calibration workbench"};
  app.set_version_flag("--version", mscal::version_line("mscal"));
  app.require_subcommand(1);
  std::string ws_opt;
  app.add_option("-w,--workspace", ws_opt, "Workspace directory (default: $MSCAL_WORKSPACE or .)");
  int rc = 0;

  // ---- init
  auto* init = app.add_subcommand("init", "Create a workspace (project) or an implicit standalone workspace");
  std::string init_dir, init_name;
  bool init_standalone = false;
  init->add_option("dir", init_dir, "Directory for a project workspace");
  init->add_option("--name", init_name, "Display name");
  init->add_flag("--standalone", init_standalone, "Create an implicit standalone workspace in the app data directory");
  init->callback([&] {
    mscal::Result<std::unique_ptr<Engine>> e = init_standalone
        ? Engine::create_standalone(init_name)
        : (init_dir.empty() ? mscal::Result<std::unique_ptr<Engine>>(mscal::make_error("cli.usage", "give a directory or --standalone"))
                            : Engine::create_workspace(init_dir, init_name.empty() ? fs::path(init_dir).filename().string() : init_name,
                                                       model::WorkspaceKind::Project));
    if (!e.ok()) { rc = fail(e.error()); return; }
    std::cout << e.value()->store().root().string() << "\n";
  });

  // ---- sensor
  auto* sensor = app.add_subcommand("sensor", "Manage sensors")->require_subcommand(1);
  auto* sensor_add = sensor->add_subcommand("add", "Add a sensor");
  std::string s_name, s_role = "camera", s_frame, s_model;
  sensor_add->add_option("name", s_name)->required();
  sensor_add->add_option("--role", s_role, "camera | imu | lidar | gnss");
  sensor_add->add_option("--frame", s_frame, "Frame id (default: name)");
  sensor_add->add_option("--model", s_model, "Hardware model (free text)");
  sensor_add->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    model::SensorRole role;
    if (!model::parse_role(s_role, &role)) { rc = fail("unknown role '" + s_role + "'"); return; }
    auto s = eng->add_sensor(s_name, role, s_frame, s_model);
    if (!s.ok()) { rc = fail(s.error()); return; }
    std::cout << s.value().id << "\n";
  });
  sensor->add_subcommand("list", "List sensors")->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    for (const auto& s : eng->store().workspace().sensors) {
      std::cout << s.id << "  " << s.name << "  " << model::to_string(s.role) << "  frame=" << s.frame_id
                << (s.model.empty() ? "" : "  model=" + s.model) << "\n";
    }
  });

  // ---- dataset
  auto* dataset = app.add_subcommand("dataset", "Manage datasets")->require_subcommand(1);
  auto* ds_import = dataset->add_subcommand("import", "Register a dataset (referenced in place, not copied)");
  std::string d_path, d_reader = "auto", d_name;
  std::vector<std::string> d_binds;
  ds_import->add_option("path", d_path)->required();
  ds_import->add_option("--reader", d_reader, "auto | euroc_asl | image_folder");
  ds_import->add_option("--name", d_name);
  ds_import->add_option("--bind", d_binds, "stream=sensor (repeatable), e.g. cam0=left");
  ds_import->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    mscal::engine::DatasetImport spec;
    spec.path = d_path;
    spec.reader = d_reader;
    spec.name = d_name;
    for (const auto& b : d_binds) {
      const auto eq = b.find('=');
      if (eq == std::string::npos) { rc = fail("--bind expects stream=sensor"); return; }
      spec.bindings[b.substr(0, eq)] = b.substr(eq + 1);
    }
    auto d = eng->import_dataset(spec);
    if (!d.ok()) { rc = fail(d.error()); return; }
    std::cout << d.value().id << "  " << d.value().reader << "  files=" << d.value().fingerprint.file_count << "\n";
    if (const auto cs = d.value().metadata.value("capture_state", std::string()); !cs.empty() && cs != "complete") {
      std::cout << "  note: the recording " << (cs == "interrupted" ? "was interrupted and recovered" : "ended early (state " + cs + ")")
                << "; see capture.json stop_reason\n";
    }
    for (const auto& s : d.value().metadata["streams"]) {
      std::cout << "  stream " << s["name"].get<std::string>() << " (" << s["kind"].get<std::string>() << ", "
                << s["count"] << " items)\n";
    }
  });
  dataset->add_subcommand("list", "List datasets")->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    for (const auto& d : eng->store().datasets()) {
      std::cout << d.id << "  " << d.name << "  " << d.reader << "  " << d.path << "\n";
    }
  });
  auto* ds_check = dataset->add_subcommand("check", "Compare a dataset with its import fingerprint");
  std::string dc_id;
  ds_check->add_option("id", dc_id)->required();
  ds_check->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().datasets(), dc_id, "dataset");
    if (!id.ok()) { rc = fail(id.error()); return; }
    auto c = eng->check_dataset(id.value());
    if (!c.ok()) { rc = fail(c.error()); return; }
    std::cout << (!c.value().path_exists ? "missing" : c.value().unchanged ? "unchanged" : "CHANGED") << "\n";
    if (c.value().path_exists && !c.value().unchanged) rc = 3;
  });
  auto* ds_timing = dataset->add_subcommand("timing", "Time quality of a dataset (stamps as recorded; nothing assumed synchronised)");
  std::string dt_id;
  bool dt_json = false;
  ds_timing->add_option("id", dt_id)->required();
  ds_timing->add_flag("--json", dt_json, "Machine-readable report");
  ds_timing->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().datasets(), dt_id, "dataset");
    if (!id.ok()) { rc = fail(id.error()); return; }
    auto t = mscal::engine::dataset_timing(*eng, id.value());
    if (!t.ok()) { rc = fail(t.error()); return; }
    if (dt_json) {
      std::cout << mscal::engine::to_json(t.value()).dump(2) << "\n";
      return;
    }
    const auto& r = t.value();
    std::cout << "dataset " << r.dataset_name << " (" << r.dataset_id << "), clock domain: "
              << (r.time_base.is_object() ? r.time_base.value("clock_domain", "unknown") : "unknown") << "\n";
    std::printf("  %-14s %-7s %9s %10s %9s %9s %11s %9s %6s\n", "stream", "kind", "count", "duration_s", "rate_hz", "jitter",
                "max_dt_ms", "non_incr", "gaps");
    for (const auto& s : r.streams) {
      if (!s.stamped) {
        std::printf("  %-14s %-7s %9zu   (no timestamps)\n", s.stream.c_str(), s.kind.c_str(), s.count);
        continue;
      }
      std::printf("  %-14s %-7s %9zu %10.2f %9.2f %9.3f %11.2f %9zu %6zu\n", s.stream.c_str(), s.kind.c_str(), s.count, s.duration_s,
                  s.rate_hz, s.interval_jitter, s.largest_interval_s * 1e3, s.non_increasing, s.gaps);
    }
    if (r.converter.is_object()) {
      std::cout << "converted by " << r.converter.value("converter", "") << ": stamp minus receive time (median ms, drift ppm)\n";
      for (const auto& [name, st] : r.converter["streams"].items()) {
        std::printf("  %-14s %10.3f ms  %s\n", name.c_str(), st["stamp_minus_receive_ms"].value("median", 0.0),
                    st["drift_ppm"].is_number() ? (std::to_string(st["drift_ppm"].get<double>()) + " ppm").c_str() : "-");
      }
    }
    if (r.device_clocks.is_object() && !r.device_clocks.empty()) {
      std::cout << "device clocks against the time base (device_stamps.csv): drift, device stamp at the first sample, residual std / max\n";
      for (const auto& [name, c] : r.device_clocks.items()) {
        std::printf("  %-14s %+10.2f ppm  %14.6f s  %7.3f / %7.3f ms\n", name.c_str(), c.value("drift_ppm", 0.0), c.value("device_first_s", 0.0),
                    c.value("residual_std_ms", 0.0), c.value("residual_max_ms", 0.0));
      }
    }
    if (r.findings.empty()) std::cout << "findings: none\n";
    for (const auto& f : r.findings) std::cout << "finding: " << f << "\n";
  });

  // ---- review (the GUI's "Review recording..." for camera-IMU, same engine session)
  auto* review = app.add_subcommand("review", "Review what a recording offers for a calibration (indicators only)")->require_subcommand(1);
  auto* rv_ci = review->add_subcommand("camera-imu", "Target visibility and rotation per axis against the camera-IMU checks");
  std::string rv_ds, rv_cam, rv_imu, rv_target, rv_task;
  std::size_t rv_every = 1;
  rv_ci->add_option("dataset", rv_ds)->required();
  rv_ci->add_option("--camera", rv_cam, "Camera stream (default: the first image stream)");
  rv_ci->add_option("--imu", rv_imu, "IMU stream (default: the first IMU stream)");
  rv_ci->add_option("--target", rv_target, "Kalibr target YAML or target JSON")->required();
  rv_ci->add_option("--task", rv_task, "A camera_imu task whose acceptance thresholds apply (default: the check defaults)");
  rv_ci->add_option("--every", rv_every, "Look at one in N frames, two neighbouring ones at a time (default 1: all, as the run)");
  rv_ci->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().datasets(), rv_ds, "dataset");
    if (!id.ok()) { rc = fail(id.error()); return; }
    Json tj;
    if (!rv_target.empty() && rv_target[0] == '{') {
      tj = Json::parse(rv_target, nullptr, false);
    } else {
      auto t = mscal::targets::load_kalibr_yaml(rv_target);
      if (!t.ok()) { rc = fail(t.error()); return; }
      tj = mscal::targets::to_json(t.value());
    }
    const auto ds = eng->store().dataset(id.value()).value();
    for (const auto& b : ds.streams) {
      if (b.kind == "imu" && rv_imu.empty()) rv_imu = b.stream;
      if (b.kind == "images" && rv_cam.empty()) rv_cam = b.stream;
    }
    std::optional<mscal::model::Task> task;
    if (!rv_task.empty()) {
      auto tid = resolve_id(eng->store().tasks(), rv_task, "task");
      if (!tid.ok()) { rc = fail(tid.error()); return; }
      task = eng->store().task(tid.value()).value();
    }
    auto s = mscal::engine::CameraImuCaptureSession::open(*eng, id.value(), rv_cam, rv_imu, tj, task ? &*task : nullptr);
    if (!s.ok()) { rc = fail(s.error()); return; }
    const auto look = [&](std::size_t every) {
      const auto at = mscal::engine::neighbouring_pairs(s.value()->frame_count(), every);
      if (auto p = s.value()->camera().preload(at); !p.ok()) { rc = fail(p.error()); return false; }
      for (const std::size_t i : at) {
        if (auto f = s.value()->frame(i); !f.ok()) { rc = fail(f.error()); return false; }
      }
      return true;
    };
    if (!look(rv_every)) return;
    auto st = s.value()->status();
    if (rv_every > 1 && !st.enough && !st.far_too_little()) {  // the whole recording can still be enough
      std::printf("not enough in one of %zu frames (weakest direction %.3f rad/s): looking at all of them\n", rv_every, st.excitation[0]);
      if (!look(1)) return;
      st = s.value()->status();
    }
    std::printf("camera %s, IMU %s: %zu frames looked at, target in %zu; camera and IMU overlap %.1f s%s\n", rv_cam.c_str(),
                rv_imu.c_str(), st.frames_seen, st.frames_detected, st.overlap_s, st.clocks_known ? "" : " (IMU clock unknown)");
    if (st.as_the_run) std::printf("counted as the run counts: %zu pairs of neighbouring frames, %zu agree with the gyro\n", st.pairs_looked_at, st.pairs_kept);
    else std::printf("no camera intrinsics: all turning around the frames with the target is counted; the run may count less\n");
    std::printf("rotation while the target is in view: RMS per IMU axis x %.3f y %.3f z %.3f rad/s\n", st.rate_rms[0], st.rate_rms[1],
                st.rate_rms[2]);
    std::printf("rotation excitation (weakest direction first): %.3f %.3f %.3f rad/s; the check needs %.3f\n", st.excitation[0],
                st.excitation[1], st.excitation[2], st.required_rad_s);
    if (st.correlation > -1) std::printf("same motion seen by camera and IMU: correlation %.3f; the check needs %.2f\n", st.correlation, st.required_correlation);
    std::printf("translation (|a| variation while in view): %.3f m/s^2 (information)\n", st.accel_dynamic_rms);
    if (st.area_source == "none") {
      std::printf("intrinsics area of use: none validated (%s); every frame with the target counted\n",
                  st.intrinsics_external ? "external intrinsics" : st.intrinsics_adopted ? "validated before validator 1.2" : "no intrinsics adopted");
    } else {
      std::printf("intrinsics area of use: r <= %.0f px (%s%s); %zu of %zu frames with the target keep >= 12 corners inside it; "
                  "%zu corners inside, %zu beyond\n", st.area_radius_px, st.area_source.c_str(),
                  st.area_source == "declared" ? ", not validated" : "", st.frames_in_area, st.frames_detected, st.corners_in_area,
                  st.corners_beyond);
    }
    for (const auto& h : st.hints) std::cout << "hint: " << h << "\n";
    std::cout << (st.enough ? "enough: the recording meets these indicators (not a calibration result)\n"
                            : "enough: no (see the hints)\n");
    if (!st.enough) rc = 3;
  });

  // ---- task
  // ---- external parameter sets
  auto* params = app.add_subcommand("params", "External calibration parameters (not solved by mscal)")->require_subcommand(1);
  auto* p_import = params->add_subcommand("import", "Import a calibration file (kept with its source and frames)");
  mscal::engine::ParameterImport p_spec;
  std::string p_file;
  p_import->add_option("file", p_file)->required();
  std::string formats, kinds;
  for (const auto& f : mscal::engine::parameter_formats()) formats += (formats.empty() ? "" : " | ") + f;
  for (const auto& [k, roles] : mscal::engine::parameter_kinds()) kinds += (kinds.empty() ? "" : " | ") + k;
  p_spec.format = "auto";
  p_import->add_option("--format", p_spec.format, formats + " (default auto: by content and kind)");
  p_import->add_option("--kind", p_spec.kind, kinds)->required();
  p_import->add_option("--sensor", p_spec.sensors, "subject sensors in the kind's order")->required();
  p_import->add_option("--select", p_spec.selector, "part of the file, e.g. 00 (KITTI camera) or cam0 (Kalibr)");
  p_import->add_option("--source-type", p_spec.source_type,
                       "vendor_certificate | datasheet | document | prior_system | reference_dataset | manual");
  p_import->add_option("--description", p_spec.description, "where the values come from, in words");
  p_import->add_option("--name", p_spec.name);
  p_import->add_option("--notes", p_spec.notes);
  p_import->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    p_spec.file = p_file;
    auto p = eng->import_parameters(p_spec);
    if (!p.ok()) { rc = fail(p.error()); return; }
    std::cout << p.value().id << "  " << p.value().kind << "  " << p.value().name << "\n"
              << "  source " << p.value().source.type << ": " << p.value().source.format << " "
              << p.value().source.selector << " " << p.value().source.file << "\n"
              << "  frames " << p.value().frames.dump() << "\n";
  });
  params->add_subcommand("list", "List external parameter sets")->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    for (const auto& p : eng->parameter_sets()) {
      std::cout << p.id << "  " << p.kind << "  " << p.name << "  [" << p.source.type << ", " << p.source.format
                << (p.source.selector.empty() ? "" : " " + p.source.selector) << "]\n";
    }
  });

  auto* task = app.add_subcommand("task", "Manage calibration tasks")->require_subcommand(1);
  auto* task_create = task->add_subcommand("create", "Create a task");
  std::string t_kind = "camera_intrinsics", t_algo, t_name, t_target, t_vmode = "holdout", t_vds;
  std::vector<std::string> t_sensors, t_datasets, t_sets, t_inputs;
  double t_hold = 0.2;
  task_create->add_option("--kind", t_kind);
  task_create->add_option("--name", t_name);
  task_create->add_option("--algorithm", t_algo);
  task_create->add_option("--sensor", t_sensors)->required();
  task_create->add_option("--dataset", t_datasets)->required();
  task_create->add_option("--target", t_target, "Kalibr-style target YAML (sets the 'target' setting)");
  task_create->add_option("--set", t_sets, "key=value setting (value parsed as JSON if possible)");
  task_create->add_option("--validation", t_vmode, "holdout | none | dataset");
  task_create->add_option("--holdout-fraction", t_hold);
  task_create->add_option("--validation-dataset", t_vds);
  task_create->add_option("--input", t_inputs, "input=parameter-set id (repeatable); default: the Active result");
  task_create->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    mscal::engine::TaskSpec spec;
    spec.kind = t_kind;
    spec.name = t_name;
    spec.algorithm_id = t_algo;
    spec.sensors = t_sensors;
    for (const auto& kv : t_inputs) {
      const auto eq = kv.find('=');
      if (eq == std::string::npos) { rc = fail("--input expects input=parameter-set"); return; }
      spec.input_sources[kv.substr(0, eq)] = kv.substr(eq + 1);
    }
    for (const auto& d : t_datasets) {
      auto id = resolve_id(eng->store().datasets(), d, "dataset");
      if (!id.ok()) { rc = fail(id.error()); return; }
      spec.dataset_ids.push_back(id.value());
    }
    if (!t_target.empty()) {
      auto tc = mscal::targets::load_kalibr_yaml(t_target);
      if (!tc.ok()) { rc = fail(tc.error()); return; }
      spec.settings["target"] = mscal::targets::to_json(tc.value());
    }
    for (const auto& kv : t_sets) {
      std::string k;
      Json v;
      if (!parse_kv(kv, &k, &v)) { rc = fail("--set expects key=value"); return; }
      spec.settings[k] = v;
    }
    spec.validation_data.mode = t_vmode;
    spec.validation_data.holdout_fraction = t_hold;
    if (!t_vds.empty()) {
      auto id = resolve_id(eng->store().datasets(), t_vds, "dataset");
      if (!id.ok()) { rc = fail(id.error()); return; }
      spec.validation_data.dataset_id = id.value();
    }
    auto t = eng->create_task(spec);
    if (!t.ok()) { rc = fail(t.error()); return; }
    std::cout << t.value().id << "\n";
  });
  task->add_subcommand("list", "List tasks")->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    for (const auto& t : eng->store().tasks()) {
      std::cout << t.id << "  " << t.name << "  " << t.algorithm_id << "  rev " << t.revision << "  acceptance rev "
                << t.acceptance.revision << "\n";
    }
  });
  auto* task_show = task->add_subcommand("show", "Show a task as JSON");
  std::string ts_id;
  task_show->add_option("id", ts_id)->required();
  task_show->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().tasks(), ts_id, "task");
    if (!id.ok()) { rc = fail(id.error()); return; }
    std::cout << Json(eng->store().task(id.value()).value()).dump(2) << "\n";
  });
  auto* task_accept = task->add_subcommand("acceptance", "Formally apply new acceptance settings");
  std::string ta_id;
  std::vector<std::string> ta_thr, ta_opt;
  task_accept->add_option("id", ta_id)->required();
  task_accept->add_option("--threshold", ta_thr, "check=value (repeatable)");
  task_accept->add_option("--optional", ta_opt, "Optional checks to enable (repeatable; replaces the set)");
  task_accept->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().tasks(), ta_id, "task");
    if (!id.ok()) { rc = fail(id.error()); return; }
    Json thr = Json::object();
    for (const auto& kv : ta_thr) {
      std::string k;
      Json v;
      if (!parse_kv(kv, &k, &v)) { rc = fail("--threshold expects check=value"); return; }
      thr[k] = v;
    }
    auto opt = ta_opt;
    if (opt.empty()) opt = eng->store().task(id.value()).value().acceptance.enabled_optional_checks;
    auto t = eng->apply_acceptance(id.value(), thr, opt);
    if (!t.ok()) { rc = fail(t.error()); return; }
    std::cout << "acceptance revision " << t.value().acceptance.revision << " applied\n";
  });

  // ---- run
  auto* run = app.add_subcommand("run", "Run the task's algorithm (Ctrl+C cancels safely)");
  std::string r_task;
  run->add_option("task", r_task)->required();
  run->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().tasks(), r_task, "task");
    if (!id.ok()) { rc = fail(id.error()); return; }
    auto h = eng->start_run(id.value());
    if (!h.ok()) { rc = fail(h.error()); return; }
    std::signal(SIGINT, on_sigint);
    const bool tty = ::isatty(STDERR_FILENO);
    std::string last;
    std::cerr << "run " << h.value()->run_id() << "\n";
    while (!h.value()->finished()) {
      if (g_interrupted && !h.value()->cancel_requested()) {
        std::cerr << "\ncancellation requested; stopping at the next safe point...\n";
        h.value()->cancel();
      }
      const auto p = h.value()->progress();
      const std::string line = "[" + p.stage + "] " + p.message;
      if (line != last) {
        if (tty) std::cerr << "\r\033[K" << line << std::flush;
        else std::cerr << line << "\n";
        last = line;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(150));
    }
    if (tty) std::cerr << "\n";
    auto r = h.value()->wait();
    if (!r.ok()) { rc = fail(r.error()); return; }
    std::cout << "run " << r.value().id << ": " << model::to_string(r.value().status) << " - " << r.value().message << "\n";
    if (r.value().status == model::RunStatus::Succeeded) print_result(r.value().result);
    else rc = 4;
  });

  // ---- validate
  auto* validate = app.add_subcommand("validate", "Validate a run (acceptance by default)");
  std::string v_run;
  bool v_explore = false;
  validate->add_option("run", v_run)->required();
  validate->add_flag("--exploratory", v_explore, "Exploratory validation (never affects Active)");
  validate->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().runs(), v_run, "run");
    if (!id.ok()) { rc = fail(id.error()); return; }
    auto v = eng->validate(id.value(), v_explore ? model::ValidationMode::Exploratory : model::ValidationMode::Acceptance);
    if (!v.ok()) { rc = fail(v.error()); return; }
    print_validation(*eng, v.value());
    if (const auto r = eng->store().run(id.value()); r.ok()) {
      print_pose(mscal::engine::sensor_pose(*eng, r.value(), &v.value()), true);
      print_focal(*eng, r.value(), v.value());
    }
    if (v.value().outcome != model::Outcome::Passed) rc = 3;
  });

  // ---- adopt
  auto* adopt = app.add_subcommand("adopt", "Adopt a validated run as the Active result");
  std::string a_val, a_note, a_actor;
  bool a_yes = false;
  adopt->add_option("validation", a_val)->required();
  adopt->add_option("--note", a_note);
  adopt->add_option("--actor", a_actor, "Who adopts (default: $USER)");
  adopt->add_flag("-y,--yes", a_yes, "Do not ask for confirmation");
  adopt->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    auto id = resolve_id(eng->store().validations(), a_val, "validation");
    if (!id.ok()) { rc = fail(id.error()); return; }
    auto p = eng->preview_adopt(id.value());
    if (!p.ok()) { rc = fail(p.error()); return; }
    const auto& pv = p.value();
    std::cout << "slot " << pv.slot_key << "\n";
    if (pv.current.is_null()) std::cout << "no current Active result\n";
    for (const auto& c : pv.changes) {
      std::printf("  %-32s %14s -> %14s  (delta %s)\n", c["field"].get<std::string>().c_str(), val_str(c["current"]).c_str(),
                  val_str(c["proposed"]).c_str(), val_str(c.value("delta", Json())).c_str());
    }
    if (!pv.allowed) {
      std::cerr << "cannot adopt:\n";
      for (const auto& b : pv.blockers) std::cerr << "  - " << b << "\n";
      rc = 1;
      return;
    }
    if (!a_yes) {
      if (!::isatty(STDIN_FILENO)) { rc = fail("confirmation needed: pass --yes"); return; }
      std::cout << "adopt this result? [y/N] " << std::flush;
      std::string ans;
      std::getline(std::cin, ans);
      if (ans != "y" && ans != "Y") { std::cout << "not adopted\n"; return; }
    }
    const char* user = std::getenv("USER");
    auto e = eng->adopt(id.value(), a_actor.empty() ? (user ? user : "unknown") : a_actor, a_note);
    if (!e.ok()) { rc = fail(e.error()); return; }
    std::cout << "adopted (event " << e.value().seq << ")\n";
  });

  // ---- status
  auto* status = app.add_subcommand("status", "Active results and their validity");
  bool st_verify = false;
  status->add_flag("--verify", st_verify, "Also re-check dataset fingerprints");
  status->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    const auto ws = eng->store().workspace();
    std::cout << "workspace " << ws.name << " (" << model::to_string(ws.kind) << ") " << eng->store().root().string() << "\n";
    const auto slots = eng->active_slots(st_verify);
    if (slots.empty()) std::cout << "no Active results yet\n";
    for (const auto& s : slots) {
      const auto label = mscal::engine::describe_slot(*eng, s);  // same label as GUI, workflow and export
      std::cout << s.slot_key << "\n  active run " << s.active.run_id << " (validation " << s.active.validation_id
                << ", adopted " << s.active.at << ")\n  state " << label.label << "\n";
      for (const auto& r : s.reasons) std::cout << "    - " << r << "\n";
      print_pose(mscal::engine::sensor_pose(*eng, s.run, &s.validation), true);
      if (s.reasons.empty()) print_focal(*eng, s.run, s.validation);
      for (const auto& n : s.notices) std::cout << "  note: " << n << "\n";
      if (!label.caution.empty()) std::cout << "  caution: " << label.caution << "\n";
    }
    print_loops(*eng, slots);
    report_unreadable(*eng);
  });

  // ---- workflow
  auto* workflow = app.add_subcommand("workflow", "Calibration steps the rig needs, their order and state, and the next step");
  bool wf_verify = false, wf_json = false;
  int wf_defer = 0, wf_resume = 0;
  workflow->add_flag("--verify", wf_verify, "Also re-check dataset fingerprints");
  workflow->add_flag("--json", wf_json, "Print the plan as JSON");
  workflow->add_option("--defer", wf_defer, "Set step N to \"not now\" (skipped when choosing the next step)");
  workflow->add_option("--resume", wf_resume, "Put step N back in the plan");
  workflow->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    for (const auto& [n, deferred] : {std::pair<int, bool>{wf_defer, true}, {wf_resume, false}}) {
      if (n == 0) continue;
      const auto before = mscal::engine::plan_workflow(*eng, false);
      if (n < 1 || n > static_cast<int>(before.steps.size())) {
        rc = fail("no step " + std::to_string(n) + " (1-" + std::to_string(before.steps.size()) + ")");
        return;
      }
      if (auto st = mscal::engine::set_deferred(*eng, before.steps[static_cast<std::size_t>(n - 1)].slot_key, deferred); !st.ok()) {
        rc = fail(st.error());
        return;
      }
    }
    const auto plan = mscal::engine::plan_workflow(*eng, wf_verify);
    if (wf_json) {
      std::cout << mscal::engine::to_json(plan).dump(2) << "\n";
      return;
    }
    std::map<std::string, std::string> names;
    for (const auto& s : plan.sensors) {
      names[s.id] = s.name;
      std::cout << "sensor " << s.name << " (" << model::to_string(s.role) << "): " << s.streams << " stream(s), "
                << s.active << "/" << s.steps << " calibrations adopted" << (s.calibratable ? "" : ", no calibration in this build") << "\n";
    }
    for (std::size_t i = 0; i < plan.steps.size(); ++i) {
      const auto& s = plan.steps[i];
      std::string sensors;
      for (const auto& id : s.sensors) sensors += (sensors.empty() ? "" : " + ") + (names.count(id) ? names[id] : id);
      std::cout << (static_cast<int>(i) == plan.next ? "> " : "  ") << i + 1 << ". [stage " << s.stage << "] " << s.title << " — "
                << sensors << (s.suggested ? "" : " (not suggested)") << (s.deferred ? " (not now)" : "") << "\n     "
                << s.label << ": " << s.summary << "\n";
      if (s.action != mscal::engine::StepAction::None) std::cout << "     next: " << mscal::engine::to_string(s.action) << "\n";
      for (const auto& u : s.unsuitable) std::cout << "     not suitable: " << u << "\n";
      for (const auto& d : s.details) std::cout << "     - " << d << "\n";
      if (!s.recording.empty() && (s.state == mscal::engine::StepState::NeedsData || s.state == mscal::engine::StepState::NoTask)) {
        std::cout << "     recording: " << s.recording << "\n";
      }
      if (!s.caution.empty()) std::cout << "     caution: " << s.caution << "\n";
    }
    for (const auto& n : plan.notes) std::cout << "note: " << n << "\n";
    if (plan.next < 0 && !plan.steps.empty()) std::cout << "no actionable step\n";
  });

  // ---- history
  auto* history = app.add_subcommand("history", "Runs, validations and adoptions");
  std::string h_task;
  history->add_option("--task", h_task);
  history->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    std::string task_id;
    if (!h_task.empty()) {
      auto id = resolve_id(eng->store().tasks(), h_task, "task");
      if (!id.ok()) { rc = fail(id.error()); return; }
      task_id = id.value();
    }
    const auto vals = eng->store().validations();
    const auto events = eng->store().events();
    for (const auto& r : eng->store().runs()) {
      if (!task_id.empty() && r.task_id != task_id) continue;
      std::cout << r.id << "  " << model::to_string(r.status) << "  " << r.started_at << "  " << r.algorithm_id << " "
                << r.algorithm_version << "  " << r.message << "\n";
      for (const auto& v : vals) {
        if (v.run_id != r.id) continue;
        std::cout << "    " << v.id << "  " << model::to_string(v.mode) << "  " << mscal::engine::outcome_text(*eng, v)
                  << "  acceptance rev " << v.acceptance_revision << "\n";
      }
      for (const auto& e : events) {
        if (e.run_id == r.id) std::cout << "    adopted #" << e.seq << " " << e.at << " by " << e.actor << "\n";
      }
    }
    report_unreadable(*eng);
  });

  // ---- export
  auto* exp = app.add_subcommand("export", "Export a calibration (JSON, camchain YAML, HTML report)");
  std::string e_slot, e_run, e_val, e_out;
  exp->add_option("--slot", e_slot, "Export the Active result of a slot");
  exp->add_option("--run", e_run, "Export a specific run (diagnostic unless it is Active)");
  exp->add_option("--validation", e_val);
  exp->add_option("--out", e_out, "Output directory");
  exp->callback([&] {
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    mscal::engine::ExportOptions opts;
    opts.out_dir = e_out;
    mscal::Result<mscal::engine::ExportResult> res = mscal::make_error("cli.usage", "give --slot or --run");
    if (!e_slot.empty()) {
      res = eng->export_slot(e_slot, opts);
    } else if (!e_run.empty()) {
      auto rid = resolve_id(eng->store().runs(), e_run, "run");
      if (!rid.ok()) { rc = fail(rid.error()); return; }
      std::string vid;
      if (!e_val.empty()) {
        auto v = resolve_id(eng->store().validations(), e_val, "validation");
        if (!v.ok()) { rc = fail(v.error()); return; }
        vid = v.value();
      }
      res = eng->export_run(rid.value(), vid, opts);
    }
    if (!res.ok()) { rc = fail(res.error()); return; }
    std::cout << (res.value().formal ? (res.value().accuracy_limitation.empty() ? "formal" : "CANDIDATE (checks passed, accuracy not formally accepted)")
                                     : "DIAGNOSTIC")
              << " export: " << res.value().dir.string() << "\n";
    for (const auto& r : res.value().reasons) std::cout << "  - " << r << "\n";
  });

  // ---- detect (diagnostic)
  auto* detect = app.add_subcommand("detect", "Diagnostic: detect a target in images (no workspace needed)");
  std::vector<std::string> dt_images, dt_sets;
  std::string dt_target, dt_draw;
  bool dt_fast = false;
  detect->add_option("images", dt_images, "Image files")->required();
  detect->add_option("--target", dt_target, "Kalibr target YAML or target JSON")->required();
  detect->add_option("--set", dt_sets, "Override a target field, e.g. tag_border_bits=2");
  detect->add_flag("--fast", dt_fast, "Search at half size, as the live view does with large images");
  detect->add_option("--draw", dt_draw, "Write each image with its detected corners into this directory");
  detect->callback([&] {
    Json tj;
    if (dt_target.size() > 0 && dt_target[0] == '{') {
      tj = Json::parse(dt_target, nullptr, false);
    } else {
      auto t = mscal::targets::load_kalibr_yaml(dt_target);
      if (!t.ok()) { rc = fail(t.error()); return; }
      tj = mscal::targets::to_json(t.value());
    }
    for (const auto& kv : dt_sets) {
      std::string k;
      Json v;
      if (!parse_kv(kv, &k, &v)) { rc = fail("--set expects key=value"); return; }
      tj[k] = v;
    }
    auto target = mscal::targets::from_json(tj);
    if (!target.ok()) { rc = fail(target.error()); return; }
    auto det = mscal::targets::make_detector(target.value(), dt_fast);
    if (!det.ok()) { rc = fail(det.error()); return; }
    std::size_t found = 0, points = 0;
    for (const auto& path : dt_images) {
      const cv::Mat gray = mscal::data::read_gray(path);
      if (gray.empty()) { std::cout << path << ": unreadable\n"; continue; }
      const auto d = det.value()->detect(gray);
      std::set<int> boards;
      for (int id : d.ids) boards.insert(mscal::targets::board_of(target.value(), id));
      std::cout << fs::path(path).filename().string() << ": " << d.ids.size() << " points";
      if (boards.size() > 1) std::cout << " on " << boards.size() << " boards";
      if (d.seen && !d.found()) {
        std::cout << ", in view: " << d.seen->rows << " x " << d.seen->cols << " inner corners" << (d.seen->whole ? "" : " or more");
      }
      std::cout << "\n";
      if (!dt_draw.empty()) {
        cv::Mat vis;
        cv::cvtColor(gray, vis, cv::COLOR_GRAY2BGR);
        for (std::size_t i = 0; i < d.ids.size(); ++i) {
          const int b = mscal::targets::board_of(target.value(), d.ids[i]);
          const cv::Scalar color((b * 97) % 256, (b * 57 + 128) % 256, (b * 31 + 64) % 256);
          const cv::Point p(static_cast<int>(std::lround(d.image_points[i][0])), static_cast<int>(std::lround(d.image_points[i][1])));
          cv::circle(vis, p, 3, color, 1, cv::LINE_AA);
          if (i == 0 || mscal::targets::board_of(target.value(), d.ids[i - 1]) != b) {
            cv::putText(vis, std::to_string(b), p + cv::Point(4, -4), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2);
          }
        }
        std::error_code ec;
        fs::create_directories(dt_draw, ec);
        cv::imwrite((fs::path(dt_draw) / fs::path(path).filename()).string(), vis);
        Json pts = Json::array();
        for (std::size_t i = 0; i < d.ids.size(); ++i) {
          const auto o = mscal::targets::object_point(target.value(), d.ids[i]);
          pts.push_back({{"id", d.ids[i]}, {"board", mscal::targets::board_of(target.value(), d.ids[i])},
                         {"image", {d.image_points[i][0], d.image_points[i][1]}}, {"object", {o[0], o[1], o[2]}}});
        }
        (void)mscal::write_file_atomic(fs::path(dt_draw) / (fs::path(path).stem().string() + ".json"),
                                       Json{{"points", pts}}.dump() + "\n");
      }
      found += d.found() ? 1 : 0;
      points += d.ids.size();
    }
    std::cout << "target found in " << found << "/" << dt_images.size() << " images, " << points << " points\n";
  });

  // ---- algorithms
  app.add_subcommand("algorithms", "List built-in algorithms")->callback([&] {
    for (const auto& a : mscal::algorithms::Registry::builtin().algorithms()) {
      const auto& i = a->info();
      std::cout << i.id << " " << i.version << "  [" << i.kind << "]  " << i.title << "\n";
      for (const auto& s : i.settings) {
        std::cout << "    setting " << s.key << " = " << s.default_value.dump() << (s.advanced ? " (advanced)" : "") << "  " << s.description << "\n";
      }
      for (const auto& c : i.checks) {
        std::cout << "    check   " << c.id << " [" << model::to_string(c.check_class) << "] " << c.comparator << " "
                  << c.default_threshold.dump() << " " << c.unit << "\n";
      }
    }
  });

  // ---- devices (ADR-0007): gates and recording. Nothing here enumerates or opens hardware while the
  // hardware gate is closed; `record` takes a replayed dataset or the simulated rig.
  app.add_subcommand("devices", "Device gates and adapters (does not enumerate hardware)")->callback([&] {
    const auto policy = mscal::devices::read_hardware_policy();
    const auto adapters = mscal::devices::compiled_adapters();
    std::string list;
    for (const auto& a : adapters) list += (list.empty() ? "" : ", ") + a;
    std::cout << "adapters in this build:  " << (list.empty() ? "none (build options off)" : list) << "\n"
              << "hardware:                " << (policy.hardware_enabled ? "enabled" : "disabled") << " (" << policy.source << ")\n"
              << "camera read directly:    " << (policy.camera.allowed ? "allowed: " + policy.camera.adapter + " " + policy.camera.serial : "not allowed")
              << " (" << policy.camera.source << ")\n"
              << "writing device settings: not implemented (settings are recorded, never changed)\n"
              << "sources without hardware: replay (a recorded dataset), mock (simulated rig)\n";
  });
  auto* record = app.add_subcommand("record", "Record a source into a new dataset folder (ASL layout + capture.json)");
  std::string rec_replay, rec_reader = "auto", rec_out, rec_time = "host";
  bool rec_mock = false, rec_pylon = false;
  std::string rec_serial;
  double rec_duration = 0, rec_speed = 0;
  record->add_option("--replay", rec_replay, "Dataset to replay");
  record->add_option("--reader", rec_reader, "Reader of the replayed dataset")->capture_default_str();
  record->add_flag("--mock", rec_mock, "Simulated camera + IMU rig (each on its own clock)");
  record->add_flag("--pylon", rec_pylon,
                   "The Basler camera itself, without ROS: the one the owner's camera.json names (docs/devices.md). Stop the camera's ROS driver first");
  record->add_option("--serial", rec_serial, "With --pylon: must be the camera that camera.json names")->needs("--pylon");
  record->add_option("--out", rec_out, "New dataset folder (must not exist or be empty)");
  record->require_subcommand(0, 1);
  std::string rec_dir;
  auto* rec_check = record->add_subcommand("check", "Check a recording folder (manifest, rows, files); changes nothing");
  rec_check->add_option("dir", rec_dir, "Recording folder")->required();
  auto* rec_recover = record->add_subcommand(
      "recover", "Recover a recording that did not finish (state recording or failed): keep complete rows, recount. Before import.");
  rec_recover->add_option("dir", rec_dir, "Recording folder")->required();
  auto print_check = [&](const mscal::devices::RecordingCheck& c) {
    std::cout << c.dir.string() << "  " << c.schema << "  state " << c.state << "\n";
    for (const auto& [name, sc] : c.streams) {
      std::printf("  %-8s %-6s rows %zu (manifest %lld), device stamps %zu, files without row %zu\n", name.c_str(), sc.kind.c_str(), sc.rows,
                  sc.manifest_written, sc.stamp_rows, sc.files_without_row);
    }
    for (const auto& p : c.problems) std::cout << "  problem: " << p << "\n";
    std::cout << (c.ok() ? "consistent\n" : "not consistent\n");
  };
  rec_check->callback([&] {
    auto c = mscal::devices::check_recording(rec_dir);
    if (!c.ok()) {
      rc = fail(c.error());
      return;
    }
    print_check(c.value());
    if (!c.value().ok()) rc = 3;
  });
  rec_recover->callback([&] {
    auto c = mscal::devices::recover_recording(rec_dir);
    if (!c.ok()) {
      rc = fail(c.error());
      return;
    }
    print_check(c.value());
    std::cout << "recovered: see capture.json \"recovered\"; import: mscal dataset import " << rec_dir << " --reader euroc_asl\n";
    if (!c.value().ok()) rc = 3;
  });
  record->add_option("--duration", rec_duration, "Stop after this many seconds (mock: simulated length, default 5)");
  std::vector<std::string> rec_clocks;
  record->add_option("--simulate-clock", rec_clocks,
                     "Replay: give STREAM its own simulated clock, STREAM=offset_s,drift_ppm,latency_s[,latency_jitter_s[,jitter_s]] "
                     "(rehearsal without hardware; repeatable)");
  record->add_option("--speed", rec_speed, "Replay pace: 1 = real time, 0 = as fast as possible")->capture_default_str();
  double rec_min_free_mb = 1024;
  bool rec_realtime = false;
  record->add_flag("--realtime", rec_realtime, "Mock: emit samples at their receive times like a live device (drops when the writer falls behind)");
  std::string rec_mock_format = "mono8";
  record->add_option("--mock-pixel-format", rec_mock_format, "Mock: the camera's pixel format (mono8, mono12, bayer_bggr8, bayer_rggb12, bgr8, ...)")
      ->capture_default_str();
  record->add_option("--min-free-mb", rec_min_free_mb, "Stop cleanly below this much free space [MiB]")->capture_default_str();
  record->add_option("--time-base", rec_time, "host: receive time (default); device: the devices' own (one known clock only)")
      ->check(CLI::IsMember({"host", "device"}))
      ->capture_default_str();
  record->callback([&] {
    if (rec_check->parsed() || rec_recover->parsed()) return;
    if (rec_out.empty()) {
      rc = fail("--out is required");
      return;
    }
    if (rec_mock && !rec_clocks.empty()) {
      rc = fail("--simulate-clock is for --replay (the mock rig has its own clocks)");
      return;
    }
    if ((rec_mock ? 1 : 0) + (rec_pylon ? 1 : 0) + (rec_replay.empty() ? 0 : 1) != 1) {
      rc = fail("give one of --replay DATASET, --mock or --pylon");
      return;
    }
    if (rec_pylon && !(rec_duration > 0)) {
      rc = fail("--pylon needs --duration (seconds; Ctrl-C stops too)");
      return;
    }
    if (rec_pylon && !rec_clocks.empty()) {
      rc = fail("--simulate-clock is for --replay");
      return;
    }
    std::unique_ptr<mscal::devices::Device> device;
    if (rec_mock) {
      if (!mscal::data::parse_pixel_format(rec_mock_format)) {
        rc = fail("unknown pixel format '" + rec_mock_format + "' (mono8, mono10, mono12, mono16, bayer_{rggb,bggr,gbrg,grbg}{8,10,12,16}, bgr8, rgb8)");
        return;
      }
      auto mo = mscal::devices::mock_camera_imu_rig(rec_duration > 0 ? rec_duration : 5, rec_mock_format);
      mo.realtime = rec_realtime;
      device = mscal::devices::make_mock_device(mo);
    } else if (rec_pylon) {
      auto d = mscal::engine::direct_camera_source(rec_serial, mscal::engine::CollectKind::CameraIntrinsics);
      if (!d.ok()) {
        rc = fail(d.error());
        return;
      }
      device = std::move(d).value();
    } else {
      mscal::devices::ReplayOptions ro;
      ro.speed = rec_speed;
      for (const auto& c : rec_clocks) {
        const auto eq = c.find('=');
        std::vector<double> v;
        bool ok = eq != std::string::npos && eq > 0;
        if (ok) {
          std::stringstream ss(c.substr(eq + 1));
          for (std::string x; std::getline(ss, x, ',');) {
            const auto d = mscal::parse_double(x);  // the whole token, finite
            if (d) v.push_back(*d);
            ok = ok && d.has_value();
          }
        }
        if (!ok || v.size() < 3 || v.size() > 5) {
          rc = fail("--simulate-clock expects STREAM=offset_s,drift_ppm,latency_s[,latency_jitter_s[,jitter_s]], got '" + c + "'");
          return;
        }
        mscal::devices::MockClock mc;
        mc.offset_s = v[0], mc.drift_ppm = v[1], mc.latency_s = v[2];
        if (v.size() > 3) mc.latency_jitter_s = v[3];
        if (v.size() > 4) mc.jitter_s = v[4];
        ro.clocks[c.substr(0, eq)] = mc;
      }
      auto d = mscal::devices::make_replay_device(rec_replay, rec_reader, ro);
      if (!d.ok()) {
        rc = fail(d.error());
        return;
      }
      device = std::move(d).value();
    }
    mscal::engine::RecordRequest req;
    req.options.out_dir = rec_out;
    req.options.time_base = rec_time == "device" ? mscal::devices::TimeBase::Device : mscal::devices::TimeBase::HostReceive;
    req.max_duration_s = rec_mock ? 0 : rec_duration;
    req.options.wait_when_full = rec_pylon ? false : rec_mock ? !rec_realtime : rec_speed <= 0;  // not real time: wait rather than drop
    req.options.min_free_bytes = static_cast<std::uint64_t>(std::max(0.0, rec_min_free_mb) * 1024 * 1024);
    static std::atomic<bool> cancel{false};
    std::signal(SIGINT, [](int) { cancel = true; });
    struct ShowSettings final : mscal::engine::RecordObserver {
      mscal::Status opened(const mscal::devices::Device& d) override {
        const auto id = d.identity();
        std::cout << "camera " << id.vendor << " " << id.model << ", serial " << id.serial << ", read directly (" << id.transport << ")\n";
        for (const auto& l : mscal::devices::camera_settings_lines(d.settings_snapshot())) std::cout << "  " << l << "\n";
        std::cout << "recording, Ctrl-C ends it" << std::endl;
        return mscal::ok_status();
      }
    } show;
    auto sum = mscal::engine::record(*device, req, &cancel, rec_pylon ? &show : nullptr);
    std::signal(SIGINT, SIG_DFL);
    if (!sum.ok()) {
      rc = fail(sum.error());
      return;
    }
    std::cout << "recorded " << rec_out << " (time base: " << (rec_time == "device" ? "device" : "host receive") << "), state "
              << sum.value().state << (sum.value().stop_reason.empty() ? "" : ": " + sum.value().stop_reason) << "\n";
    for (const auto& [name, c] : sum.value().streams) {
      std::printf("  %-8s received %zu, written %zu, dropped %zu (queue) %zu (time not increasing) %zu (after the stop)\n", name.c_str(),
                  c.received, c.written, c.dropped_queue, c.dropped_time, c.dropped_stopped);
      if (c.missing_by_stamps.value_or(0) > 0) {
        std::printf("  %-8s %zu more never arrived: they are missing in the device's own stamps\n", "", *c.missing_by_stamps);
      }
    }
    for (const auto& l : mscal::devices::device_report_lines(sum.value().device_report)) std::cout << "  " << l << "\n";
    if (sum.value().state != "complete") rc = 3;
    std::cout << "import: mscal dataset import " << rec_out << " --reader euroc_asl\n";
  });

  // ---- collect (ADR-0008): the GUI's simple page in text. Records, says whether the data is enough, then judges the
  // recording itself; --compute runs and validates the calibration. Adopting stays a separate, explicit command.
  auto* collect = app.add_subcommand("collect", "Record for one calibration and say whether the data is enough");
  std::string co_kind, co_replay, co_target, co_check;
  bool co_mock = false, co_ros2 = false, co_pylon = false, co_compute = false, co_anyway = false;
  std::string co_serial;
  mscal::engine::RosSource co_ros;
  double co_duration = 600, co_min_free_mb = 2048, co_max_speed = mscal::engine::CollectRequest{}.max_board_speed;
  collect->add_option("what", co_kind, "camera | camera-imu | lidar-imu (recordings only; its result is a candidate)")
      ->required()->check(CLI::IsMember({"camera", "camera-imu", "lidar-imu"}));
  collect->add_option("--target", co_target, "Kalibr target YAML or target JSON (camera and camera-imu)");
  collect->add_option("--replay", co_replay, "Play a recorded dataset in real time instead of live sensors");
  collect->add_option("--check", co_check, "Judge a recording made before instead of recording. One that was cut off is recovered first, which changes its files");
  collect->add_flag("--ros2", co_ros2, "Listen to the running ROS 2 drivers (needs the hardware gates open, docs/devices.md)");
  collect->add_option("--camera-topic", co_ros.camera_topic, "With --ros2")->capture_default_str();
  collect->add_option("--imu-topic", co_ros.imu_topic, "With --ros2")->capture_default_str();
  collect->add_option("--ros-domain", co_ros.domain_id, "With --ros2, when ROS_DOMAIN_ID is not set")->capture_default_str();
  collect->add_flag("--pylon", co_pylon,
                    "camera only: the Basler camera itself, without ROS: the one the owner's camera.json names (docs/devices.md). Stop its ROS driver first");
  collect->add_option("--serial", co_serial, "With --pylon: must be the camera that camera.json names")->needs("--pylon");
  collect->add_flag("--mock", co_mock, "Simulated rig (shows no target: for testing the recording only)");
  collect->add_option("--duration", co_duration, "Stop after this many seconds (Ctrl-C stops too)")->capture_default_str();
  collect->add_option("--max-board-speed", co_max_speed, "Camera: take a picture only when the board moves slower [image widths / s]; 0 = any")
      ->capture_default_str();
  collect->add_option("--min-free-mb", co_min_free_mb, "Stop cleanly below this much free space [MiB]")->capture_default_str();
  collect->add_flag("--compute", co_compute, "Then run and validate the calibration, when the recording is enough");
  collect->add_flag("--compute-anyway", co_anyway, "The same also when the recording is not enough");
  collect->callback([&] {
    namespace en = mscal::engine;
    auto eng = open_or_die(workspace_dir(ws_opt), &rc);
    if (!eng) return;
    if ((co_mock ? 1 : 0) + (co_ros2 ? 1 : 0) + (co_pylon ? 1 : 0) + (co_replay.empty() ? 0 : 1) + (co_check.empty() ? 0 : 1) != 1) {
      rc = fail("give one of --ros2, --pylon, --replay DATASET, --check RECORDING or --mock");
      return;
    }
    en::CollectRequest req;
    req.kind = co_kind == "camera" ? en::CollectKind::CameraIntrinsics : co_kind == "camera-imu" ? en::CollectKind::CameraImu : en::CollectKind::LidarImu;
    if (en::uses_camera(req.kind) && co_target.empty()) {
      rc = fail("--target is needed for " + co_kind);
      return;
    }
    if (!co_target.empty() && co_target[0] == '{') {
      req.target = Json::parse(co_target, nullptr, false);
    } else if (!co_target.empty()) {
      auto t = en::target_settings_from_kalibr_yaml(co_target);
      if (!t.ok()) { rc = fail(t.error()); return; }
      req.target = t.value();
    }
    co_compute = co_compute || co_anyway;
    if (co_mock && en::uses_lidar(req.kind)) {
      rc = fail("--mock has no LiDAR: give --replay DATASET");
      return;
    }
    if (en::uses_camera(req.kind)) {
      auto cam = en::collect_sensor(*eng, mscal::model::SensorRole::Camera);
      if (!cam.ok()) { rc = fail(cam.error()); return; }
      req.camera_sensor = cam.value();
    }
    if (en::uses_lidar(req.kind)) {
      auto lidar = en::collect_sensor(*eng, mscal::model::SensorRole::Lidar);
      if (!lidar.ok()) { rc = fail(lidar.error()); return; }
      req.lidar_sensor = lidar.value();
    }
    if (en::uses_imu(req.kind)) {
      auto imu = en::collect_sensor(*eng, mscal::model::SensorRole::Imu);
      if (!imu.ok()) { rc = fail(imu.error()); return; }
      req.imu_sensor = imu.value();
    }
    if (req.kind == en::CollectKind::CameraImu) {
      const auto slots = eng->active_slots(false);
      if (co_compute && std::none_of(slots.begin(), slots.end(), [&](const en::SlotStatus& s) {
            return s.slot_key == mscal::model::slot_key("camera_intrinsics", {req.camera_sensor});
          })) {
        rc = fail("--compute needs the camera's own calibration in use: run `mscal collect camera ... --compute` and adopt its result first");
        return;
      }
    }
    req.max_duration_s = co_duration;
    req.max_board_speed = co_max_speed;
    req.min_free_bytes = static_cast<std::uint64_t>(std::max(0.0, co_min_free_mb) * 1024 * 1024);
    std::unique_ptr<mscal::devices::Device> device;
    if (co_mock) {
      auto mo = mscal::devices::mock_camera_imu_rig(co_duration);
      mo.realtime = true;
      device = mscal::devices::make_mock_device(mo);
    } else if (co_check.empty()) {
      auto d = co_ros2    ? en::live_source(co_ros, req.kind)
               : co_pylon ? en::direct_camera_source(co_serial, req.kind)
                          : en::replay_source(co_replay, req.kind);
      if (!d.ok()) { rc = fail(d.error()); return; }
      device = std::move(d).value();
    }
    req.out_dir = co_check;
    auto c = co_check.empty() ? en::Collector::start(*eng, std::move(device), req) : en::Collector::judge(*eng, req);
    if (!c.ok()) { rc = fail(c.error()); return; }
    static std::atomic<bool> interrupted{false};
    std::signal(SIGINT, [](int) { interrupted = true; });
    auto print = [](const en::CollectStatus& st) {
      for (const auto& b : st.verdict.bars) std::printf("  %-22s %s %s\n", b.label.c_str(), b.ok ? "ok " : "   ", b.text.c_str());
      for (const auto& n : st.verdict.notes) std::cout << "  note: " << n << "\n";
      for (const auto& t : st.timed) std::cout << "  " << t << "\n";
      for (const auto& w : st.warnings) std::cout << "  warning: " << w << "\n";
      std::cout << (st.verdict.enough ? "ENOUGH" : "NOT ENOUGH") << " - " << st.verdict.next << std::endl;
    };
    en::CollectStatus st;
    bool was_enough = false;
    std::vector<std::string> timed;
    bool settings_shown = false;
    const auto show_settings = [&] {
      if (std::exchange(settings_shown, settings_shown || !st.camera_settings.empty())) return;
      for (const auto& l : st.camera_settings) std::cout << "  " << l << std::endl;
    };
    for (double shown = -5, losing = 0;;) {
      st = c.value()->status();
      show_settings();
      if (st.state == en::CollectState::Ready || st.state == en::CollectState::Failed) break;
      if (interrupted) c.value()->stop();
      if (st.state == en::CollectState::Recording && st.timed != timed) {  // when it changes, also back to arrival
        timed = st.timed;
        for (const auto& t : timed) std::printf("%5.1f s  %s\n", st.elapsed_s, t.c_str());
      }
      if (st.losing.missing > 0 && st.elapsed_s >= losing) {
        losing = st.elapsed_s + 10;
        std::printf("%5.1f s  pictures are being lost before they reach mscal: %zu of the last %zu\n", st.elapsed_s, st.losing.missing, st.losing.of);
      }
      if (st.state == en::CollectState::Recording && (st.elapsed_s - shown >= 5 || st.verdict.enough != was_enough)) {
        shown = st.elapsed_s;
        was_enough = st.verdict.enough;
        if (en::uses_lidar(req.kind)) {
          std::printf("%5.1f s  LiDAR %zu (%.1f Hz), IMU %zu (%.1f Hz)  %s - %s\n", st.elapsed_s, st.lidar_scans, st.lidar_hz, st.imu_samples,
                      st.imu_hz, st.verdict.enough ? "ENOUGH" : "not enough", st.verdict.next.c_str());
        } else {
          std::printf("%5.1f s  camera %zu (%.1f Hz), IMU %zu (%.1f Hz), searched %zu, board in %zu, taken %zu  %s - %s\n", st.elapsed_s,
                      st.camera_frames, st.camera_hz, st.imu_samples, st.imu_hz, st.analysed, st.with_target, st.taken,
                      st.verdict.enough ? "ENOUGH" : "not enough", st.verdict.next.c_str());
        }
        if (st.verdict.enough) for (const auto& n : st.verdict.notes) std::printf("         %s\n", n.c_str());
        std::fflush(stdout);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::signal(SIGINT, SIG_DFL);
    for (const auto& l : mscal::devices::device_report_lines(st.device_report)) std::cout << "  " << l << "\n";
    if (st.state == en::CollectState::Failed) {
      rc = fail(st.error);
      for (const auto& w : st.warnings) std::cerr << "warning: " << w << "\n";
      if (st.kept) std::cerr << "what was recorded until then is kept but not used: " << st.folder.string() << "\n";
      return;
    }
    std::cout << "recording " << st.folder.string() << " (" << st.dataset_id << "), judged from its files:\n";
    print(st);
    if (!st.verdict.enough) rc = 3;
    if (!co_compute) return;
    if (!st.verdict.enough && !co_anyway) {
      std::cout << "not computed: the recording is not enough. To compute anyway: mscal collect ... --check '" << st.folder.string() << "' --compute-anyway\n";
      return;
    }
    auto spec = c.value()->task();
    if (!spec.ok()) { rc = fail(spec.error()); return; }
    auto made = eng->create_task(spec.value());
    if (!made.ok()) { rc = fail(made.error()); return; }
    auto h = eng->start_run(made.value().id);
    if (!h.ok()) { rc = fail(h.error()); return; }
    auto done = h.value()->wait();
    if (!done.ok()) { rc = fail(done.error()); return; }
    std::cout << "run " << done.value().id << ": " << mscal::model::to_string(done.value().status) << " - " << done.value().message << "\n";
    if (done.value().status != mscal::model::RunStatus::Succeeded) { rc = 3; return; }
    auto val = eng->validate(done.value().id, mscal::model::ValidationMode::Acceptance);
    if (!val.ok()) { rc = fail(val.error()); return; }
    std::cout << "validation " << val.value().id << ": " << en::outcome_text(*eng, val.value()) << "\n";
    const auto result = en::collect_result(req.kind, done.value(), val.value(), st.verdict.too_short);
    for (const auto& b : result.bars) std::printf("  %-22s %s %s\n", b.label.c_str(), b.ok ? "ok " : "NO ", b.text.c_str());
    for (const auto& a : result.advice) std::cout << "  to do: " << a << "\n";
    const auto pose = en::sensor_pose(*eng, done.value(), &val.value());
    print_pose(pose);
    print_focal(*eng, done.value(), val.value());
    for (const auto& n : result.notes) std::cout << "  note: " << n << "\n";
    for (const auto& n : en::corner_notes(eng->store(), done.value(), &val.value())) std::cout << "  note: " << n << "\n";
    if (pose && !pose->note.empty() && std::find(result.notes.begin(), result.notes.end(), pose->note) == result.notes.end()) {
      std::cout << "  note: " << pose->note << "\n";
    }
    for (const auto& d : result.details) std::cout << "  details: " << d << "\n";
    if (val.value().outcome != mscal::model::Outcome::Passed) rc = 3;
    else if (const auto caution = en::describe_run(*eng, done.value()).caution; !caution.empty()) {
      std::cout << "note: " << en::kCheckedNotAccepted << " (" << caution << ")\n";
      std::cout << "use it as a candidate: mscal adopt " << val.value().id << " --yes\n";
    } else {
      std::cout << "use this result: mscal adopt " << val.value().id << " --yes\n";
    }
  });

  CLI11_PARSE(app, argc, argv);
  return rc;
}
