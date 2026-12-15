#include "mscal/devices/recording_check.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <fstream>
#include <set>
#include <sstream>

#include <nlohmann/json.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/time.hpp"
#include "mscal/data/pixel_format.hpp"

namespace mscal::devices {
namespace {

using Json = nlohmann::json;

Result<Json> read_manifest(const fs::path& dir) {
  std::ifstream f(dir / "capture.json");
  if (!f) return make_error("record.check", (dir / "capture.json").string() + " not found: not a recording made by mscal");
  try {
    Json m = Json::parse(f);
    if (m.value("schema", std::string()).rfind("mscal.capture/", 0) != 0) {
      return make_error("record.check", (dir / "capture.json").string() + " is not an mscal capture manifest");
    }
    const std::string version = m.value("schema", std::string()).substr(14);
    if (version != "1" && version != "2" && version != "3") {  // a later version may say something this one would misread
      return make_error("record.check", (dir / "capture.json").string() + " has schema mscal.capture/" + version +
                                            ": made by a newer mscal, this one reads up to mscal.capture/3");
    }
    return m;
  } catch (const std::exception& e) {
    return make_error("record.check", (dir / "capture.json").string() + " does not parse: " + e.what());
  }
}

std::string state_of(const Json& m) {
  if (m.value("schema", std::string()) == "mscal.capture/1") return "complete";
  return m.value("state", std::string("unknown"));
}

// Whether a data file was written to its end (a cut file is not).
bool file_complete(const fs::path& p) {
  std::error_code ec;
  const auto size = fs::file_size(p, ec);
  if (ec || size == 0) return false;
  const std::string ext = p.extension().string();
  std::ifstream f(p, std::ios::binary);
  auto tail = [&](std::size_t n) {
    std::string t(n, '\0');
    if (size < n) return std::string();
    f.seekg(static_cast<std::streamoff>(size - n));
    f.read(t.data(), static_cast<std::streamsize>(n));
    return f ? t : std::string();
  };
  if (ext == ".png") return tail(8) == std::string("IEND\xAE\x42\x60\x82", 8);
  if (ext == ".jpg" || ext == ".jpeg") return tail(2) == std::string("\xFF\xD9", 2);
  if (ext == ".bin") return size % 16 == 0;
  if (ext == ".xyzit") return size % 20 == 0;
  return true;
}

struct Row {
  std::string line;
  std::int64_t t = 0;
  std::string file;
};

struct StreamScan {
  std::string header, stamp_header;
  std::vector<Row> kept;
  std::map<std::int64_t, std::string> stamps;  // data.csv time -> device_stamps.csv line
  std::vector<std::string> stamp_order;
};

// Reads one stream; with `keep` the rows a recovery keeps.
StreamScan scan_stream(const fs::path& sdir, const std::string& kind, StreamCheck& c) {
  StreamScan out;
  c.kind = kind;
  std::ifstream f(sdir / "data.csv", std::ios::binary);
  std::string all((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  std::set<std::string> named;
  bool any = false;
  std::int64_t last = 0;
  std::size_t pos = 0;
  while (pos < all.size()) {
    const auto nl = all.find('\n', pos);
    const bool complete = nl != std::string::npos;
    const std::string line = all.substr(pos, complete ? nl - pos : std::string::npos);
    pos = complete ? nl + 1 : all.size();
    if (line.empty()) continue;
    if (line[0] == '#') {
      if (out.header.empty()) out.header = line;
      continue;
    }
    std::vector<std::string> cols;
    std::stringstream ss(line);
    for (std::string x; std::getline(ss, x, ',');) cols.push_back(x);
    const std::size_t want = kind == "imu" ? 7 : 2;
    Row r;
    bool ok = complete && cols.size() == want;
    if (ok) {
      try {
        std::size_t used = 0;
        r.t = std::stoll(cols[0], &used);
        ok = used == cols[0].size();
        if (kind == "imu") {
          for (std::size_t i = 1; i < 7 && ok; ++i) {
            used = 0;
            (void)std::stod(cols[i], &used);
            ok = used == cols[i].size();
          }
        }
      } catch (const std::exception&) {
        ok = false;
      }
    }
    if (!ok) {
      ++c.truncated_rows;
      continue;
    }
    if (any && r.t <= last) {
      ++c.out_of_order;
      continue;
    }
    if (kind != "imu") {
      r.file = cols[1];
      named.insert(r.file);
      if (r.file.find('/') != std::string::npos || !file_complete(sdir / "data" / r.file)) {
        ++c.missing_files;
        continue;
      }
    }
    r.line = line;
    any = true, last = r.t;
    out.kept.push_back(std::move(r));
  }
  c.rows = out.kept.size();
  if (kind != "imu") {
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(sdir / "data", ec)) {
      if (e.is_regular_file() && !named.count(e.path().filename().string())) ++c.files_without_row;
    }
  }
  std::ifstream st(sdir / "device_stamps.csv", std::ios::binary);
  std::string sall((std::istreambuf_iterator<char>(st)), std::istreambuf_iterator<char>());
  pos = 0;
  while (pos < sall.size()) {
    const auto nl = sall.find('\n', pos);
    if (nl == std::string::npos) break;  // a cut last line is not a row
    const std::string line = sall.substr(pos, nl - pos);
    pos = nl + 1;
    if (line.empty()) continue;
    if (line[0] == '#') {
      if (out.stamp_header.empty()) out.stamp_header = line;
      continue;
    }
    try {
      out.stamps[std::stoll(line.substr(0, line.find(',')))] = line;
      ++c.stamp_rows;
    } catch (const std::exception&) {
    }
  }
  return out;
}

Result<RecordingCheck> run(const fs::path& dir, bool recover) {
  auto m = read_manifest(dir);
  if (!m.ok()) return m.error();
  Json man = std::move(m).value();
  RecordingCheck out;
  out.dir = dir;
  out.schema = man.value("schema", std::string());
  out.state = state_of(man);
  if (recording_in_progress(dir)) {
    const auto w = man.value("writer", Json::object());
    const std::string who = "process " + std::to_string(w.value("pid", 0LL)) + " on " + w.value("host", std::string("?"));
    if (recover) return make_error("record.in_progress", dir.string() + " is being recorded (" + who + "); recover only after it ended");
    out.state = "recording (in progress)";
    out.problems.push_back("being recorded now (" + who + "): check again when it has finished");
    return out;
  }
  const bool recoverable = out.state == "recording" || (out.state == "failed" && !man.contains("recovered"));
  if (recover && !recoverable) {
    return make_error("record.recover", dir.string() + " is a finished recording (state " + out.state +
                                            (man.contains("recovered") ? ", already recovered" : "") +
                                            "); recover is only for a folder left in state recording or failed");
  }
  Json recovered = Json::object();
  for (auto& js : man["streams"]) {
    const std::string name = js.value("name", std::string()), kind = js.value("kind", std::string());
    const fs::path sdir = dir / "mav0" / name;
    auto& c = out.streams[name];
    if (js.contains("written")) c.manifest_written = js["written"].get<long long>();
    if (!fs::exists(sdir / "data.csv")) {
      out.problems.push_back(name + ": data.csv missing");
      continue;
    }
    auto sc = scan_stream(sdir, kind, c);
    if (recover) {
      std::string data = sc.header + "\n", stamps = sc.stamp_header + "\n";
      std::size_t no_stamp = 0, kept = 0;
      for (const auto& r : sc.kept) {  // a row is kept when it is complete in both files
        const auto it = sc.stamps.find(r.t);
        if (it == sc.stamps.end()) {
          ++no_stamp;
          continue;
        }
        data += r.line + "\n";
        stamps += it->second + "\n";
        ++kept;
      }
      c.rows = kept;
      MSCAL_TRY(write_file_atomic(sdir / "data.csv", data));
      MSCAL_TRY(write_file_atomic(sdir / "device_stamps.csv", stamps));
      recovered["streams"][name] = {{"rows_kept", c.rows},
                                    {"rows_dropped_truncated", c.truncated_rows},
                                    {"rows_dropped_out_of_order", c.out_of_order},
                                    {"rows_dropped_file_missing_or_incomplete", c.missing_files},
                                    {"files_without_row", c.files_without_row},
                                    {"rows_dropped_no_device_stamp", no_stamp}};
      js["written_before_recovery"] = js.value("written", 0);
      js["written"] = c.rows;
      c.manifest_written = static_cast<long long>(c.rows);
      c.truncated_rows = c.out_of_order = c.missing_files = 0;
      c.stamp_rows = c.rows;
    }
  }
  if (recover) {
    recovered["at_utc"] = utc_now_iso8601();
    if (out.state == "recording") {
      recovered["note"] = "the process recording this folder ended without finishing it; rows after the last complete one are lost";
      man["state"] = "interrupted";
      man["stop_reason"] = "interrupted: the recording process ended before finishing; recovered by mscal record recover";
      out.state = "interrupted";
    } else {
      recovered["note"] = "the recording stopped on a write error; rows not on the disk are not counted";
    }
    man["recovered"] = recovered;
    MSCAL_TRY(write_file_atomic(dir / "capture.json", man.dump(2) + "\n"));
  }
  if (out.state == "recording") out.problems.push_back("the recording was interrupted (state recording): run mscal record recover");
  if (out.state == "failed" && !man.contains("recovered")) {
    out.problems.push_back("the recording stopped on a write error (" + man.value("error", std::string()) + "): run mscal record recover");
  }
  for (const auto& js : man["streams"]) {  // readers convert by sensor.yaml: it must say what the manifest says
    const std::string fmt = js.value("pixel_format", std::string("unknown")), name = js.value("name", std::string());
    const std::string stated = data::stated_pixel_format(dir / "mav0" / name / "data" / "x.png");
    if (fmt != "unknown" && stated != fmt) {
      out.problems.push_back(name + ": recorded as " + fmt + ", but sensor.yaml states " + (stated.empty() ? "no pixel format" : stated));
    }
  }
  for (const auto& [name, c] : out.streams) {
    if (c.truncated_rows) out.problems.push_back(name + ": " + std::to_string(c.truncated_rows) + " incomplete row(s)");
    if (c.out_of_order) out.problems.push_back(name + ": " + std::to_string(c.out_of_order) + " row(s) not after the previous");
    if (c.missing_files) out.problems.push_back(name + ": " + std::to_string(c.missing_files) + " row(s) whose file is missing or incomplete");
    if (c.stamp_rows < c.rows) out.problems.push_back(name + ": device_stamps.csv has " + std::to_string(c.stamp_rows) + " row(s) for " + std::to_string(c.rows));
    if (out.state != "recording" && c.manifest_written >= 0 && static_cast<std::size_t>(c.manifest_written) != c.rows) {
      out.problems.push_back(name + ": the manifest says " + std::to_string(c.manifest_written) + " written, data.csv has " + std::to_string(c.rows));
    }
  }
  return out;
}

}  // namespace

std::string capture_state(const fs::path& dir) {
  if (!fs::exists(dir / "capture.json")) return {};
  auto m = read_manifest(dir);
  return m.ok() ? state_of(m.value()) : std::string("unreadable");
}

bool recording_in_progress(const fs::path& dir) {
  const int fd = ::open((dir / "mav0").c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (fd < 0) return false;
  const bool held = ::flock(fd, LOCK_EX | LOCK_NB) != 0 && errno == EWOULDBLOCK;
  ::close(fd);  // releases the probe's own lock, if it got one
  return held;
}

bool needs_recovery(const fs::path& dir) {
  if (recording_in_progress(dir)) return false;
  auto m = read_manifest(dir);
  if (!m.ok()) return false;
  const auto st = state_of(m.value());
  return st == "recording" || (st == "failed" && !m.value().contains("recovered"));
}

Result<RecordingCheck> check_recording(const fs::path& dir) { return run(dir, false); }
Result<RecordingCheck> recover_recording(const fs::path& dir) { return run(dir, true); }

}  // namespace mscal::devices
