#include <cstdlib>
#include <fstream>
#include <string>

#include "mscal/data/dataset_reader.hpp"

namespace mscal::data {

Result<PointCloud> read_cloud(const fs::path& file) {
  PointCloud cloud;
  if (file.extension() == ".xyzit") {
    std::ifstream in(file, std::ios::binary | std::ios::ate);
    if (!in) return make_error("data.io", "cannot read '" + file.string() + "'");
    const auto bytes = static_cast<std::size_t>(in.tellg());
    if (bytes % (5 * sizeof(float)) != 0) {
      return make_error("data.format", "'" + file.string() + "' is not a float32 x/y/z/intensity/time array");
    }
    std::vector<std::array<float, 5>> rec(bytes / (5 * sizeof(float)));
    in.seekg(0);
    in.read(reinterpret_cast<char*>(rec.data()), static_cast<std::streamsize>(bytes));
    if (!in) return make_error("data.io", "short read on '" + file.string() + "'");
    cloud.points.reserve(rec.size());
    cloud.time_s.reserve(rec.size());
    for (const auto& p : rec) {
      cloud.points.push_back({p[0], p[1], p[2], p[3]});
      cloud.time_s.push_back(p[4]);
    }
    return cloud;
  }
  if (file.extension() == ".bin") {
    std::ifstream in(file, std::ios::binary | std::ios::ate);
    if (!in) return make_error("data.io", "cannot read '" + file.string() + "'");
    const auto bytes = static_cast<std::size_t>(in.tellg());
    if (bytes % (4 * sizeof(float)) != 0) {
      return make_error("data.format", "'" + file.string() + "' is not a float32 x/y/z/intensity array");
    }
    cloud.points.resize(bytes / (4 * sizeof(float)));
    in.seekg(0);
    in.read(reinterpret_cast<char*>(cloud.points.data()), static_cast<std::streamsize>(bytes));
    if (!in) return make_error("data.io", "short read on '" + file.string() + "'");
    return cloud;
  }
  if (file.extension() == ".txt") {
    std::ifstream in(file);
    if (!in) return make_error("data.io", "cannot read '" + file.string() + "'");
    std::string line;
    std::size_t lineno = 0;
    while (std::getline(in, line)) {
      ++lineno;
      const char* p = line.c_str();
      std::array<float, 4> pt{0, 0, 0, 0};
      int n = 0;
      for (; n < 4; ++n) {
        char* end = nullptr;
        const float v = std::strtof(p, &end);
        if (end == p) break;
        pt[static_cast<std::size_t>(n)] = v;
        p = end;
      }
      if (n == 0) continue;  // blank line
      if (n < 3) return make_error("data.format", file.string() + ":" + std::to_string(lineno) + ": expected x y z [intensity]");
      cloud.points.push_back(pt);
    }
    return cloud;
  }
  return make_error("data.format", "unsupported point cloud file '" + file.string() + "' (.bin, .txt or .xyzit)");
}

}  // namespace mscal::data
