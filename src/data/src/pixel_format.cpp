#include "mscal/data/pixel_format.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <map>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace mscal::data {
namespace {

// ROS / GenICam name a pattern by the first pixels of rows 0 and 1, OpenCV's BayerXX by the second row's second and
// third pixel: rggb is OpenCV's BayerBG.
int cv_code(const std::string& bayer, bool gray) {
  static const std::map<std::string, std::pair<int, int>> codes = {
      {"rggb", {cv::COLOR_BayerBG2GRAY, cv::COLOR_BayerBG2BGR}},
      {"bggr", {cv::COLOR_BayerRG2GRAY, cv::COLOR_BayerRG2BGR}},
      {"gbrg", {cv::COLOR_BayerGR2GRAY, cv::COLOR_BayerGR2BGR}},
      {"grbg", {cv::COLOR_BayerGB2GRAY, cv::COLOR_BayerGB2BGR}},
  };
  const auto& c = codes.at(bayer);
  return gray ? c.first : c.second;
}

bool matches(const cv::Mat& m, const PixelFormat& f) {
  return !m.empty() && m.channels() == f.channels && m.depth() == (f.bits > 8 ? CV_16U : CV_8U);
}

cv::Mat to_8bit(const cv::Mat& m, int bits) {
  if (m.depth() == CV_8U) return m;
  cv::Mat out;
  m.convertTo(out, CV_8U, 1.0 / static_cast<double>(1 << (bits - 8)));
  return out;
}

cv::Mat convert(const cv::Mat& stored, const PixelFormat& f, bool gray) {
  if (!matches(stored, f)) return {};
  cv::Mat m = stored;
  if (!f.bayer.empty()) {
    if (m.cols < 4 || m.rows < 4) return {};
    cv::Mat demosaiced;  // its own buffer: gray has the mosaic's size and type, writing into it would be in place
    cv::cvtColor(stored, demosaiced, cv_code(f.bayer, gray));
    m = demosaiced;
  }
  m = to_8bit(m, f.bits);
  cv::Mat out = m;
  if (gray && m.channels() == 3) cv::cvtColor(m, out, cv::COLOR_BGR2GRAY);
  if (!gray && m.channels() == 1) cv::cvtColor(m, out, cv::COLOR_GRAY2BGR);
  return out;
}

cv::Mat read(const std::filesystem::path& image, bool gray) {
  const std::string name = stated_pixel_format(image);
  if (!name.empty()) {
    const auto f = parse_pixel_format(name);
    if (!f) return {};
    if (!f->plain()) return convert(cv::imread(image.string(), cv::IMREAD_UNCHANGED), *f, gray);
  }
  return cv::imread(image.string(), gray ? cv::IMREAD_GRAYSCALE : cv::IMREAD_COLOR);
}

}  // namespace

std::optional<PixelFormat> parse_pixel_format(const std::string& name) {
  if (name == "bgr8" || name == "rgb8") return PixelFormat{name, "", 8, 3};
  std::string rest;
  PixelFormat f;
  f.name = name;
  if (name.rfind("mono", 0) == 0) {
    rest = name.substr(4);
  } else if (name.rfind("bayer_", 0) == 0 && name.size() > 10) {
    f.bayer = name.substr(6, 4);
    if (f.bayer != "rggb" && f.bayer != "bggr" && f.bayer != "gbrg" && f.bayer != "grbg") return std::nullopt;
    rest = name.substr(10);
  }
  for (int b : {8, 10, 12, 16}) {
    if (rest == std::to_string(b)) {
      f.bits = b;
      return f;
    }
  }
  return std::nullopt;
}

std::string stated_pixel_format(const std::filesystem::path& image) {
  const auto dir = image.parent_path();
  if (dir.filename() != "data") return {};
  const auto yaml = dir.parent_path() / "sensor.yaml";
  std::error_code ec;
  if (!std::filesystem::exists(yaml, ec)) return {};
  try {
    const YAML::Node n = YAML::LoadFile(yaml.string());
    if (n["pixel_format"] && n["pixel_format"].IsScalar()) return n["pixel_format"].as<std::string>();
  } catch (const std::exception&) {
  }
  return {};
}

cv::Mat decode_gray(const std::vector<std::uint8_t>& file, const std::string& stated) {
  if (file.empty()) return {};
  if (!stated.empty()) {
    const auto f = parse_pixel_format(stated);
    if (!f) return {};
    if (!f->plain()) return convert(cv::imdecode(file, cv::IMREAD_UNCHANGED), *f, true);
  }
  return cv::imdecode(file, cv::IMREAD_GRAYSCALE);
}

cv::Mat read_gray(const std::filesystem::path& image) { return read(image, true); }
cv::Mat read_bgr(const std::filesystem::path& image) { return read(image, false); }
cv::Mat to_gray(const cv::Mat& stored, const PixelFormat& format) { return convert(stored, format, true); }
cv::Mat to_bgr(const cv::Mat& stored, const PixelFormat& format) { return convert(stored, format, false); }

std::optional<SensorFormat> sensor_format(const std::string& device_name) {
  std::string rest, prefix;
  if (device_name.rfind("Mono", 0) == 0) {
    prefix = "mono";
    rest = device_name.substr(4);
  } else if (device_name.rfind("Bayer", 0) == 0 && device_name.size() > 7) {
    static const std::map<std::string, std::string> patterns = {{"RG", "rggb"}, {"BG", "bggr"}, {"GB", "gbrg"}, {"GR", "grbg"}};
    const auto it = patterns.find(device_name.substr(5, 2));
    if (it == patterns.end()) return std::nullopt;
    prefix = "bayer_" + it->second;
    rest = device_name.substr(7);
  } else {
    return std::nullopt;
  }
  SensorFormat f;
  for (const auto& [suffix, packing] : {std::pair{std::string("Packed"), SensorFormat::Packing::GigEVision},
                                        std::pair{std::string("p"), SensorFormat::Packing::Lsb}}) {
    if (rest.size() > suffix.size() && rest.compare(rest.size() - suffix.size(), suffix.size(), suffix) == 0) {
      f.packing = packing;
      rest.resize(rest.size() - suffix.size());
      break;
    }
  }
  const auto recorded = parse_pixel_format(prefix + rest);
  if (!recorded || (f.packing != SensorFormat::Packing::None && recorded->bits != 10 && recorded->bits != 12)) return std::nullopt;
  f.recorded = *recorded;
  return f;
}

Result<std::vector<std::uint16_t>> unpack_values(const std::uint8_t* d, std::size_t bytes, std::size_t count, const SensorFormat& f) {
  const auto bits = static_cast<std::size_t>(f.recorded.bits);
  if (f.packing == SensorFormat::Packing::None || (bits != 10 && bits != 12)) {
    return make_error("data.pixel_format", "'" + f.recorded.name + "' is not a packed format");
  }
  std::vector<std::uint16_t> out(count);
  if (f.packing == SensorFormat::Packing::Lsb) {  // PFNC "p": one little-endian bit stream
    if (bytes * 8 < count * bits) return make_error("data.pixel_format", "packed image is too short");
    for (std::size_t i = 0; i < count; ++i) {
      const std::size_t bit = i * bits, k = bit / 8, shift = bit % 8;  // shift + bits <= 16 for 10 and 12 bits
      const unsigned v = static_cast<unsigned>(d[k]) | (static_cast<unsigned>(d[k + 1]) << 8);
      out[i] = static_cast<std::uint16_t>((v >> shift) & ((1u << bits) - 1u));
    }
    return out;
  }
  // GigE Vision "Packed": two values in three bytes: high 8 bits, the low bits of both, high 8 bits.
  if (bytes * 2 < count * 3) return make_error("data.pixel_format", "packed image is too short");
  const unsigned low = static_cast<unsigned>(bits) - 8u, mask = (1u << low) - 1u;
  for (std::size_t i = 0; i < count; ++i) {
    const std::uint8_t* g = d + (i / 2) * 3;
    const unsigned v = i % 2 == 0 ? (static_cast<unsigned>(g[0]) << low) | (g[1] & mask)
                                  : (static_cast<unsigned>(g[2]) << low) | ((static_cast<unsigned>(g[1]) >> 4) & mask);
    out[i] = static_cast<std::uint16_t>(v);
  }
  return out;
}

}  // namespace mscal::data
