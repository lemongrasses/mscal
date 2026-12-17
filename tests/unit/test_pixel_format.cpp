// Pixel formats of recorded images: names, conversion on read, unpacking of camera SDK formats.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"

namespace mscal {
namespace {
namespace fs = std::filesystem;

constexpr int kB = 20, kG = 60, kR = 220;  // 8-bit colour of the test scene

// What a sensor with this colour filter delivers of a uniform scene (values in the low `bits` bits).
cv::Mat mosaic(const data::PixelFormat& f, int rows = 16, int cols = 20) {
  cv::Mat m(rows, cols, f.bits > 8 ? CV_16UC1 : CV_8UC1);
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < cols; ++x) {
      const char c = f.bayer[static_cast<std::size_t>((y % 2) * 2 + x % 2)];
      const int v = (c == 'b' ? kB : c == 'g' ? kG : kR) << (f.bits - 8);
      if (f.bits > 8) m.at<std::uint16_t>(y, x) = static_cast<std::uint16_t>(v);
      else m.at<std::uint8_t>(y, x) = static_cast<std::uint8_t>(v);
    }
  }
  return m;
}

TEST(PixelFormat, NamesParse) {
  for (const char* n : {"mono8", "mono10", "mono12", "mono16", "bgr8", "rgb8", "bayer_rggb8", "bayer_bggr10", "bayer_gbrg12", "bayer_grbg16"}) {
    ASSERT_TRUE(data::parse_pixel_format(n)) << n;
    EXPECT_EQ(data::parse_pixel_format(n)->name, n);
  }
  for (const char* n : {"", "mono", "mono9", "bayer_rgbg8", "bayer_rggb", "bayer_rggb8 ", "yuv422", "BayerBG8", "bayer_"}) {
    EXPECT_FALSE(data::parse_pixel_format(n)) << n;
  }
  EXPECT_TRUE(data::parse_pixel_format("mono16")->plain());
  EXPECT_FALSE(data::parse_pixel_format("mono12")->plain());
  EXPECT_FALSE(data::parse_pixel_format("bayer_rggb8")->plain());
}

TEST(PixelFormat, EveryBayerPatternAndDepthGivesTheSceneColour) {
  const int luma = static_cast<int>(std::lround(0.114 * kB + 0.587 * kG + 0.299 * kR));
  for (const char* p : {"rggb", "bggr", "gbrg", "grbg"}) {
    for (int bits : {8, 10, 12, 16}) {
      const auto f = data::parse_pixel_format("bayer_" + std::string(p) + std::to_string(bits)).value();
      const cv::Mat raw = mosaic(f), bgr = data::to_bgr(raw, f), gray = data::to_gray(raw, f);
      ASSERT_EQ(bgr.type(), CV_8UC3) << f.name;
      ASSERT_EQ(gray.type(), CV_8UC1) << f.name;
      ASSERT_EQ(bgr.size(), raw.size());
      ASSERT_EQ(cv::norm(raw, mosaic(f), cv::NORM_INF), 0) << "the recorded pixels were changed";
      for (int y = 2; y < raw.rows - 2; ++y) {
        for (int x = 2; x < raw.cols - 2; ++x) {
          ASSERT_EQ(bgr.at<cv::Vec3b>(y, x), cv::Vec3b(kB, kG, kR)) << f.name << " " << x << "," << y;
          ASSERT_NEAR(gray.at<std::uint8_t>(y, x), luma, 1) << f.name;
        }
      }
      EXPECT_TRUE(data::to_gray(cv::Mat(16, 20, CV_8UC3), f).empty()) << "a colour image is not a mosaic";
      EXPECT_TRUE(data::to_gray(cv::Mat(16, 20, bits > 8 ? CV_8UC1 : CV_16UC1), f).empty()) << "wrong depth";
    }
  }
}

TEST(PixelFormat, SensorNamesMapToWhatIsRecorded) {
  using P = data::SensorFormat::Packing;
  const std::vector<std::tuple<std::string, std::string, P>> cases = {
      {"Mono8", "mono8", P::None},           {"Mono12", "mono12", P::None},         {"Mono12p", "mono12", P::Lsb},
      {"Mono12Packed", "mono12", P::GigEVision}, {"BayerBG8", "bayer_bggr8", P::None}, {"BayerRG8", "bayer_rggb8", P::None},
      {"BayerGB10", "bayer_gbrg10", P::None}, {"BayerGR12p", "bayer_grbg12", P::Lsb}, {"BayerRG12Packed", "bayer_rggb12", P::GigEVision},
      {"BayerBG16", "bayer_bggr16", P::None}};
  for (const auto& [device, recorded, packing] : cases) {
    const auto f = data::sensor_format(device);
    ASSERT_TRUE(f) << device;
    EXPECT_EQ(f->recorded.name, recorded) << device;
    EXPECT_EQ(f->packing, packing) << device;
  }
  for (const char* n : {"RGB8", "BGR8", "YUV422Packed", "YCbCr422_8", "Mono8p", "BayerXX8", "Mono1p", ""}) EXPECT_FALSE(data::sensor_format(n)) << n;
}

TEST(PixelFormat, PackedValuesUnpack) {
  // Byte layouts written out by hand (PFNC 2.x "p", GigE Vision "Packed").
  const std::uint8_t b12[] = {0xBC, 0x3A, 0x12};  // p: ABC, 123
  EXPECT_EQ(data::unpack_values(b12, 3, 2, *data::sensor_format("Mono12p")).value(), (std::vector<std::uint16_t>{0xABC, 0x123}));
  const std::uint8_t g12[] = {0xAB, 0x3C, 0x12};  // Packed: high 8 of ABC | low 4 of 123, low 4 of ABC | high 8 of 123
  EXPECT_EQ(data::unpack_values(g12, 3, 2, *data::sensor_format("BayerRG12Packed")).value(), (std::vector<std::uint16_t>{0xABC, 0x123}));
  // 10p: 0x3FF, 0x000, 0x155, 0x2AA as one little-endian bit stream of 40 bits.
  std::uint64_t bits = 0x3FFull | (0x000ull << 10) | (0x155ull << 20) | (0x2AAull << 30);
  std::uint8_t b10[5];
  for (auto& b : b10) b = static_cast<std::uint8_t>(bits & 0xff), bits >>= 8;
  EXPECT_EQ(data::unpack_values(b10, 5, 4, *data::sensor_format("BayerBG10p")).value(), (std::vector<std::uint16_t>{0x3FF, 0, 0x155, 0x2AA}));
  const std::uint8_t g10[] = {0xFF, 0x13, 0x80};  // 0x3FF (ff, low 3), 0x201 (80, low 1)
  EXPECT_EQ(data::unpack_values(g10, 3, 2, *data::sensor_format("Mono10Packed")).value(), (std::vector<std::uint16_t>{0x3FF, 0x201}));
  // An odd count ends inside a group; a buffer that is too short is refused, not read past its end.
  EXPECT_EQ(data::unpack_values(b12, 2, 1, *data::sensor_format("Mono12p")).value(), (std::vector<std::uint16_t>{0xABC}));
  EXPECT_FALSE(data::unpack_values(b12, 2, 2, *data::sensor_format("Mono12p")).ok());
  EXPECT_FALSE(data::unpack_values(g12, 2, 2, *data::sensor_format("Mono12Packed")).ok());
  EXPECT_FALSE(data::unpack_values(b12, 3, 2, *data::sensor_format("Mono12")).ok());
}

class PixelFormatFiles : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_pixfmt_" + new_id("t"));
    fs::create_directories(root_ / "mav0" / "cam0" / "data");
  }
  void TearDown() override { fs::remove_all(root_); }
  fs::path write(const cv::Mat& m, const std::string& format) {
    const fs::path f = root_ / "mav0" / "cam0" / "data" / "1000.png";
    cv::imwrite(f.string(), m);
    std::ofstream(root_ / "mav0" / "cam0" / "data.csv") << "#timestamp [ns],filename\n1000,1000.png\n";
    const fs::path yaml = root_ / "mav0" / "cam0" / "sensor.yaml";
    fs::remove(yaml);
    if (!format.empty()) std::ofstream(yaml) << "sensor_type: camera\npixel_format: " << format << "\n";
    return f;
  }
  fs::path root_;
};

TEST_F(PixelFormatFiles, ReadByTheStreamsStatedFormat) {
  const auto f = data::parse_pixel_format("bayer_gbrg12").value();
  const fs::path p = write(mosaic(f), f.name);
  EXPECT_EQ(data::stated_pixel_format(p), "bayer_gbrg12");
  EXPECT_EQ(data::read_bgr(p).at<cv::Vec3b>(8, 8), cv::Vec3b(kB, kG, kR));
  const auto in_memory = [](const fs::path& file, const std::string& stated) {  // a live device's encoded image
    std::ifstream in(file, std::ios::binary);
    const std::vector<std::uint8_t> bytes{std::istreambuf_iterator<char>(in), {}};
    const cv::Mat a = data::decode_gray(bytes, stated), b = data::read_gray(file);
    return !a.empty() && a.size() == b.size() && cv::norm(a, b, cv::NORM_INF) == 0;
  };
  EXPECT_TRUE(in_memory(p, f.name));
  EXPECT_TRUE(data::decode_gray({1, 2, 3}, f.name).empty());
  EXPECT_TRUE(data::decode_gray({}, "").empty());
  auto r = data::open_reader("euroc_asl", root_);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  EXPECT_EQ(r.value()->streams().at(0).details["pixel_format"], "bayer_gbrg12");
  // Ordinary images: exactly what cv::imread gives, with and without a stated format (no change for old data).
  cv::Mat img(33, 47, CV_8UC3), img16(33, 47, CV_16UC1);
  cv::randu(img, 0, 256);
  cv::randu(img16, 0, 65536);
  for (const auto& [m, name] : {std::pair<cv::Mat, std::string>{img, ""}, {img, "bgr8"}, {img16, ""}, {img16, "mono16"}}) {
    const fs::path q = write(m, name);
    EXPECT_EQ(cv::norm(data::read_gray(q), cv::imread(q.string(), cv::IMREAD_GRAYSCALE), cv::NORM_INF), 0) << name;
    EXPECT_EQ(cv::norm(data::read_bgr(q), cv::imread(q.string(), cv::IMREAD_COLOR), cv::NORM_INF), 0) << name;
    EXPECT_TRUE(in_memory(q, name)) << name;
  }
}

TEST_F(PixelFormatFiles, AFormatThatCannotBeRightIsRefused) {
  const auto f = data::parse_pixel_format("bayer_rggb8").value();
  for (const char* wrong : {"bayer_rggb", "nv12", "bayer_rggb12", "bgr8"}) {  // unknown, unknown, 16-bit, three channels
    write(mosaic(f), wrong);
    auto r = data::open_reader("euroc_asl", root_);
    ASSERT_FALSE(r.ok()) << wrong;
    EXPECT_EQ(r.error().code, "data.pixel_format") << wrong;
  }
  EXPECT_TRUE(data::read_gray(write(mosaic(f), "nv12")).empty());  // never read as plain gray
}

}  // namespace
}  // namespace mscal
