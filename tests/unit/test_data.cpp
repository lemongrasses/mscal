// Dataset readers on small generated folders.

#include <gtest/gtest.h>

#include <fstream>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"

namespace mscal::data {
namespace {

class TempDir {
 public:
  TempDir() : path_(fs::temp_directory_path() / ("mscal_data_" + new_id("t"))) { fs::create_directories(path_); }
  ~TempDir() { fs::remove_all(path_); }
  const fs::path& path() const { return path_; }

 private:
  fs::path path_;
};

void write_text(const fs::path& p, const std::string& s) {
  fs::create_directories(p.parent_path());
  std::ofstream(p) << s;
}

TEST(KittiRaw, StreamsTimestampsAndClouds) {
  TempDir dir;
  const fs::path& d = dir.path();
  const cv::Mat img(8, 12, CV_8U, cv::Scalar(100));
  fs::create_directories(d / "image_00" / "data");
  for (int i = 0; i < 2; ++i) cv::imwrite((d / "image_00" / "data" / ("000000000" + std::to_string(i) + ".png")).string(), img);
  write_text(d / "image_00" / "timestamps.txt", "2011-09-26 15:52:40.087864320\n2011-09-26 15:52:40.295419904\n");
  // Velodyne: one binary and one ASCII scan.
  fs::create_directories(d / "velodyne_points" / "data");
  const float bin[8] = {1.f, 2.f, 3.f, 0.5f, -1.f, 0.f, 0.25f, 0.f};
  std::ofstream(d / "velodyne_points" / "data" / "0000000000.bin", std::ios::binary)
      .write(reinterpret_cast<const char*>(bin), sizeof(bin));
  write_text(d / "velodyne_points" / "data" / "0000000001.txt", "1.5 2.5 -3.5 0.1\n\n4 5 6\n");
  write_text(d / "velodyne_points" / "timestamps.txt", "2011-09-26 15:52:40.343739199\n2011-09-26 15:52:40.447523868\n");
  write_text(d / "oxts" / "data" / "0000000000.txt", "ignored\n");

  auto r = open_reader("auto", d);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  EXPECT_EQ(r.value()->reader_id(), "kitti_raw");
  const auto streams = r.value()->streams();
  ASSERT_EQ(streams.size(), 2u);  // oxts is not read
  EXPECT_EQ(streams[0].name, "image_00");
  EXPECT_EQ(streams[1].name, "velodyne_points");
  EXPECT_EQ(streams[1].kind, "lidar");

  const auto frames = r.value()->image_frames("image_00").value();
  ASSERT_EQ(frames.size(), 2u);
  // 2011-09-26 15:52:40 UTC = 1317052360 s; fractional part kept to the nanosecond.
  EXPECT_EQ(frames[0].timestamp_ns, 1317052360LL * 1000000000LL + 87864320LL);
  EXPECT_EQ(frames[1].timestamp_ns - frames[0].timestamp_ns, 207555584LL);

  const auto clouds = r.value()->cloud_frames("velodyne_points").value();
  ASSERT_EQ(clouds.size(), 2u);
  EXPECT_FALSE(r.value()->cloud_frames("image_00").ok());
  const auto c0 = read_cloud(clouds[0].path).value();
  ASSERT_EQ(c0.points.size(), 2u);
  EXPECT_FLOAT_EQ(c0.points[1][0], -1.f);
  EXPECT_FLOAT_EQ(c0.points[1][2], 0.25f);
  const auto c1 = read_cloud(clouds[1].path).value();
  ASSERT_EQ(c1.points.size(), 2u);
  EXPECT_FLOAT_EQ(c1.points[0][2], -3.5f);
  EXPECT_FLOAT_EQ(c1.points[1][3], 0.f);  // intensity absent -> 0
  // Every consumed file (incl. timestamps) is fingerprinted.
  EXPECT_EQ(r.value()->files().size(), 6u);
}

TEST(KittiRaw, TimestampCountMismatchIsAnError) {
  TempDir dir;
  fs::create_directories(dir.path() / "velodyne_points" / "data");
  write_text(dir.path() / "velodyne_points" / "data" / "0000000000.txt", "1 2 3 0\n");
  write_text(dir.path() / "velodyne_points" / "timestamps.txt", "2011-09-26 15:52:40.1\n2011-09-26 15:52:40.2\n");
  EXPECT_FALSE(open_reader("kitti_raw", dir.path()).ok());
}

}  // namespace
}  // namespace mscal::data
