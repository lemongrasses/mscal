// SensorId, ImuSample, ImageRef, ImageBuffer, ImageView, CameraFrame.

#include "check_macros.hpp"

#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/image_buffer.hpp"
#include "mscal/sensors/image_ref.hpp"
#include "mscal/sensors/imu_sample.hpp"
#include "mscal/sensors/sensor_id.hpp"

#include <unordered_set>

using namespace mscal;

int main() {
  // SensorId: equality, ordering, hash, to_string.
  SensorId a{SensorKind::Camera, "cam0"};
  SensorId b{SensorKind::Camera, "cam0"};
  SensorId c{SensorKind::Imu,    "imu0"};
  MSCAL_CHECK(a == b);
  MSCAL_CHECK(a != c);
  MSCAL_CHECK_EQ(a.kind(), SensorKind::Camera);
  MSCAL_CHECK(a.id() == std::string{"cam0"});
  MSCAL_CHECK(a.to_string() == std::string{"camera:cam0"});

  std::unordered_set<SensorId> set;
  set.insert(a);
  set.insert(b);
  set.insert(c);
  MSCAL_CHECK_EQ(set.size(), static_cast<std::size_t>(2));

  // Default constructed SensorId is empty.
  SensorId empty;
  MSCAL_CHECK(empty.empty());

  // ImuSample initializes to zero everywhere.
  ImuSample s;
  MSCAL_CHECK_NEAR(s.gyro_rad_s.norm(),  0.0, 1e-12);
  MSCAL_CHECK_NEAR(s.accel_m_s2.norm(),  0.0, 1e-12);
  MSCAL_CHECK_EQ(s.t.nanoseconds(), static_cast<long long>(0));

  // ImuDataset wires sensor id and samples.
  ImuDataset ds;
  ds.sensor_id = SensorId{SensorKind::Imu, "imu0"};
  ds.samples.push_back(s);
  MSCAL_CHECK(!ds.empty());
  MSCAL_CHECK_EQ(ds.samples.size(), static_cast<std::size_t>(1));
  MSCAL_CHECK(ds.sensor_id == c);

  // ImageRef.
  ImageRef ref;
  MSCAL_CHECK(ref.empty());
  ref = ImageRef{"/tmp/img.png", ImageFormat::Png, 640, 480};
  MSCAL_CHECK(!ref.empty());
  MSCAL_CHECK_EQ(ref.format, ImageFormat::Png);
  MSCAL_CHECK(image_format_name(ImageFormat::Png) == std::string_view{"png"});

  // ImageBuffer and ImageView basics.
  ImageBuffer buf{4, 3, PixelFormat::Gray8};
  MSCAL_CHECK_EQ(buf.width(),  4);
  MSCAL_CHECK_EQ(buf.height(), 3);
  MSCAL_CHECK_EQ(buf.stride_bytes(), 4);
  MSCAL_CHECK_EQ(buf.format(), PixelFormat::Gray8);
  MSCAL_CHECK_EQ(buf.size_bytes(), static_cast<std::size_t>(12));

  buf.data()[0] = 0xAB;
  buf.data()[buf.stride_bytes() + 0] = 0xCD;

  ImageView view = buf.view();
  MSCAL_CHECK(!view.empty());
  MSCAL_CHECK_EQ(view.width(),  4);
  MSCAL_CHECK_EQ(view.height(), 3);
  MSCAL_CHECK_EQ(view.stride_bytes(), 4);
  MSCAL_CHECK_EQ(view.format(), PixelFormat::Gray8);
  MSCAL_CHECK_EQ(view.row(0)[0], static_cast<unsigned char>(0xAB));
  MSCAL_CHECK_EQ(view.row(1)[0], static_cast<unsigned char>(0xCD));

  // bytes_per_pixel matches PixelFormat.
  MSCAL_CHECK_EQ(bytes_per_pixel(PixelFormat::Gray8), 1);
  MSCAL_CHECK_EQ(bytes_per_pixel(PixelFormat::Bgr8),  3);
  MSCAL_CHECK_EQ(bytes_per_pixel(PixelFormat::Rgba8), 4);
  MSCAL_CHECK_EQ(bytes_per_pixel(PixelFormat::Unknown), 0);

  // ImageView ctor with explicit pointer + stride (e.g. non-contiguous).
  const std::uint8_t pixels[6] = {1, 2, 3, 4, 5, 6};
  ImageView raw{pixels, 3, 2, 3, PixelFormat::Gray8};
  MSCAL_CHECK_EQ(raw.row(0)[0], static_cast<unsigned char>(1));
  MSCAL_CHECK_EQ(raw.row(1)[2], static_cast<unsigned char>(6));

  // Empty ImageView.
  ImageView empty_view;
  MSCAL_CHECK(empty_view.empty());

  // CameraFrame wires the pieces.
  CameraFrame frame;
  frame.camera_id = a;
  frame.t = Timestamp::from_seconds(1.0);
  frame.image = ref;
  MSCAL_CHECK(frame.camera_id == a);
  MSCAL_CHECK_NEAR(frame.t.seconds(), 1.0, 1e-12);
  MSCAL_CHECK(frame.image.format == ImageFormat::Png);

  MSCAL_TEST_REPORT("sensors");
}
