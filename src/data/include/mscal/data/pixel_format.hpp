#pragma once

// Pixel formats of recorded images, and the one way to read an image file of a dataset.
//
// A camera stream keeps the pixels as the sensor delivered them; a raw Bayer mosaic or a 10 / 12-bit image is
// stored unchanged in a one-channel PNG. Such a file looks like an ordinary gray image, so what its values mean is
// stated beside it: `pixel_format` in the stream's sensor.yaml (mav0/<stream>/sensor.yaml). Conversion happens when
// an image is read (preview, detection), never at capture. Every reader of dataset images uses read_gray / read_bgr
// below (checked by the test image_reads); a plain cv::imread of a mosaic would silently detect corners on it.
//
// Names (ROS sensor_msgs spelling): mono8, mono10, mono12, mono16, bgr8, rgb8 and bayer_<p>8 / 10 / 12 / 16 with
// <p> = rggb, bggr, gbrg, grbg (the first two pixels of row 0, then of row 1). 10 and 12-bit values sit in the low
// bits of 16-bit pixels (the value the sensor gave, not scaled); mono16 / bayer_*16 use the full 16-bit range.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "mscal/core/result.hpp"

namespace mscal::data {

struct PixelFormat {
  std::string name;
  std::string bayer;  // "rggb" | "bggr" | "gbrg" | "grbg"; empty: not a mosaic
  int bits = 8;       // significant bits per value
  int channels = 1;   // of the stored file (a mosaic has one)
  int bytes_per_value() const { return bits > 8 ? 2 : 1; }
  // Stored as it would be read by an ordinary image reader (no conversion needed): mono8, mono16, bgr8, rgb8.
  bool plain() const { return bayer.empty() && (bits == 8 || bits == 16); }
};

// nullopt for a name not listed above.
std::optional<PixelFormat> parse_pixel_format(const std::string& name);

// `pixel_format` of the stream an image file belongs to (<stream>/data/<file> -> <stream>/sensor.yaml); "" when
// the file is not in such a layout or the stream does not state one.
std::string stated_pixel_format(const std::filesystem::path& image);

// The image as 8-bit gray / BGR, converted from its stream's pixel format (bilinear demosaic, value range scaled to
// 8 bit). Empty when the file cannot be read, the stated format is unknown, or the file does not match it (a colour
// PNG in a Bayer stream). Files of streams without a stated format, and plain ones, are read exactly as
// cv::imread(IMREAD_GRAYSCALE / IMREAD_COLOR) reads them.
cv::Mat read_gray(const std::filesystem::path& image);
cv::Mat read_bgr(const std::filesystem::path& image);
// read_gray for an image file held in memory, of a stream that states `stated` ("" = none).
cv::Mat decode_gray(const std::vector<std::uint8_t>& file, const std::string& stated);
// The same conversion on pixels in memory (one channel for mono and mosaics).
cv::Mat to_gray(const cv::Mat& stored, const PixelFormat& format);
cv::Mat to_bgr(const cv::Mat& stored, const PixelFormat& format);

// A camera SDK's pixel format (GenICam PFNC names and the older GigE Vision ones: "BayerBG8", "Mono12", "Mono12p",
// "BayerRG12Packed") and how it is recorded without losing anything.
struct SensorFormat {
  enum class Packing { None, Lsb, GigEVision };  // None: 8-bit, or 16-bit containers
  PixelFormat recorded;
  Packing packing = Packing::None;
};
// nullopt for formats that are not mono or Bayer (RGB, YUV, ...): those are converted to bgr8 by the adapter.
std::optional<SensorFormat> sensor_format(const std::string& device_name);
// Unpacks `count` contiguous 10 / 12-bit values to 16-bit (low bits). Error when `bytes` is too short.
Result<std::vector<std::uint16_t>> unpack_values(const std::uint8_t* data, std::size_t bytes, std::size_t count, const SensorFormat& format);

}  // namespace mscal::data
