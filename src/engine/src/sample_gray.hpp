#pragma once

// A device's image sample as 8-bit gray (internal: OpenCV types stay out of the public headers).

#include <string>

#include <opencv2/core.hpp>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"

namespace mscal::engine {

// `stated`: the pixel format the stream states, for encoded files (raw pixels name their own). The result never
// refers to the sample's memory.
Result<cv::Mat> sample_gray(const devices::ImageSample& sample, const std::string& stated);

}  // namespace mscal::engine
