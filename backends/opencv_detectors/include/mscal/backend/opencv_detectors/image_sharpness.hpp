// image_sharpness — optional dataset preflight sharpness metric (M7b).
//
// Variance-of-Laplacian focus measure: the image is loaded as 8-bit
// grayscale, filtered with a 3x3 Laplacian (CV_64F), and the variance of the
// response is returned. Higher values indicate sharper images. The score is
// unit-free and comparable only within one dataset; no absolute threshold is
// applied anywhere (diagnostic use only).

#pragma once

#include <filesystem>

#include "mscal/core/expected.hpp"

namespace mscal::backend::opencv_detectors {

/// Returns the variance-of-Laplacian sharpness score for the image at path,
/// or an error status when the file is missing or cannot be decoded.
::mscal::Expected<double> compute_image_sharpness(
    const std::filesystem::path& image_path);

}  // namespace mscal::backend::opencv_detectors
