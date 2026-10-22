#pragma once

// Detection of several checkerboards of unknown size in one image, after Geiger et al.,
// "Automatic camera and range sensor calibration using a single shot", ICRA 2012
// (corner templates, orientation/sub-pixel refinement, board growing by energy).
// Re-implemented from the paper's algorithm description; no code copied.

#include <vector>

#include <opencv2/core.hpp>

namespace mscal::targets::detail {

struct Corner {
  cv::Point2d p;
  cv::Vec2d v1, v2;  // unit edge directions
  double score = 0.0;
};

// Row-major corner indices of one board (rows x cols).
struct BoardGrid {
  int rows = 0;
  int cols = 0;
  std::vector<int> idx;
  int at(int r, int c) const { return idx[static_cast<std::size_t>(r * cols + c)]; }
};

struct BoardSetParams {
  double corner_threshold = 0.01;  // minimum corner score
  double nms_threshold = 0.025;    // minimum corner likelihood
  double max_energy = -10.0;       // keep boards with energy below this
};

std::vector<Corner> find_corners(const cv::Mat& gray, const BoardSetParams& params);
std::vector<BoardGrid> grow_boards(const std::vector<Corner>& corners, const BoardSetParams& params);

}  // namespace mscal::targets::detail
