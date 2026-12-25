#pragma once

// A quick look at a picture before the search for one checkerboard (KI-51). cv::findChessboardCorners ends early only when it
// finds a complete board of the count asked for; without one it goes through all its thresholds, 56 of them, which takes seconds
// on a small computer. The look finds the pattern of squares that is really there, whatever its count, in small copies of the picture.

#include <opencv2/core.hpp>

namespace mscal::targets::detail {

struct BoardLook {
  // A complete board of the count asked for may be in the picture. False only when what is seen rules it out.
  bool possible = false;
  // Inner corners of the largest pattern seen, the smaller number first; 0 x 0: none.
  int rows = 0, cols = 0;
  // The pattern ends inside the picture on all four sides, so rows x cols is the board's own count and not what is left of it.
  bool whole = false;
};

// `gray`: the picture the board is searched in, 8-bit single channel. `rows` x `cols`: inner corners asked for, either way round.
// `border`: a board with a corner nearer than this to the picture's edge [pixels] is not complete.
BoardLook look_for_board(const cv::Mat& gray, int rows, int cols, float border);

}  // namespace mscal::targets::detail
