// frame_capture.hpp — PNG capture of a rendered GUI frame (M6j7).
//
// Used by the --screenshot smoke argument for Xvfb visual inspection. The
// caller supplies raw RGB pixels read back from OpenGL (bottom-up row order,
// as produced by glReadPixels); this helper flips and encodes them.

#pragma once

#include <string>

namespace mscal::gui::workbench {

/// Write a bottom-up RGB8 pixel buffer (width*height*3 bytes) as a PNG.
/// Returns false when the buffer is invalid or the file cannot be written.
bool save_rgb_frame_png(const std::string& path, int width, int height,
                        const unsigned char* rgb_bottom_up);

}  // namespace mscal::gui::workbench
