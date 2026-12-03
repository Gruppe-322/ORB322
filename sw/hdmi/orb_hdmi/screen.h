// screen.h - makes the 1280 x 720 picture for the HDMI output.
//
// The 4056 x 3040 picture is scaled down to fit (960 x 720, black bars of 160
// pixels left and right). The boxes and dots are drawn AFTER scaling, so the
// lines stay sharp. The left bar shows the numbers (keypoints, matches, times).
#pragma once

#include "orb.h"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace screen {

// Lines of text for the left black bar, e.g. "Keypoints 12345".
using InfoLines = std::vector<std::string>;

// Builds the screen picture in normal memory (3 channels, B,G,R as OpenCV uses):
//   - the gray picture scaled to fit,
//   - one small yellow dot per keypoint (if 'keypoints' is not empty),
//   - one green rectangle + label around the matches of each template,
//   - the info lines in the left bar.
cv::Mat make(const cv::Mat &gray,
             const std::vector<orb::Keypoint> &keypoints,
             const std::vector<orb::Match> &matches,
             const InfoLines &info);

// Converts B,G,R (OpenCV) to G,B,R,0 (what the FPGA reads), 4 bytes per pixel.
// The result is one block of 1280 * 720 * 4 bytes: pass .data to write_frame().
cv::Mat to_gbr0(const cv::Mat &bgr);

}  // namespace screen
