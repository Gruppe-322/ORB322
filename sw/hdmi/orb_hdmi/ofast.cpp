// ofast.cpp - processor side of ORB: FAST corners and the oFAST angle, and
// decoding of match words. Taken from the working board program
// sw/orb_run (orb_run). No FPGA access here, so it also runs on a PC.
#include "orb.h"
#include "config.h"

#include <opencv2/features2d.hpp>   // cv::FAST

#include <algorithm>
#include <cmath>

namespace orb {

// =============================================================================
// Processor side
// =============================================================================

namespace {

// Rounds .5 up, with a tiny margin against floating-point noise.
// Must stay like this: the FPGA ROM and the golden model round the same way.
int round_half_up(double v) { return int(std::floor(v + 0.5 + 1e-9)); }

}  // namespace

int angle_step(const cv::Mat &gray, int x, int y)
{
    // Intensity centroid: sum of (offset * brightness) over a circle with
    // radius PATCH_HALF around the keypoint. The direction from the keypoint
    // to the centroid is the keypoint's angle.
    const int r = cfg::PATCH_HALF;
    long m10 = 0, m01 = 0;
    for (int dy = -r; dy <= r; dy++) {
        const uint8_t *row = gray.ptr<uint8_t>(y + dy);
        for (int dx = -r; dx <= r; dx++) {
            if (dx * dx + dy * dy > r * r) continue;   // outside the circle
            int pixel = row[x + dx];
            m10 += dx * pixel;
            m01 += dy * pixel;
        }
    }
    double angle_deg = std::atan2(double(m01), double(m10)) * 180.0 / 3.14159265358979323846;
    if (angle_deg < 0.0) angle_deg += 360.0;                 // 0-360, y points down
    return round_half_up(angle_deg / (360.0 / cfg::N_ANGLE_STEPS)) % cfg::N_ANGLE_STEPS;
}

std::vector<Keypoint> detect_keypoints(const cv::Mat &gray)
{
    // 1. FAST-9: a pixel is a corner if 9 neighbouring pixels in a row on a
    //    16-pixel circle are all brighter or all darker than it by THRESHOLD.
    //    Non-maximum suppression (true) keeps only the strongest corner in each spot.
    std::vector<cv::KeyPoint> found;
    cv::FAST(gray, found, cfg::FAST_THRESHOLD, true, cv::FastFeatureDetector::TYPE_9_16);

    // 2. Drop keypoints too close to the edge (the 31 x 31 patch must fit).
    const int b = cfg::BORDER;
    std::vector<cv::KeyPoint> inside;
    inside.reserve(found.size());
    for (const cv::KeyPoint &k : found)
        if (k.pt.x >= b && k.pt.y >= b && k.pt.x < gray.cols - b && k.pt.y < gray.rows - b)
            inside.push_back(k);

    // 3. Keep the MAX_KEYPOINTS strongest ('response' is the FAST score).
    if (int(inside.size()) > cfg::MAX_KEYPOINTS) {
        std::stable_sort(inside.begin(), inside.end(),
                         [](const cv::KeyPoint &a, const cv::KeyPoint &c) { return a.response > c.response; });
        inside.resize(cfg::MAX_KEYPOINTS);
    }

    // 4. Our own keypoints with the oFAST angle.
    std::vector<Keypoint> kps;
    kps.reserve(inside.size());
    for (const cv::KeyPoint &k : inside) {
        Keypoint kp;
        kp.x = int(std::lround(k.pt.x));
        kp.y = int(std::lround(k.pt.y));
        kp.angle_step = angle_step(gray, kp.x, kp.y);
        kps.push_back(kp);
    }

    // 5. Raster order: y first, then x (the order the FPGA reads the picture in).
    std::sort(kps.begin(), kps.end(), [](const Keypoint &a, const Keypoint &c) {
        return a.y != c.y ? a.y < c.y : a.x < c.x;
    });
    return kps;
}

Match decode_match(uint32_t word)
{
    // Takes 'bits' bits starting at bit 'shift'.
    auto field = [word](int shift, int bits) { return int((word >> shift) & ((1u << bits) - 1u)); };
    Match m;
    m.x = field(cfg::MATCH_X_SHIFT, cfg::MATCH_X_BITS);
    m.y = field(cfg::MATCH_Y_SHIFT, cfg::MATCH_Y_BITS);
    m.template_id = field(cfg::MATCH_T_SHIFT, cfg::MATCH_T_BITS);
    return m;
}

}  // namespace orb
