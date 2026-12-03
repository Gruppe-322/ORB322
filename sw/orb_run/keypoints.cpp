/* keypoints.cpp - FAST og oFAST. Ingen FPGA her, så det kan også køre på en PC. */
#include "keypoints.h"
#include "config.h"

#include <algorithm>
#include <math.h>
#include <opencv2/features2d.hpp>

static int round_half_up(double v) /* runder tal */
{
    return (int)floor(v + 0.5);
}

int keypoint_x(const cv::KeyPoint &kp) { return (int)lroundf(kp.pt.x); }
int keypoint_y(const cv::KeyPoint &kp) { return (int)lroundf(kp.pt.y); }

/* Raster-rækkefølge: y først */
static bool raster_order(const cv::KeyPoint &a, const cv::KeyPoint &b)
{
    int ay = keypoint_y(a), by = keypoint_y(b);
    if (ay != by)
        return ay < by;
    return keypoint_x(a) < keypoint_x(b);
}

std::vector<cv::KeyPoint> find_keypoints(const cv::Mat &img)
{
    std::vector<cv::KeyPoint> kps; /* opretter en liste til keypoints */
    /* OpenCV's FAST: gråtonebillede, liste, keypoint-threshold, true = nms 3x3 */
    cv::FAST(img, kps, FAST_THRESHOLD, true, cv::FastFeatureDetector::TYPE_9_16);
    cv::KeyPointsFilter::runByImageBorder(kps, img.size(), BORDER); /* fjern dem tættere end BORDER på kanten */

    if ((int)kps.size() > MAX_KEYPOINTS) /* for mange: behold kun de bedste */
    {
        /* stable = samme score beholder deres plads ved sortering */
        std::stable_sort(kps.begin(), kps.end(),
                         [](const cv::KeyPoint &a, const cv::KeyPoint &b) {
                             return a.response > b.response;
                         });
        kps.resize(MAX_KEYPOINTS);
    }
    std::sort(kps.begin(), kps.end(), raster_order);
    return kps;
}

int angle_step(const cv::Mat &img, int x, int y)
{
    long m10 = 0, m01 = 0;
    for (int dy = -PATCH_HALF; dy <= PATCH_HALF; dy++) /* fra -15 til 15 i y-retning */
    {
        for (int dx = -PATCH_HALF; dx <= PATCH_HALF; dx++) /* fra -15 til 15 i x-retning */
        {
            if (dx * dx + dy * dy > PATCH_HALF * PATCH_HALF)
                continue; /* uden for cirklen */
            int pixel = img.at<uint8_t>(y + dy, x + dx);
            m10 += dx * pixel;
            m01 += dy * pixel;
        }
    }
    double angle_deg = atan2((double)m01, (double)m10) * 180.0 / M_PI; /* udregner vinkel */
    if (angle_deg < 0.0)
        angle_deg += 360.0;
    return round_half_up(angle_deg / (360.0 / N_ANGLE_STEPS)) % N_ANGLE_STEPS; /* returnerer vinkel-trin */
}

uint32_t keypoint_word(int x, int y, int step)
{
    return ((uint32_t)step << 24) | ((uint32_t)y << 12) | (uint32_t)x;
}

void write_keypoint_words(const cv::Mat &img, const std::vector<cv::KeyPoint> &kps, uint32_t *words)
{
    for (size_t i = 0; i < kps.size(); i++)
    {
        int x = keypoint_x(kps[i]);
        int y = keypoint_y(kps[i]);
        words[i] = keypoint_word(x, y, angle_step(img, x, y));
    }
}
