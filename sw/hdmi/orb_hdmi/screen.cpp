// screen.cpp - see screen.h.
#include "screen.h"
#include "config.h"
#include "hdmi.h"

#include <opencv2/imgproc.hpp>   // cv::resize, cv::cvtColor, cv::rectangle, cv::putText

#include <algorithm>

namespace screen {

cv::Mat make(const cv::Mat &gray,
             const std::vector<orb::Keypoint> &keypoints,
             const std::vector<orb::Match> &matches,
             const InfoLines &info)
{
    // Black WIDTH x HEIGHT picture, 3 bytes per pixel (blue, green, red).
    cv::Mat out(hdmi::HEIGHT, hdmi::WIDTH, CV_8UC3, cv::Scalar(0, 0, 0));

    // ---- 1. The picture, scaled to fit -------------------------------------
    // Largest scale at which the whole picture fits: for 4056 x 3040 that is
    // 1080p: 1080 / 3040 = 0.3553, giving 1441 x 1080, centred with bars left and right.
    const double scale = std::min(double(hdmi::WIDTH) / gray.cols, double(hdmi::HEIGHT) / gray.rows);
    const int w = int(gray.cols * scale), h = int(gray.rows * scale);
    const int left = (hdmi::WIDTH - w) / 2, top = (hdmi::HEIGHT - h) / 2;

    // INTER_AREA: each screen pixel is the average of the picture pixels it
    // covers (about 4 x 4 here). The right method for making a picture smaller.
    cv::Mat small, small_bgr;
    cv::resize(gray, small, cv::Size(w, h), 0, 0, cv::INTER_AREA);
    cv::cvtColor(small, small_bgr, cv::COLOR_GRAY2BGR);   // gray in all 3 channels
    small_bgr.copyTo(out(cv::Rect(left, top, w, h)));

    // Picture position -> screen position (same numbers as the scaling above).
    auto to_screen = [&](int x, int y) {
        return cv::Point(left + int(x * scale), top + int(y * scale));
    };

    // ---- 2. Keypoints: one yellow pixel each -------------------------------
    const cv::Vec3b yellow(0, 255, 255);                   // (blue, green, red)
    for (const orb::Keypoint &k : keypoints) {
        cv::Point p = to_screen(k.x, k.y);
        out.at<cv::Vec3b>(p.y, p.x) = yellow;
    }

    // ---- 3. Matches: one green rectangle around each template's matches ----
    const cv::Scalar green(0, 255, 0);
    for (int t = 1; t <= cfg::N_TEMPLATES; t++) {
        bool found = false;
        cv::Point lo, hi;                                  // corners, in screen pixels
        for (const orb::Match &m : matches) {
            if (m.template_id != t) continue;
            cv::Point p = to_screen(m.x, m.y);
            if (!found) { lo = hi = p; found = true; }
            lo.x = std::min(lo.x, p.x); lo.y = std::min(lo.y, p.y);
            hi.x = std::max(hi.x, p.x); hi.y = std::max(hi.y, p.y);
        }
        if (!found) continue;
        cv::rectangle(out, lo, hi, green, 2);
        cv::putText(out, "T" + std::to_string(t), cv::Point(lo.x, std::max(lo.y - 6, 14)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, green, 2);
    }

    // ---- 4. Text in the left black bar --------------------------------------
    const cv::Scalar white(255, 255, 255);
    int y = 24;
    for (const std::string &line : info) {
        cv::putText(out, line, cv::Point(8, y), cv::FONT_HERSHEY_SIMPLEX, 0.45, white, 1);
        y += 22;
    }
    return out;
}

cv::Mat to_gbr0(const cv::Mat &bgr)
{
    cv::Mat gbr0(bgr.rows, bgr.cols, CV_8UC4, cv::Scalar(0, 0, 0, 0));   // byte 3 stays 0
    // Pairs (input channel, output channel): green 1->0, blue 0->1, red 2->2.
    const int from_to[] = { 1, 0,   0, 1,   2, 2 };
    cv::mixChannels(&bgr, 1, &gbr0, 1, from_to, 3);
    return gbr0;
}

}  // namespace screen
