/* keypoints.h - trin 1 og 2 på processoren: FAST og oFAST-vinkel */
#pragma once

#include <stdint.h>
#include <vector>
#include <opencv2/core.hpp>

/* Trin 1: FAST-hjørner, for tæt på kanten fjernet, de MAX_KEYPOINTS stærkeste beholdt,
 * sorteret i raster-rækkefølge (y først, så x: den rækkefølge FPGA'en forventer) */
std::vector<cv::KeyPoint> find_keypoints(const cv::Mat &img);

/* Keypointets position som hele pixels (den FPGA'en får og sender tilbage) */
int keypoint_x(const cv::KeyPoint &kp);
int keypoint_y(const cv::KeyPoint &kp);

/* Trin 2: oFAST - vinkel-trin (0 .. N_ANGLE_STEPS-1) med intensity centroid */
int angle_step(const cv::Mat &img, int x, int y);

/* Pak x, y og vinkel-trin i ét 32-bit ord: [28:24] vinkel, [23:12] y, [11:0] x */
uint32_t keypoint_word(int x, int y, int step);

/* Trin 2 for alle keypoints: ét keypoint-ord pr. keypoint skrives i 'words' */
void write_keypoint_words(const cv::Mat &img, const std::vector<cv::KeyPoint> &kps, uint32_t *words);
