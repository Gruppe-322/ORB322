/* draw.h - billede med én farvet boks pr. fundet template */
#pragma once

#include <vector>
#include <opencv2/core.hpp>
#include "landmarks.h"

/* Tegner boks, navn og de brugte matches for hver landmark på gråtonebilledet 'img'
 * og gemmer det i halv størrelse i 'path' */
void draw_matches(const cv::Mat &img, const std::vector<Landmark> &landmarks, const char *path);
