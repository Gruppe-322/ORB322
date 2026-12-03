/* templates.h - de templates FPGA'en matcher mod */
#pragma once

#include <opencv2/core.hpp>

/* Samme rækkefølge som ROM'erne i feature_matching_top.vhd: template-id = indeks i TEMPLATES */
#define N_TEMPLATES 7

struct TemplateInfo
{
    const char *name;
    int width, height; /* størrelse af template-billedet ROM'en er lavet fra [pixels]; boksen tegnes i den */
    double lat, lon;   /* centrum [grader, WGS84]. NAN = ukendt: bruges ikke til attitude (men tegnes) */
    cv::Scalar color;  /* farve på boks og prikker (OpenCV-rækkefølge: B, G, R) */
};

extern const TemplateInfo TEMPLATES[N_TEMPLATES];
