/* templates.cpp - én linje pr. template
 *
 * ThatPlaceYouKnow er fjernet: den lå samme sted som borreholm (ca. 35 px fra hinanden),
 * så de to delte matches i det område mellem sig.
 *
 * Bredde- og længdegrad er fundet sådan: template-billedet søgt i Nordjyland.png
 * (cv::matchTemplate, score 0,97-0,99)
 * -> pixel i mosaikken (Nordjyland.png starter i mosaik-pixel 2540, 736)
 * -> UTM 32N via mosaikkens source_transform (simulated_camera_metadata.json) -> lat/lon.
 *
 * Farverne er lyse, så de kan ses på det mørke kort.
 */
#include "templates.h"

const TemplateInfo TEMPLATES[N_TEMPLATES] = {
    /* navn          bredde højde  bredde     længde     farve (B, G, R)                    pixel i Nordjyland.png */
    {"borreholm",    316, 237, 56.985924,  9.257693, cv::Scalar(0, 255, 0)},     /* grøn      (852,5 / 1732,0) */
    {"dory",         355, 266, 56.825818,  9.017177, cv::Scalar(80, 80, 255)},   /* lys rød   (424,0 / 2255,5) */
    {"hals",         308, 231, 56.980815, 10.314718, cv::Scalar(180, 105, 255)}, /* pink      (2736,5 / 1727,0) */
    {"Kridt",        167, 167, 57.048151,  9.988544, cv::Scalar(0, 255, 255)},   /* gul       (2152,0 / 1517,0) */
    {"livoe",        315, 236, 56.883672,  9.107858, cv::Scalar(255, 0, 255)},   /* magenta   (586,0 / 2066,5) */
    {"lundoe",       316, 237, 56.643910,  9.149709, cv::Scalar(255, 255, 0)},   /* cyan      (662,5 / 2849,0) */
    {"testcenter",   301, 226, 57.063792,  8.885147, cv::Scalar(0, 128, 255)},   /* orange    (189,0 / 1478,5) */
};
