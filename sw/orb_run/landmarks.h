/* landmarks.h - trin 4: fra match-resultater til én position pr. fundet template */
#pragma once

#include <vector>
#include <opencv2/core.hpp>
#include "fpga.h" /* Match */

/* En fundet template: hvor i billedet den er, og hvilke matches der blev brugt */
struct Landmark
{
    int id;                      /* template-id 0-6 */
    cv::Point center;            /* median af de beholdte matches = templatens centrum i billedet */
    std::vector<cv::Point> kept; /* de matches der overlevede filtreringen */
    int n_matches;               /* antal matches før filtreringen */
};

/* Tjek at resultat i hører til keypoint i (matcheren sender x og y tilbage).
 * Skriver en advarsel, hvis nogle ikke passer. */
void check_results_match_keypoints(const std::vector<Match> &matches, const std::vector<cv::KeyPoint> &kps);

/* Hvor mange matches ligger under nogle afstande? Bruges til at vælge MAX_DISTANCE. */
void print_distance_summary(const std::vector<Match> &matches);

/* Fra alle match-resultater til én Landmark pr. fundet template:
 * 1) smid matches med for stor afstand væk (MAX_DISTANCE)
 * 2) grupper pr. template
 * 3) behold kun punkterne omkring det tætteste område (CELL_SIZE)
 * 4) kræv mindst MIN_MATCHES tilbage; centrum = median af punkterne */
std::vector<Landmark> find_landmarks(const std::vector<Match> &matches, int img_w, int img_h);
