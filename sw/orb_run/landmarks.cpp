/* landmarks.cpp - filtrering af matches og placering af templates */
#include "landmarks.h"
#include "config.h"
#include "keypoints.h"
#include "templates.h"

#include <algorithm>
#include <stdio.h>
#include <stdlib.h>

void check_results_match_keypoints(const std::vector<Match> &matches, const std::vector<cv::KeyPoint> &kps)
{
    int out_of_step = 0;
    for (size_t i = 0; i < matches.size() && i < kps.size(); i++)
        if (matches[i].x != keypoint_x(kps[i]) || matches[i].y != keypoint_y(kps[i]))
            out_of_step++;
    if (out_of_step > 0)
        printf("ADVARSEL: %d resultater passer ikke med deres keypoint\n", out_of_step);
}

void print_distance_summary(const std::vector<Match> &matches)
{
    int below32 = 0, below64 = 0, below128 = 0;
    for (const Match &m : matches)
    {
        if (m.distance < 32) below32++;
        if (m.distance < 64) below64++;
        if (m.distance < 128) below128++;
    }
    printf("Afstande:  <32: %d   <64: %d   <128: %d   (af %d)\n",
           below32, below64, below128, (int)matches.size());
}

/* Medianen af punkterne: x og y sorteres hver for sig, og den midterste værdi tages.
 * Et enkelt punkt langt væk flytter ikke medianen (det ville det med gennemsnittet).
 * Listen må ikke være tom. */
static cv::Point median_point(const std::vector<cv::Point> &pts)
{
    std::vector<int> xs, ys;
    for (const cv::Point &p : pts)
    {
        xs.push_back(p.x);
        ys.push_back(p.y);
    }
    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end());
    return cv::Point(xs[xs.size() / 2], ys[ys.size() / 2]);
}

/* Fjerner punkter langt fra det sted, hvor de fleste af punkterne ligger.
 * 1) Tæl hvor mange punkter der ligger i hver firkant på CELL_SIZE x CELL_SIZE.
 * 2) Find firkanten med flest punkter.
 * 3) Behold kun punkter i den firkant og dens 8 naboer (et område på 3 x 3 firkanter). */
static std::vector<cv::Point> keep_densest(const std::vector<cv::Point> &pts, int img_w, int img_h)
{
    int cols = (img_w + CELL_SIZE - 1) / CELL_SIZE; /* antal firkanter vandret, rundet op */
    int rows = (img_h + CELL_SIZE - 1) / CELL_SIZE; /* antal firkanter lodret, rundet op */
    std::vector<int> count(cols * rows, 0);         /* én tæller pr. firkant */

    /* 1) tæl */
    for (const cv::Point &p : pts)
    {
        int cx = p.x / CELL_SIZE; /* hvilken kolonne punktet ligger i */
        int cy = p.y / CELL_SIZE; /* hvilken række punktet ligger i */
        if (cx >= 0 && cx < cols && cy >= 0 && cy < rows)
            count[cy * cols + cx]++;
    }

    /* 2) find firkanten med flest */
    int best = 0;
    for (int i = 1; i < cols * rows; i++)
        if (count[i] > count[best])
            best = i;
    int best_cx = best % cols; /* kolonne */
    int best_cy = best / cols; /* række */

    /* 3) behold punkter højst 1 firkant væk fra den bedste */
    std::vector<cv::Point> kept;
    for (const cv::Point &p : pts)
    {
        int cx = p.x / CELL_SIZE;
        int cy = p.y / CELL_SIZE;
        if (abs(cx - best_cx) <= 1 && abs(cy - best_cy) <= 1)
            kept.push_back(p);
    }
    return kept;
}

/* 1) + 2): gyldige matches, grupperet pr. template */
static std::vector<std::vector<cv::Point>> group_by_template(const std::vector<Match> &matches)
{
    std::vector<std::vector<cv::Point>> points(N_TEMPLATES); /* én liste pr. template */
    int invalid = 0, first_invalid = -1;

    for (const Match &m : matches)
    {
        if (m.tmpl < 0 || m.tmpl >= N_TEMPLATES)
        {
            if (invalid++ == 0)
                first_invalid = m.tmpl;
            continue;
        }
        if (m.distance > MAX_DISTANCE)
            continue; /* for forskellig: ikke et rigtigt match */
        points[m.tmpl].push_back(cv::Point(m.x, m.y));
    }
    if (invalid > 0)
        printf("ADVARSEL: %d matches med ugyldigt template-id (fx %d). Passer bitstreamen til "
               "N_TEMPLATES = %d?\n", invalid, first_invalid, N_TEMPLATES);
    return points;
}

std::vector<Landmark> find_landmarks(const std::vector<Match> &matches, int img_w, int img_h)
{
    std::vector<std::vector<cv::Point>> points = group_by_template(matches);

    std::vector<Landmark> found;
    for (int t = 0; t < N_TEMPLATES; t++)
    {
        /* 3) */
        std::vector<cv::Point> kept = keep_densest(points[t], img_w, img_h);

        /* 4) */
        if ((int)kept.size() < MIN_MATCHES)
        {
            printf("%-18s ikke fundet (%d matches, %d efter filtrering)\n", TEMPLATES[t].name,
                   (int)points[t].size(), (int)kept.size());
            continue; /* for få matches */
        }

        Landmark lm;
        lm.id = t;
        lm.center = median_point(kept);
        lm.kept = kept;
        lm.n_matches = (int)points[t].size();
        found.push_back(lm);

        printf("%-18s %5d matches, %4d beholdt, centrum (%d, %d)\n", TEMPLATES[t].name,
               lm.n_matches, (int)kept.size(), lm.center.x, lm.center.y);
    }
    return found;
}
