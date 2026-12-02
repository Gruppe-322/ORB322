/*
 * template_gen.cpp - Laver .mem-filer med template-descriptors til matcheren
 *
 * For hvert template-billede:
 *   FAST -> de 1024 stærkeste keypoints -> oFAST (vinkel) -> rBRIEF (256 bit)
 * Præcis samme regler som scenen (FPGA'en og golden-modellen):
 *   31x31-udsnit, rå pixels, 30 vinkel-trin, klipning til +-15.
 *
 * Kør:  .\template_gen.exe cola.png pepsi.png fanta.png sprite.png
 *
 * Output pr. billede (f.eks. cola.png):
 *   cola.mem      1024 linjer, én descriptor pr. linje (64 hex-tegn = 256 bit,
 *                 bit 255 længst til venstre, bit 0 længst til højre)
 *   cola_kp.txt   første linje: bredde højde
 *                 derefter 1024 linjer: x y vinkel-trin  (samme rækkefølge som .mem)
 */

#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <string>
#include <vector>
#include <algorithm>
#include <opencv2/opencv.hpp>

/* ---- Skal passe med hardwaren --------------------------------------- */
#define N_TEMPLATE_DESC  1024      /* descriptors pr. template          */
#define PATCH_HALF       15
#define N_ANGLE_STEPS    30
#define N_TESTS          256
#define BORDER           31
#define PI_D             3.14159265358979323846

/* FAST-tærskel: starter her og sænkes, hvis der er for få keypoints */
#define FAST_THRESHOLD_START  30
#define FAST_THRESHOLD_MIN    5

/* ORB-mønstret (samme som rbrief_pkg.vhd) */
static const int PATTERN[N_TESTS * 4] = {
      8,  -3,   9,   5,   4,   2,   7, -12, -11,   9,  -8,   2,   7, -12,  12, -13,
      2, -13,   2,  12,   1,  -7,   1,   6,  -2, -10,  -2,  -4, -13, -13, -11,  -8,
    -13,  -3, -12,  -9,  10,   4,  11,   9, -13,  -8,  -8,  -9, -11,   7,  -9,  12,
      7,   7,  12,   6,  -4,  -5,  -3,   0, -13,   2, -12,  -3,  -9,   0,  -7,   5,
     12,  -6,  12,  -1,  -3,   6,  -2,  12,  -6, -13,  -4,  -8,  11, -13,  12,  -8,
      4,   7,   5,   1,   5,  -3,  10,  -3,   3,  -7,   6,  12,  -8,  -7,  -6,  -2,
     -2,  11,  -1, -10, -13,  12,  -8,  10,  -7,   3,  -5,  -3,  -4,   2,  -3,   7,
    -10, -12,  -6,  11,   5, -12,   6,  -7,   5,  -6,   7,  -1,   1,   0,   4,  -5,
      9,  11,  11, -13,   4,   7,   4,  12,   2,  -1,   4,   4,  -4, -12,  -2,   7,
     -8,  -5,  -7, -10,   4,  11,   9,  12,   0,  -8,   1, -13, -13,  -2,  -8,   2,
     -3,  -2,  -2,   3,  -6,   9,  -4,  -9,   8,  12,  10,   7,   0,   9,   1,   3,
      7,  -5,  11, -10, -13,  -6, -11,   0,  10,   7,  12,   1,  -6,  -3,  -6,  12,
     10,  -9,  12,  -4, -13,   8,  -8, -12, -13,   0,  -8,  -4,   3,   3,   7,   8,
      5,   7,  10,  -7,  -1,   7,   1, -12,   3, -10,   5,   6,   2,  -4,   3, -10,
    -13,   0, -13,   5, -13,  -7, -12,  12, -13,   3, -11,   8,  -7,  12,  -4,   7,
      6, -10,  12,   8,  -9,  -1,  -7,  -6,  -2,  -5,   0,  12, -12,   5,  -7,   5,
      3, -10,   8, -13,  -7,  -7,  -4,   5,  -3,  -2,  -1,  -7,   2,   9,   5, -11,
    -11, -13,  -5, -13,  -1,   6,   0,  -1,   5,  -3,   5,   2,  -4, -13,  -4,  12,
     -9,  -6,  -9,   6, -12, -10,  -8,  -4,  10,   2,  12,  -3,   7,  12,  12,  12,
     -7, -13,  -6,   5,  -4,   9,  -3,   4,   7,  -1,  12,   2,  -7,   6,  -5,   1,
    -13,  11, -12,   5,  -3,   7,  -2,  -6,   7,  -8,  12,  -7, -13,  -7, -11, -12,
      1,  -3,  12,  12,   2,  -6,   3,   0,  -4,   3,  -2, -13,  -1, -13,   1,   9,
      7,   1,   8,  -6,   1,  -1,   3,  12,   9,   1,  12,   6,  -1,  -9,  -1,   3,
    -13, -13, -10,   5,   7,   7,  10,  12,  12,  -5,  12,   9,   6,   3,   7,  11,
      5, -13,   6,  10,   2, -12,   2,   3,   3,   8,   4,  -6,   2,   6,  12, -13,
      9, -12,  10,   3,  -8,   4,  -7,   9, -11,  12,  -4,  -6,   1,  12,   2,  -8,
      6,  -9,   7,  -4,   2,   3,   3,  -2,   6,   3,  11,   0,   3,  -3,   8,  -8,
      7,   8,   9,   3, -11,  -5,  -6,  -4, -10,  11,  -5,  10,  -5,  -8,  -3,  12,
    -10,   5,  -9,   0,   8,  -1,  12,  -6,   4,  -6,   6, -11, -10,  12,  -8,   7,
      4,  -2,   6,   7,  -2,   0,  -2,  12,  -5,  -8,  -5,   2,   7,  -6,  10,  12,
     -9, -13,  -8,  -8,  -5, -13,  -5,  -2,   8,  -8,   9, -13,  -9, -11,  -9,   0,
      1,  -8,   1,  -2,   7,  -4,   9,   1,  -2,   1,  -1,  -4,  11,  -6,  12, -11,
    -12,  -9,  -6,   4,   3,   7,   7,  12,   5,   5,  10,   8,   0,  -4,   2,   8,
     -9,  12,  -5, -13,   0,   7,   2,  12,  -1,   2,   1,   7,   5,  11,   7,  -9,
      3,   5,   6,  -8, -13,  -4,  -8,   9,  -5,   9,  -3,  -3,  -4,  -7,  -3, -12,
      6,   5,   8,   0,  -7,   6,  -6,  12, -13,   6,  -5,  -2,   1, -10,   3,  10,
      4,   1,   8,  -4,  -2,  -2,   2, -13,   2, -12,  12,  12,  -2, -13,   0,  -6,
      4,   1,   9,   3,  -6, -10,  -3,  -5,  -3, -13,  -1,   1,   7,   5,  12, -11,
      4,  -2,   5,  -7, -13,   9,  -9,  -5,   7,   1,   8,   6,   7,  -8,   7,   6,
     -7,  -4,  -7,   1,  -8,  11,  -7,  -8, -13,   6, -12,  -8,   2,   4,   3,   9,
     10,  -5,  12,   3,  -6,  -5,  -6,   7,   8,  -3,   9,  -8,   2, -12,   2,   8,
    -11,  -2, -10,   3, -12, -13,  -7,  -9, -11,   0, -10,  -5,   5,  -3,  11,   8,
     -2, -13,  -1,  12,  -1,  -8,   0,   9, -13, -11, -12,  -5, -10,  -2, -10,  11,
     -3,   9,  -2, -13,   2,  -3,   3,   2,  -9, -13,  -4,   0,  -4,   6,  -3, -10,
     -4,  12,  -2,  -7,  -6, -11,  -4,   9,   6,  -3,   6,  11, -13,  11,  -5,   5,
     11,  11,  12,   6,   7,  -5,  12,  -2,  -1,  12,   0,   7,  -4,  -8,  -3,  -2,
     -7,   1,  -6,   7, -13, -12,  -8, -13,  -7,  -2,  -6,  -8,  -8,   5,  -6,  -9,
     -5,  -1,  -4,   5, -13,   7,  -8,  10,   1,   5,   5, -13,   1,   0,  10, -13,
      9,  12,  10,  -1,   5,  -8,  10,  -9,  -1,  11,   1, -13,  -9,  -3,  -6,   2,
     -1, -10,   1,  12, -13,   1,  -8, -10,   8, -11,  10,  -6,   2, -13,   3,  -6,
      7, -13,  12,  -9, -10, -10,  -5,  -7, -10,  -8,  -8, -13,   4,  -6,   8,   5,
      3,  12,   8, -13,  -4,   2,  -3,  -3,   5, -13,  10, -12,   4, -13,   5,  -1,
     -9,   9,  -4,   3,   0,   3,   3,  -9, -12,   1,  -6,   1,   3,   2,   4,  -8,
    -10, -10, -10,   9,   8, -13,  12,  12,  -8, -12,  -6,  -5,   2,   2,   3,   7,
     10,   6,  11,  -8,   6,   8,   8, -12,  -7,  10,  -6,   5,  -3,  -9,  -3,   9,
     -1, -13,  -1,   5,  -3,  -7,  -3,   4,  -8,  -2,  -8,   3,   4,   2,  12,  12,
      2,  -5,   3,  11,   6,  -9,  11, -13,   3,  -1,   7,  12,  11,  -1,  12,   4,
     -3,   0,  -3,   6,   4, -11,   4,  12,   2,  -4,   2,   1, -10,  -6,  -8,   1,
    -13,   7, -11,   1, -13,  12, -11, -13,   6,   0,  11, -13,   0,  -1,   1,   4,
    -13,   3,  -9,  -2,  -9,   8,  -6,  -3, -13,  -6,  -8,  -2,   5,  -9,   8,  10,
      2,   7,   3,  -9,  -1,  -6,  -1,  -1,   9,   5,  11,  -2,  11,  -3,  12,  -8,
      3,   0,   3,   5,  -1,   4,   0,  10,   3,  -6,   4,   5, -13,   0, -10,   5,
      5,   8,  12,  11,   8,   9,   9,  -6,   7,  -4,   8, -12, -10,   4, -10,   9,
      7,   3,  12,   4,   9,  -7,  10,  -2,   7,   0,  12,  -2,  -1,  -6,   0, -11,
};

static int round_half_up(double v)
{
    return (int)floor(v + 0.5 + 1e-9);
}

static int clamp(int v)
{
    if (v >  PATCH_HALF) return  PATCH_HALF;
    if (v < -PATCH_HALF) return -PATCH_HALF;
    return v;
}

/* oFAST: vinkel-trin med intensity centroid */
static int angle_step(const cv::Mat &img, int x, int y)
{
    long m10 = 0, m01 = 0;
    for (int dy = -PATCH_HALF; dy <= PATCH_HALF; dy++) {
        for (int dx = -PATCH_HALF; dx <= PATCH_HALF; dx++) {
            if (dx * dx + dy * dy > PATCH_HALF * PATCH_HALF)
                continue;
            int pixel = img.at<uint8_t>(y + dy, x + dx);
            m10 += dx * pixel;
            m01 += dy * pixel;
        }
    }
    double angle_deg = atan2((double)m01, (double)m10) * 180.0 / PI_D;
    if (angle_deg < 0.0)
        angle_deg += 360.0;
    return round_half_up(angle_deg / (360.0 / N_ANGLE_STEPS)) % N_ANGLE_STEPS;
}

/* rBRIEF: 256 tests -> 8 ord (ord 0 = bit 0-31) */
static void descriptor(const cv::Mat &img, int x, int y, int step, uint32_t desc[8])
{
    double angle = 2.0 * PI_D * step / N_ANGLE_STEPS;
    double c = cos(angle), s = sin(angle);
    for (int w = 0; w < 8; w++)
        desc[w] = 0;

    for (int t = 0; t < N_TESTS; t++) {
        int ax = PATTERN[4*t],     ay = PATTERN[4*t + 1];
        int bx = PATTERN[4*t + 2], by = PATTERN[4*t + 3];
        int a_col = clamp(round_half_up(ax * c - ay * s));
        int a_row = clamp(round_half_up(ax * s + ay * c));
        int b_col = clamp(round_half_up(bx * c - by * s));
        int b_row = clamp(round_half_up(bx * s + by * c));
        int pixel_a = img.at<uint8_t>(y + a_row, x + a_col);
        int pixel_b = img.at<uint8_t>(y + b_row, x + b_col);
        if (pixel_a < pixel_b)
            desc[t / 32] |= (1u << (t % 32));
    }
}

/* FAST: find keypoints, sænk tærsklen indtil der er nok */
static std::vector<cv::KeyPoint> find_keypoints(const cv::Mat &img, int *used_threshold)
{
    std::vector<cv::KeyPoint> kps;
    int thr = FAST_THRESHOLD_START;
    while (true) {
        kps.clear();
        cv::FAST(img, kps, thr, true, cv::FastFeatureDetector::TYPE_9_16);
        cv::KeyPointsFilter::runByImageBorder(kps, img.size(), BORDER);
        if ((int)kps.size() >= N_TEMPLATE_DESC || thr <= FAST_THRESHOLD_MIN)
            break;
        thr -= 5;
    }
    *used_threshold = thr;

    /* behold præcis de 1024 stærkeste */
    std::stable_sort(kps.begin(), kps.end(),
                     [](const cv::KeyPoint &a, const cv::KeyPoint &b) {
                         return a.response > b.response;
                     });
    if ((int)kps.size() > N_TEMPLATE_DESC)
        kps.resize(N_TEMPLATE_DESC);
    return kps;
}

/* Filnavn uden mappe og endelse: "C:/x/cola.png" -> "cola" */
static std::string base_name(const std::string &path)
{
    size_t slash = path.find_last_of("/\\");
    std::string name = (slash == std::string::npos) ? path : path.substr(slash + 1);
    size_t dot = name.find_last_of('.');
    return (dot == std::string::npos) ? name : name.substr(0, dot);
}

static int make_template(const char *path)
{
    cv::Mat img = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (img.empty()) {
        printf("Kunne ikke læse %s\n", path);
        return 1;
    }

    int thr;
    std::vector<cv::KeyPoint> kps = find_keypoints(img, &thr);
    int found = (int)kps.size();
    if (found == 0) {
        printf("%s: ingen keypoints fundet - billedet er for lille eller ensfarvet\n", path);
        return 1;
    }

    std::string name = base_name(path);
    FILE *f_mem = fopen((name + ".mem").c_str(), "w");
    FILE *f_kp  = fopen((name + "_kp.txt").c_str(), "w");
    fprintf(f_kp, "%d %d\n", img.cols, img.rows);

    /* Altid 1024 linjer. Er der færre keypoints, gentages de forfra,
     * så matcheren aldrig ser "falske" descriptors.                        */
    for (int i = 0; i < N_TEMPLATE_DESC; i++) {
        const cv::KeyPoint &kp = kps[i % found];
        int x = (int)lroundf(kp.pt.x);
        int y = (int)lroundf(kp.pt.y);
        int step = angle_step(img, x, y);

        uint32_t desc[8];
        descriptor(img, x, y, step, desc);

        for (int w = 7; w >= 0; w--)           /* bit 255 først, bit 0 sidst */
            fprintf(f_mem, "%08x", desc[w]);
        fprintf(f_mem, "\n");
        fprintf(f_kp, "%d %d %d\n", x, y, step);
    }
    fclose(f_mem);
    fclose(f_kp);

    printf("%-20s %4d x %-4d  FAST-tærskel %2d  keypoints %4d%s  -> %s.mem\n",
           path, img.cols, img.rows, thr, found,
           found < N_TEMPLATE_DESC ? " (gentaget)" : "", name.c_str());
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        printf("Brug: %s billede1.png [billede2.png ...]\n", argv[0]);
        return 1;
    }
    int errors = 0;
    for (int i = 1; i < argc; i++)
        errors += make_template(argv[i]);
    return errors ? 1 : 0;
}