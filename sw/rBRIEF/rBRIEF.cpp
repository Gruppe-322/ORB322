/*
 * oFAST.cpp - Golden model for rBRIEF-blokken (31x31-udsnit)
 *
 * Regner PRÆCIS som hardwaren:
 *   - 31x31-udsnit omkring hvert keypoint, rå pixels (ingen udglatning)
 *   - Vinkel med intensity centroid (cirkel med radius 15) -> 30 vinkel-trin
 *   - 256 tests med ORB-mønstret, drejet til vinkel-trinnet og klippet til +-15
 *
 * Kør:  .\oFAST.exe billede.png fast_keypoints.txt
 *
 * Output:
 *   golden_descriptors.txt   én linje pr. keypoint: x y vinkel-trin descriptor
 *   golden_fpga_words.txt    9 hex-ord pr. keypoint, som FPGA'en sender dem
 */

#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include <opencv2/opencv.hpp>

/* ---- Konstanter: SKAL matche orb_pkg.vhd og rbrief_pkg.vhd ------------- */
#define PATCH_SIZE     31
#define PATCH_HALF     15
#define N_ANGLE_STEPS  30
#define N_TESTS        256
#define PI_D           3.14159265358979323846

/* ORB-mønstret (bit_pattern_31_): x_a, y_a, x_b, y_b pr. test */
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

/* ---- Hjælpefunktioner: samme som i rbrief_pkg.vhd --------------------- */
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

/* ---- Trin 1: vinkel-trin med intensity centroid ----------------------- */
static int angle_step_from_centroid(const cv::Mat &img, int x, int y)
{
    long m10 = 0, m01 = 0;

    for (int dy = -PATCH_HALF; dy <= PATCH_HALF; dy++) {
        for (int dx = -PATCH_HALF; dx <= PATCH_HALF; dx++) {
            if (dx * dx + dy * dy > PATCH_HALF * PATCH_HALF)
                continue;                              /* uden for cirklen */
            int pixel = img.at<uint8_t>(y + dy, x + dx);
            m10 += dx * pixel;
            m01 += dy * pixel;
        }
    }

    double angle_deg = atan2((double)m01, (double)m10) * 180.0 / PI_D;
    if (angle_deg < 0.0)
        angle_deg += 360.0;                            /* 0 ... 360 grader */

    double step_size = 360.0 / N_ANGLE_STEPS;          /* 12 grader */
    return round_half_up(angle_deg / step_size) % N_ANGLE_STEPS;
}

/* ---- Trin 2: 256 tests -> descriptor ---------------------------------- */
static void compute_descriptor(const cv::Mat &img, int x, int y, int step,
                               uint32_t desc[8])
{
    double angle = 2.0 * PI_D * step / N_ANGLE_STEPS;
    double c = cos(angle), s = sin(angle);

    for (int w = 0; w < 8; w++)
        desc[w] = 0;

    for (int t = 0; t < N_TESTS; t++) {
        int ax = PATTERN[4*t],     ay = PATTERN[4*t + 1];
        int bx = PATTERN[4*t + 2], by = PATTERN[4*t + 3];

        /* drej og klip - præcis som rotated_index() i VHDL */
        int a_col = clamp(round_half_up(ax * c - ay * s));
        int a_row = clamp(round_half_up(ax * s + ay * c));
        int b_col = clamp(round_half_up(bx * c - by * s));
        int b_row = clamp(round_half_up(bx * s + by * c));

        int pixel_a = img.at<uint8_t>(y + a_row, x + a_col);
        int pixel_b = img.at<uint8_t>(y + b_row, x + b_col);

        if (pixel_a < pixel_b)
            desc[t / 32] |= (1u << (t % 32));          /* bit t */
    }
}

/* ---- Hovedprogram ----------------------------------------------------- */
int main(int argc, char **argv)
{
    if (argc < 3) {
        printf("Brug: %s billede.png fast_keypoints.txt\n", argv[0]);
        return 1;
    }

    cv::Mat img = cv::imread(argv[1], cv::IMREAD_GRAYSCALE);
    if (img.empty()) {
        printf("Kunne ikke læse billedet: %s\n", argv[1]);
        return 1;
    }

    /* Rå billede til DDR: én byte pr. pixel, række for række */
    FILE *f_raw = fopen("image.raw", "wb");
    for (int r = 0; r < img.rows; r++)
        fwrite(img.ptr<uint8_t>(r), 1, img.cols, f_raw);
    fclose(f_raw);
    printf("Billede: %d x %d -> image.raw (%d bytes)\n",
           img.cols, img.rows, img.cols * img.rows);

    FILE *f_kp   = fopen(argv[2], "r");
    FILE *f_list = fopen("descriptors.txt", "w");
    FILE *f_fpga = fopen("fpga_words.txt", "w");
    FILE *f_bin  = fopen("keypoints.bin", "wb");
    if (!f_kp || !f_list || !f_fpga) {
        printf("Kunne ikke åbne filerne\n");
        return 1;
    }

    int x, y, score, count = 0, skipped = 0;
    while (fscanf(f_kp, "%d %d %d", &x, &y, &score) == 3) {

        /* hele udsnittet skal ligge inde i billedet */
        if (x < PATCH_HALF || y < PATCH_HALF ||
            x + PATCH_HALF >= img.cols || y + PATCH_HALF >= img.rows) {
            skipped++;
            continue;
        }

        int      step = angle_step_from_centroid(img, x, y);
        uint32_t desc[8];
        compute_descriptor(img, x, y, step, desc);

        /* læsbar liste */
        fprintf(f_list, "%d %d %d ", x, y, step);
        for (int w = 0; w < 8; w++)
            fprintf(f_list, "%08x", desc[w]);
        fprintf(f_list, "\n");

        /* FPGA-format: keypoint-ord + 8 descriptor-ord */
        uint32_t kp_word = ((uint32_t)step << 24) | ((uint32_t)y << 12) | (uint32_t)x;
        fwrite(&kp_word, sizeof(uint32_t), 1, f_bin);
        fprintf(f_fpga, "%08x\n", kp_word);
        for (int w = 0; w < 8; w++)
            fprintf(f_fpga, "%08x\n", desc[w]);

        count++;
    }

    fclose(f_kp);
    fclose(f_bin);
    fclose(f_list);
    fclose(f_fpga);

    printf("Keypoints beregnet: %d (sprunget over: %d)\n", count, skipped);
    printf("Gemt: descriptors.txt, fpga_words.txt\n");
    return 0;
}