/*
 * orb_run - hele ORB-kæden på ZedBoard'et, fra billede til attitude.
 *
 * Kompilér:  make            (eller se Makefile for g++-kommandoen)
 * Kør:       sudo ./orb_run billede.png [bredde længde [højde_m]]
 *            Uden position bruges SAT_POS_LA/LO og SAT_ALTITUDE_M fra config.h (Nordjyland.png).
 *            Eksempel, 15-graders billedet:  sudo ./orb_run billede_15.png 55.721586 9.922478
 *
 * Trin:                                                         Fil
 *   1  FAST - find keypoints                       (processor)  keypoints.cpp
 *   2  oFAST - vinkel pr. keypoint, ord i DDR      (processor)  keypoints.cpp
 *   3  rBRIEF + matching                           (FPGA)       fpga.cpp
 *   4  læs resultater, find hver template          (processor)  landmarks.cpp, draw.cpp
 *   5  attitude (TRIAD + RANSAC)                   (processor)  attitude.cpp
 */
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "config.h"
#include "fpga.h"
#include "keypoints.h"
#include "landmarks.h"
#include "draw.h"
#include "attitude.h"

static double now_ms(void) /* nuværende tidspunkt (bruges til tidtagning) */
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

/* Læs et tal fra kommandolinjen. Returnerer false hvis teksten ikke er et helt tal/decimaltal. */
static bool parse_number(const char *text, double &value)
{
    char *end = NULL;
    value = strtod(text, &end);
    return end != text && *end == '\0';
}

/* Det der står på kommandolinjen */
struct Options
{
    const char *image_path;
    double sat_lat, sat_lon, sat_alt; /* satellittens fodpunkt og højde */
    bool position_given;              /* true = fra kommandolinjen, false = fra config.h */
};

/* Returnerer false (og skriver hvorfor), hvis kommandolinjen er forkert */
static bool parse_args(int argc, char **argv, Options &opt)
{
    if (argc != 2 && argc != 4 && argc != 5) /* billede, evt. + bredde længde, evt. + højde */
    {
        printf("Brug: %s billede.png [bredde længde [højde_m]]\n", argv[0]);
        printf("  bredde/længde: satellittens fodpunkt i grader (WGS84), fx 55.721586 9.922478\n");
        printf("  højde_m:       højde over jorden i meter (standard %.0f)\n", SAT_ALTITUDE_M);
        printf("  Uden position bruges %.6f %.6f (Nordjyland.png)\n", SAT_POS_LA, SAT_POS_LO);
        return false;
    }

    opt.image_path = argv[1];
    opt.sat_lat = SAT_POS_LA;
    opt.sat_lon = SAT_POS_LO;
    opt.sat_alt = SAT_ALTITUDE_M;
    opt.position_given = argc >= 4;

    if (argc >= 4)
    {
        if (!parse_number(argv[2], opt.sat_lat) || !parse_number(argv[3], opt.sat_lon) ||
            opt.sat_lat < -90.0 || opt.sat_lat > 90.0 || opt.sat_lon < -180.0 || opt.sat_lon > 180.0)
        {
            printf("Ugyldig position: '%s' '%s' (bredde -90..90, længde -180..180, punktum som decimaltegn)\n",
                   argv[2], argv[3]);
            return false;
        }
    }
    if (argc == 5)
    {
        if (!parse_number(argv[4], opt.sat_alt) || opt.sat_alt <= 0.0)
        {
            printf("Ugyldig højde: '%s' (meter, større end 0)\n", argv[4]);
            return false;
        }
    }
    return true;
}

/* Indlæs billedet som gråtoner og tjek at det har den størrelse FPGA'en er bygget til */
static bool load_image(const char *path, cv::Mat &img)
{
    img = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (img.empty())
    {
        printf("Kunne ikke læse billedet: %s\n", path);
        return false;
    }
    if (img.cols != IMG_WIDTH || img.rows != IMG_HEIGHT)
    {
        printf("Billedet skal være %d x %d, men er %d x %d\n",
               IMG_WIDTH, IMG_HEIGHT, img.cols, img.rows);
        return false;
    }
    return true;
}

/* Sløring til rBRIEF, præcis som OpenCV's ORB gør: 7 x 7 Gauss, sigma 2.
 * Template-ROM'erne er lavet med OpenCV ORB, som sammenligner pixelpar i et sløret billede.
 * Uden sløring vender små støjforskelle mange af de 256 bits, og afstandene bliver for store.
 * Kun rBRIEF (i FPGA'en) bruger det slørede billede. FAST og vinklen bruger det skarpe. */
static cv::Mat blur_for_rbrief(const cv::Mat &img)
{
    cv::Mat blurred;
    cv::GaussianBlur(img, blurred, cv::Size(7, 7), 2, 2, cv::BORDER_REFLECT_101);
    return blurred;
}

static void print_attitude(const Mat3 &A_hat, double nadir_deg)
{
    printf("Rotationsmatrix A (kamera -> ECEF):\n");
    for (int r = 0; r < 3; r++)
        printf("  %9.5f %9.5f %9.5f\n", A_hat.m[r][0], A_hat.m[r][1], A_hat.m[r][2]);
    printf("Vinkel fra nadir: %.3f grader\n", nadir_deg);
}

/* Tidspunkter for hvert trin [ms] */
struct Timing
{
    double start, load, blur, image, fast, ofast, rbrief, read, draw, attitude;
};

static void print_timing(const Timing &t)
{
    printf("Tid:  indlæs billede         %8.1f ms\n", t.load - t.start);
    printf("      sløring (Gauss 7x7)    %8.1f ms\n", t.blur - t.load);
    printf("      billede ind i DDR      %8.1f ms\n", t.image - t.blur);
    printf("      FAST                   %8.1f ms\n", t.fast - t.image);
    printf("      oFAST                  %8.1f ms\n", t.ofast - t.fast);
    printf("      rBRIEF + matching      %8.1f ms\n", t.rbrief - t.ofast);
    printf("      læs + find templates   %8.1f ms\n", t.read - t.rbrief);
    printf("      tegn + gem output.png  %8.1f ms\n", t.draw - t.read);
    printf("      attitude               %8.1f ms\n", t.attitude - t.draw);
}

int main(int argc, char **argv)
{
    Options opt;
    if (!parse_args(argc, argv, opt))
        return 1;
    printf("Satellit: %.6f N, %.6f E, %.0f m %s\n", opt.sat_lat, opt.sat_lon, opt.sat_alt,
           opt.position_given ? "(fra kommandolinjen)" : "(standard fra koden)");

    Timing t;
    t.start = now_ms();

    /* Indlæs og slør billedet */
    cv::Mat img;
    if (!load_image(opt.image_path, img))
        return 1;
    t.load = now_ms();

    cv::Mat blurred = blur_for_rbrief(img);
    t.blur = now_ms();

    /* Få adgang til DDR og DMA, og læg det SLØREDE billede i DDR (det er det, FPGA'en læser) */
    FpgaMemory mem;
    if (!fpga_open(mem))
    {
        printf("Kunne ikke åbne /dev/mem (kør som root)\n");
        return 1;
    }
    fpga_write_image(mem, blurred);
    t.image = now_ms();

    /* Trin 1: FAST */
    std::vector<cv::KeyPoint> kps = find_keypoints(img);
    int n = (int)kps.size();
    if (n == 0)
    {
        printf("Ingen keypoints fundet\n");
        return 1;
    }
    if (n > (int)MAX_RESULTS)
    {
        printf("For mange keypoints: %d (plads til %d)\n", n, (int)MAX_RESULTS);
        return 1;
    }
    t.fast = now_ms();

    /* Trin 2: oFAST - keypoint-ordene skrives direkte i DDR */
    write_keypoint_words(img, kps, mem.keypoints);
    t.ofast = now_ms();

    /* Trin 3: rBRIEF + matching i FPGA'en */
    run_rbrief(n);
    t.rbrief = now_ms();

    /* Trin 4: læs resultaterne og find én position pr. template */
    std::vector<Match> matches = read_results(mem, n);
    check_results_match_keypoints(matches, kps);
    print_distance_summary(matches);
    std::vector<Landmark> landmarks = find_landmarks(matches, img.cols, img.rows);
    t.read = now_ms();

    /* Tegn bokse og gem (på det skarpe billede) */
    draw_matches(img, landmarks, "output.png");
    t.draw = now_ms();

    /* Trin 5: attitude */
    Mat3 A_hat{};
    double nadir_deg = 0.0;
    if (estimate_attitude(landmarks, attitude_setup(opt.sat_lat, opt.sat_lon, opt.sat_alt), A_hat, nadir_deg))
        print_attitude(A_hat, nadir_deg);
    t.attitude = now_ms();

    printf("Keypoints: %d\n", n);
    print_timing(t);
    printf("Gemt: output.png\n");

    fpga_close(mem);
    return 0;
}
