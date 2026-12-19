/*
 * test_1_main.cpp - batch-test af hele kæden (FAST -> oFAST -> rBRIEF/matching -> attitude)
 *                   på simulerede billeder med kendt facit (sim_metadata_*.json).
 *
 * Samme algoritme som oFAST.cpp, men for mange billeder i én kørsel, med fejl målt mod facit.
 * En fejl (ingen attitude, DMA-fejl) giver en række med ok=0 i stedet for at stoppe.
 * --sw laver rBRIEF + matching i software (bit-eksakt efter VHDL'en), så testen kan køre på en PC.
 *
 * Kompilér på boardet (hardware + software):
 *   g++ -O2 -std=c++17 -Wall -Wextra test_1_main.cpp -o test_1_main -I/usr/include/opencv4 \
 *       -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d
 * Kompilér på Windows (MSYS2 UCRT64, kun --sw):
 *   g++ -O2 -std=c++17 -Wall -Wextra test_1_main.cpp -o test_1_main.exe -IC:/msys64/ucrt64/include/opencv5 \
 *       -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features   (OpenCV 4: -lopencv_features2d)
 *
 * Kør:  ./test_1_main [valg] billede_eller_mappe ...   (valg: se usage())
 * Kun .png. Metadata: sim_<tag>.png -> sim_metadata_<tag>.json i samme mappe, ellers springes billedet over.
 */

#define _USE_MATH_DEFINES
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <opencv2/opencv.hpp>

#ifdef __linux__
#define HAVE_HW 1
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#else
#define HAVE_HW 0
#endif

namespace fs = std::filesystem;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define IMG_WIDTH 4056
#define IMG_HEIGHT 3040
#define BORDER 31
#define PATCH_HALF 15
#define N_ANGLE_STEPS 30
#define N_TESTS 256
#define MAX_KEYPOINTS 30000
#define CELL_SIZE 256
#define RANSAC_THRESHOLD 1.0 /* grader */

/* ======================================================================
 * Indstillinger (kan ændres fra kommandolinjen)
 * ====================================================================== */
struct Options
{
    bool use_hw = HAVE_HW;
    std::string csv_path = "results.csv";
    std::string lm_csv_path = "landmarks.csv";
    std::string template_dir;
    std::string draw_dir;
    int fast_threshold = 30;
    int max_distance = 30;
    int min_matches = 5;
};

/* ======================================================================
 * Templates - SAMME rækkefølge som ROM'erne i feature_matching_top.vhd
 * Centrum (bredde, længde) fundet med cv::matchTemplate i full_nocloud.png
 * og mosaikkens source_transform (UTM 32N) -> WGS84.
 * ====================================================================== */
#define N_TEMPLATES 8
struct TemplateInfo
{
    const char *name;     /* til udskrift */
    const char *mem_file; /* i hw/templates */
    int w, h;             /* template-billedets størrelse [px] */
    double lat, lon;      /* centrum [grader, WGS84] */
};
static const TemplateInfo TEMPLATES[N_TEMPLATES] = {
    {"borreholm", "borreholm.mem", 316, 237, 56.985924, 9.257693},
    {"dory", "dory.mem", 355, 266, 56.825818, 9.017177},
    {"hals", "hals.mem", 308, 231, 56.980815, 10.314718},
    {"Kridt", "Kridt.mem", 167, 167, 57.048151, 9.988544},
    {"frederikshavn", "frederikshavn.mem", 205, 205, 57.441125, 10.543960},
    {"lundoe", "lundoe.mem", 316, 237, 56.643910, 9.149709},
    {"testcenter", "testcenter.mem", 301, 226, 57.063792, 8.885147},
    {"mariager_fjord", "mariager_fjord.mem", 201, 201, 56.712793, 10.120675},
};

static const cv::Scalar TEMPLATE_COLORS[N_TEMPLATES] = {
    cv::Scalar(0, 255, 0), cv::Scalar(80, 80, 255), cv::Scalar(180, 105, 255), cv::Scalar(0, 255, 255),
    cv::Scalar(255, 0, 255), cv::Scalar(255, 255, 0), cv::Scalar(0, 128, 255), cv::Scalar(255, 255, 255),
};

static double now_ms(void)
{
    return (double)cv::getTickCount() * 1000.0 / cv::getTickFrequency();
}

static int round_half_up(double v) { return (int)floor(v + 0.5); }

/* ======================================================================
 * Trin 1 + 2: FAST og oFAST (som oFAST.cpp)
 * ====================================================================== */
static bool raster_order(const cv::KeyPoint &a, const cv::KeyPoint &b)
{
    int ay = (int)lroundf(a.pt.y), by = (int)lroundf(b.pt.y);
    if (ay != by)
        return ay < by;
    return lroundf(a.pt.x) < lroundf(b.pt.x);
}

static std::vector<cv::KeyPoint> find_keypoints(const cv::Mat &img, const Options &opt)
{
    std::vector<cv::KeyPoint> kps;
    cv::FAST(img, kps, opt.fast_threshold, true, cv::FastFeatureDetector::TYPE_9_16);
    cv::KeyPointsFilter::runByImageBorder(kps, img.size(), BORDER);
    if ((int)kps.size() > MAX_KEYPOINTS)
    {
        std::stable_sort(kps.begin(), kps.end(),
                         [](const cv::KeyPoint &a, const cv::KeyPoint &b) { return a.response > b.response; });
        kps.resize(MAX_KEYPOINTS);
    }
    std::sort(kps.begin(), kps.end(), raster_order);
    return kps;
}

static int angle_step(const cv::Mat &img, int x, int y)
{
    long m10 = 0, m01 = 0;
    for (int dy = -PATCH_HALF; dy <= PATCH_HALF; dy++)
        for (int dx = -PATCH_HALF; dx <= PATCH_HALF; dx++)
        {
            if (dx * dx + dy * dy > PATCH_HALF * PATCH_HALF)
                continue;
            int pixel = img.at<uint8_t>(y + dy, x + dx);
            m10 += dx * pixel;
            m01 += dy * pixel;
        }
    double angle_deg = atan2((double)m01, (double)m10) * 180.0 / M_PI;
    if (angle_deg < 0.0)
        angle_deg += 360.0;
    return round_half_up(angle_deg / (360.0 / N_ANGLE_STEPS)) % N_ANGLE_STEPS;
}

/* Ét match-resultat pr. keypoint (samme 5 ord som matching_dma_out.vhd sender) */
struct Match
{
    int x, y, tmpl, distance, index;
};

/* ======================================================================
 * Trin 3a: rBRIEF + matching i SOFTWARE (bit-eksakt efter VHDL'en)
 *   rBRIEF.vhd:              bit t i descriptoren = test t (pixel_a < pixel_b), på det slørede billede
 *   template_rom.vhd:        linje i .mem læses som bit_vector(255 downto 0): tegn 0 = bit 255
 *   feature_matching_dma_top: bytter bytes i hvert ord (se load_templates)
 *   feature_matching_top:    rækker der er 0 (padding) springes over
 *   best_distance_unit:      strengt mindre -> første descriptor vinder ved lighed
 *   best_template_selector:  strengt mindre -> laveste template-id vinder ved lighed
 * ====================================================================== */
static const int PATTERN[N_TESTS * 4] = {
    8, -3, 9, 5, 4, 2, 7, -12, -11, 9, -8, 2, 7, -12, 12, -13, 2, -13, 2, 12, 1, -7, 1, 6, -2, -10, -2, -4, -13, -13, -11, -8,
    -13, -3, -12, -9, 10, 4, 11, 9, -13, -8, -8, -9, -11, 7, -9, 12, 7, 7, 12, 6, -4, -5, -3, 0, -13, 2, -12, -3, -9, 0, -7, 5,
    12, -6, 12, -1, -3, 6, -2, 12, -6, -13, -4, -8, 11, -13, 12, -8, 4, 7, 5, 1, 5, -3, 10, -3, 3, -7, 6, 12, -8, -7, -6, -2,
    -2, 11, -1, -10, -13, 12, -8, 10, -7, 3, -5, -3, -4, 2, -3, 7, -10, -12, -6, 11, 5, -12, 6, -7, 5, -6, 7, -1, 1, 0, 4, -5,
    9, 11, 11, -13, 4, 7, 4, 12, 2, -1, 4, 4, -4, -12, -2, 7, -8, -5, -7, -10, 4, 11, 9, 12, 0, -8, 1, -13, -13, -2, -8, 2,
    -3, -2, -2, 3, -6, 9, -4, -9, 8, 12, 10, 7, 0, 9, 1, 3, 7, -5, 11, -10, -13, -6, -11, 0, 10, 7, 12, 1, -6, -3, -6, 12,
    10, -9, 12, -4, -13, 8, -8, -12, -13, 0, -8, -4, 3, 3, 7, 8, 5, 7, 10, -7, -1, 7, 1, -12, 3, -10, 5, 6, 2, -4, 3, -10,
    -13, 0, -13, 5, -13, -7, -12, 12, -13, 3, -11, 8, -7, 12, -4, 7, 6, -10, 12, 8, -9, -1, -7, -6, -2, -5, 0, 12, -12, 5, -7, 5,
    3, -10, 8, -13, -7, -7, -4, 5, -3, -2, -1, -7, 2, 9, 5, -11, -11, -13, -5, -13, -1, 6, 0, -1, 5, -3, 5, 2, -4, -13, -4, 12,
    -9, -6, -9, 6, -12, -10, -8, -4, 10, 2, 12, -3, 7, 12, 12, 12, -7, -13, -6, 5, -4, 9, -3, 4, 7, -1, 12, 2, -7, 6, -5, 1,
    -13, 11, -12, 5, -3, 7, -2, -6, 7, -8, 12, -7, -13, -7, -11, -12, 1, -3, 12, 12, 2, -6, 3, 0, -4, 3, -2, -13, -1, -13, 1, 9,
    7, 1, 8, -6, 1, -1, 3, 12, 9, 1, 12, 6, -1, -9, -1, 3, -13, -13, -10, 5, 7, 7, 10, 12, 12, -5, 12, 9, 6, 3, 7, 11,
    5, -13, 6, 10, 2, -12, 2, 3, 3, 8, 4, -6, 2, 6, 12, -13, 9, -12, 10, 3, -8, 4, -7, 9, -11, 12, -4, -6, 1, 12, 2, -8,
    6, -9, 7, -4, 2, 3, 3, -2, 6, 3, 11, 0, 3, -3, 8, -8, 7, 8, 9, 3, -11, -5, -6, -4, -10, 11, -5, 10, -5, -8, -3, 12,
    -10, 5, -9, 0, 8, -1, 12, -6, 4, -6, 6, -11, -10, 12, -8, 7, 4, -2, 6, 7, -2, 0, -2, 12, -5, -8, -5, 2, 7, -6, 10, 12,
    -9, -13, -8, -8, -5, -13, -5, -2, 8, -8, 9, -13, -9, -11, -9, 0, 1, -8, 1, -2, 7, -4, 9, 1, -2, 1, -1, -4, 11, -6, 12, -11,
    -12, -9, -6, 4, 3, 7, 7, 12, 5, 5, 10, 8, 0, -4, 2, 8, -9, 12, -5, -13, 0, 7, 2, 12, -1, 2, 1, 7, 5, 11, 7, -9,
    3, 5, 6, -8, -13, -4, -8, 9, -5, 9, -3, -3, -4, -7, -3, -12, 6, 5, 8, 0, -7, 6, -6, 12, -13, 6, -5, -2, 1, -10, 3, 10,
    4, 1, 8, -4, -2, -2, 2, -13, 2, -12, 12, 12, -2, -13, 0, -6, 4, 1, 9, 3, -6, -10, -3, -5, -3, -13, -1, 1, 7, 5, 12, -11,
    4, -2, 5, -7, -13, 9, -9, -5, 7, 1, 8, 6, 7, -8, 7, 6, -7, -4, -7, 1, -8, 11, -7, -8, -13, 6, -12, -8, 2, 4, 3, 9,
    10, -5, 12, 3, -6, -5, -6, 7, 8, -3, 9, -8, 2, -12, 2, 8, -11, -2, -10, 3, -12, -13, -7, -9, -11, 0, -10, -5, 5, -3, 11, 8,
    -2, -13, -1, 12, -1, -8, 0, 9, -13, -11, -12, -5, -10, -2, -10, 11, -3, 9, -2, -13, 2, -3, 3, 2, -9, -13, -4, 0, -4, 6, -3, -10,
    -4, 12, -2, -7, -6, -11, -4, 9, 6, -3, 6, 11, -13, 11, -5, 5, 11, 11, 12, 6, 7, -5, 12, -2, -1, 12, 0, 7, -4, -8, -3, -2,
    -7, 1, -6, 7, -13, -12, -8, -13, -7, -2, -6, -8, -8, 5, -6, -9, -5, -1, -4, 5, -13, 7, -8, 10, 1, 5, 5, -13, 1, 0, 10, -13,
    9, 12, 10, -1, 5, -8, 10, -9, -1, 11, 1, -13, -9, -3, -6, 2, -1, -10, 1, 12, -13, 1, -8, -10, 8, -11, 10, -6, 2, -13, 3, -6,
    7, -13, 12, -9, -10, -10, -5, -7, -10, -8, -8, -13, 4, -6, 8, 5, 3, 12, 8, -13, -4, 2, -3, -3, 5, -13, 10, -12, 4, -13, 5, -1,
    -9, 9, -4, 3, 0, 3, 3, -9, -12, 1, -6, 1, 3, 2, 4, -8, -10, -10, -10, 9, 8, -13, 12, 12, -8, -12, -6, -5, 2, 2, 3, 7,
    10, 6, 11, -8, 6, 8, 8, -12, -7, 10, -6, 5, -3, -9, -3, 9, -1, -13, -1, 5, -3, -7, -3, 4, -8, -2, -8, 3, 4, 2, 12, 12,
    2, -5, 3, 11, 6, -9, 11, -13, 3, -1, 7, 12, 11, -1, 12, 4, -3, 0, -3, 6, 4, -11, 4, 12, 2, -4, 2, 1, -10, -6, -8, 1,
    -13, 7, -11, 1, -13, 12, -11, -13, 6, 0, 11, -13, 0, -1, 1, 4, -13, 3, -9, -2, -9, 8, -6, -3, -13, -6, -8, -2, 5, -9, 8, 10,
    2, 7, 3, -9, -1, -6, -1, -1, 9, 5, 11, -2, 11, -3, 12, -8, 3, 0, 3, 5, -1, 4, 0, 10, 3, -6, 4, 5, -13, 0, -10, 5,
    5, 8, 12, 11, 8, 9, 9, -6, 7, -4, 8, -12, -10, 4, -10, 9, 7, 3, 12, 4, 9, -7, 10, -2, 7, 0, 12, -2, -1, -6, 0, -11,
};

struct Desc
{
    uint64_t w[4]; /* bit i = w[i / 64] bit (i % 64) */
};

static int hamming(const Desc &a, const Desc &b)
{
    return __builtin_popcountll(a.w[0] ^ b.w[0]) + __builtin_popcountll(a.w[1] ^ b.w[1]) +
           __builtin_popcountll(a.w[2] ^ b.w[2]) + __builtin_popcountll(a.w[3] ^ b.w[3]);
}

/* Drejede testpunkter pr. vinkel-trin regnes én gang (som rotated_index() i rBRIEF_pkg.vhd) */
struct RotatedPattern
{
    int8_t ax[N_TESTS], ay[N_TESTS], bx[N_TESTS], by[N_TESTS];
};
static RotatedPattern ROT[N_ANGLE_STEPS];

static void init_rotated_pattern(void)
{
    auto rhu = [](double v) { return (int)floor(v + 0.5 + 1e-9); };
    auto clampp = [](int v) { return std::max(-PATCH_HALF, std::min(PATCH_HALF, v)); };
    for (int s = 0; s < N_ANGLE_STEPS; s++)
    {
        double ang = 2.0 * M_PI * s / N_ANGLE_STEPS, c = cos(ang), sn = sin(ang);
        for (int t = 0; t < N_TESTS; t++)
        {
            int ax = PATTERN[4 * t], ay = PATTERN[4 * t + 1], bx = PATTERN[4 * t + 2], by = PATTERN[4 * t + 3];
            ROT[s].ax[t] = (int8_t)clampp(rhu(ax * c - ay * sn));
            ROT[s].ay[t] = (int8_t)clampp(rhu(ax * sn + ay * c));
            ROT[s].bx[t] = (int8_t)clampp(rhu(bx * c - by * sn));
            ROT[s].by[t] = (int8_t)clampp(rhu(bx * sn + by * c));
        }
    }
}

static Desc compute_descriptor(const cv::Mat &blurred, int x, int y, int step)
{
    Desc d{{0, 0, 0, 0}};
    const RotatedPattern &r = ROT[step];
    for (int t = 0; t < N_TESTS; t++)
    {
        int pa = blurred.at<uint8_t>(y + r.ay[t], x + r.ax[t]);
        int pb = blurred.at<uint8_t>(y + r.by[t], x + r.bx[t]);
        if (pa < pb)
            d.w[t / 64] |= (uint64_t)1 << (t % 64);
    }
    return d;
}

struct TemplateRom
{
    std::vector<Desc> desc; /* alle rækker, også nul-rækker (så index passer med hardwaren) */
    std::vector<bool> nonzero;
};
static TemplateRom ROMS[N_TEMPLATES];

/* .mem: én linje = 256 tegn '0'/'1' (gen.cpp: OpenCV-byte b skrevet MSB først).
 * template_rom.vhd læser tegn k som ROM-bit (255 - k). feature_matching_dma_top.vhd bytter
 * byte-rækkefølgen i hvert rBRIEF-ord og lægger ord 1 øverst, så test 8b + j havner i
 * query-bit 248 - 8b + j. De to mødes i: tegn k  <->  test 8 * (k / 8) + (7 - k % 8).
 * (Uden den byte-ombytning matcher intet - testet med denne fil.) */
static bool load_templates(const std::string &dir)
{
    for (int t = 0; t < N_TEMPLATES; t++)
    {
        std::string path = (fs::path(dir) / TEMPLATES[t].mem_file).string();
        std::ifstream f(path);
        if (!f)
        {
            printf("Kunne ikke åbne %s\n", path.c_str());
            return false;
        }
        ROMS[t].desc.clear();
        ROMS[t].nonzero.clear();
        std::string line;
        while (std::getline(f, line) && ROMS[t].desc.size() < 1024)
        {
            while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
                line.pop_back();
            if (line.empty())
                continue;
            if (line.size() != 256)
            {
                printf("%s: linje med %d tegn (forventede 256)\n", path.c_str(), (int)line.size());
                return false;
            }
            Desc d{{0, 0, 0, 0}};
            bool nz = false;
            for (int k = 0; k < 256; k++)
            {
                if (line[k] != '1')
                    continue;
                int bit = 8 * (k / 8) + (7 - k % 8); /* = test-nummer */
                d.w[bit / 64] |= (uint64_t)1 << (bit % 64);
                nz = true;
            }
            ROMS[t].desc.push_back(d);
            ROMS[t].nonzero.push_back(nz);
        }
    }
    return true;
}

static std::vector<Match> match_software(const cv::Mat &blurred, const std::vector<cv::Point> &pts,
                                         const std::vector<int> &steps)
{
    std::vector<Match> out(pts.size());
    for (size_t i = 0; i < pts.size(); i++)
    {
        Desc d = compute_descriptor(blurred, pts[i].x, pts[i].y, steps[i]);
        Match best{pts[i].x, pts[i].y, 0, 257, 0};
        for (int t = 0; t < N_TEMPLATES; t++)
        {
            int best_t = 257, best_idx = 0;
            const TemplateRom &rom = ROMS[t];
            for (size_t k = 0; k < rom.desc.size(); k++)
            {
                if (!rom.nonzero[k])
                    continue;
                int dist = hamming(d, rom.desc[k]);
                if (dist < best_t)
                {
                    best_t = dist;
                    best_idx = (int)k;
                }
            }
            if (best_t < best.distance)
            {
                best.distance = best_t;
                best.tmpl = t;
                best.index = best_idx;
            }
        }
        out[i] = best;
    }
    return out;
}

/* ======================================================================
 * Trin 3b: rBRIEF + matching i FPGA'en (som oFAST.cpp, men uden exit() ved fejl)
 * ====================================================================== */
#if HAVE_HW
#define IMAGE_ADDR 0x1F000000u
#define IMAGE_SIZE (IMG_WIDTH * IMG_HEIGHT)
#define KEYPOINT_ADDR 0x1FC00000u
#define KEYPOINT_SIZE 0x00100000u
#define RESULT_ADDR 0x1FD00000u
#define RESULT_SIZE 0x00100000u
#define WORDS_PER_RESULT 5
#define BYTES_PER_RESULT (WORDS_PER_RESULT * 4)
#define MAX_RESULTS (RESULT_SIZE / BYTES_PER_RESULT)
#define DMA_ADDR 0x40400000u
#define DMA_SIZE 0x00010000u
#define MM2S_CONTROL 0x00
#define MM2S_STATUS 0x04
#define MM2S_ADDRESS 0x18
#define MM2S_LENGTH 0x28
#define S2MM_CONTROL 0x30
#define S2MM_STATUS 0x34
#define S2MM_ADDRESS 0x48
#define S2MM_LENGTH 0x58
#define CONTROL_RUN 0x1
#define CONTROL_RESET 0x4
#define STATUS_DONE 0x1000
#define STATUS_ERRORS 0x70

struct Hardware
{
    int fd = -1;
    uint8_t *image = nullptr;
    volatile uint32_t *keypoints = nullptr;
    volatile uint32_t *results = nullptr;
    volatile uint32_t *dma = nullptr;
};
static Hardware HW;

static void *map_physical(int fd, uint32_t addr, uint32_t size)
{
    void *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, addr);
    return p == MAP_FAILED ? nullptr : p;
}

static bool hw_open(void)
{
    HW.fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (HW.fd < 0)
    {
        printf("Kunne ikke åbne /dev/mem (kør som root, eller brug --sw)\n");
        return false;
    }
    HW.image = (uint8_t *)map_physical(HW.fd, IMAGE_ADDR, IMAGE_SIZE);
    HW.keypoints = (volatile uint32_t *)map_physical(HW.fd, KEYPOINT_ADDR, KEYPOINT_SIZE);
    HW.results = (volatile uint32_t *)map_physical(HW.fd, RESULT_ADDR, RESULT_SIZE);
    HW.dma = (volatile uint32_t *)map_physical(HW.fd, DMA_ADDR, DMA_SIZE);
    if (!HW.image || !HW.keypoints || !HW.results || !HW.dma)
    {
        printf("mmap fejlede\n");
        return false;
    }
    return true;
}

static void dma_write(uint32_t reg, uint32_t v) { HW.dma[reg / 4] = v; }
static uint32_t dma_read(uint32_t reg) { return HW.dma[reg / 4]; }

static bool wait_done(uint32_t status_reg, std::string &err)
{
    for (long i = 0; i < 100000000; i++)
    {
        uint32_t status = dma_read(status_reg);
        if (status & STATUS_ERRORS)
        {
            char b[64];
            snprintf(b, sizeof b, "dma_error_0x%08x", status);
            err = b;
            return false;
        }
        if (status & STATUS_DONE)
        {
            dma_write(status_reg, STATUS_DONE);
            return true;
        }
    }
    err = "dma_timeout";
    return false;
}

static void dma_reset(void)
{
    dma_write(MM2S_CONTROL, CONTROL_RESET);
    for (int i = 0; i < 1000000 && (dma_read(MM2S_CONTROL) & CONTROL_RESET); i++)
        ;
}

static bool match_hardware(const cv::Mat &blurred, const std::vector<cv::Point> &pts,
                           const std::vector<int> &steps, std::vector<Match> &out, std::string &err)
{
    int n = (int)pts.size();
    if (n > (int)MAX_RESULTS)
    {
        err = "too_many_keypoints";
        return false;
    }
    for (int row = 0; row < IMG_HEIGHT; row++)
        memcpy(HW.image + row * IMG_WIDTH, blurred.ptr<uint8_t>(row), IMG_WIDTH);
    for (int i = 0; i < n; i++)
        HW.keypoints[i] = ((uint32_t)steps[i] << 24) | ((uint32_t)pts[i].y << 12) | (uint32_t)pts[i].x;
    __sync_synchronize();

    dma_reset();
    dma_write(MM2S_CONTROL, CONTROL_RUN);
    dma_write(S2MM_CONTROL, CONTROL_RUN);
    dma_write(MM2S_ADDRESS, KEYPOINT_ADDR);
    dma_write(MM2S_LENGTH, n * 4);
    for (int i = 0; i < n; i++)
    {
        dma_write(S2MM_ADDRESS, RESULT_ADDR + i * BYTES_PER_RESULT);
        dma_write(S2MM_LENGTH, BYTES_PER_RESULT);
        if (!wait_done(S2MM_STATUS, err))
        {
            dma_reset();
            return false;
        }
    }
    if (!wait_done(MM2S_STATUS, err))
    {
        dma_reset();
        return false;
    }

    out.resize(n);
    int out_of_step = 0;
    for (int i = 0; i < n; i++)
    {
        const volatile uint32_t *r = HW.results + i * WORDS_PER_RESULT;
        out[i] = Match{(int)r[0], (int)r[1], (int)r[2], (int)r[3], (int)r[4]};
        if (out[i].x != pts[i].x || out[i].y != pts[i].y)
            out_of_step++;
    }
    if (out_of_step > 0)
        printf("  ADVARSEL: %d resultater passer ikke med deres keypoint\n", out_of_step);
    return true;
}
#endif

/* ======================================================================
 * Trin 4: fra matches til landmarks (som oFAST.cpp)
 * ====================================================================== */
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

static std::vector<cv::Point> keep_densest(const std::vector<cv::Point> &pts, int w, int h, int cell)
{
    int cols = (w + cell - 1) / cell, rows = (h + cell - 1) / cell;
    std::vector<int> count(cols * rows, 0);
    for (const cv::Point &p : pts)
    {
        int cx = p.x / cell, cy = p.y / cell;
        if (cx >= 0 && cx < cols && cy >= 0 && cy < rows)
            count[cy * cols + cx]++;
    }
    int best = 0;
    for (int i = 1; i < cols * rows; i++)
        if (count[i] > count[best])
            best = i;
    int bx = best % cols, by = best / cols;
    std::vector<cv::Point> kept;
    for (const cv::Point &p : pts)
        if (abs(p.x / cell - bx) <= 1 && abs(p.y / cell - by) <= 1)
            kept.push_back(p);
    return kept;
}

struct Landmark
{
    int id;
    cv::Point center;
    std::vector<cv::Point> kept;
    int n_matches;
};

/* n_matches_out: antal matches pr. template under MAX_DISTANCE (også for ikke-fundne) */
static std::vector<Landmark> find_landmarks(const std::vector<Match> &matches, const Options &opt,
                                            std::vector<int> &n_matches_out, std::vector<int> &n_kept_out)
{
    std::vector<std::vector<cv::Point>> points(N_TEMPLATES);
    for (const Match &m : matches)
    {
        if (m.tmpl < 0 || m.tmpl >= N_TEMPLATES || m.distance > opt.max_distance)
            continue;
        points[m.tmpl].push_back(cv::Point(m.x, m.y));
    }
    std::vector<Landmark> found;
    n_matches_out.assign(N_TEMPLATES, 0);
    n_kept_out.assign(N_TEMPLATES, 0);
    for (int t = 0; t < N_TEMPLATES; t++)
    {
        std::vector<cv::Point> kept = keep_densest(points[t], IMG_WIDTH, IMG_HEIGHT, CELL_SIZE);
        n_matches_out[t] = (int)points[t].size();
        n_kept_out[t] = (int)kept.size();
        if ((int)kept.size() < opt.min_matches)
            continue;
        found.push_back(Landmark{t, median_point(kept), kept, (int)points[t].size()});
    }
    return found;
}

/* ======================================================================
 * Trin 5: attitude (TRIAD + RANSAC) - samme matematik som oFAST.cpp
 * ====================================================================== */
struct Vec3
{
    double x, y, z;
    Vec3 operator+(const Vec3 &o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3 &o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
};
struct Mat3
{
    double m[3][3];
};

static double dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vec3 cross(const Vec3 &a, const Vec3 &b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
static double norm(const Vec3 &v) { return std::sqrt(dot(v, v)); }
static Vec3 normalize(const Vec3 &v)
{
    double n = norm(v);
    return n < 1e-12 ? Vec3{0, 0, 0} : v / n;
}
static Mat3 transpose(const Mat3 &A)
{
    Mat3 T{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            T.m[r][c] = A.m[c][r];
    return T;
}
static Mat3 mat_mul(const Mat3 &A, const Mat3 &B)
{
    Mat3 C{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            C.m[r][c] = A.m[r][0] * B.m[0][c] + A.m[r][1] * B.m[1][c] + A.m[r][2] * B.m[2][c];
    return C;
}
static Vec3 mat_vec_mul(const Mat3 &A, const Vec3 &v)
{
    return {A.m[0][0] * v.x + A.m[0][1] * v.y + A.m[0][2] * v.z,
            A.m[1][0] * v.x + A.m[1][1] * v.y + A.m[1][2] * v.z,
            A.m[2][0] * v.x + A.m[2][1] * v.y + A.m[2][2] * v.z};
}
static Mat3 make_basis(const Vec3 &c0, const Vec3 &c1, const Vec3 &c2)
{
    Mat3 M{};
    M.m[0][0] = c0.x; M.m[0][1] = c1.x; M.m[0][2] = c2.x;
    M.m[1][0] = c0.y; M.m[1][1] = c1.y; M.m[1][2] = c2.y;
    M.m[2][0] = c0.z; M.m[2][1] = c1.z; M.m[2][2] = c2.z;
    return M;
}
static Vec3 column(const Mat3 &A, int c) { return {A.m[0][c], A.m[1][c], A.m[2][c]}; }
static double angle_between_rad(const Vec3 &u, const Vec3 &v)
{
    double c = dot(normalize(u), normalize(v));
    return std::acos(std::max(-1.0, std::min(1.0, c)));
}

static const double DEG2RAD = M_PI / 180.0;
static const double RAD2DEG = 180.0 / M_PI;
static const double WGS84_A = 6378137.0;
static const double WGS84_F = 1.0 / 298.257223563;
static const double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);

static Vec3 latlon_to_ecef(double lat_deg, double lon_deg, double h = 0.0)
{
    double phi = lat_deg * DEG2RAD, lam = lon_deg * DEG2RAD;
    double N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * std::sin(phi) * std::sin(phi));
    return {(N + h) * std::cos(phi) * std::cos(lam), (N + h) * std::cos(phi) * std::sin(lam),
            (N * (1.0 - WGS84_E2) + h) * std::sin(phi)};
}
static Vec3 local_up_ecef(double lat_deg, double lon_deg)
{
    double phi = lat_deg * DEG2RAD, lam = lon_deg * DEG2RAD;
    return {std::cos(phi) * std::cos(lam), std::cos(phi) * std::sin(lam), std::sin(phi)};
}

struct Camera
{
    double pitch_mm = 0.00155, focal_mm = 25.0;
    double cx = (IMG_WIDTH - 1) * 0.5, cy = (IMG_HEIGHT - 1) * 0.5;
};

static Vec3 pixel_to_los_unit(double x, double y, const Camera &cam)
{
    return normalize(Vec3{(x - cam.cx) * cam.pitch_mm, (y - cam.cy) * cam.pitch_mm, cam.focal_mm});
}

struct VectorPair
{
    int id;
    Vec3 C_hat, W_hat;
};

static bool compute_triad(const VectorPair &p1, const VectorPair &p2, Mat3 &A)
{
    Vec3 cC = cross(p1.C_hat, p2.C_hat), cW = cross(p1.W_hat, p2.W_hat);
    if (norm(cC) < 1e-9 || norm(cW) < 1e-9)
        return false;
    Vec3 MB = normalize(cC), MR = normalize(cW);
    A = mat_mul(make_basis(p1.W_hat, MR, cross(p1.W_hat, MR)),
                transpose(make_basis(p1.C_hat, MB, cross(p1.C_hat, MB))));
    return true;
}

/* Som estimate_attitude_ransac i oFAST.cpp, men giver også inlier-listen tilbage */
static bool estimate_attitude_ransac(const std::vector<VectorPair> &pairs, double thresh_deg, Mat3 &A_final,
                                     std::vector<size_t> &best_inliers)
{
    const size_t N = pairs.size();
    best_inliers.clear();
    if (N < 2)
        return false;
    const double thr = thresh_deg * DEG2RAD;
    size_t min_out = std::numeric_limits<size_t>::max();
    double best_err = std::numeric_limits<double>::max();
    for (size_t i = 0; i < N; ++i)
        for (size_t j = i + 1; j < N; ++j)
        {
            if (pairs[i].id == pairs[j].id)
                continue;
            Mat3 A{};
            if (!compute_triad(pairs[i], pairs[j], A))
                continue;
            std::vector<size_t> inl;
            size_t out = 0;
            double err_sum = 0.0;
            for (size_t k = 0; k < N; ++k)
            {
                double e = angle_between_rad(mat_vec_mul(A, pairs[k].C_hat), pairs[k].W_hat);
                if (e <= thr)
                {
                    inl.push_back(k);
                    err_sum += e;
                }
                else
                    ++out;
            }
            if (out < min_out || (out == min_out && err_sum < best_err))
            {
                min_out = out;
                best_err = err_sum;
                best_inliers = inl;
            }
        }
    if (best_inliers.size() < 2)
        return false;

    std::vector<size_t> s = best_inliers;
    std::sort(s.begin(), s.end(), [&pairs](size_t a, size_t b) { return pairs[a].C_hat.x < pairs[b].C_hat.x; });
    size_t mid = s.size() / 2;
    Vec3 C1{0, 0, 0}, W1{0, 0, 0}, C2{0, 0, 0}, W2{0, 0, 0};
    for (size_t k = 0; k < mid; ++k)
    {
        C1 = C1 + pairs[s[k]].C_hat;
        W1 = W1 + pairs[s[k]].W_hat;
    }
    for (size_t k = mid; k < s.size(); ++k)
    {
        C2 = C2 + pairs[s[k]].C_hat;
        W2 = W2 + pairs[s[k]].W_hat;
    }
    return compute_triad(VectorPair{-1, normalize(C1), normalize(W1)},
                         VectorPair{-2, normalize(C2), normalize(W2)}, A_final);
}

/* ======================================================================
 * Facit fra simulatorens metadata-JSON (tools/imageMosaicGenerator/tilt.py)
 * ====================================================================== */
struct Truth
{
    std::string pose_tag;
    Vec3 P_sat{0, 0, 0};
    Vec3 forward{0, 0, 0}, right{0, 0, 0}, up{0, 0, 0};
    double sub_lat = NAN, sub_lon = NAN;
    double azimuth = NAN, roll = NAN;
    Camera cam;
    Mat3 A_true{}; /* kamera -> ECEF: [right | -up | forward] */
    Vec3 nadir{0, 0, 0};
};

/* Lille JSON-læser: finder "nøgle" og læser tallet eller [a, b, c] efter kolon */
static const char *json_value(const std::string &text, const std::string &key)
{
    size_t p = text.find("\"" + key + "\"");
    if (p == std::string::npos)
        return nullptr;
    p = text.find(':', p);
    return p == std::string::npos ? nullptr : text.c_str() + p + 1;
}
static bool json_number(const std::string &text, const std::string &key, double &v)
{
    const char *s = json_value(text, key);
    if (!s)
        return false;
    char *end;
    v = strtod(s, &end);
    return end != s;
}
static bool json_vec3(const std::string &text, const std::string &key, Vec3 &v)
{
    const char *s = json_value(text, key);
    if (!s)
        return false;
    s = strchr(s, '[');
    if (!s)
        return false;
    double a[3];
    char *end;
    s++;
    for (int i = 0; i < 3; i++)
    {
        a[i] = strtod(s, &end);
        if (end == s)
            return false;
        s = end;
        while (*s == ',' || isspace((unsigned char)*s))
            s++;
    }
    v = {a[0], a[1], a[2]};
    return true;
}
static std::string json_string(const std::string &text, const std::string &key)
{
    const char *s = json_value(text, key);
    if (!s || !(s = strchr(s, '"')))
        return "";
    const char *e = strchr(s + 1, '"');
    return e ? std::string(s + 1, e) : "";
}

static bool load_truth(const fs::path &json_path, Truth &t)
{
    std::ifstream f(json_path);
    if (!f)
        return false;
    std::stringstream ss;
    ss << f.rdbuf();
    std::string s = ss.str();
    double pitch_um = 1.55;
    bool ok = json_vec3(s, "camera_center_ecef_m", t.P_sat) && json_vec3(s, "camera_forward_ecef", t.forward) &&
              json_vec3(s, "camera_right_ecef", t.right) && json_vec3(s, "camera_up_ecef", t.up) &&
              json_number(s, "subpoint_latitude_deg", t.sub_lat) && json_number(s, "subpoint_longitude_deg", t.sub_lon);
    if (!ok)
        return false;
    t.pose_tag = json_string(s, "pose_tag");
    json_number(s, "look_azimuth_deg", t.azimuth);
    json_number(s, "roll_deg", t.roll);
    json_number(s, "focal_length_mm", t.cam.focal_mm);
    if (json_number(s, "pixel_pitch_um", pitch_um))
        t.cam.pitch_mm = pitch_um / 1000.0;
    json_number(s, "principal_x_px", t.cam.cx);
    json_number(s, "principal_y_px", t.cam.cy);
    t.A_true = make_basis(normalize(t.right), normalize(t.up) * -1.0, normalize(t.forward));
    t.nadir = local_up_ecef(t.sub_lat, t.sub_lon) * -1.0;
    return true;
}

/* Hvor i billedet landmarket BURDE ligge (med den rigtige kamera-pose) */
static bool project_truth(const Truth &t, double lat, double lon, cv::Point2d &px)
{
    Vec3 v = latlon_to_ecef(lat, lon) - t.P_sat;
    Vec3 c = mat_vec_mul(transpose(t.A_true), v); /* ECEF -> kamera */
    if (c.z <= 0)
        return false;
    double f_px = t.cam.focal_mm / t.cam.pitch_mm;
    px = cv::Point2d(t.cam.cx + f_px * c.x / c.z, t.cam.cy + f_px * c.y / c.z);
    return px.x >= 0 && px.y >= 0 && px.x <= IMG_WIDTH - 1 && px.y <= IMG_HEIGHT - 1;
}

/* Fejl-rotation i kameraets akser: R = A_est^T * A_true. Rotationsvektor [x, y, z] i grader:
 * x/y = pegefejl (om billedets akser), z = rulle-fejl om kameraets akse. */
static Vec3 rotation_vector_deg(const Mat3 &R)
{
    double c = std::max(-1.0, std::min(1.0, (R.m[0][0] + R.m[1][1] + R.m[2][2] - 1.0) / 2.0));
    double th = std::acos(c);
    Vec3 axis{R.m[2][1] - R.m[1][2], R.m[0][2] - R.m[2][0], R.m[1][0] - R.m[0][1]};
    if (th < 1e-9)
        return {0, 0, 0};
    return normalize(axis) * (th * RAD2DEG); /* (ikke gyldig tæt på 180 grader fejl) */
}

/* ======================================================================
 * Ét billede
 * ====================================================================== */
struct LandmarkRow
{
    int id;
    bool in_frame = false, found = false, correct = false, inlier = false;
    cv::Point2d truth{NAN, NAN};
    cv::Point center{-1, -1};
    double px_err = NAN;
    int n_matches = 0, n_kept = 0;
};

struct Result
{
    std::string image, pose_tag, error;
    Truth truth;
    int n_keypoints = 0, n_in_frame = 0, n_found = 0, n_correct = 0, n_inliers = 0;
    bool ok = false;
    double nadir_est = NAN, nadir_err = NAN, att_err = NAN;
    Vec3 rotvec{NAN, NAN, NAN};
    double t_fast = 0, t_ofast = 0, t_match = 0, t_total = 0;
    std::vector<LandmarkRow> lms;
};

static std::string mask_names(const std::vector<LandmarkRow> &lms, bool LandmarkRow::*field)
{
    std::string s;
    for (const LandmarkRow &l : lms)
        if (l.*field)
            s += (s.empty() ? "" : ";") + std::string(TEMPLATES[l.id].name);
    return s;
}

static void draw_result(const cv::Mat &img, const std::vector<Landmark> &found, const Result &r,
                        const std::string &path)
{
    cv::Mat out;
    cv::cvtColor(img, out, cv::COLOR_GRAY2BGR);
    for (const LandmarkRow &l : r.lms)
        if (l.in_frame)
        {
            cv::Point p((int)l.truth.x, (int)l.truth.y);
            cv::drawMarker(out, p, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 60, 6);
        }
    for (const Landmark &lm : found)
    {
        const TemplateInfo &t = TEMPLATES[lm.id];
        const cv::Scalar &col = TEMPLATE_COLORS[lm.id];
        for (const cv::Point &p : lm.kept)
            cv::circle(out, p, 8, col, cv::FILLED);
        cv::Rect box(lm.center.x - t.w / 2, lm.center.y - t.h / 2, t.w, t.h);
        cv::rectangle(out, box, col, 6);
        cv::putText(out, t.name, cv::Point(box.x, std::max(40, box.y - 12)), cv::FONT_HERSHEY_SIMPLEX, 2.0, col, 4);
    }
    cv::Mat small;
    cv::resize(out, small, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
    if (!cv::imwrite(path, small))
        printf("  Kunne ikke gemme %s\n", path.c_str());
}

static Result process_image(const fs::path &img_path, const Truth &truth, const Options &opt)
{
    Result r;
    r.image = img_path.filename().string();
    r.truth = truth;
    r.pose_tag = truth.pose_tag;
    double t0 = now_ms();

    cv::Mat img = cv::imread(img_path.string(), cv::IMREAD_GRAYSCALE);
    if (img.empty())
    {
        r.error = "cannot_read_image";
        return r;
    }
    if (img.cols != IMG_WIDTH || img.rows != IMG_HEIGHT)
    {
        r.error = "wrong_size";
        return r;
    }

    /* Facit for hvert landmark: ligger det i billedet? */
    r.lms.resize(N_TEMPLATES);
    for (int t = 0; t < N_TEMPLATES; t++)
    {
        LandmarkRow &l = r.lms[t];
        l.id = t;
        l.in_frame = project_truth(truth, TEMPLATES[t].lat, TEMPLATES[t].lon, l.truth);
        r.n_in_frame += l.in_frame;
    }

    cv::Mat blurred;
    cv::GaussianBlur(img, blurred, cv::Size(7, 7), 2, 2, cv::BORDER_REFLECT_101);

    double t1 = now_ms();
    std::vector<cv::KeyPoint> kps = find_keypoints(img, opt);
    r.n_keypoints = (int)kps.size();
    double t2 = now_ms();
    r.t_fast = t2 - t1;

    std::vector<cv::Point> pts(kps.size());
    std::vector<int> steps(kps.size());
    for (size_t i = 0; i < kps.size(); i++)
    {
        pts[i] = cv::Point((int)lroundf(kps[i].pt.x), (int)lroundf(kps[i].pt.y));
        steps[i] = angle_step(img, pts[i].x, pts[i].y);
    }
    double t3 = now_ms();
    r.t_ofast = t3 - t2;

    std::vector<Match> matches;
    if (kps.empty())
        r.error = "no_keypoints";
    else if (opt.use_hw)
    {
#if HAVE_HW
        if (!match_hardware(blurred, pts, steps, matches, r.error))
            matches.clear();
#endif
    }
    else
        matches = match_software(blurred, pts, steps);
    double t4 = now_ms();
    r.t_match = t4 - t3;

    std::vector<int> n_matches, n_kept;
    std::vector<Landmark> found = find_landmarks(matches, opt, n_matches, n_kept);
    for (int t = 0; t < N_TEMPLATES; t++)
    {
        r.lms[t].n_matches = n_matches[t];
        r.lms[t].n_kept = n_kept[t];
    }
    for (const Landmark &lm : found)
    {
        LandmarkRow &l = r.lms[lm.id];
        l.found = true;
        l.center = lm.center;
        if (l.in_frame)
        {
            l.px_err = std::hypot(lm.center.x - l.truth.x, lm.center.y - l.truth.y);
            /* rigtigt = højst en halv template-side fra facit */
            l.correct = l.px_err <= 0.5 * std::max(TEMPLATES[lm.id].w, TEMPLATES[lm.id].h);
        }
        r.n_found++;
        r.n_correct += l.correct;
    }

    /* Attitude: bruger ALLE fundne landmarks (som om facit var ukendt); RANSAC skal fjerne de forkerte */
    std::vector<VectorPair> pairs;
    for (const Landmark &lm : found)
        pairs.push_back(VectorPair{lm.id, pixel_to_los_unit(lm.center.x, lm.center.y, truth.cam),
                                   normalize(latlon_to_ecef(TEMPLATES[lm.id].lat, TEMPLATES[lm.id].lon) - truth.P_sat)});
    Mat3 A_hat{};
    std::vector<size_t> inliers;
    if (r.error.empty())
    {
        if (pairs.size() < 2)
            r.error = "fewer_than_2_landmarks";
        else if (!estimate_attitude_ransac(pairs, RANSAC_THRESHOLD, A_hat, inliers))
            r.error = "ransac_failed";
        else
        {
            r.ok = true;
            r.n_inliers = (int)inliers.size();
            for (size_t k : inliers)
                r.lms[pairs[k].id].inlier = true;
            r.nadir_est = angle_between_rad(column(A_hat, 2), truth.nadir) * RAD2DEG;
            double nadir_true = angle_between_rad(truth.forward, truth.nadir) * RAD2DEG;
            r.nadir_err = r.nadir_est - nadir_true;
            r.rotvec = rotation_vector_deg(mat_mul(transpose(A_hat), truth.A_true));
            r.att_err = norm(r.rotvec);
        }
    }
    r.t_total = now_ms() - t0;

    if (!opt.draw_dir.empty())
        draw_result(img, found, r, (fs::path(opt.draw_dir) / (img_path.stem().string() + "_out.jpg")).string());
    return r;
}

/* ======================================================================
 * Filer: billeder og deres metadata
 * ====================================================================== */
/* sim_<tag>.png -> sim_metadata_<tag>.json i samme mappe ("" hvis den ikke findes) */
static fs::path find_metadata(const fs::path &img)
{
    std::string stem = img.stem().string();
    if (stem.rfind("sim_", 0) != 0)
        return "";
    fs::path meta = img.parent_path() / ("sim_metadata_" + stem.substr(4) + ".json");
    return fs::exists(meta) ? meta : "";
}

/* Filer som de er, og alle .png i mapper */
static std::vector<fs::path> collect_images(const std::vector<std::string> &args)
{
    std::vector<fs::path> imgs;
    for (const std::string &a : args)
    {
        if (!fs::is_directory(a))
        {
            imgs.push_back(a);
            continue;
        }
        for (const auto &e : fs::directory_iterator(a))
            if (e.is_regular_file() && e.path().extension() == ".png")
                imgs.push_back(e.path());
    }
    std::sort(imgs.begin(), imgs.end());
    return imgs;
}

/* ======================================================================
 * Hovedprogram
 * ====================================================================== */
static void usage(const char *prog)
{
    printf("Brug: %s [valg] billede_eller_mappe ...\n"
           "  --hw | --sw           matching i FPGA'en (standard på Linux) eller i software\n"
           "  --csv FIL             resultat pr. billede  (standard results.csv)\n"
           "  --landmarks-csv FIL   resultat pr. landmark (standard landmarks.csv)\n"
           "  --templates MAPPE     .mem-filer til --sw   (standard <exe-mappe>/../../hw/templates)\n"
           "  --draw MAPPE          gem <navn>_out.jpg med fundne bokse og facit\n"
           "  --fast-threshold N    (standard 30)\n"
           "  --max-distance N      (standard 30)\n"
           "  --min-matches N       (standard 5)\n",
           prog);
}

int main(int argc, char **argv)
{
    Options opt;
    std::vector<std::string> inputs;
    for (int i = 1; i < argc; i++)
    {
        std::string a = argv[i];
        auto next = [&](void) -> const char * {
            if (i + 1 >= argc)
            {
                printf("Mangler værdi efter %s\n", a.c_str());
                exit(1);
            }
            return argv[++i];
        };
        if (a == "--hw")
            opt.use_hw = true;
        else if (a == "--sw")
            opt.use_hw = false;
        else if (a == "--csv")
            opt.csv_path = next();
        else if (a == "--landmarks-csv")
            opt.lm_csv_path = next();
        else if (a == "--templates")
            opt.template_dir = next();
        else if (a == "--draw")
            opt.draw_dir = next();
        else if (a == "--fast-threshold")
            opt.fast_threshold = atoi(next());
        else if (a == "--max-distance")
            opt.max_distance = atoi(next());
        else if (a == "--min-matches")
            opt.min_matches = atoi(next());
        else if (a == "-h" || a == "--help")
        {
            usage(argv[0]);
            return 0;
        }
        else if (a.rfind("--", 0) == 0)
        {
            printf("Ukendt valg: %s\n", a.c_str());
            usage(argv[0]);
            return 1;
        }
        else
            inputs.push_back(a);
    }
    if (inputs.empty())
    {
        usage(argv[0]);
        return 1;
    }

    if (opt.use_hw)
    {
#if HAVE_HW
        if (!hw_open())
            return 1;
#else
        printf("--hw kræver boardet (Linux). Brug --sw.\n");
        return 1;
#endif
    }
    else
    {
        if (opt.template_dir.empty())
            opt.template_dir = (fs::path(argv[0]).parent_path() / "../../hw/templates").string();
        if (!load_templates(opt.template_dir))
        {
            printf("Fandt ikke template-filerne. Angiv --templates <repo>/hw/templates\n");
            return 1;
        }
        init_rotated_pattern();
    }
    if (!opt.draw_dir.empty())
        fs::create_directories(opt.draw_dir);

    std::vector<fs::path> images = collect_images(inputs);
    printf("Mode: %s   billeder: %d   FAST %d   MAX_DISTANCE %d   MIN_MATCHES %d\n",
           opt.use_hw ? "FPGA" : "software", (int)images.size(), opt.fast_threshold, opt.max_distance,
           opt.min_matches);

    FILE *csv = fopen(opt.csv_path.c_str(), "w");
    FILE *lcsv = fopen(opt.lm_csv_path.c_str(), "w");
    if (!csv || !lcsv)
    {
        printf("Kunne ikke skrive %s / %s\n", opt.csv_path.c_str(), opt.lm_csv_path.c_str());
        return 1;
    }
    fprintf(csv, "image,pose_tag,mode,nadir_true_deg,azimuth_deg,roll_deg,n_keypoints,n_in_frame,"
                 "n_found,n_correct,n_inliers,ok,error,nadir_est_deg,nadir_err_deg,att_err_deg,"
                 "err_x_deg,err_y_deg,err_roll_deg,t_fast_ms,t_ofast_ms,t_match_ms,"
                 "t_total_ms,found,correct,in_frame\n");
    fprintf(lcsv, "image,pose_tag,nadir_true_deg,roll_deg,template,in_frame,true_x,true_y,found,"
                  "center_x,center_y,px_err,correct,inlier,n_matches,n_kept\n");

    /* Opsamling pr. vinkel-kategori (afrundet nadir-vinkel) */
    struct Acc
    {
        int n = 0, n_ok = 0;
        double att = 0, att2 = 0, nadir_abs = 0, found = 0, correct = 0, in_frame = 0;
    };
    std::map<int, Acc> cats;

    int skipped = 0;
    for (const fs::path &p : images)
    {
        Truth truth;
        fs::path meta = find_metadata(p);
        if (meta.empty() || !load_truth(meta, truth))
        {
            printf("%-40s springes over: ingen/ugyldig metadata\n", p.filename().string().c_str());
            skipped++;
            continue;
        }
        Result r = process_image(p, truth, opt);
        double nadir_true = angle_between_rad(truth.forward, truth.nadir) * RAD2DEG;

        fprintf(csv, "%s,%s,%s,%.4f,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,"
                     "%.1f,%.1f,%.1f,%.1f,%s,%s,%s\n",
                r.image.c_str(), r.pose_tag.c_str(), opt.use_hw ? "hw" : "sw", nadir_true, truth.azimuth,
                truth.roll, r.n_keypoints, r.n_in_frame, r.n_found, r.n_correct, r.n_inliers, r.ok,
                r.error.c_str(), r.nadir_est, r.nadir_err, r.att_err, r.rotvec.x, r.rotvec.y,
                r.rotvec.z, r.t_fast, r.t_ofast, r.t_match, r.t_total,
                mask_names(r.lms, &LandmarkRow::found).c_str(), mask_names(r.lms, &LandmarkRow::correct).c_str(),
                mask_names(r.lms, &LandmarkRow::in_frame).c_str());
        for (const LandmarkRow &l : r.lms)
            fprintf(lcsv, "%s,%s,%.4f,%.4f,%s,%d,%.1f,%.1f,%d,%d,%d,%.1f,%d,%d,%d,%d\n", r.image.c_str(),
                    r.pose_tag.c_str(), nadir_true, truth.roll, TEMPLATES[l.id].name, l.in_frame,
                    l.truth.x, l.truth.y, l.found, l.center.x, l.center.y, l.px_err, l.correct, l.inlier,
                    l.n_matches, l.n_kept);
        fflush(csv);
        fflush(lcsv);

        printf("%-36s nadir %5.1f roll %6.1f | kp %5d | lm i billede %d fundet %d rigtige %d inliers %d | ",
               r.image.c_str(), nadir_true, truth.roll, r.n_keypoints, r.n_in_frame, r.n_found, r.n_correct,
               r.n_inliers);
        if (r.ok)
            printf("fejl %.3f grader (nadir %+.3f, rulle %+.3f) | %.0f ms\n", r.att_err, r.nadir_err, r.rotvec.z,
                   r.t_total);
        else
            printf("INGEN ATTITUDE (%s) | %.0f ms\n", r.error.c_str(), r.t_total);

        Acc &a = cats[(int)lround(nadir_true)];
        a.n++;
        a.found += r.n_found;
        a.correct += r.n_correct;
        a.in_frame += r.n_in_frame;
        if (r.ok)
        {
            a.n_ok++;
            a.att += r.att_err;
            a.att2 += r.att_err * r.att_err;
            a.nadir_abs += std::fabs(r.nadir_err);
        }
    }
    fclose(csv);
    fclose(lcsv);

    printf("\n=== Gennemsnit pr. vinkel (nadir afrundet) ===\n");
    printf("%7s %6s %9s %14s %13s %15s %10s %10s %10s\n", "nadir", "antal", "lykkedes", "att.fejl[gr]",
           "std[gr]", "|nadirfejl|[gr]", "i billede", "fundet", "rigtige");
    for (const auto &kv : cats)
    {
        const Acc &a = kv.second;
        double mean = a.n_ok ? a.att / a.n_ok : NAN;
        double sd = a.n_ok > 1 ? std::sqrt(std::max(0.0, (a.att2 - a.n_ok * mean * mean) / (a.n_ok - 1))) : NAN;
        printf("%7d %6d %8.0f%% %14.4f %13.4f %15.4f %10.2f %10.2f %10.2f\n", kv.first, a.n, 100.0 * a.n_ok / a.n,
               mean, sd, a.n_ok ? a.nadir_abs / a.n_ok : NAN, a.in_frame / a.n, a.found / a.n, a.correct / a.n);
    }
    if (skipped)
        printf("%d billede(r) sprunget over (ingen metadata)\n", skipped);
    printf("Gemt: %s, %s\n", opt.csv_path.c_str(), opt.lm_csv_path.c_str());

#if HAVE_HW
    if (HW.fd >= 0)
        close(HW.fd);
#endif
    return 0;
}
