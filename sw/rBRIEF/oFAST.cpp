/*
 * orb_run.cpp - Hele ORB-kæden på ZedBoardet med én kommando
 *
 *   ARM (PS):  billede -> FAST -> oFAST (vinkel) -> keypoint-ord i DDR
 *   FPGA (PL): patch reader + rBRIEF -> descriptors i DDR
 *   ARM (PS):  gemmer resultatet
 *
 * Kompilér:  g++ orb_run.cpp -o orb_run -I/usr/include/opencv4 \
 *                -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d
 * Kør:       ./orb_run billede.png
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <opencv2/opencv.hpp>

/* ---- Billede og adresser (skal passe med orb_pkg.vhd) ------------------ */
#define IMG_WIDTH     4056
#define IMG_HEIGHT    3040
#define IMG_ADDR      0x1F000000u
#define IMG_SIZE      (IMG_WIDTH * IMG_HEIGHT)
#define KP_ADDR       0x1FC00000u
#define DESC_ADDR     0x1FD00000u
#define AREA_SIZE     0x00100000u            /* 1 MB */
#define DMA_ADDR      0x40400000u
#define DMA_SIZE      0x00010000u

#define WORDS_PER_KP  9
#define BYTES_PER_KP  (WORDS_PER_KP * 4)
#define MAX_KP_ROOM   (AREA_SIZE / BYTES_PER_KP)   /* plads til ca. 29.000 */

/* ---- FAST-indstillinger (samme som FAST.cpp) -------------------------- */
#define FAST_THR      20
#define MAX_KP        30000
#define BORDER        31

/* ---- oFAST (samme som oFAST.cpp) -------------------------------------- */
#define PATCH_HALF    15
#define N_ANGLE_STEPS 30
#define PI_D          3.14159265358979323846

/* ---- AXI DMA-registre -------------------------------------------------- */
#define MM2S_DMACR    0x00
#define MM2S_DMASR    0x04
#define MM2S_SA       0x18
#define MM2S_LENGTH   0x28
#define S2MM_DMACR    0x30
#define S2MM_DMASR    0x34
#define S2MM_DA       0x48
#define S2MM_LENGTH   0x58
#define DMACR_RUN     0x1
#define DMACR_RESET   0x4
#define DMASR_DONE    0x1000
#define DMASR_ERRORS  0x70

static volatile uint32_t *dma;

static void dma_write(uint32_t offset, uint32_t value) { dma[offset / 4] = value; }
static uint32_t dma_read(uint32_t offset)              { return dma[offset / 4]; }

/* ---- Tid i millisekunder ----------------------------------------------- */
static double now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

static void *map_physical(int fd, uint32_t addr, uint32_t size)
{
    void *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, addr);
    if (p == MAP_FAILED) {
        printf("mmap fejlede for 0x%08x\n", addr);
        exit(1);
    }
    return p;
}

static int wait_done(uint32_t status_reg)
{
    for (long i = 0; i < 100000000; i++) {
        uint32_t sr = dma_read(status_reg);
        if (sr & DMASR_ERRORS) {
            printf("DMA-fejl: status = 0x%08x\n", sr);
            return -1;
        }
        if (sr & DMASR_DONE) {
            dma_write(status_reg, DMASR_DONE);
            return 0;
        }
    }
    printf("Timeout: status = 0x%08x\n", dma_read(status_reg));
    return -1;
}

/* ---- oFAST: vinkel-trin med intensity centroid ------------------------- */
static int round_half_up(double v)
{
    return (int)floor(v + 0.5 + 1e-9);
}

static int angle_step_from_centroid(const cv::Mat &img, int x, int y)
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

/* ---- Sortering i raster-rækkefølge ------------------------------------- */
static bool raster_order(const cv::KeyPoint &a, const cv::KeyPoint &b)
{
    int ay = (int)lroundf(a.pt.y), by = (int)lroundf(b.pt.y);
    if (ay != by) return ay < by;
    return lroundf(a.pt.x) < lroundf(b.pt.x);
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        printf("Brug: %s billede.png\n", argv[0]);
        return 1;
    }
    double t0 = now_ms();

    /* 1. Indlæs billedet */
    cv::Mat img = cv::imread(argv[1], cv::IMREAD_GRAYSCALE);
    if (img.empty()) {
        printf("Kunne ikke læse billedet: %s\n", argv[1]);
        return 1;
    }
    if (img.cols != IMG_WIDTH || img.rows != IMG_HEIGHT) {
        printf("Billedet skal være %d x %d, men er %d x %d\n",
               IMG_WIDTH, IMG_HEIGHT, img.cols, img.rows);
        return 1;
    }

    /* 2. Map DDR-områderne og DMA'en */
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        printf("Kunne ikke åbne /dev/mem (kør som root)\n");
        return 1;
    }
    uint8_t  *ddr_img   = (uint8_t  *)map_physical(fd, IMG_ADDR,  IMG_SIZE);
    uint32_t *ddr_kps   = (uint32_t *)map_physical(fd, KP_ADDR,   AREA_SIZE);
    uint32_t *ddr_descs = (uint32_t *)map_physical(fd, DESC_ADDR, AREA_SIZE);
    dma                 = (volatile uint32_t *)map_physical(fd, DMA_ADDR, DMA_SIZE);

    /* 3. Kopiér billedet ind i DDR, række for række */
    for (int r = 0; r < IMG_HEIGHT; r++)
        memcpy(ddr_img + r * IMG_WIDTH, img.ptr<uint8_t>(r), IMG_WIDTH);
    double t1 = now_ms();

    /* 4. FAST */
    std::vector<cv::KeyPoint> kps;
    cv::FAST(img, kps, FAST_THR, true, cv::FastFeatureDetector::TYPE_9_16);
    cv::KeyPointsFilter::runByImageBorder(kps, img.size(), BORDER);
    if (MAX_KP > 0)
        cv::KeyPointsFilter::retainBest(kps, MAX_KP);
    std::sort(kps.begin(), kps.end(), raster_order);
    int n_kp = (int)kps.size();
    if (n_kp > (int)MAX_KP_ROOM)
        n_kp = MAX_KP_ROOM;
    double t2 = now_ms();

    /* 5. oFAST: vinkel-trin og keypoint-ord direkte i DDR */
    for (int i = 0; i < n_kp; i++) {
        int x = (int)lroundf(kps[i].pt.x);
        int y = (int)lroundf(kps[i].pt.y);
        int step = angle_step_from_centroid(img, x, y);
        ddr_kps[i] = ((uint32_t)step << 24) | ((uint32_t)y << 12) | (uint32_t)x;
    }
    double t3 = now_ms();

    /* 6. rBRIEF i FPGA'en */
    dma_write(MM2S_DMACR, DMACR_RESET);
    while (dma_read(MM2S_DMACR) & DMACR_RESET)
        ;
    dma_write(MM2S_DMACR, DMACR_RUN);
    dma_write(S2MM_DMACR, DMACR_RUN);

    dma_write(MM2S_SA, KP_ADDR);
    dma_write(MM2S_LENGTH, n_kp * 4);

    for (int i = 0; i < n_kp; i++) {
        dma_write(S2MM_DA, DESC_ADDR + i * BYTES_PER_KP);
        dma_write(S2MM_LENGTH, BYTES_PER_KP);
        if (wait_done(S2MM_DMASR) != 0) {
            printf("Stoppede ved keypoint %d\n", i);
            return 1;
        }
    }
    if (wait_done(MM2S_DMASR) != 0)
        return 1;
    double t4 = now_ms();

    /* 7. Gem resultatet */
    FILE *out = fopen("fpga_words.txt", "w");
    for (int i = 0; i < n_kp * WORDS_PER_KP; i++)
        fprintf(out, "%08x\n", ddr_descs[i]);
    fclose(out);

    printf("Keypoints: %d\n", n_kp);
    printf("Tid:  indlæs + kopiér billede  %8.1f ms\n", t1 - t0);
    printf("      FAST                     %8.1f ms\n", t2 - t1);
    printf("      oFAST                    %8.1f ms\n", t3 - t2);
    printf("      rBRIEF (FPGA)            %8.1f ms\n", t4 - t3);
    printf("Gemt: fpga_words.txt\n");

    close(fd);
    return 0;
}