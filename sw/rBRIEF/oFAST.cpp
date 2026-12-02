/*
 * Kompilér:  g++ -O2 oFAST.cpp -o orb_run -I/usr/include/opencv4 \
 *                -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d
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

#define IMG_WIDTH 4056
#define IMG_HEIGHT 3040

/* FAST */
#define FAST_THRESHOLD 30
#define MAX_KEYPOINTS 30000
#define BORDER 31

/* oFAST */
#define PATCH_HALF 15
#define N_ANGLE_STEPS 30

/* ======================================================================
 *   0x1F00_0000  billede      12,3 MB   (fast i hardwaren: orb_pkg.vhd)
 *   0x1FC0_0000  keypoints     1 MB     4 bytes pr. keypoint
 *   0x1FD0_0000  resultater    3 MB     36 bytes pr. keypoint nyt desc start fra -> adresse + 36*i
 *   0x2000_0000  (slut på DDR)
 * ====================================================================== */

#define IMAGE_ADDR 0x1F000000u
#define IMAGE_SIZE (IMG_WIDTH * IMG_HEIGHT)

#define KEYPOINT_ADDR 0x1FC00000u
#define KEYPOINT_SIZE 0x00100000u /* 1 MB */

#define RESULT_ADDR 0x1FD00000u
#define RESULT_SIZE 0x00300000u /* 3 MB */

#define WORDS_PER_RESULT 9 /* keypoint-ord + 8 descriptor-ord */
#define BYTES_PER_RESULT (WORDS_PER_RESULT * 4)
#define MAX_RESULTS (RESULT_SIZE / BYTES_PER_RESULT) /* 87.381 */

#define DMA_ADDR 0x40400000u /* fra Address Editor i Vivado */
#define DMA_SIZE 0x00010000u

#define GPIO_ADDR 0x41210000u /* fra Address Editor */
#define GPIO_SIZE 0x00010000u
static volatile uint32_t *gpio;

/* AXI DMA-registre
 * MM2S = læser fra DDR  (keypoints  -> FPGA)
 * S2MM = skriver til DDR (resultater -> DDR)                                */
#define MM2S_CONTROL 0x00
#define MM2S_STATUS 0x04
#define MM2S_ADDRESS 0x18
#define MM2S_LENGTH 0x28 /* skrivning hertil starter overførslen */
#define S2MM_CONTROL 0x30
#define S2MM_STATUS 0x34
#define S2MM_ADDRESS 0x48
#define S2MM_LENGTH 0x58 /* skrivning hertil starter overførslen */

#define CONTROL_RUN 0x1    /* bit 0  */
#define CONTROL_RESET 0x4  /* bit 2  */
#define STATUS_DONE 0x1000 /* bit 12 - nulstilles ved at skrive 1 */
#define STATUS_ERRORS 0x70 /* bit 4-6 */

/* ======================================================================
 * Hjælpefunktioner
 * ====================================================================== */

static volatile uint32_t *dma; /*peger på dma adresse*/

static void dma_write(uint32_t reg, uint32_t value) { dma[reg / 4] = value; }
static uint32_t dma_read(uint32_t reg) { return dma[reg / 4]; }

static double now_ms(void) /*når kaldes, findes nuværende tidspunkt (bruges til tidtagning)*/
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

/* Giv programmet en pointer til et fysisk adresseområde */
static void *map_physical(int fd, uint32_t addr, uint32_t size)
{
    void *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, addr);
    if (p == MAP_FAILED)
    {
        printf("mmap fejlede for 0x%08x\n", addr);
        exit(1);
    }
    return p;
}

/* Vent til en DMA-overførsel er færdig */
static void wait_done(uint32_t status_reg)
{
    for (long i = 0; i < 100000000; i++)
    {
        uint32_t status = dma_read(status_reg);
        if (status & STATUS_ERRORS)
        {
            printf("DMA-fejl: status = 0x%08x\n", status);
            exit(1);
        }
        if (status & STATUS_DONE)
        {
            dma_write(status_reg, STATUS_DONE);
            return;
        }
    }
    printf("DMA timeout: status = 0x%08x\n", dma_read(status_reg));
    exit(1);
}

static int round_half_up(double v) /*runder tal*/
{
    return (int)floor(v + 0.5);
}

/* Raster-rækkefølge: y først*/
static bool raster_order(const cv::KeyPoint &a, const cv::KeyPoint &b)
{
    int ay = (int)lroundf(a.pt.y), by = (int)lroundf(b.pt.y);
    if (ay != by)
        return ay < by;
    return lroundf(a.pt.x) < lroundf(b.pt.x);
}

/* ======================================================================
 * Trin 1: FAST - find keypoints
 * ====================================================================== */
static std::vector<cv::KeyPoint> find_keypoints(const cv::Mat &img)
{
    std::vector<cv::KeyPoint> kps; /*opretter en liste til keypoints*/
    cv::FAST(img, kps, FAST_THRESHOLD, true, cv::FastFeatureDetector::TYPE_9_16); /*openCV fast funktion, gråtone billede, liste, keypoint threshold, true til nms3x3*/
    cv::KeyPointsFilter::runByImageBorder(kps, img.size(), BORDER); /*liste, billede størrelse, hvor langt fra kanten (31)*/
        if ((int)kps.size() > MAX_KEYPOINTS) { /*overstiger kps.liste maks sat, resize, beholder kun bedste*/
        std::stable_sort(kps.begin(), kps.end(), /*sorter liste, stable = samme score beholder deres plads ved sortering*/
                         [](const cv::KeyPoint &a, const cv::KeyPoint &b) {
                             return a.response > b.response;
                         });
        kps.resize(MAX_KEYPOINTS);
    }
    std::sort(kps.begin(), kps.end(), raster_order);
}

/* ======================================================================
 * Trin 2: oFAST - vinkel-trin med intensity centroid
 * ====================================================================== */
static int angle_step(const cv::Mat &img, int x, int y)
{
    long m10 = 0, m01 = 0; /*reset*/
    for (int dy = -PATCH_HALF; dy <= PATCH_HALF; dy++) /*fra -15 til 15 i y-retning*/
    {
        for (int dx = -PATCH_HALF; dx <= PATCH_HALF; dx++) /*fra -15 til 15 i x-retning*/
        {
            if (dx * dx + dy * dy > PATCH_HALF * PATCH_HALF)
                continue; /* uden for cirklen */
            int pixel = img.at<uint8_t>(y + dy, x + dx);
            m10 += dx * pixel;
            m01 += dy * pixel;
        }
    }
    double angle_deg = atan2((double)m01, (double)m10) * 180.0 / M_PI; /*udregner vinkel*/
    if (angle_deg < 0.0)
        angle_deg += 360.0;
    return round_half_up(angle_deg / (360.0 / N_ANGLE_STEPS)) % N_ANGLE_STEPS; /*returnere vinkel trin*/
}

/* Pak x, y og vinkel-trin i ét 32-bit ord: [28:24] vinkel, [23:12] y, [11:0] x */
static uint32_t keypoint_word(int x, int y, int step)
{
    return ((uint32_t)step << 24) | ((uint32_t)y << 12) | (uint32_t)x;
}

/* ======================================================================
 * Trin 3: rBRIEF i FPGA'en
 * ====================================================================== */
static void run_rbrief(int n_keypoints)
{
    /* Nulstil DMA'en og start begge kanaler */
    dma_write(MM2S_CONTROL, CONTROL_RESET);
    while (dma_read(MM2S_CONTROL) & CONTROL_RESET);
    dma_write(MM2S_CONTROL, CONTROL_RUN);
    dma_write(S2MM_CONTROL, CONTROL_RUN);

    /* Keypoints ind: alle på én gang */
    dma_write(MM2S_ADDRESS, KEYPOINT_ADDR);
    dma_write(MM2S_LENGTH, n_keypoints * 4);

    /* Resultater ud: ét keypoint ad gangen, fordi rBRIEF sætter tlast efter hvert */
    for (int i = 0; i < n_keypoints; i++)
    {
        dma_write(S2MM_ADDRESS, RESULT_ADDR + i * BYTES_PER_RESULT);
        dma_write(S2MM_LENGTH, BYTES_PER_RESULT);
        wait_done(S2MM_STATUS);
    }
    wait_done(MM2S_STATUS);
}

/* ======================================================================
 * Hovedprogram
 * ====================================================================== */
int main(int argc, char **argv)
{
    if (argc < 2) /*mindst 2 argumenter ved opstart af programmet*/
    {
        printf("Brug: %s billede.png\n", argv[0]);
        return 1;
    }

    /* Indlæs billedet */
    double t_start = now_ms(); /*tid*/
    cv::Mat img = cv::imread(argv[1], cv::IMREAD_GRAYSCALE); 
    if (img.empty())
    {
        printf("Kunne ikke læse billedet: %s\n", argv[1]);
        return 1;
    }
    if (img.cols != IMG_WIDTH || img.rows != IMG_HEIGHT)
    {
        printf("Billedet skal være %d x %d, men er %d x %d\n",
               IMG_WIDTH, IMG_HEIGHT, img.cols, img.rows);
        return 1;
    }

    /* Få adgang til DDR og DMA */
    int fd = open("/dev/mem", O_RDWR | O_SYNC); /* O_SYNC = ingen cache */
    if (fd < 0)
    {
        printf("Kunne ikke åbne /dev/mem (kør som root)\n");
        return 1;
    }
    uint8_t *ddr_image = (uint8_t *)map_physical(fd, IMAGE_ADDR, IMAGE_SIZE);

    uint32_t *ddr_keypoints = (uint32_t *)map_physical(fd, KEYPOINT_ADDR, KEYPOINT_SIZE);
    uint32_t *ddr_results = (uint32_t *)map_physical(fd, RESULT_ADDR, RESULT_SIZE);
    dma = (volatile uint32_t *)map_physical(fd, DMA_ADDR, DMA_SIZE);
    gpio = (volatile uint32_t *)map_physical(fd, GPIO_ADDR, GPIO_SIZE);

    /* Billedet ind i DDR, række for række */
    for (int row = 0; row < IMG_HEIGHT; row++)
        memcpy(ddr_image + row * IMG_WIDTH, img.ptr<uint8_t>(row), IMG_WIDTH);
    double t_image = now_ms();

    /* Trin 1: FAST */
    std::vector<cv::KeyPoint> kps = find_keypoints(img);
    int n = (int)kps.size();
    double t_fast = now_ms();

    /* Trin 2: oFAST - keypoint-ordene skrives direkte i DDR */
    for (int i = 0; i < n; i++)
    {
        int x = (int)lroundf(kps[i].pt.x);
        int y = (int)lroundf(kps[i].pt.y);
        ddr_keypoints[i] = keypoint_word(x, y, angle_step(img, x, y));
    }
    double t_ofast = now_ms();

    /* Trin 3: rBRIEF i FPGA'en */
    run_rbrief(n);

    double t_rbrief = now_ms();

    gpio[0] = n;    /* antal keypoints til matching */
    gpio[2] = 1;    /* start */
    gpio[2] = 0;    /* tilbage til 0 (puls) */

    FILE *out = fopen("fpga_words.txt", "w"); /*gem til txt også*/
    for (int i = 0; i < n * WORDS_PER_RESULT; i++)
        fprintf(out, "%08x\n", ddr_results[i]);
    fclose(out);

    printf("Keypoints: %d\n", n); 
    printf("Tid:  billede ind i DDR  %8.1f ms\n", t_image - t_start);
    printf("      FAST               %8.1f ms\n", t_fast - t_image);
    printf("      oFAST              %8.1f ms\n", t_ofast - t_fast);
    printf("      rBRIEF (FPGA)      %8.1f ms\n", t_rbrief - t_ofast);
    printf("Gemt: fpga_words.txt\n");

    close(fd);
    return 0;
}