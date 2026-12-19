/*
 * Kompilér:  g++ -O2 -Wall -Wextra oFAST.cpp -o orb_run -I/usr/include/opencv4 \
 *                -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_features2d
 * Kør:       sudo ./orb_run billede.png [bredde længde [højde_m]]
 *            fx  sudo ./orb_run billede.png 57.047918 9.918557 550000
 *            Uden position bruges SAT_POS_LA/LO og SAT_ALTITUDE_M (Nordjyland.png).
 */

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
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
 *   0x1FD0_0000  resultater    1 MB     20 bytes pr. keypoint (match-resultat) -> adresse + 20*i
 *   0x1FE0_0000  (fri, 2 MB)
 *   0x2000_0000  (slut på DDR)
 * ====================================================================== */

#define IMAGE_ADDR 0x1F000000u
#define IMAGE_SIZE (IMG_WIDTH * IMG_HEIGHT)

#define KEYPOINT_ADDR 0x1FC00000u
#define KEYPOINT_SIZE 0x00100000u /* 1 MB */

#define RESULT_ADDR 0x1FD00000u
#define RESULT_SIZE 0x00100000u /* 1 MB */

/* Ét match-resultat pr. keypoint fra matching_dma_out.vhd: 5 ord
 *   ord 0: x   ord 1: y   ord 2: template-id (0-7)
 *   ord 3: Hamming-afstand (0-256, lavere = bedre)
 *   ord 4: hvilken descriptor i templaten der matchede            */
#define WORDS_PER_RESULT 5
#define BYTES_PER_RESULT (WORDS_PER_RESULT * 4)      /* 20 */
#define MAX_RESULTS (RESULT_SIZE / BYTES_PER_RESULT) /* 52.428 */

/* Templates: samme rækkefølge som ROM'erne i feature_matching_top.vhd */
#define N_TEMPLATES 8
static const char *TEMPLATE_NAMES[N_TEMPLATES] = {
    "borreholm", "dory", "hals", "Kridt", "frederikshavn", "lundoe", "testcenter", "mariager_fjord"};

/* Matches med større Hamming-afstand end dette ignoreres (justér efter første kørsel) */
#define MAX_DISTANCE 30

/* Billedet deles i firkanter på CELL_SIZE x CELL_SIZE pixels. For hver template findes
 * den firkant med flest matches; kun punkter i den og de 8 nabofirkanter beholdes. */
#define CELL_SIZE 256

/* En template bruges kun, hvis der er mindst så mange matches tilbage efter filtreringen */
#define MIN_MATCHES 5

/* Størrelse (bredde x højde i pixels) af template-billedet hver ROM er lavet fra.
 * Boksen tegnes i denne størrelse. Samme rækkefølge som TEMPLATE_NAMES. */
static const int TEMPLATE_W[N_TEMPLATES] = {316, 355, 308, 167, 205, 316, 301, 201};
static const int TEMPLATE_H[N_TEMPLATES] = {237, 266, 231, 167, 205, 237, 226, 201};

/* Én lys farve pr. template, så den kan ses på det mørke kort (OpenCV-rækkefølge: B, G, R) */
static const cv::Scalar TEMPLATE_COLORS[N_TEMPLATES] = {
    cv::Scalar(0, 255, 0),     /* grøn */
    cv::Scalar(80, 80, 255),   /* lys rød */
    cv::Scalar(180, 105, 255), /* pink */
    cv::Scalar(0, 255, 255),   /* gul */
    cv::Scalar(255, 0, 255),   /* magenta */
    cv::Scalar(255, 255, 0),   /* cyan */
    cv::Scalar(0, 128, 255),   /* orange */
    cv::Scalar(255, 255, 255), /* hvid */
};

/* Attitude-bestemmelse (fra attitude_determination.cpp)
 *
 * Kamera og satellit er sat til testbilledet assets/Nordjyland.png:
 *  - Billedet er et udsnit 1:1 af Sentinel-2-mosaikken (34,1 m pr. pixel, UTM 32N).
 *  - 34,1 m pr. pixel = det et kamera med 1,55 µm pixels og 25 mm linse ser fra 550 km lige ned
 *    (550 000 m * 0,00155 mm / 25 mm = 34,1 m). Derfor 25 mm og ikke 55 mm.
 *  - Satellitten står 550 km over billedets midte (pixel 2027,5 / 1519,5).
 *  Forventet resultat for Nordjyland.png: ca. 0 grader fra nadir.
 *  Til et rigtigt kamera: sæt FOCAL_LENGTH og satellittens position fra OBC/ADCS. */
#define UNIT_CELL_SIZE 0.00155   /* 1,55 µm: afstand mellem pixels på sensoren [mm] */
#define FOCAL_LENGTH 25.0        /* brændvidde [mm] */
#define RANSAC_THRESHOLD 1.0     /* grader: så meget må en vektor afvige og stadig være inlier */
#define SAT_POS_LA 57.047918     /* satellittens fodpunkt (bredde, længde) [grader, WGS84] */
#define SAT_POS_LO 9.918557
#define SAT_ALTITUDE_M 550000.0  /* højde over WGS84-ellipsoiden [m] */

/* Bredde- og længdegrad [grader, WGS84] for CENTRUM af hver template. Samme rækkefølge som TEMPLATE_NAMES.
 * Fundet sådan: template-billedet søgt i Nordjyland.png (cv::matchTemplate, score 0,97-0,99)
 * -> pixel i mosaikken (Nordjyland.png starter i mosaik-pixel 2540, 736)
 * -> UTM 32N via mosaikkens source_transform (simulated_camera_metadata.json) -> lat/lon.
 * NAN = ukendt: den template bruges så ikke til attitude (men tegnes stadig). */
static const double TEMPLATE_LAT[N_TEMPLATES] = {
    56.985924, /* borreholm        (852,5 / 1732,0 i Nordjyland.png) */
    56.825818, /* dory             (424,0 / 2255,5) */
    56.980815, /* hals             (2736,5 / 1727,0) */
    57.048151, /* Kridt            (2152,0 / 1517,0) */
    57.441125, /* frederikshavn */
    56.643910, /* lundoe           (662,5 / 2849,0) */
    57.063792, /* testcenter       (189,0 / 1478,5) */
    56.712793, /* mariager_fjord */
};
static const double TEMPLATE_LON[N_TEMPLATES] = {
    9.257693, 9.017177, 10.314718, 9.988544, 10.543960, 9.149709, 8.885147, 10.120675,
};

#define DMA_ADDR 0x40400000u /* fra Address Editor i Vivado */
#define DMA_SIZE 0x00010000u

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
    return kps;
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
 * Trin 3: rBRIEF + matching i FPGA'en
 * ====================================================================== */
static void run_rbrief(int n_keypoints)
{
    __sync_synchronize(); /* alle keypoint-ord er skrevet, før FPGA'en læser dem */

    /* Nulstil DMA'en og start begge kanaler */
    dma_write(MM2S_CONTROL, CONTROL_RESET);
    while (dma_read(MM2S_CONTROL) & CONTROL_RESET);
    dma_write(MM2S_CONTROL, CONTROL_RUN);
    dma_write(S2MM_CONTROL, CONTROL_RUN);

    /* Keypoints ind: alle på én gang */
    dma_write(MM2S_ADDRESS, KEYPOINT_ADDR);
    dma_write(MM2S_LENGTH, n_keypoints * 4);

    /* Resultater ud: ét keypoint ad gangen, fordi matcheren sætter tlast efter hvert */
    for (int i = 0; i < n_keypoints; i++)
    {
        dma_write(S2MM_ADDRESS, RESULT_ADDR + i * BYTES_PER_RESULT);
        dma_write(S2MM_LENGTH, BYTES_PER_RESULT);
        wait_done(S2MM_STATUS);
    }
    wait_done(MM2S_STATUS);
}

/* ======================================================================
 * Trin 4: læs match-resultaterne og find hvor hver template er
 * ====================================================================== */
struct Match
{
    int x, y;     /* position i billedet */
    int tmpl;     /* template-id 0-7 */
    int distance; /* Hamming-afstand, lavere = bedre */
    int index;    /* hvilken descriptor i templaten der matchede */
};

/* Læs n resultater á 5 ord. Ucachet hukommelse: ét 32-bit ord ad gangen. */
static std::vector<Match> read_results(const volatile uint32_t *results, int n)
{
    std::vector<Match> matches(n);
    for (int i = 0; i < n; i++)
    {
        const volatile uint32_t *r = results + i * WORDS_PER_RESULT; /* resultat nr. i */
        matches[i].x = (int)r[0];
        matches[i].y = (int)r[1];
        matches[i].tmpl = (int)r[2];
        matches[i].distance = (int)r[3];
        matches[i].index = (int)r[4];
    }
    return matches;
}

/* Hvor mange matches ligger under nogle afstande? Bruges til at vælge MAX_DISTANCE. */
static void print_distance_summary(const std::vector<Match> &matches)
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

/* En fundet template: hvor i billedet den er, og hvilke matches der blev brugt */
struct Landmark
{
    int id;                      /* template-id 0-7 */
    cv::Point center;            /* median af de beholdte matches = templatens centrum i billedet */
    std::vector<cv::Point> kept; /* de matches der overlevede filtreringen */
    int n_matches;               /* antal matches før filtreringen */
};

/* Fra alle match-resultater til én Landmark pr. fundet template:
 * 1) smid matches med for stor afstand væk (MAX_DISTANCE)
 * 2) grupper pr. template
 * 3) behold kun punkterne omkring det tætteste område (keep_densest)
 * 4) kræv mindst MIN_MATCHES tilbage; centrum = median af punkterne */
static std::vector<Landmark> find_landmarks(const std::vector<Match> &matches, int img_w, int img_h)
{
    std::vector<std::vector<cv::Point>> points(N_TEMPLATES); /* én liste pr. template */

    for (const Match &m : matches)
    {
        if (m.tmpl < 0 || m.tmpl >= N_TEMPLATES)
        {
            printf("Ugyldigt template-id %d ved (%d, %d)\n", m.tmpl, m.x, m.y);
            continue;
        }
        if (m.distance > MAX_DISTANCE)
            continue; /* for forskellig: ikke et rigtigt match */
        points[m.tmpl].push_back(cv::Point(m.x, m.y));
    }

    std::vector<Landmark> found;
    for (int t = 0; t < N_TEMPLATES; t++)
    {
        std::vector<cv::Point> kept = keep_densest(points[t], img_w, img_h);

        if ((int)kept.size() < MIN_MATCHES)
        {
            printf("%-18s ikke fundet (%d matches, %d efter filtrering)\n", TEMPLATE_NAMES[t],
                   (int)points[t].size(), (int)kept.size());
            continue; /* for få matches */
        }

        Landmark lm;
        lm.id = t;
        lm.center = median_point(kept);
        lm.kept = kept;
        lm.n_matches = (int)points[t].size();
        found.push_back(lm);

        printf("%-18s %5d matches, %4d beholdt, centrum (%d, %d)\n", TEMPLATE_NAMES[t],
               lm.n_matches, (int)kept.size(), lm.center.x, lm.center.y);
    }
    return found;
}

/* Én farvet boks pr. fundet template. Billedet gemmes i halv størrelse. */
static void draw_matches(const cv::Mat &img, const std::vector<Landmark> &landmarks, const char *path)
{
    cv::Mat out;
    cv::cvtColor(img, out, cv::COLOR_GRAY2BGR); /* 3 kanaler, så boksene kan have farve */

    for (const Landmark &lm : landmarks)
    {
        int t = lm.id;
        const cv::Scalar &color = TEMPLATE_COLORS[t];

        /* 1) Boksen har templatens størrelse og centreres på medianen af punkterne */
        cv::Rect box(lm.center.x - TEMPLATE_W[t] / 2, lm.center.y - TEMPLATE_H[t] / 2,
                     TEMPLATE_W[t], TEMPLATE_H[t]);
        box &= cv::Rect(0, 0, img.cols, img.rows); /* skær boksen til, så den er inde i billedet */

        /* 2) De matches der blev brugt, som små prikker (radius 8 bliver til 4 efter halvering) */
        for (const cv::Point &p : lm.kept)
            cv::circle(out, p, 8, color, cv::FILLED);

        cv::rectangle(out, box, color, 6);

        /* 3) Navnet: sort tekst på en udfyldt bjælke i templatens farve, lige over boksen.
         *    Er der ikke plads over boksen (øverst i billedet), lægges bjælken i boksens top. */
        const double scale = 2.0;
        const int thickness = 4;
        int baseline = 0;
        cv::Size text = cv::getTextSize(TEMPLATE_NAMES[t], cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
        int bar_h = text.height + baseline + 20; /* 10 pixels luft over og under teksten */
        int bar_y = box.y - bar_h;               /* bjælkens top */
        if (bar_y < 0)
            bar_y = box.y;
        cv::rectangle(out, cv::Rect(box.x, bar_y, text.width + 20, bar_h), color, cv::FILLED);
        cv::putText(out, TEMPLATE_NAMES[t], cv::Point(box.x + 10, bar_y + 10 + text.height),
                    cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(0, 0, 0), thickness);
    }

    cv::Mat small;
    cv::resize(out, small, cv::Size(), 0.5, 0.5, cv::INTER_AREA); /* kun til visning */
    if (!cv::imwrite(path, small))
        printf("Kunne ikke gemme %s\n", path);
}

/* ======================================================================
 * Trin 5: attitude-bestemmelse (TRIAD + RANSAC)
 * Kopieret fra attitude_determination.cpp, afsnit 1-5.
 * Dens afsnit 6 (FPGA-flag på 0x43C00000 og read_results_from_fpga) er IKKE med:
 * run_rbrief venter allerede på DMA'en, og read_results/find_landmarks giver punkterne.
 * ====================================================================== */

/* --- 1. 3D-vektor og 3x3-matrix --- */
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
    double m[3][3]; /* [række][søjle] */
};

static double dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

static Vec3 cross(const Vec3 &a, const Vec3 &b)
{
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

static double norm(const Vec3 &v) { return std::sqrt(dot(v, v)); }

static Vec3 normalize(const Vec3 &v)
{
    double n = norm(v);
    if (n < 1e-12)
        return {0.0, 0.0, 0.0};
    return v / n;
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

/* 3x3-matrix ud fra tre søjlevektorer (til TRIAD) */
static Mat3 make_basis(const Vec3 &col0, const Vec3 &col1, const Vec3 &col2)
{
    Mat3 M{};
    M.m[0][0] = col0.x; M.m[0][1] = col1.x; M.m[0][2] = col2.x;
    M.m[1][0] = col0.y; M.m[1][1] = col1.y; M.m[1][2] = col2.y;
    M.m[2][0] = col0.z; M.m[2][1] = col1.z; M.m[2][2] = col2.z;
    return M;
}

/* Vinkel i radianer mellem to vektorer */
static double angle_between_rad(const Vec3 &u, const Vec3 &v)
{
    double cos_theta = dot(normalize(u), normalize(v));
    cos_theta = std::max(-1.0, std::min(1.0, cos_theta)); /* hold i [-1, 1], ellers kan acos give NaN */
    return std::acos(cos_theta);
}

/* --- 2. Datastrukturer --- */
struct CameraParams
{
    double pixel_pitch_mm;  /* p [mm] */
    double focal_length_mm; /* f [mm] */
    int width_px;
    int height_px;
};

struct VectorPair
{
    int id;     /* landmark-id (så RANSAC ikke parrer en landmark med sig selv) */
    Vec3 C_hat; /* enhedsvektor i kameraets koordinater (sigtelinje til landmark) */
    Vec3 W_hat; /* enhedsvektor i ECEF (fra satellit til landmark) */
};

/* --- 3. Koordinat-omregning og TRIAD --- */
static const double DEG2RAD = M_PI / 180.0;
static const double RAD2DEG = 180.0 / M_PI;
/* WGS84-ellipsoiden (samme jordmodel som simulatoren i tools/imageMosaicGenerator) */
static const double WGS84_A = 6378137.0;                    /* halve storakse [m] */
static const double WGS84_F = 1.0 / 298.257223563;          /* fladtrykning */
static const double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);   /* excentricitet i anden */

/* (bredde, længde, højde over ellipsoiden) -> ECEF-position [m]
 * N = afstanden fra jordaksen langs ellipsoidens normal, ved den bredde. */
static Vec3 latlon_to_ecef(double lat_deg, double lon_deg, double height_m = 0.0)
{
    double phi = lat_deg * DEG2RAD;
    double lambda = lon_deg * DEG2RAD;
    double N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * std::sin(phi) * std::sin(phi));
    return {(N + height_m) * std::cos(phi) * std::cos(lambda),
            (N + height_m) * std::cos(phi) * std::sin(lambda),
            (N * (1.0 - WGS84_E2) + height_m) * std::sin(phi)};
}

/* Lodret op (ellipsoidens normal) ved (bredde, længde), som enhedsvektor i ECEF.
 * Nadir = minus denne. Det er samme definition af nadir som i simulatoren. */
static Vec3 local_up_ecef(double lat_deg, double lon_deg)
{
    double phi = lat_deg * DEG2RAD;
    double lambda = lon_deg * DEG2RAD;
    return {std::cos(phi) * std::cos(lambda), std::cos(phi) * std::sin(lambda), std::sin(phi)};
}

/* Pixel (x, y) -> enhedsvektor i kameraets koordinater
 * +x til højre, +y nedad, +z ud langs kameraets akse. (0, 0) er midten af billedet. */
static Vec3 pixel_to_los_unit(double x_raw, double y_raw, const CameraParams &cam)
{
    double cx = (cam.width_px - 1.0) * 0.5;  /* 2027,5 */
    double cy = (cam.height_px - 1.0) * 0.5; /* 1519,5 */
    double d_x = (x_raw - cx) * cam.pixel_pitch_mm;
    double d_y = (y_raw - cy) * cam.pixel_pitch_mm;
    return normalize(Vec3{d_x, d_y, cam.focal_length_mm});
}

/* Landmark og satellit i ECEF -> enhedsvektor fra satellit til landmark */
static Vec3 landmark_to_rel_unit(const Vec3 &P_landmark, const Vec3 &P_sat)
{
    return normalize(P_landmark - P_sat);
}

/* TRIAD med to vektorpar -> rotationsmatrix A_hat (kamera -> ECEF) */
static bool compute_triad(const VectorPair &p1, const VectorPair &p2, Mat3 &A_hat)
{
    Vec3 cross_C = cross(p1.C_hat, p2.C_hat);
    Vec3 cross_W = cross(p1.W_hat, p2.W_hat);

    /* Næsten parallelle vektorer: krydsproduktet kan ikke normaliseres sikkert */
    if (norm(cross_C) < 1e-9 || norm(cross_W) < 1e-9)
        return false;

    Vec3 M_B = normalize(cross_C);
    Vec3 M_R = normalize(cross_W);

    Mat3 W_basis = make_basis(p1.W_hat, M_R, cross(p1.W_hat, M_R));
    Mat3 C_basis = make_basis(p1.C_hat, M_B, cross(p1.C_hat, M_B));

    /* A_hat = [W_1 | M_R | W_1 x M_R] * [C_1 | M_B | C_1 x M_B]^T */
    A_hat = mat_mul(W_basis, transpose(C_basis));
    return true;
}

/* --- 4. RANSAC + endelig TRIAD på to gennemsnitlige inlier-grupper --- */
static bool estimate_attitude_ransac(const std::vector<VectorPair> &pairs,
                                     double inlier_thresh_deg, Mat3 &best_A_final)
{
    const size_t N = pairs.size();
    if (N < 2)
        return false;

    const double thresh_rad = inlier_thresh_deg * DEG2RAD;
    size_t min_outliers = std::numeric_limits<size_t>::max();
    double best_inlier_error_sum = std::numeric_limits<double>::max();
    std::vector<size_t> best_inliers;

    /* Prøv alle par (i, j) af forskellige landmarks som gæt på rotationen */
    for (size_t i = 0; i < N; ++i)
    {
        for (size_t j = i + 1; j < N; ++j)
        {
            if (pairs[i].id == pairs[j].id)
                continue;

            Mat3 A_cand{};
            if (!compute_triad(pairs[i], pairs[j], A_cand))
                continue;

            std::vector<size_t> current_inliers;
            size_t outliers = 0;
            double inlier_error_sum = 0.0;

            /* Test alle observationer mod gættet */
            for (size_t k = 0; k < N; ++k)
            {
                Vec3 W_pred = mat_vec_mul(A_cand, pairs[k].C_hat);
                double err_rad = angle_between_rad(W_pred, pairs[k].W_hat);
                if (err_rad <= thresh_rad)
                {
                    current_inliers.push_back(k);
                    inlier_error_sum += err_rad;
                }
                else
                    ++outliers;
            }

            /* Færrest outliers vinder; ved lighed vinder mindst samlet fejl */
            if (outliers < min_outliers ||
                (outliers == min_outliers && inlier_error_sum < best_inlier_error_sum))
            {
                min_outliers = outliers;
                best_inlier_error_sum = inlier_error_sum;
                best_inliers = current_inliers;
            }
        }
    }

    if (best_inliers.size() < 2)
        return false;

    /* Sorter inliers efter x på sensoren og del dem i to grupper,
     * så de to gennemsnitsvektorer ikke peger i næsten samme retning */
    std::vector<size_t> sorted_inliers = best_inliers;
    std::sort(sorted_inliers.begin(), sorted_inliers.end(),
              [&pairs](size_t a, size_t b) { return pairs[a].C_hat.x < pairs[b].C_hat.x; });

    size_t mid = sorted_inliers.size() / 2;
    Vec3 avg_C1{0, 0, 0}, avg_W1{0, 0, 0}, avg_C2{0, 0, 0}, avg_W2{0, 0, 0};
    for (size_t idx = 0; idx < mid; ++idx)
    {
        avg_C1 = avg_C1 + pairs[sorted_inliers[idx]].C_hat;
        avg_W1 = avg_W1 + pairs[sorted_inliers[idx]].W_hat;
    }
    for (size_t idx = mid; idx < sorted_inliers.size(); ++idx)
    {
        avg_C2 = avg_C2 + pairs[sorted_inliers[idx]].C_hat;
        avg_W2 = avg_W2 + pairs[sorted_inliers[idx]].W_hat;
    }

    VectorPair group1{-1, normalize(avg_C1), normalize(avg_W1)};
    VectorPair group2{-2, normalize(avg_C2), normalize(avg_W2)};
    return compute_triad(group1, group2, best_A_final);
}

/* --- 5. Vinkel mellem kameraets retning og nadir --- */
/* nadir_ecef = enhedsvektor lige ned (minus ellipsoidens normal under satellitten) */
static double compute_nadir_angle_deg(const Mat3 &A_hat, const Vec3 &nadir_ecef)
{
    /* Kameraets akse i ECEF = A_hat * [0, 0, 1] = 3. søjle i A_hat */
    Vec3 v_cam = normalize(Vec3{A_hat.m[0][2], A_hat.m[1][2], A_hat.m[2][2]});
    return angle_between_rad(v_cam, nadir_ecef) * RAD2DEG;
}

/* Alt hvad attitude-beregningen skal vide om kamera og satellit for ét billede */
struct AttitudeSetup
{
    CameraParams cam;
    Vec3 P_sat;      /* satellittens position i ECEF [m] */
    Vec3 nadir_ecef; /* enhedsvektor lige ned under satellitten */
};

/* Opsætning for en satellit med fodpunkt (lat, lon) og højden alt_m.
 * Uden argumenter på kommandolinjen bruges SAT_POS_LA/LO og SAT_ALTITUDE_M. */
static AttitudeSetup attitude_setup(double lat_deg, double lon_deg, double alt_m)
{
    AttitudeSetup s;
    s.cam = CameraParams{UNIT_CELL_SIZE, FOCAL_LENGTH, IMG_WIDTH, IMG_HEIGHT};
    s.P_sat = latlon_to_ecef(lat_deg, lon_deg, alt_m);
    s.nadir_ecef = local_up_ecef(lat_deg, lon_deg) * -1.0;
    return s;
}

/* Tal fra kommandolinjen. Returnerer false, hvis teksten ikke er et helt tal. */
static bool parse_number(const char *text, double &value)
{
    char *end = NULL;
    value = strtod(text, &end);
    return end != text && *end == '\0' && std::isfinite(value);
}

/* Bind det hele sammen: fundne landmarks -> vektorpar -> RANSAC/TRIAD -> nadir-vinkel.
 * Returnerer false (og skriver hvorfor), hvis der ikke kan beregnes en attitude. */
static bool estimate_attitude(const std::vector<Landmark> &landmarks, const AttitudeSetup &setup,
                              Mat3 &A_hat, double &nadir_deg)
{
    const CameraParams &cam = setup.cam;
    const Vec3 &P_sat = setup.P_sat;

    std::vector<VectorPair> pairs;
    for (const Landmark &lm : landmarks)
    {
        double lat = TEMPLATE_LAT[lm.id];
        double lon = TEMPLATE_LON[lm.id];
        if (std::isnan(lat) || std::isnan(lon))
        {
            printf("Attitude: %s har ingen koordinater (TEMPLATE_LAT/LON) - springes over\n",
                   TEMPLATE_NAMES[lm.id]);
            continue;
        }
        VectorPair vp;
        vp.id = lm.id;
        vp.C_hat = pixel_to_los_unit(lm.center.x, lm.center.y, cam);
        vp.W_hat = landmark_to_rel_unit(latlon_to_ecef(lat, lon), P_sat);
        pairs.push_back(vp);
    }

    if (pairs.size() < 2)
    {
        printf("Attitude: kræver mindst 2 landmarks med koordinater, har %d\n", (int)pairs.size());
        return false;
    }
    if (pairs.size() == 2)
        printf("Attitude: kun 2 landmarks - RANSAC kan ikke opdage et forkert match\n");

    if (!estimate_attitude_ransac(pairs, RANSAC_THRESHOLD, A_hat))
    {
        printf("Attitude: RANSAC/TRIAD fandt ingen løsning\n");
        return false;
    }
    nadir_deg = compute_nadir_angle_deg(A_hat, setup.nadir_ecef);
    return true;
}

/* ======================================================================
 * Hovedprogram
 * ====================================================================== */
int main(int argc, char **argv)
{
    /* billede, evt. + bredde længde, evt. + højde */
    if (argc != 2 && argc != 4 && argc != 5)
    {
        printf("Brug: %s billede.png [bredde længde [højde_m]]\n", argv[0]);
        printf("  bredde/længde: satellittens fodpunkt i grader (WGS84), fx 57.047918 9.918557\n");
        printf("  højde_m: satellittens højde over ellipsoiden i meter (standard %.0f)\n", SAT_ALTITUDE_M);
        printf("  Uden position bruges %.6f %.6f (Nordjyland.png)\n", SAT_POS_LA, SAT_POS_LO);
        return 1;
    }

    /* Satellittens position: fra kommandolinjen, ellers fra #define'erne øverst */
    double sat_lat = SAT_POS_LA, sat_lon = SAT_POS_LO, sat_alt = SAT_ALTITUDE_M;
    if (argc >= 4)
    {
        if (!parse_number(argv[2], sat_lat) || !parse_number(argv[3], sat_lon) ||
            sat_lat < -90.0 || sat_lat > 90.0 || sat_lon < -180.0 || sat_lon > 180.0)
        {
            printf("Ugyldig position: '%s' '%s' (bredde -90..90, længde -180..180 grader)\n",
                   argv[2], argv[3]);
            return 1;
        }
    }
    if (argc == 5)
    {
        if (!parse_number(argv[4], sat_alt) || sat_alt <= 0.0)
        {
            printf("Ugyldig højde: '%s' (meter, større end 0)\n", argv[4]);
            return 1;
        }
    }
    printf("Satellit: %.6f N, %.6f E, %.0f m %s\n", sat_lat, sat_lon, sat_alt,
           argc >= 4 ? "(fra kommandolinjen)" : "(standard fra #define)");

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
    double t_load = now_ms();

    /* Sløring til rBRIEF, præcis som OpenCV's ORB gør: 7 x 7 Gauss, sigma 2.
     * Template-ROM'erne er lavet med OpenCV ORB, som sammenligner pixelpar i et sløret billede.
     * Uden sløring vender små støjforskelle mange af de 256 bits, og afstandene bliver for store.
     * Kun rBRIEF (i FPGA'en) bruger det slørede billede. FAST og vinklen bruger stadig 'img'. */
    cv::Mat blurred;
    cv::GaussianBlur(img, blurred, cv::Size(7, 7), 2, 2, cv::BORDER_REFLECT_101);
    double t_blur = now_ms();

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

    /* Det SLØREDE billede ind i DDR, række for række (det er det, FPGA'en læser) */
    for (int row = 0; row < IMG_HEIGHT; row++)
        memcpy(ddr_image + row * IMG_WIDTH, blurred.ptr<uint8_t>(row), IMG_WIDTH);
    double t_image = now_ms();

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
    double t_fast = now_ms();

    /* Trin 2: oFAST - keypoint-ordene skrives direkte i DDR */
    for (int i = 0; i < n; i++)
    {
        int x = (int)lroundf(kps[i].pt.x);
        int y = (int)lroundf(kps[i].pt.y);
        ddr_keypoints[i] = keypoint_word(x, y, angle_step(img, x, y));
    }
    double t_ofast = now_ms();

    /* Trin 3: rBRIEF + matching i FPGA'en */
    run_rbrief(n);
    double t_rbrief = now_ms();

    /* Trin 4: læs resultaterne */
    std::vector<Match> matches = read_results((const volatile uint32_t *)ddr_results, n);

    /* Tjek: resultat i skal høre til keypoint i (matcheren sender x og y tilbage) */
    int out_of_step = 0;
    for (int i = 0; i < n; i++)
        if (matches[i].x != (int)lroundf(kps[i].pt.x) || matches[i].y != (int)lroundf(kps[i].pt.y))
            out_of_step++;
    if (out_of_step > 0)
        printf("ADVARSEL: %d resultater passer ikke med deres keypoint\n", out_of_step);
    print_distance_summary(matches);

    /* Én position pr. fundet template */
    std::vector<Landmark> landmarks = find_landmarks(matches, img.cols, img.rows);
    double t_read = now_ms();

    /* Tegn bokse og gem (på det skarpe billede) */
    draw_matches(img, landmarks, "output.jpg");
    double t_draw = now_ms();

    /* Trin 5: attitude */
    Mat3 A_hat{};
    double nadir_deg = 0.0;
    if (estimate_attitude(landmarks, attitude_setup(sat_lat, sat_lon, sat_alt), A_hat, nadir_deg))
    {
        printf("Rotationsmatrix A (kamera -> ECEF):\n");
        for (int r = 0; r < 3; r++)
            printf("  %9.5f %9.5f %9.5f\n", A_hat.m[r][0], A_hat.m[r][1], A_hat.m[r][2]);
        printf("Vinkel fra nadir: %.3f grader\n", nadir_deg);
    }
    double t_attitude = now_ms();

    printf("Keypoints: %d\n", n);
    printf("Tid:  indlæs billede         %8.1f ms\n", t_load - t_start);
    printf("      sløring (Gauss 7x7)    %8.1f ms\n", t_blur - t_load);
    printf("      billede ind i DDR      %8.1f ms\n", t_image - t_blur);
    printf("      FAST                   %8.1f ms\n", t_fast - t_image);
    printf("      oFAST                  %8.1f ms\n", t_ofast - t_fast);
    printf("      rBRIEF + matching      %8.1f ms\n", t_rbrief - t_ofast);
    printf("      læs + find templates   %8.1f ms\n", t_read - t_rbrief);
    printf("      tegn + gem output.jpg  %8.1f ms\n", t_draw - t_read);
    printf("      attitude               %8.1f ms\n", t_attitude - t_draw);
    printf("Gemt: output.jpg\n");

    close(fd);
    return 0;
}
