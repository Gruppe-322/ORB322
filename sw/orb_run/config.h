/* config.h - alle adresser og indstillinger for orb_run samlet ét sted.
 * Templates (navne, størrelser, koordinater, farver) står i templates.cpp. */
#pragma once

/* ======================================================================
 * Billede
 * ====================================================================== */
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
 * Hukommelseskort (DDR)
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
 *   ord 0: x   ord 1: y   ord 2: template-id (0-6)
 *   ord 3: Hamming-afstand (0-256, lavere = bedre)
 *   ord 4: hvilken descriptor i templaten der matchede            */
#define WORDS_PER_RESULT 5
#define BYTES_PER_RESULT (WORDS_PER_RESULT * 4)      /* 20 */
#define MAX_RESULTS (RESULT_SIZE / BYTES_PER_RESULT) /* 52.428 */

#define DMA_ADDR 0x40400000u /* fra Address Editor i Vivado */
#define DMA_SIZE 0x00010000u

/* ======================================================================
 * Filtrering af matches (landmarks.cpp)
 * ====================================================================== */
/* Matches med større Hamming-afstand end dette ignoreres (justér efter første kørsel) */
#define MAX_DISTANCE 30

/* Billedet deles i firkanter på CELL_SIZE x CELL_SIZE pixels. For hver template findes
 * den firkant med flest matches; kun punkter i den og de 8 nabofirkanter beholdes. */
#define CELL_SIZE 256

/* En template bruges kun, hvis der er mindst så mange matches tilbage efter filtreringen */
#define MIN_MATCHES 5

/* ======================================================================
 * Attitude-bestemmelse (attitude.cpp)
 *
 * Kamera og satellit er sat til testbilledet assets/Nordjyland.png:
 *  - Billedet er et udsnit 1:1 af Sentinel-2-mosaikken (34,1 m pr. pixel, UTM 32N).
 *  - 34,1 m pr. pixel = det et kamera med 1,55 µm pixels og 25 mm linse ser fra 550 km lige ned
 *    (550 000 m * 0,00155 mm / 25 mm = 34,1 m). Derfor 25 mm og ikke 55 mm.
 *  - Satellitten står 550 km over billedets midte (pixel 2027,5 / 1519,5).
 *  Forventet resultat for Nordjyland.png: ca. 0 grader fra nadir.
 *  Til et rigtigt kamera: sæt FOCAL_LENGTH og satellittens position fra OBC/ADCS.
 * ====================================================================== */
#define UNIT_CELL_SIZE 0.00155   /* 1,55 µm: afstand mellem pixels på sensoren [mm] */
#define FOCAL_LENGTH 25.0        /* brændvidde [mm] */
#define RANSAC_THRESHOLD 1.0     /* grader: så meget må en vektor afvige og stadig være inlier */
/* Standard-position (Nordjyland.png). Kan overskrives fra kommandolinjen, se main.cpp. */
#define SAT_POS_LA 57.047918     /* satellittens fodpunkt (bredde) [grader, WGS84] */
#define SAT_POS_LO 9.918557      /* satellittens fodpunkt (længde) [grader, WGS84] */
#define SAT_ALTITUDE_M 550000.0  /* højde over jordoverfladen (kuglen) [m] */
#define EARTH_RADIUS_M 6371000.0 /* R i kugle-tilnærmelsen af Jorden [m] (middelradius) */
