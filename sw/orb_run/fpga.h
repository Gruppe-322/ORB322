/* fpga.h - adgang til DDR og AXI DMA via /dev/mem (kør som root).
 * Kun fpga.cpp kender til mmap og DMA-registre. */
#pragma once

#include <stdint.h>
#include <vector>
#include <opencv2/core.hpp>

/* De områder i DDR programmet bruger (adresser i config.h) */
struct FpgaMemory
{
    int fd;
    uint8_t *image;              /* billedet FPGA'en læser */
    uint32_t *keypoints;         /* ét keypoint-ord pr. keypoint */
    volatile uint32_t *results;  /* WORDS_PER_RESULT ord pr. keypoint */
};

/* Ét match-resultat fra FPGA'en */
struct Match
{
    int x, y;     /* position i billedet */
    int tmpl;     /* template-id 0-6 */
    int distance; /* Hamming-afstand, lavere = bedre */
    int index;    /* hvilken descriptor i templaten der matchede */
};

/* Åbn /dev/mem og map billede, keypoints, resultater og DMA. Returnerer false hvis /dev/mem
 * ikke kan åbnes; stopper programmet hvis en mapping fejler. */
bool fpga_open(FpgaMemory &mem);
void fpga_close(FpgaMemory &mem);

/* Kopiér et IMG_WIDTH x IMG_HEIGHT gråtonebillede ind i DDR, række for række */
void fpga_write_image(FpgaMemory &mem, const cv::Mat &img);

/* Trin 3: send keypoint-ordene gennem DMA'en til rBRIEF + matching, og vent på ét
 * resultat pr. keypoint. Keypoint-ordene skal allerede ligge i mem.keypoints. */
void run_rbrief(int n_keypoints);

/* Læs n resultater á WORDS_PER_RESULT ord */
std::vector<Match> read_results(const FpgaMemory &mem, int n);
