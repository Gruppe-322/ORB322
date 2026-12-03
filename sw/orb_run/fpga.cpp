/* fpga.cpp - /dev/mem, mmap og AXI DMA */
#include "fpga.h"
#include "config.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>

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

static volatile uint32_t *dma; /* peger på DMA'ens registre */

static void dma_write(uint32_t reg, uint32_t value) { dma[reg / 4] = value; }
static uint32_t dma_read(uint32_t reg) { return dma[reg / 4]; }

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

bool fpga_open(FpgaMemory &mem)
{
    mem.fd = open("/dev/mem", O_RDWR | O_SYNC); /* O_SYNC = ingen cache */
    if (mem.fd < 0)
        return false;
    mem.image = (uint8_t *)map_physical(mem.fd, IMAGE_ADDR, IMAGE_SIZE);
    mem.keypoints = (uint32_t *)map_physical(mem.fd, KEYPOINT_ADDR, KEYPOINT_SIZE);
    mem.results = (volatile uint32_t *)map_physical(mem.fd, RESULT_ADDR, RESULT_SIZE);
    dma = (volatile uint32_t *)map_physical(mem.fd, DMA_ADDR, DMA_SIZE);
    return true;
}

void fpga_close(FpgaMemory &mem)
{
    close(mem.fd);
}

void fpga_write_image(FpgaMemory &mem, const cv::Mat &img)
{
    for (int row = 0; row < IMG_HEIGHT; row++)
        memcpy(mem.image + row * IMG_WIDTH, img.ptr<uint8_t>(row), IMG_WIDTH);
}

void run_rbrief(int n_keypoints)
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

/* Ucachet hukommelse: ét 32-bit ord ad gangen */
std::vector<Match> read_results(const FpgaMemory &mem, int n)
{
    std::vector<Match> matches(n);
    for (int i = 0; i < n; i++)
    {
        const volatile uint32_t *r = mem.results + i * WORDS_PER_RESULT; /* resultat nr. i */
        matches[i].x = (int)r[0];
        matches[i].y = (int)r[1];
        matches[i].tmpl = (int)r[2];
        matches[i].distance = (int)r[3];
        matches[i].index = (int)r[4];
    }
    return matches;
}
