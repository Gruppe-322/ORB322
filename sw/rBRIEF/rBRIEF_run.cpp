/*
 * rbrief_run.c - Kører rBRIEF-hardwaren på ZedBoardet (PetaLinux)
 *
 * 1. Lægger image.raw og keypoints.bin ind i DDR
 * 2. Starter AXI DMA: keypoints ind, descriptors ud
 * 3. Gemmer resultatet i fpga_words.txt (samme format som golden_fpga_words.txt)
 *
 * Kør som root:  ./rbrief_run
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>

/* ---- Adresser (skal passe med orb_pkg.vhd og Address Editor) ---------- */
#define IMG_ADDR      0x1F000000u
#define IMG_SIZE      (4056u * 3040u)        /* 12.330.240 bytes */
#define KP_ADDR       0x1FC00000u
#define DESC_ADDR     0x1FD00000u
#define AREA_SIZE     0x00100000u            /* 1 MB til keypoints / descriptors */
#define DMA_ADDR      0x40400000u
#define DMA_SIZE      0x00010000u

#define WORDS_PER_KP  9                      /* keypoint-ord + 8 descriptor-ord */
#define BYTES_PER_KP  (WORDS_PER_KP * 4)     /* 36 bytes */

/* ---- AXI DMA-registre (offset fra DMA_ADDR, se PG021) ------------------ */
#define MM2S_DMACR    0x00   /* læsekanal: styring  */
#define MM2S_DMASR    0x04   /* læsekanal: status   */
#define MM2S_SA       0x18   /* læsekanal: kildeadresse */
#define MM2S_LENGTH   0x28   /* læsekanal: antal bytes (starter overførslen) */
#define S2MM_DMACR    0x30   /* skrivekanal: styring */
#define S2MM_DMASR    0x34   /* skrivekanal: status  */
#define S2MM_DA       0x48   /* skrivekanal: destinationsadresse */
#define S2MM_LENGTH   0x58   /* skrivekanal: maks. antal bytes (starter overførslen) */

#define DMACR_RUN     0x1    /* bit 0: Run/Stop */
#define DMACR_RESET   0x4    /* bit 2: Reset    */
#define DMASR_DONE    0x1000 /* bit 12: overførsel færdig (IOC) - nulstilles ved at skrive 1 */
#define DMASR_ERRORS  0x70   /* bit 4-6: fejl */

static volatile uint32_t *dma;   /* DMA'ens registre */

static void dma_write(uint32_t offset, uint32_t value) { dma[offset / 4] = value; }
static uint32_t dma_read(uint32_t offset)              { return dma[offset / 4]; }

/* Map et fysisk adresseområde ind i programmets hukommelse */
static void *map_physical(int fd, uint32_t addr, uint32_t size)
{
    void *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, addr);
    if (p == MAP_FAILED) {
        printf("mmap fejlede for 0x%08x\n", addr);
        exit(1);
    }
    return p;
}

/* Læs en hel fil ind på en adresse; returnerer antal bytes */
static long load_file(const char *name, void *dest, long max_size)
{
    FILE *f = fopen(name, "rb");
    if (!f) {
        printf("Kunne ikke åbne %s\n", name);
        exit(1);
    }
    long n = fread(dest, 1, max_size, f);
    fclose(f);
    return n;
}

/* Vent til en overførsel er færdig, og nulstil "færdig"-bitten igen */
static int wait_done(uint32_t status_reg)
{
    for (long i = 0; i < 100000000; i++) {
        uint32_t sr = dma_read(status_reg);
        if (sr & DMASR_ERRORS) {
            printf("DMA-fejl: status = 0x%08x\n", sr);
            return -1;
        }
        if (sr & DMASR_DONE) {
            dma_write(status_reg, DMASR_DONE);    /* skriv 1 = nulstil */
            return 0;
        }
    }
    printf("Timeout: status = 0x%08x\n", dma_read(status_reg));
    return -1;
}

int main(void)
{
    /* 1. Åbn den fysiske hukommelse. O_SYNC = ingen cache */
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        printf("Kunne ikke åbne /dev/mem (kør som root)\n");
        return 1;
    }

    uint8_t  *img   = (uint8_t  *)map_physical(fd, IMG_ADDR,  IMG_SIZE);
    uint32_t *kps   = (uint32_t *)map_physical(fd, KP_ADDR,   AREA_SIZE);
    uint32_t *descs = (uint32_t *)map_physical(fd, DESC_ADDR, AREA_SIZE);
    dma             = (volatile uint32_t *)map_physical(fd, DMA_ADDR, DMA_SIZE);

    /* 2. Læg data ind i DDR */
    long img_bytes = load_file("image.raw", img, IMG_SIZE);
    long kp_bytes  = load_file("keypoints.bin", kps, AREA_SIZE);
    int  n_kp      = kp_bytes / 4;
    printf("Billede: %ld bytes, keypoints: %d\n", img_bytes, n_kp);
    if (img_bytes != IMG_SIZE) {
        printf("Advarsel: billedet har ikke den forventede størrelse\n");
    }

    /* 3. Nulstil DMA'en og sæt begge kanaler i gang */
    dma_write(MM2S_DMACR, DMACR_RESET);
    while (dma_read(MM2S_DMACR) & DMACR_RESET)
        ;                                         /* vent til reset er færdig */
    dma_write(MM2S_DMACR, DMACR_RUN);
    dma_write(S2MM_DMACR, DMACR_RUN);

    /* 4. Send ALLE keypoints ind i én overførsel */
    dma_write(MM2S_SA, KP_ADDR);
    dma_write(MM2S_LENGTH, n_kp * 4);             /* starter læsningen */

    /* 5. Modtag resultatet: én overførsel pr. keypoint,
     *    fordi rBRIEF sætter tlast efter hver 9. ord      */
    for (int i = 0; i < n_kp; i++) {
        dma_write(S2MM_DA, DESC_ADDR + i * BYTES_PER_KP);
        dma_write(S2MM_LENGTH, BYTES_PER_KP);     /* starter skrivningen */
        if (wait_done(S2MM_DMASR) != 0) {
            printf("Stoppede ved keypoint %d\n", i);
            return 1;
        }
    }
    if (wait_done(MM2S_DMASR) != 0)
        return 1;
    printf("Færdig: %d keypoints behandlet\n", n_kp);

    /* 6. Gem resultatet i samme format som golden-modellen */
    FILE *out = fopen("fpga_words.txt", "w");
    for (int i = 0; i < n_kp * WORDS_PER_KP; i++)
        fprintf(out, "%08x\n", descs[i]);
    fclose(out);
    printf("Gemt: fpga_words.txt\n");

    close(fd);
    return 0;
}