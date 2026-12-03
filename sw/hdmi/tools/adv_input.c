/*
 * adv_input.c - try the ADV7511 "input style" and "bit justification"
 * settings while a picture is on the screen, to find the combination that
 * matches how the ZedBoard wires the 16 video data pins.
 *
 * These two settings decide which of the chip's 24 data pins it reads
 * brightness (Y) and colour (Cb/Cr) from. Only pins D8..D23 are wired on the
 * ZedBoard, so a wrong choice makes it read brightness from unconnected pins:
 * white and grey turn black, strong colours come out wrong.
 *
 * Run AFTER hdmi_start.sh, with testbars.png on the screen:
 *   ./adv_input sweep          step through all 9 combinations (Enter = next)
 *   ./adv_input 3 right        set one combination (style 1-3,
 *                              justification evenly|right|left)
 *   ./adv_input show           print the current setting
 *   ./adv_input dump           print all 256 chip registers
 *
 * Talks to the AXI IIC block directly at 0x41600000 through /dev/mem (no
 * Linux I2C driver needed), like hdmi_init on this board.
 *
 * Build: arm-linux-gnueabihf-gcc -O2 -static -o adv_input adv_input.c
 */
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define ADV7511_ADDR 0x39
#define AXI_IIC_BASE 0x41600000UL   /* from the overlay / Address Editor */

/* AXI IIC registers (Xilinx PG090), used in "dynamic" mode */
#define IIC_SOFTR    0x040
#define IIC_CR       0x100
#define IIC_SR       0x104
#define IIC_TX_FIFO  0x108
#define IIC_RX_FIFO  0x10C
#define IIC_RX_PIRQ  0x120
#define SR_BB        (1u << 2)      /* bus busy */
#define SR_RX_EMPTY  (1u << 6)
#define SR_TX_EMPTY  (1u << 7)
#define TX_START     0x100
#define TX_STOP      0x200

static volatile uint32_t *iic;
static uint32_t ird(unsigned off)             { return iic[off / 4]; }
static void     iwr(unsigned off, uint32_t v) { iic[off / 4] = v; }

static int wait_for(uint32_t mask, uint32_t want)
{
    for (int i = 0; i < 20000; i++) {            /* ~200 ms */
        if ((ird(IIC_SR) & mask) == want) return 0;
        usleep(10);
    }
    return -1;
}

static void iic_init(void)
{
    iwr(IIC_SOFTR, 0xA);                         /* soft reset */
    usleep(1000);
    iwr(IIC_RX_PIRQ, 0x0F);
    iwr(IIC_CR, 0x2);                            /* reset TX FIFO */
    iwr(IIC_CR, 0x1);                            /* enable */
    usleep(1000);
}

static int wr(uint8_t reg, uint8_t val)
{
    if (wait_for(SR_BB, 0)) { iic_init(); }
    iwr(IIC_TX_FIFO, TX_START | (ADV7511_ADDR << 1));
    iwr(IIC_TX_FIFO, reg);
    iwr(IIC_TX_FIFO, TX_STOP | val);
    if (wait_for(SR_TX_EMPTY | SR_BB, SR_TX_EMPTY)) {
        fprintf(stderr, "write reg 0x%02X timed out\n", reg);
        iic_init();
        return -1;
    }
    return 0;
}

static int rd(uint8_t reg)
{
    if (wait_for(SR_BB, 0)) { iic_init(); }
    while (!(ird(IIC_SR) & SR_RX_EMPTY)) (void)ird(IIC_RX_FIFO);   /* drain */
    iwr(IIC_TX_FIFO, TX_START | (ADV7511_ADDR << 1));
    iwr(IIC_TX_FIFO, reg);
    iwr(IIC_TX_FIFO, TX_START | (ADV7511_ADDR << 1) | 1);         /* repeated start, read */
    iwr(IIC_TX_FIFO, TX_STOP | 1);                                 /* read 1 byte, then stop */
    if (wait_for(SR_RX_EMPTY, 0)) {
        fprintf(stderr, "read reg 0x%02X timed out\n", reg);
        iic_init();
        return -1;
    }
    int v = (int)(ird(IIC_RX_FIFO) & 0xFF);
    wait_for(SR_BB, 0);
    return v;
}

static void open_iic(void)
{
    char st[64] = "";
    FILE *f = fopen("/sys/class/fpga_manager/fpga0/state", "r");
    if (f) { if (!fgets(st, sizeof st, f)) st[0] = 0; fclose(f); }
    if (strncmp(st, "operating", 9) != 0) {
        fprintf(stderr, "FPGA not programmed - run hdmi_start.sh first\n");
        exit(1);
    }
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { fprintf(stderr, "open /dev/mem: %s (run as root)\n", strerror(errno)); exit(1); }
    void *m = mmap(NULL, 0x10000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)AXI_IIC_BASE);
    if (m == MAP_FAILED) { fprintf(stderr, "mmap AXI IIC: %s\n", strerror(errno)); exit(1); }
    close(fd);
    iic = m;
    iic_init();
}

static const char *just_name[3] = { "evenly", "right", "left" };

/* style 1..3 -> register 0x16 bits [3:2] (as in the Linux adv7511 driver) */
static const uint8_t style_bits[4] = { 0, 0x2, 0x1, 0x3 };

static void show(void)
{
    int r16 = rd(0x16), r48 = rd(0x48), vic = rd(0x3E);
    if (r16 < 0 || r48 < 0) return;
    int sb = (r16 >> 2) & 3, style = 0;
    for (int s = 1; s <= 3; s++) if (style_bits[s] == sb) style = s;
    int j = (r48 >> 3) & 3;
    printf("Now: style %d, justification %s  (0x16=0x%02X 0x48=0x%02X, VIC %d)\n",
           style, j < 3 ? just_name[j] : "?", r16, r48, vic >= 0 ? vic >> 2 : -1);
}

static void set(int style, int just)
{
    int r16 = rd(0x16), r48 = rd(0x48);
    if (r16 < 0 || r48 < 0) exit(1);
    wr(0x16, (uint8_t)((r16 & ~0x0C) | (style_bits[style] << 2)));
    wr(0x48, (uint8_t)((r48 & ~0x18) | (just << 3)));
}

static int parse_just(const char *s)
{
    for (int j = 0; j < 3; j++) if (!strcmp(s, just_name[j])) return j;
    return -1;
}

int main(int argc, char **argv)
{
    open_iic();
    int id_hi = rd(0xF5), id_lo = rd(0xF6);
    if (id_hi != 0x75 || id_lo != 0x11) {
        fprintf(stderr, "ADV7511 not answering correctly (chip ID read: %d %d, expect 117 17)\n",
                id_hi, id_lo);
        return 1;
    }
    printf("ADV7511 found over AXI IIC (chip ID 0x7511). Before: ");
    show();

    if (argc == 2 && !strcmp(argv[1], "show")) {
        show();
    } else if (argc == 2 && !strcmp(argv[1], "dump")) {
        printf("\nADV7511 main registers (hex):\n     ");
        for (int c = 0; c < 16; c++) printf(" %X ", c);
        for (int r = 0; r < 256; r++) {
            if (r % 16 == 0) printf("\n%02X: ", r);
            int v = rd((uint8_t)r);
            if (v < 0) printf(" ??"); else printf(" %02X", v);
        }
        printf("\n");
    } else if (argc == 2 && !strcmp(argv[1], "sweep")) {
        int n = 1;
        for (int style = 1; style <= 3; style++)
            for (int j = 0; j < 3; j++, n++) {
                set(style, j);
                printf("\n[%d/9] style %d, justification %-6s  -> look at the TV, then press Enter",
                       n, style, just_name[j]);
                fflush(stdout);
                int c;
                while ((c = getchar()) != '\n' && c != EOF) { }
                if (c == EOF) break;
            }
        printf("\nDone. Set the best one with:  ./adv_input <style> <justification>\n");
        show();
    } else if (argc == 3) {
        int style = atoi(argv[1]), j = parse_just(argv[2]);
        if (style < 1 || style > 3 || j < 0) goto usage;
        set(style, j);
        show();
    } else {
        goto usage;
    }
    return 0;

usage:
    fprintf(stderr, "usage: adv_input sweep | show | dump | <1-3> <evenly|right|left>\n");
    return 2;
}
