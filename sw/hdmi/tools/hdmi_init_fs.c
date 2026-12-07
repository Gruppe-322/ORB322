/*
 * hdmi_init (freestanding, direct register access)
 *
 * Sets up the ZedBoard ADV7511 HDMI transmitter by driving the AXI IIC block
 * (0x41600000) directly through /dev/mem. No Linux I2C driver is needed.
 *
 * Before touching the FPGA it checks, using processor-side registers only:
 *   - the FPGA is programmed (DONE), level shifters enabled, resets released
 *   - FCLK0 runs at ~100 MHz (fixes it from the IO PLL if not)
 *
 * Usage: ./hdmi_init [style]     style = 1, 2 or 3 (default 3)
 * Target: Zynq-7000 Cortex-A9, Linux ARM EABI, no C library.
 */
typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
typedef volatile u32 reg32;

/* ---------------- raw syscalls ---------------- */
static long sys6(long n, long a, long b, long c, long d, long e, long f)
{
    register long r0 __asm__("r0") = a;
    register long r1 __asm__("r1") = b;
    register long r2 __asm__("r2") = c;
    register long r3 __asm__("r3") = d;
    register long r4 __asm__("r4") = e;
    register long r5 __asm__("r5") = f;
    register long r7 __asm__("r7") = n;
    __asm__ volatile("svc #0" : "+r"(r0) : "r"(r1), "r"(r2), "r"(r3), "r"(r4), "r"(r5), "r"(r7) : "memory");
    return r0;
}
#define sys3(n, a, b, c) sys6(n, a, b, c, 0, 0, 0)
#define SYS_exit      1
#define SYS_write     4
#define SYS_open      5
#define SYS_nanosleep 162
#define SYS_mmap2     192
#define O_RDWR  2
#define O_SYNC  0x101000
#define PROT_RW 3
#define MAP_SHARED 1

void *memset(void *d, int c, unsigned long n) { u8 *p = d; while (n--) *p++ = (u8)c; return d; }
void *memcpy(void *d, const void *s, unsigned long n) { u8 *p = d; const u8 *q = s; while (n--) *p++ = *q++; return d; }

/* Cortex-A9 has no divide instruction: shift-and-subtract */
static u32 udiv(u32 n, u32 d)
{
    u32 q = 0, r = 0;
    if (!d) return 0;
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1);
        if (r >= d) { r -= d; q |= 1u << i; }
    }
    return q;
}

/* ---------------- printing ---------------- */
static unsigned long slen(const char *s) { unsigned long n = 0; while (s[n]) n++; return n; }
static void out(int fd, const char *s) { sys3(SYS_write, fd, (long)s, (long)slen(s)); }
static void p(const char *s) { out(1, s); }
static void e(const char *s) { out(2, s); }
static void phex(int fd, u32 v, int digits)
{
    char b[12]; int i = 0;
    b[i++] = '0'; b[i++] = 'x';
    for (int k = digits - 1; k >= 0; k--) b[i++] = "0123456789ABCDEF"[(v >> (4 * k)) & 15];
    b[i] = 0; out(fd, b);
}
static void pdec(u32 v)
{
    char b[12]; int i = 11; b[i] = 0;
    if (!v) b[--i] = '0';
    while (v) { u32 q = udiv(v, 10); b[--i] = (char)('0' + (v - q * 10)); v = q; }
    p(b + i);
}
static void msleep(long ms)
{
    long ts[2] = { 0, 0 };
    while (ms >= 1000) { ts[0]++; ms -= 1000; }
    ts[1] = ms * 1000000L;
    sys3(SYS_nanosleep, (long)ts, 0, 0);
}

/* ---------------- /dev/mem mapping ---------------- */
static int memfd = -1;
static reg32 *map(u32 phys)
{
    long a = sys6(SYS_mmap2, 0, 0x1000, PROT_RW, MAP_SHARED, memfd, (long)(phys >> 12));
    if (a < 0 && a > -4096) return 0;
    return (reg32 *)a;
}
#define R(base, off) (base[(off) / 4])

/* ---------------- Zynq PS checks ---------------- */
#define PS_CLK_HZ 33333333u      /* ZedBoard PS reference clock */

static u32 pll_hz(reg32 *slcr, u32 off) { return PS_CLK_HZ * ((R(slcr, off) >> 12) & 0x7F); }

static u32 fclk0_hz(reg32 *slcr)
{
    u32 c = R(slcr, 0x170);                  /* FPGA0_CLK_CTRL */
    u32 src = (c >> 4) & 3, d0 = (c >> 8) & 0x3F, d1 = (c >> 20) & 0x3F;
    u32 pll = (src & 2) ? ((src & 1) ? pll_hz(slcr, 0x104) : pll_hz(slcr, 0x100))
                        : pll_hz(slcr, 0x108);
    if (!d0 || !d1) return 0;
    return udiv(udiv(pll, d0), d1);
}

static int ps_checks(reg32 *slcr, reg32 *devcfg)
{
    int ok = 1;

    u32 done = R(devcfg, 0x00C) & 0x4;      /* INT_STS.PCFG_DONE */
    p("FPGA programmed:      "); p(done ? "yes\n" : "NO\n");
    if (!done) ok = 0;

    u32 lvl = R(slcr, 0x900) & 0xF;         /* LVL_SHFTR_EN */
    p("Level shifters:       "); p(lvl == 0xF ? "enabled\n" : "NOT enabled\n");
    if (lvl != 0xF) ok = 0;

    u32 hz = fclk0_hz(slcr);
    p("FCLK0:                "); pdec(udiv(hz + 500000, 1000000)); p(" MHz");
    if (hz < 98000000u || hz > 102000000u) {
        u32 io = pll_hz(slcr, 0x108);
        u32 div = udiv(io + 50000000u, 100000000u);
        p(" -> wrong, setting 100 MHz from IO PLL (div "); pdec(div); p(")\n");
        if (div < 1 || div > 63) { e("Cannot reach 100 MHz from IO PLL\n"); return 0; }
        if (R(slcr, 0x00C) & 1) R(slcr, 0x008) = 0xDF0D;   /* unlock SLCR */
        R(slcr, 0x170) = (1u << 20) | (div << 8);           /* IO PLL / div / 1 */
        msleep(10);
        p("FCLK0 now:            "); pdec(udiv(fclk0_hz(slcr) + 500000, 1000000)); p(" MHz\n");
        /* pulse the PL reset so the clock wizard re-locks on the new clock */
        R(slcr, 0x240) = 0xF; msleep(10); R(slcr, 0x240) = 0x0; msleep(50);
    } else {
        p(" (ok)\n");
    }

    u32 rst = R(slcr, 0x240) & 0xF;         /* FPGA_RST_CTRL */
    p("FPGA resets:          "); p(rst ? "HELD\n" : "released\n");
    if (rst) ok = 0;
    return ok;
}

/* ---------------- AXI IIC (PG090) dynamic mode ---------------- */
static reg32 *iic;
static u32 last_sr, last_isr; static const char *last_why = "";
#define IIC_ISR    0x020
#define IIC_SOFTR  0x040
#define IIC_CR     0x100
#define IIC_SR     0x104
#define IIC_TX     0x108
#define IIC_RX     0x10C
#define IIC_RXPIRQ 0x120
#define SR_BB       0x04
#define SR_RX_EMPTY 0x40
#define SR_TX_EMPTY 0x80
#define ISR_ARB     0x01
#define ISR_TXERR   0x02
#define TX_START 0x100
#define TX_STOP  0x200
#define ADDR 0x39

static void iic_reset(void)
{
    R(iic, IIC_SOFTR) = 0xA;
    msleep(1);
    R(iic, IIC_RXPIRQ) = 0x00;
    R(iic, IIC_CR) = 0x2;      /* TX FIFO reset */
    R(iic, IIC_CR) = 0x1;      /* enable */
    R(iic, IIC_ISR) = R(iic, IIC_ISR);   /* clear (toggle-on-write) */
}

static int wait_idle(void)
{
    for (int i = 0; i < 2000; i++) {
        if (!(R(iic, IIC_SR) & SR_BB)) return 0;
        msleep(1);
    }
    return -1;
}

static int fail(const char *why)
{
    last_sr = R(iic, IIC_SR); last_isr = R(iic, IIC_ISR); last_why = why;
    iic_reset();
    return -1;
}

static int finish(void)                 /* wait for STOP, check for NACK */
{
    for (int i = 0; i < 2000; i++) {
        u32 isr = R(iic, IIC_ISR);
        if (isr & ISR_ARB)   return fail("arbitration lost (line held by something else)");
        if (isr & ISR_TXERR) return fail("NACK (no device answered)");
        if ((R(iic, IIC_SR) & (SR_TX_EMPTY | SR_BB)) == SR_TX_EMPTY) return 0;
        msleep(1);
    }
    return fail("timeout (bus stuck)");
}

static int wr(u8 reg, u8 val)
{
    if (wait_idle()) iic_reset();
    R(iic, IIC_ISR) = R(iic, IIC_ISR);
    R(iic, IIC_TX) = TX_START | (ADDR << 1);
    R(iic, IIC_TX) = reg;
    R(iic, IIC_TX) = TX_STOP | val;
    if (finish()) { e("  write failed, reg "); phex(2, reg, 2); e("\n"); return -1; }
    return 0;
}

/* Note: the AXI IIC sets ISR TXERR both for a NACK *and* when a read
 * completes, so always look for received data before treating it as NACK. */
static int wait_rx(void)
{
    for (int i = 0; i < 2000; i++) {
        if (!(R(iic, IIC_SR) & SR_RX_EMPTY)) {
            int v = (int)(R(iic, IIC_RX) & 0xFF);
            wait_idle();
            return v;
        }
        u32 isr = R(iic, IIC_ISR);
        if (isr & ISR_ARB) return fail("arbitration lost (line held by something else)");
        if (isr & ISR_TXERR) {
            msleep(2);                           /* give the byte time to land */
            if (!(R(iic, IIC_SR) & SR_RX_EMPTY)) continue;
            return fail("NACK (no device answered)");
        }
        msleep(1);
    }
    return fail("timeout (bus stuck)");
}

/* Second method: classic (non-dynamic) master mode, address-only write. */
static int probe_std(u8 a)
{
    if (wait_idle()) iic_reset();
    R(iic, IIC_CR) = 0x2;                       /* TX FIFO reset */
    R(iic, IIC_CR) = 0x1;                       /* enable */
    R(iic, IIC_TX) = (u32)(a << 1);             /* address, write */
    R(iic, IIC_ISR) = R(iic, IIC_ISR);
    R(iic, IIC_CR) = 0x0D;                      /* EN | MSMS (start) | TX */
    for (int i = 0; i < 200; i++) {
        u32 isr = R(iic, IIC_ISR);
        if (isr & ISR_ARB) return fail("arbitration lost");
        if (isr & 0x04) {                        /* address byte left the FIFO */
            msleep(2);                           /* wait past the ACK bit */
            isr = R(iic, IIC_ISR);
            R(iic, IIC_CR) = 0x1;                /* drop MSMS -> STOP */
            wait_idle();
            if (isr & ISR_TXERR) return fail("NACK (no device answered)");
            return 0;
        }
        msleep(1);
    }
    R(iic, IIC_CR) = 0x1;
    return fail("timeout (bus stuck)");
}

static int rd(u8 reg)
{
    if (wait_idle()) iic_reset();
    R(iic, IIC_ISR) = R(iic, IIC_ISR);
    R(iic, IIC_TX) = TX_START | (ADDR << 1);
    R(iic, IIC_TX) = reg;
    R(iic, IIC_TX) = TX_START | (ADDR << 1) | 1;   /* repeated start, read */
    R(iic, IIC_TX) = TX_STOP | 1;                  /* read 1 byte, then stop */
    return wait_rx();
}

/* Probe one address with a 1-byte read (like i2cdetect -r). */
static int probe(u8 a)
{
    if (wait_idle()) iic_reset();
    R(iic, IIC_ISR) = R(iic, IIC_ISR);
    R(iic, IIC_TX) = TX_START | (a << 1) | 1;
    R(iic, IIC_TX) = TX_STOP | 1;
    return wait_rx();
}

static void report(void)
{
    e("  reason: "); e(last_why);
    e("\n  AXI IIC status SR="); phex(2, last_sr, 2); e(" ISR="); phex(2, last_isr, 2); e("\n");
}

static int scan(void)
{
    p("AXI IIC idle status SR="); phex(1, R(iic, IIC_SR), 2);
    p((R(iic, IIC_SR) & SR_BB) ? "  <- bus BUSY while idle: SCL or SDA held low\n" : "  (expect 0xC0)\n");
    p("Scanning I2C addresses 0x08-0x77...\n");
    int found = 0, timeouts = 0;
    for (int a = 0x08; a <= 0x77; a++) {
        if (probe((u8)a) >= 0) { p("  device answers at "); phex(1, (u32)a, 2); p("\n"); found++; }
        else if (last_why[0] == 't') { timeouts++; if (timeouts == 1) { p("  first failure: "); p(last_why); p(" at "); phex(1, (u32)a, 2); p("\n"); } if (timeouts > 3) break; }
    }
    if (!found) p("  no devices found\n");
    p("Second method (classic mode) at 0x39: ");
    if (probe_std(0x39) == 0) p("ANSWERS\n"); else { p("no answer\n"); report(); }
    p("Second method, full scan:\n");
    int f2 = 0;
    for (int a = 0x08; a <= 0x77; a++)
        if (probe_std((u8)a) == 0) { p("  device answers at "); phex(1, (u32)a, 2); p("\n"); f2++; }
    if (!f2) p("  no devices found\n");
    p("Last failure detail:\n"); report();
    return 0;
}

static void update(u8 reg, u8 mask, u8 bits)
{
    int v = rd(reg);
    if (v >= 0) wr(reg, (u8)((v & ~mask) | (bits & mask)));
}

/* ---------------- main ---------------- */
static int run(int argc, char **argv)
{
    int style = 3, do_scan = 0;
    if (argc > 1 && argv[1][0] == 's') do_scan = 1;
    else if (argc > 1) style = argv[1][0] - '0';
    if (!do_scan && (style < 1 || style > 3 || (argc > 1 && argv[1][1]))) { e("input style must be 1, 2 or 3\n"); return 1; }

    memfd = (int)sys3(SYS_open, (long)"/dev/mem", O_RDWR | O_SYNC, 0);
    if (memfd < 0) { e("Cannot open /dev/mem (run as root)\n"); return 1; }

    reg32 *slcr = map(0xF8000000), *devcfg = map(0xF8007000);
    if (!slcr || !devcfg) { e("mmap of PS registers failed\n"); return 1; }

    p("--- Processor-side checks ---\n");
    if (!ps_checks(slcr, devcfg)) {
        e("\nStopping before touching the FPGA (it would freeze the board).\n"
          "Re-run: sh hdmi_start.sh\n");
        return 1;
    }

    iic = map(0x41600000);
    if (!iic) { e("mmap of AXI IIC failed\n"); return 1; }
    iic_reset();
    if (do_scan) { p("\n--- I2C bus scan ---\n"); return scan(); }

    p("\n--- HDMI chip (ADV7511) ---\nInput style "); pdec((u32)style); p("\n");

    int hi = rd(0xF5), lo = rd(0xF6);
    if (hi < 0 || lo < 0) {
        e("No answer from the ADV7511 at I2C address 0x39.\n"); report();
        e("Run  ./hdmi_init scan  for more detail.\n"
          "Check the I2C pins (AA18/Y16) in the XDC and that the bitstream is the new one.\n");
        return 1;
    }
    p("Chip ID: "); phex(1, (u32)hi, 2); p(" "); phex(1, (u32)lo, 2); p(" (expect 0x75 0x11)\n");

    int st = rd(0x42);
    p("Monitor connected (HPD): "); p((st >= 0 && (st & 0x40)) ? "yes\n" : "NO - plug it in\n");
    wr(0xD6, 0xC0);                       /* force HPD high */

    wr(0x41, 0x10);                       /* power up */
    msleep(20);
    int pw = rd(0x41);
    if (pw >= 0 && (pw & 0x40)) { e("Warning: chip still in power-down, 0x41="); phex(2, (u32)pw, 2); e("\n"); }

    /* fixed values required by the programming guide */
    wr(0x98, 0x03); wr(0x9A, 0xE0); wr(0x9C, 0x30); wr(0x9D, 0x61);
    wr(0xA2, 0xA4); wr(0xA3, 0xA4); wr(0xE0, 0xD0); wr(0xF9, 0x00);

    /* input: 16-bit YCbCr 4:2:2, separate syncs; output RGB 4:4:4, 8 bit */
    wr(0x15, 0x01);
    static const u8 style_bits[4] = { 0, 0x2, 0x1, 0x3 };
    wr(0x16, (u8)(0x30 | (style_bits[style] << 2)));
    wr(0x17, 0x02);                       /* 16:9 */
    update(0x48, 0x18, 0x00);             /* evenly justified */

    /* CSC: YCbCr BT.709 limited -> RGB (table from the Linux adv7511 driver) */
    static const u16 csc[12] = {
        0x0734, 0x04AD, 0x0000, 0x1C1B,
        0x1DDC, 0x04AD, 0x1F24, 0x0135,
        0x0000, 0x04AD, 0x087C, 0x1B77,
    };
    for (int i = 0; i < 12; i++) {
        u8 h = (u8)((csc[i] >> 8) & 0x1F);
        if (i == 0) h |= 0xC0;            /* CSC enable + scaling mode */
        wr((u8)(0x18 + 2 * i), h);
        wr((u8)(0x19 + 2 * i), (u8)(csc[i] & 0xFF));
    }

    update(0xAF, 0x02, 0x00);             /* DVI mode */

    msleep(100);
    int vic = rd(0x3E), pll = rd(0x9E);
    st = rd(0x42);
    p("\nStatus:\n");
    if (vic >= 0) { p("  Detected video format (VIC): "); pdec((u32)vic >> 2); p("  (4 = 720p60, 0 = nothing/unknown)\n"); }
    if (pll >= 0) { p("  PLL locked: "); p((pll & 0x10) ? "yes\n" : "no\n"); }
    if (st >= 0)  { p("  HPD: "); p((st & 0x40) ? "high" : "low");
                    p(", monitor sense: "); p((st & 0x20) ? "yes\n" : "no\n"); }
    p("\nDone. Bars left to right should be: white, yellow, cyan, green, magenta, red, blue.\n");
    return 0;
}

__attribute__((used)) static void cstart(long *sp)
{
    int argc = (int)sp[0];
    char **argv = (char **)(sp + 1);
    sys3(SYS_exit, run(argc, argv), 0, 0);
    for (;;) {}
}
__asm__(".text\n.global _start\n.type _start,%function\n_start:\n"
        "  mov r0, sp\n  bic sp, sp, #7\n  bl cstart\n");
