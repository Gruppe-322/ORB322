// hdmi.cpp - see hdmi.h for how to use it.
//
// Based on the tested board programs in sw/hdmi/tools/:
//   hdmi_init_fs.c  processor checks, I2C to the ADV7511, register list
//   adv_input.c     input style 2 + right justification
//   show_png.c      VDMA start/stop, frame buffer checks
#include "hdmi.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace hdmi {

namespace {

// ---- Small helpers ---------------------------------------------------------

std::string hex(uint32_t v)
{
    char b[16];
    std::snprintf(b, sizeof b, "0x%08X", v);
    return b;
}

// Maps 'len' bytes of physical memory at 'phys' into this program.
volatile uint32_t *map_phys(int fd, uint32_t phys, std::size_t len, const char *what)
{
    void *p = mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, off_t(phys));
    if (p == MAP_FAILED)
        throw std::runtime_error(std::string("mmap of ") + what + " at " + hex(phys) +
                                 " failed: " + std::strerror(errno));
    return static_cast<volatile uint32_t *>(p);
}

void unmap(volatile uint32_t *p, std::size_t len)
{
    if (p) munmap(const_cast<uint32_t *>(p), len);
}

// Reads a register at a byte offset (all registers here are 32 bits wide).
inline uint32_t reg_read(volatile uint32_t *base, uint32_t offset) { return base[offset / 4]; }
inline void reg_write(volatile uint32_t *base, uint32_t offset, uint32_t v) { base[offset / 4] = v; }

void sleep_ms(unsigned ms) { usleep(ms * 1000u); }

// ---- Checks before touching the FPGA ----------------------------------------

// Linux's FPGA manager says "operating" when a bitstream is loaded.
void check_fpga_manager()
{
    char state[64] = "";
    if (FILE *f = std::fopen("/sys/class/fpga_manager/fpga0/state", "r")) {
        if (!std::fgets(state, sizeof state, f)) state[0] = 0;
        std::fclose(f);
    }
    if (std::strncmp(state, "operating", 9) != 0)
        throw std::runtime_error(std::string("the FPGA is not programmed (fpga0 state: '") + state +
                                 "'). Load the ORB + HDMI bitstream first.");
}

// Processor-side registers (SLCR and DEVCFG) that tell whether the FPGA can be
// accessed safely. Only reads; nothing is changed.
constexpr uint32_t SLCR_BASE   = 0xF8000000;
constexpr uint32_t DEVCFG_BASE = 0xF8007000;
constexpr uint32_t PS_CLK_HZ   = 33333333;   // ZedBoard processor reference clock

uint32_t pll_hz(volatile uint32_t *slcr, uint32_t off)
{
    return PS_CLK_HZ * ((reg_read(slcr, off) >> 12) & 0x7F);   // feedback divider
}

uint32_t fclk0_hz(volatile uint32_t *slcr)
{
    uint32_t c = reg_read(slcr, 0x170);                        // FPGA0_CLK_CTRL
    uint32_t src = (c >> 4) & 3, div0 = (c >> 8) & 0x3F, div1 = (c >> 20) & 0x3F;
    uint32_t pll = (src & 2) ? ((src & 1) ? pll_hz(slcr, 0x104)   // DDR PLL
                                          : pll_hz(slcr, 0x100))  // ARM PLL
                             : pll_hz(slcr, 0x108);               // IO PLL
    if (div0 == 0 || div1 == 0) return 0;
    return pll / div0 / div1;
}

void check_processor_side(int fd)
{
    volatile uint32_t *slcr = map_phys(fd, SLCR_BASE, 0x1000, "SLCR");
    volatile uint32_t *devcfg = map_phys(fd, DEVCFG_BASE, 0x1000, "DEVCFG");

    std::string problem;
    if (!(reg_read(devcfg, 0x00C) & 0x4))                       // INT_STS.PCFG_DONE
        problem = "the FPGA is not configured (PCFG_DONE = 0)";
    else if ((reg_read(slcr, 0x900) & 0xF) != 0xF)              // LVL_SHFTR_EN
        problem = "the level shifters between processor and FPGA are not enabled";
    else if ((reg_read(slcr, 0x240) & 0xF) != 0)                // FPGA_RST_CTRL
        problem = "the FPGA resets are held";
    else {
        uint32_t hz = fclk0_hz(slcr);
        if (hz < 98000000u || hz > 102000000u)
            problem = "FCLK0 runs at " + std::to_string((hz + 500000) / 1000000) +
                      " MHz, the design needs 100 MHz (set it in the device tree overlay)";
    }

    unmap(slcr, 0x1000);
    unmap(devcfg, 0x1000);
    if (!problem.empty())
        throw std::runtime_error(problem + ". Not touching the FPGA (it would freeze the board).");
}

// The frame buffer must be memory that Linux does not use, otherwise writing it
// overwrites the running system. /proc/iomem lists Linux's RAM as "System RAM".
void check_not_linux_ram(uint32_t fb, std::size_t size)
{
    FILE *f = std::fopen("/proc/iomem", "r");
    if (!f) throw std::runtime_error("cannot read /proc/iomem to check the frame buffer address");
    char line[256];
    bool overlap = false, zeros = false;
    while (std::fgets(line, sizeof line, f)) {
        unsigned long a, b;
        if (line[0] == ' ') continue;                       // only top-level entries
        if (!std::strstr(line, "System RAM")) continue;
        if (std::sscanf(line, "%lx-%lx", &a, &b) != 2) continue;
        if (a == 0 && b == 0) zeros = true;                 // not root: addresses hidden
        if (fb <= b && fb + size - 1 >= a) overlap = true;
    }
    std::fclose(f);
    if (zeros) throw std::runtime_error("run the program as root (needed for /dev/mem and /proc/iomem)");
    if (overlap)
        throw std::runtime_error("the frame buffer " + hex(fb) + " is inside Linux's RAM. "
                                 "Boot with mem=480M (check with: cat /proc/cmdline).");
}

// ---- AXI VDMA registers (Xilinx PG020), read channel (MM2S) -----------------
constexpr uint32_t MM2S_VDMACR        = 0x00;   // control
constexpr uint32_t MM2S_VDMASR        = 0x04;   // status
constexpr uint32_t VDMA_VERSION       = 0x2C;
constexpr uint32_t MM2S_VSIZE         = 0x50;   // number of lines; writing it starts the VDMA
constexpr uint32_t MM2S_HSIZE         = 0x54;   // bytes per line
constexpr uint32_t MM2S_FRMDLY_STRIDE = 0x58;   // bytes from the start of one line to the next
constexpr uint32_t MM2S_START_ADDR1   = 0x5C;   // frame buffer address

constexpr uint32_t CR_RUN      = 1u << 0;
constexpr uint32_t CR_CIRCULAR = 1u << 1;       // keep repeating the frame
constexpr uint32_t CR_RESET    = 1u << 2;
constexpr uint32_t SR_HALTED   = 1u << 0;
constexpr uint32_t SR_ERRORS   = (1u << 4) | (1u << 5) | (1u << 6);   // internal, slave, decode

constexpr std::size_t VDMA_MAP = 0x10000;
constexpr std::size_t IIC_MAP  = 0x10000;

// ---- AXI IIC registers (Xilinx PG090), "dynamic" mode -----------------------
constexpr uint32_t IIC_ISR    = 0x020;   // interrupt status (toggle on write)
constexpr uint32_t IIC_SOFTR  = 0x040;   // soft reset
constexpr uint32_t IIC_CR     = 0x100;   // control
constexpr uint32_t IIC_SR     = 0x104;   // status
constexpr uint32_t IIC_TX     = 0x108;   // transmit FIFO
constexpr uint32_t IIC_RX     = 0x10C;   // receive FIFO
constexpr uint32_t IIC_RXPIRQ = 0x120;   // receive FIFO level for interrupt

constexpr uint32_t SR_BUS_BUSY = 0x04;
constexpr uint32_t SR_RX_EMPTY = 0x40;
constexpr uint32_t SR_TX_EMPTY = 0x80;
constexpr uint32_t ISR_ARB_LOST = 0x01;
constexpr uint32_t ISR_TX_ERROR = 0x02;  // NACK, but also set when a read completes
constexpr uint32_t TX_START = 0x100;
constexpr uint32_t TX_STOP  = 0x200;

constexpr uint8_t ADV7511_ADDR = 0x39;   // 7-bit I2C address

}  // namespace

// ---- Display -----------------------------------------------------------------

Display::Display(uint32_t fb_phys) : fb_phys_(fb_phys)
{
    if (fb_phys % 0x1000) throw std::runtime_error("the frame buffer address must be page aligned");

    check_fpga_manager();
    fd_ = open("/dev/mem", O_RDWR | O_SYNC);   // O_SYNC: no caching, writes go straight to DDR
    if (fd_ < 0)
        throw std::runtime_error(std::string("open /dev/mem: ") + std::strerror(errno) + " (run as root)");

    try {
        check_processor_side(fd_);
        check_not_linux_ram(fb_phys, FRAME_BYTES);

        vdma_ = map_phys(fd_, VDMA_BASE, VDMA_MAP, "VDMA");
        iic_  = map_phys(fd_, IIC_BASE, IIC_MAP, "AXI IIC");
        fb_   = map_phys(fd_, fb_phys, FRAME_BYTES, "frame buffer");

        // A loaded bitstream without the hdmi_out block has nothing at this
        // address; the register then reads as 0 or all ones.
        uint32_t ver = reg_read(vdma_, VDMA_VERSION);
        if (ver == 0 || ver == 0xFFFFFFFFu)
            throw std::runtime_error("no AXI VDMA at " + hex(VDMA_BASE) + " (version register " + hex(ver) +
                                     "). Is the loaded bitstream the one with hdmi_out?");
    } catch (...) {
        unmap(vdma_, VDMA_MAP);
        unmap(iic_, IIC_MAP);
        unmap(fb_, FRAME_BYTES);
        close(fd_);
        throw;
    }
}

Display::~Display()
{
    unmap(vdma_, VDMA_MAP);
    unmap(iic_, IIC_MAP);
    unmap(fb_, FRAME_BYTES);
    if (fd_ >= 0) close(fd_);
}

// ---- VDMA ----------------------------------------------------------------------

uint32_t Display::status() const { return reg_read(vdma_, MM2S_VDMASR); }

bool Display::running() const
{
    uint32_t sr = status();
    return !(sr & SR_HALTED) && !(sr & SR_ERRORS);
}

void Display::stop()
{
    // Clear "run" and wait until the VDMA reports halted, so no memory reads are
    // left half-finished in the HP port. Otherwise the next start (or the next
    // bitstream) gets stale data as its first pixels: the picture shifts right.
    if (!(status() & SR_HALTED)) {
        reg_write(vdma_, MM2S_VDMACR, reg_read(vdma_, MM2S_VDMACR) & ~CR_RUN);
        for (int i = 0; i < 1000 && !(status() & SR_HALTED); i++) usleep(100);
        if (!(status() & SR_HALTED))
            std::fprintf(stderr, "hdmi: warning: VDMA did not halt cleanly\n");
    }

    reg_write(vdma_, MM2S_VDMACR, CR_RESET);                     // soft reset
    for (int i = 0; i < 1000 && (reg_read(vdma_, MM2S_VDMACR) & CR_RESET); i++) usleep(100);
    if (reg_read(vdma_, MM2S_VDMACR) & CR_RESET)
        throw std::runtime_error("VDMA reset did not finish - is the 100 MHz clock running?");
}

void Display::start()
{
    stop();

    const uint32_t line_bytes = WIDTH * BYTES_PER_PIXEL;
    reg_write(vdma_, MM2S_VDMACR, CR_RUN | CR_CIRCULAR);
    reg_write(vdma_, MM2S_START_ADDR1, fb_phys_);
    reg_write(vdma_, MM2S_FRMDLY_STRIDE, line_bytes);
    reg_write(vdma_, MM2S_HSIZE, line_bytes);
    reg_write(vdma_, MM2S_VSIZE, HEIGHT);                          // this write starts it

    sleep_ms(100);
    uint32_t sr = status();
    if (sr & (1u << 4))
        throw std::runtime_error("VDMA internal error (status " + hex(sr) + "): the size does not match "
                                 "the VDMA settings (stream must be 32 bits wide)");
    if (sr & ((1u << 5) | (1u << 6)))
        throw std::runtime_error("VDMA slave/decode error (status " + hex(sr) + "): the frame buffer "
                                 "address is not reachable through S_AXI_HP1 (check the Address Editor)");
    if (sr & SR_HALTED)
        throw std::runtime_error("VDMA did not start (status " + hex(sr) + ")");
}

// ---- Frame buffer ------------------------------------------------------------

void Display::clear()
{
    for (std::size_t i = 0; i < FRAME_BYTES / 4; i++) fb_[i] = 0;
}

void Display::write_frame(const uint8_t *gbr0)
{
    // Copy in 32-bit words: the frame buffer is uncached device memory, where
    // memcpy's byte or unaligned accesses are not allowed.
    for (std::size_t i = 0; i < FRAME_BYTES / 4; i++) {
        uint32_t w;
        std::memcpy(&w, gbr0 + 4 * i, 4);   // safe read from normal memory
        fb_[i] = w;
    }
}

// ---- I2C (AXI IIC) -----------------------------------------------------------

void Display::iic_reset()
{
    reg_write(iic_, IIC_SOFTR, 0xA);
    sleep_ms(1);
    reg_write(iic_, IIC_RXPIRQ, 0x00);
    reg_write(iic_, IIC_CR, 0x2);                       // reset TX FIFO
    reg_write(iic_, IIC_CR, 0x1);                       // enable
    reg_write(iic_, IIC_ISR, reg_read(iic_, IIC_ISR));  // clear the interrupt flags
}

bool Display::iic_wait_idle()
{
    for (int i = 0; i < 2000; i++) {
        if (!(reg_read(iic_, IIC_SR) & SR_BUS_BUSY)) return true;
        sleep_ms(1);
    }
    return false;
}

// Waits until a write has been sent and the STOP is done. False on NACK/timeout.
bool Display::iic_finish()
{
    for (int i = 0; i < 2000; i++) {
        uint32_t isr = reg_read(iic_, IIC_ISR);
        if (isr & (ISR_ARB_LOST | ISR_TX_ERROR)) { iic_reset(); return false; }
        if ((reg_read(iic_, IIC_SR) & (SR_TX_EMPTY | SR_BUS_BUSY)) == SR_TX_EMPTY) return true;
        sleep_ms(1);
    }
    iic_reset();
    return false;
}

bool Display::adv_write(uint8_t reg, uint8_t value)
{
    if (!iic_wait_idle()) iic_reset();
    reg_write(iic_, IIC_ISR, reg_read(iic_, IIC_ISR));
    reg_write(iic_, IIC_TX, TX_START | (ADV7511_ADDR << 1));   // address, write
    reg_write(iic_, IIC_TX, reg);                               // register number
    reg_write(iic_, IIC_TX, TX_STOP | value);                   // value, then STOP
    return iic_finish();
}

int Display::adv_read(uint8_t reg)
{
    if (!iic_wait_idle()) iic_reset();
    reg_write(iic_, IIC_ISR, reg_read(iic_, IIC_ISR));
    reg_write(iic_, IIC_TX, TX_START | (ADV7511_ADDR << 1));       // address, write
    reg_write(iic_, IIC_TX, reg);                                   // register number
    reg_write(iic_, IIC_TX, TX_START | (ADV7511_ADDR << 1) | 1);   // repeated start, read
    reg_write(iic_, IIC_TX, TX_STOP | 1);                           // read 1 byte, then STOP

    for (int i = 0; i < 2000; i++) {
        if (!(reg_read(iic_, IIC_SR) & SR_RX_EMPTY)) {
            int v = int(reg_read(iic_, IIC_RX) & 0xFF);
            iic_wait_idle();
            return v;
        }
        uint32_t isr = reg_read(iic_, IIC_ISR);
        if (isr & ISR_ARB_LOST) break;
        if (isr & ISR_TX_ERROR) {
            // Set for a NACK, but also when a read has just completed:
            // give the byte time to arrive before calling it a NACK.
            sleep_ms(2);
            if (!(reg_read(iic_, IIC_SR) & SR_RX_EMPTY)) continue;
            break;
        }
        sleep_ms(1);
    }
    iic_reset();
    return -1;
}

void Display::adv_update(uint8_t reg, uint8_t mask, uint8_t bits)
{
    int v = adv_read(reg);
    if (v < 0 || !adv_write(reg, uint8_t((v & ~mask) | (bits & mask))))
        throw std::runtime_error("ADV7511: could not update register " + hex(reg));
}

// ---- ADV7511 setup -------------------------------------------------------------

void Display::setup_chip()
{
    iic_reset();

    int id_hi = adv_read(0xF5), id_lo = adv_read(0xF6);
    if (id_hi != 0x75 || id_lo != 0x11)
        throw std::runtime_error("the ADV7511 HDMI chip does not answer on I2C (chip ID " +
                                 std::to_string(id_hi) + " " + std::to_string(id_lo) +
                                 ", expected 117 17). Try ./hdmi_init scan on the board.");

    bool ok = true;
    auto w = [&](uint8_t reg, uint8_t value) { ok = adv_write(reg, value) && ok; };

    w(0xD6, 0xC0);              // treat the monitor as always connected (force HPD high)
    w(0x41, 0x10);              // power up
    sleep_ms(20);

    // Fixed values the ADV7511 programming guide requires after power-up
    w(0x98, 0x03); w(0x9A, 0xE0); w(0x9C, 0x30); w(0x9D, 0x61);
    w(0xA2, 0xA4); w(0xA3, 0xA4); w(0xE0, 0xD0); w(0xF9, 0x00);

    // Input: 16-bit YCbCr 4:2:2 with separate HSYNC/VSYNC.
    w(0x15, 0x01);
    // 0x16: output 4:4:4, 8 bits per colour, input style 2 (bits [3:2] = 01).
    // Style 2 + right justification is what the ZedBoard wiring needs: only the
    // chip's pins D8..D23 are connected.
    w(0x16, 0x34);
    w(0x17, 0x02);              // 16:9 picture
    adv_update(0x48, 0x18, 0x08);   // bits [4:3] = 01: right justified

    // Colour conversion YCbCr (BT.709, limited range) -> RGB.
    // Table from the Linux adv7511 driver.
    static const uint16_t csc[12] = {
        0x0734, 0x04AD, 0x0000, 0x1C1B,
        0x1DDC, 0x04AD, 0x1F24, 0x0135,
        0x0000, 0x04AD, 0x087C, 0x1B77,
    };
    for (int i = 0; i < 12; i++) {
        uint8_t hi = uint8_t((csc[i] >> 8) & 0x1F);
        if (i == 0) hi |= 0xC0;                  // enable the conversion, scaling mode
        w(uint8_t(0x18 + 2 * i), hi);
        w(uint8_t(0x19 + 2 * i), uint8_t(csc[i] & 0xFF));
    }

    adv_update(0xAF, 0x02, 0x00);   // DVI mode: any HDMI or DVI monitor accepts it

    if (!ok) throw std::runtime_error("ADV7511: one or more register writes failed (I2C NACK or timeout)");
}

void Display::print_chip_status()
{
    sleep_ms(100);                          // give the chip time to lock onto the video
    int vic = adv_read(0x3E), pll = adv_read(0x9E), st = adv_read(0x42);
    std::printf("HDMI chip: video format (VIC) %d (16 = 1080p60, 4 = 720p60, 0 = none), PLL locked: %s, monitor: %s\n",
                vic >= 0 ? vic >> 2 : -1,
                pll >= 0 && (pll & 0x10) ? "yes" : "no",
                st >= 0 && (st & 0x40) ? "connected" : "NOT connected");
}

}  // namespace hdmi
