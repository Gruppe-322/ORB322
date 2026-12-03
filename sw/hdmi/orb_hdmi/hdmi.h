// hdmi.h - show pictures on the ZedBoard HDMI output from your own program.
//
// Works with the hdmi_out block in the ORB bitstream (hw/hdmi/hdmi_out.tcl).
// Talks to the hardware directly through /dev/mem, so the program must run as root.
//
// How the hardware shows a picture:
//   The VDMA reads a WIDTH x HEIGHT picture from DDR at FB_BASE, 60 times per second,
//   and sends it to the HDMI chip. Once started it keeps doing that on its own,
//   also after your program has ended. To change what is on the screen, you only
//   write new pixels into that memory.
//
// Pixel format in the frame buffer: 4 bytes per pixel, in the order
//   G, B, R, 0   (byte 0 = green, byte 1 = blue, byte 2 = red, byte 3 unused)
// Lines follow each other with no gap: line y starts at byte y * WIDTH * 4.
//
// Typical use:
//   hdmi::Display display;     // checks the FPGA, maps the memory
//   display.clear();           // black screen
//   display.start();           // VDMA starts reading the frame buffer
//   display.setup_chip();      // sets up the ADV7511 HDMI chip
//   ... write pixels with display.pixels() / display.write_frame(...)
#pragma once

#include <cstddef>
#include <cstdint>

namespace hdmi {

// Addresses set in the block design (Address Editor) and in the boot arguments.
constexpr uint32_t VDMA_BASE = 0x43000000;  // AXI VDMA registers
constexpr uint32_t IIC_BASE  = 0x41600000;  // AXI IIC registers (I2C to the ADV7511)
constexpr uint32_t FB_BASE   = 0x1E000000;  // frame buffer in DDR. Linux must not use it:
                                            // boot with mem=480M (ORB uses 0x1F000000-0x1FFFFFFF)

// Screen size. Must match the FPGA: HDMI_RES in hw/hdmi/hdmi_out.tcl
// (1080 -> 1920 x 1080, 720 -> 1280 x 720).
constexpr int WIDTH  = 1920;
constexpr int HEIGHT = 1080;
constexpr int BYTES_PER_PIXEL = 4;
constexpr std::size_t FRAME_BYTES = std::size_t(WIDTH) * HEIGHT * BYTES_PER_PIXEL;  // 7.9 MiB (720p: 3.5 MiB)

class Display {
public:
    // Opens /dev/mem, checks that the FPGA is programmed and clocked, and maps
    // the VDMA, the IIC and the frame buffer. Throws std::runtime_error with an
    // explanation if something is wrong. Touches nothing in the FPGA before the
    // checks have passed (reading an FPGA that is not running freezes the board).
    explicit Display(uint32_t fb_phys = FB_BASE);

    // Unmaps the memory. Does NOT stop the VDMA: the picture stays on the screen.
    ~Display();

    Display(const Display &) = delete;             // one object per program
    Display &operator=(const Display &) = delete;

    // Sets up the ADV7511 HDMI chip: 16-bit YCbCr 4:2:2 in, RGB out (DVI mode),
    // input style 2 with right justification (what the ZedBoard wiring needs).
    // Throws if the chip does not answer. Call it after start(), so the chip
    // sees the video signal while it is being set up.
    void setup_chip();

    // Prints what the ADV7511 sees: detected video format (16 = 1080p60, 4 = 720p60),
    // whether its PLL is locked and whether a monitor is connected.
    // Useful when the screen stays black.
    void print_chip_status();

    // Starts the VDMA (it then reads the frame buffer 60 times per second).
    // Stops it cleanly first if it is already running.
    void start();

    // Stops the VDMA cleanly. Do this before loading another bitstream.
    void stop();

    // True if the VDMA is running without errors.
    bool running() const;

    // VDMA status register (MM2S_VDMASR), for printing when something is wrong.
    uint32_t status() const;

    // Fills the whole frame buffer with black.
    void clear();

    // Copies a finished picture (FRAME_BYTES bytes, G,B,R,0 order) into the
    // frame buffer. Draw in normal memory first and copy the result with this:
    // the VDMA reads while you write, so drawing directly in the frame buffer
    // can show a half-drawn picture for one frame.
    void write_frame(const uint8_t *gbr0);

    // Address of the frame buffer in this program, if you want to write it
    // yourself. Write whole 32-bit words only (this memory is not cached and
    // the processor does not allow unaligned or byte-by-byte access to it
    // with all instructions).
    volatile uint32_t *pixels() { return fb_; }

private:
    int fd_ = -1;                       // /dev/mem
    volatile uint32_t *vdma_ = nullptr;
    volatile uint32_t *iic_ = nullptr;
    volatile uint32_t *fb_ = nullptr;
    uint32_t fb_phys_;

    // I2C to the ADV7511 (AXI IIC in "dynamic" mode)
    void iic_reset();
    bool iic_wait_idle();
    bool iic_finish();
    int  adv_read(uint8_t reg);                  // returns -1 on error
    bool adv_write(uint8_t reg, uint8_t value);
    void adv_update(uint8_t reg, uint8_t mask, uint8_t bits);
};

}  // namespace hdmi
