// orb.h - the ORB chain: FAST + oFAST angle on the processor, rBRIEF (and later
// matching) in the FPGA. All addresses and settings are in config.h.
#pragma once

#include <opencv2/core.hpp>

#include <cstdint>
#include <vector>

namespace orb {

// One keypoint as the FPGA wants it.
struct Keypoint {
    int x = 0, y = 0;        // position in the picture
    int angle_step = 0;      // 0-29, 12 degrees per step (oFAST)
    // The 32-bit word sent to the FPGA: [28:24] angle step, [23:12] y, [11:0] x
    uint32_t word() const { return (uint32_t(angle_step) << 24) | (uint32_t(y) << 12) | uint32_t(x); }
};

// One match from the FPGA, decoded from its 32-bit word (field positions in config.h).
struct Match {
    int x = 0, y = 0;        // position in the picture
    int template_id = 0;     // 1..N_TEMPLATES = template, 0 = invalid, higher = error code
};

// ---- Processor side (no FPGA needed, also runs on a PC) ---------------------

// FAST corners, closer than BORDER to the edge removed, the MAX_KEYPOINTS
// strongest kept, sorted in raster order (y first, then x: the order the
// FPGA expects), each with its oFAST angle step.
std::vector<Keypoint> detect_keypoints(const cv::Mat &gray);

// oFAST: angle of the keypoint by intensity centroid, rounded to one of
// N_ANGLE_STEPS steps. Bit-exact with the FPGA's rBRIEF ROM and the golden model.
int angle_step(const cv::Mat &gray, int x, int y);

// Takes the fields out of one match word (positions from config.h).
Match decode_match(uint32_t word);

// ---- FPGA side (through /dev/mem, run as root) -------------------------------

class Hardware {
public:
    // Checks that a bitstream is loaded and maps the picture, keypoint,
    // descriptor and match areas and the AXI DMA. Throws std::runtime_error.
    Hardware();
    ~Hardware();
    Hardware(const Hardware &) = delete;
    Hardware &operator=(const Hardware &) = delete;

    // Copies the 4056 x 3040 gray picture to IMG_ADDR.
    void write_picture(const cv::Mat &gray);

    // Writes one word per keypoint to KP_ADDR. Returns how many were written
    // (at most what fits in the descriptor area).
    int write_keypoints(const std::vector<Keypoint> &keypoints);

    // Sends the keypoints through the AXI DMA to the patch reader + rBRIEF and
    // receives 9 words per keypoint at DESC_ADDR. Throws on a DMA error or timeout.
    void run_rbrief(int n_keypoints);

    // Copies the descriptor area (9 words per keypoint) out, e.g. to save it.
    std::vector<uint32_t> read_descriptors(int n_keypoints) const;

    // TODO when the matcher exists: start it here if the processor has to.
    // Called after run_rbrief() when MATCHES_AVAILABLE is true.
    void run_matcher();

    // Reads and decodes the match words at MATCH_ADDR. How many there are is
    // decided by MATCH_COUNT_METHOD in config.h.
    std::vector<Match> read_matches() const;

private:
    int fd_ = -1;
    volatile uint32_t *img_ = nullptr, *kp_ = nullptr, *desc_ = nullptr, *match_ = nullptr;
    volatile uint32_t *dma_ = nullptr;

    uint32_t dma_read(uint32_t offset) const { return dma_[offset / 4]; }
    void dma_write(uint32_t offset, uint32_t v) { dma_[offset / 4] = v; }
    void wait_dma_done(uint32_t status_reg, const char *what);
    int match_word_count() const;
};

}  // namespace orb
