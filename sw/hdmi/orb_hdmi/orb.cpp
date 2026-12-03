// orb.cpp - see orb.h.
//
// FPGA side: picture, keypoints, rBRIEF through the AXI DMA, match words.
// The DMA sequence is taken from the working board program sw/orb_run/fpga.cpp
// (orb_run). The processor side (FAST, angle) is in ofast.cpp.
#include "orb.h"
#include "config.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace orb {

// =============================================================================
// FPGA side
// =============================================================================

namespace {

// AXI DMA registers (Xilinx PG021), simple mode, byte offsets
constexpr uint32_t MM2S_DMACR  = 0x00;   // read channel (memory -> FPGA): control
constexpr uint32_t MM2S_DMASR  = 0x04;   //   status
constexpr uint32_t MM2S_SA     = 0x18;   //   source address
constexpr uint32_t MM2S_LENGTH = 0x28;   //   number of bytes; writing it starts the transfer
constexpr uint32_t S2MM_DMACR  = 0x30;   // write channel (FPGA -> memory): control
constexpr uint32_t S2MM_DMASR  = 0x34;   //   status
constexpr uint32_t S2MM_DA     = 0x48;   //   destination address
constexpr uint32_t S2MM_LENGTH = 0x58;   //   max bytes; writing starts it, after the transfer
                                          //   it holds the number of bytes actually written
constexpr uint32_t DMACR_RUN    = 0x1;
constexpr uint32_t DMACR_RESET  = 0x4;
constexpr uint32_t DMASR_DONE   = 0x1000; // transfer finished (write 1 to clear)
constexpr uint32_t DMASR_ERRORS = 0x70;   // internal, slave, decode error
constexpr std::size_t DMA_MAP   = 0x10000;

std::string hex(uint32_t v)
{
    char b[16];
    std::snprintf(b, sizeof b, "0x%08X", v);
    return b;
}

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

// Reads one 32-bit word at any physical address (maps the page around it).
uint32_t read_phys_word(int fd, uint32_t phys)
{
    const uint32_t page = phys & ~0xFFFu;
    volatile uint32_t *p = map_phys(fd, page, 0x1000, "word");
    uint32_t v = p[(phys - page) / 4];
    unmap(p, 0x1000);
    return v;
}

// Image area rounded up to whole pages for mmap.
constexpr std::size_t IMG_MAP = (cfg::IMG_BYTES + 0xFFFu) & ~std::size_t(0xFFF);

}  // namespace

Hardware::Hardware()
{
    // Linux's FPGA manager says "operating" when a bitstream is loaded.
    // Touching FPGA registers without one freezes the board.
    char state[64] = "";
    if (FILE *f = std::fopen("/sys/class/fpga_manager/fpga0/state", "r")) {
        if (!std::fgets(state, sizeof state, f)) state[0] = 0;
        std::fclose(f);
    }
    if (std::strncmp(state, "operating", 9) != 0)
        throw std::runtime_error(std::string("the FPGA is not programmed (fpga0 state: '") + state + "')");

    fd_ = open("/dev/mem", O_RDWR | O_SYNC);   // O_SYNC: no caching, reads/writes go straight to DDR
    if (fd_ < 0)
        throw std::runtime_error(std::string("open /dev/mem: ") + std::strerror(errno) + " (run as root)");

    try {
        img_  = map_phys(fd_, cfg::IMG_ADDR, IMG_MAP, "picture area");
        kp_   = map_phys(fd_, cfg::KP_ADDR, cfg::KP_BYTES, "keypoint area");
        desc_ = map_phys(fd_, cfg::DESC_ADDR, cfg::DESC_BYTES, "descriptor area");
        dma_  = map_phys(fd_, cfg::DMA_ADDR, DMA_MAP, "AXI DMA");
        if (cfg::MATCHES_AVAILABLE)
            match_ = map_phys(fd_, cfg::MATCH_ADDR, cfg::MATCH_BYTES, "match area");
    } catch (...) {
        unmap(img_, IMG_MAP); unmap(kp_, cfg::KP_BYTES); unmap(desc_, cfg::DESC_BYTES);
        unmap(dma_, DMA_MAP); unmap(match_, cfg::MATCH_BYTES);
        close(fd_);
        throw;
    }
}

Hardware::~Hardware()
{
    unmap(img_, IMG_MAP);
    unmap(kp_, cfg::KP_BYTES);
    unmap(desc_, cfg::DESC_BYTES);
    unmap(dma_, DMA_MAP);
    unmap(match_, cfg::MATCH_BYTES);
    if (fd_ >= 0) close(fd_);
}

void Hardware::write_picture(const cv::Mat &gray)
{
    if (gray.cols != cfg::IMG_WIDTH || gray.rows != cfg::IMG_HEIGHT || gray.type() != CV_8UC1)
        throw std::runtime_error("the picture must be 8-bit gray, " + std::to_string(cfg::IMG_WIDTH) +
                                 " x " + std::to_string(cfg::IMG_HEIGHT));

    // Rows follow each other with no gap in DDR (4056 bytes = 1014 words per row).
    // Copied in 32-bit words: the area is uncached, where byte-wise or unaligned
    // accesses are not allowed for every instruction.
    const int words_per_row = cfg::IMG_WIDTH / 4;
    for (int r = 0; r < cfg::IMG_HEIGHT; r++) {
        const uint8_t *src = gray.ptr<uint8_t>(r);
        volatile uint32_t *dst = img_ + std::size_t(r) * words_per_row;
        for (int i = 0; i < words_per_row; i++) {
            uint32_t w;
            std::memcpy(&w, src + 4 * i, 4);
            dst[i] = w;
        }
    }
}

int Hardware::write_keypoints(const std::vector<Keypoint> &keypoints)
{
    // Every keypoint gives 36 bytes of descriptor, so the descriptor area decides the maximum.
    const int max_kp = int(cfg::DESC_BYTES / cfg::BYTES_PER_DESC);   // 29,127
    const int n = std::min(int(keypoints.size()), max_kp);
    for (int i = 0; i < n; i++) kp_[i] = keypoints[i].word();
    return n;
}

void Hardware::wait_dma_done(uint32_t status_reg, const char *what)
{
    for (long i = 0; i < 100000000L; i++) {
        uint32_t sr = dma_read(status_reg);
        if (sr & DMASR_ERRORS) throw std::runtime_error(std::string("DMA error (") + what + "), status " + hex(sr));
        if (sr & DMASR_DONE) {
            dma_write(status_reg, DMASR_DONE);   // write 1 to clear "done"
            return;
        }
    }
    throw std::runtime_error(std::string("DMA timeout (") + what + "), status " + hex(dma_read(status_reg)));
}

void Hardware::run_rbrief(int n)
{
    if (n <= 0) return;

    // Reset the DMA (resets both channels), then start both.
    dma_write(MM2S_DMACR, DMACR_RESET);
    for (long i = 0; i < 1000000L && (dma_read(MM2S_DMACR) & DMACR_RESET); i++) { }
    if (dma_read(MM2S_DMACR) & DMACR_RESET) throw std::runtime_error("AXI DMA reset did not finish");
    dma_write(MM2S_DMACR, DMACR_RUN);
    dma_write(S2MM_DMACR, DMACR_RUN);

    // All keypoint words to the patch reader in one transfer.
    dma_write(MM2S_SA, cfg::KP_ADDR);
    dma_write(MM2S_LENGTH, uint32_t(n) * 4);          // starts the transfer

    // rBRIEF ends every keypoint's 9 words with TLAST, which ends an S2MM
    // transfer, so the results are received one keypoint at a time.
    for (int i = 0; i < n; i++) {
        dma_write(S2MM_DA, cfg::DESC_ADDR + uint32_t(i) * cfg::BYTES_PER_DESC);
        dma_write(S2MM_LENGTH, cfg::BYTES_PER_DESC);  // starts receiving
        wait_dma_done(S2MM_DMASR, ("descriptor " + std::to_string(i)).c_str());
    }
    wait_dma_done(MM2S_DMASR, "keypoints");
}

std::vector<uint32_t> Hardware::read_descriptors(int n) const
{
    std::vector<uint32_t> words(std::size_t(n) * cfg::WORDS_PER_DESC);
    for (std::size_t i = 0; i < words.size(); i++) words[i] = desc_[i];
    return words;
}

void Hardware::run_matcher()
{
    // TODO: if the matcher has to be started by the processor (a control
    // register, or a DMA transfer like run_rbrief), do it here and wait until
    // it is done. If it starts by itself from the rBRIEF results, leave this empty.
}

int Hardware::match_word_count() const
{
    const int max_words = int(cfg::MATCH_BYTES / 4);
    switch (cfg::MATCH_COUNT_METHOD) {
    case cfg::MatchCount::END_MARKER: {
        // Count words until the first one with template field 0.
        int n = 0;
        while (n < max_words && decode_match(match_[n]).template_id != 0) n++;
        return n;
    }
    case cfg::MatchCount::COUNT_IN_MEMORY:
        return std::min(int(read_phys_word(fd_, cfg::MATCH_COUNT_ADDR)), max_words);
    case cfg::MatchCount::DMA_LENGTH: {
        // After an S2MM transfer, S2MM_LENGTH holds the number of bytes written.
        return std::min(int(read_phys_word(fd_, cfg::MATCH_DMA_ADDR + S2MM_LENGTH) / 4), max_words);
    }
    }
    return 0;
}

std::vector<Match> Hardware::read_matches() const
{
    if (!match_) return {};
    const int n = match_word_count();
    std::vector<Match> matches;
    matches.reserve(std::size_t(n));
    for (int i = 0; i < n; i++) matches.push_back(decode_match(match_[i]));
    return matches;
}

}  // namespace orb
