// config.h - every address and setting of the program, in one place.
//
// When the matcher is ready in the FPGA, you only need to change the
// section "MATCH RESULTS" at the bottom of this file.
//
// The memory map below must agree with the FPGA (orb_pkg.vhd, Address Editor).
// Linux does not use 0x1C000000-0x1FFFFFFF on our board (check with
// cat /proc/iomem), so everything here lives in that area:
//
//   0x1E00_0000  HDMI frame buffer    3.5 MiB  (hdmi.h, FB_BASE)
//   0x1F00_0000  picture             11.8 MiB  4056 x 3040, 1 byte per pixel
//   0x1FC0_0000  keypoint words         1 MiB  one 32-bit word per keypoint
//   0x1FD0_0000  descriptors            1 MiB  9 words per keypoint (from rBRIEF)
//   0x1FE0_0000  match words            2 MiB  free - suggested place for the matcher
#pragma once

#include <cstdint>

namespace cfg {

// ---- Picture -----------------------------------------------------------------
constexpr int IMG_WIDTH  = 4056;              // the FPGA is built for exactly this size
constexpr int IMG_HEIGHT = 3040;
constexpr uint32_t IMG_ADDR = 0x1F000000;     // = IMG_BASE_ADDR in orb_pkg.vhd
constexpr uint32_t IMG_BYTES = uint32_t(IMG_WIDTH) * IMG_HEIGHT;

// ---- FAST (processor) ----------------------------------------------------------
constexpr int FAST_THRESHOLD = 20;   // lower = more keypoints
constexpr int MAX_KEYPOINTS  = 29000; // keep the strongest N (descriptor area holds 29,127)
constexpr int BORDER         = 31;   // keypoints closer to the edge are dropped
                                     // (the 31 x 31 patch must fit inside the picture)

// ---- oFAST angle (processor), must match orb_pkg.vhd and the rBRIEF ROM ------------
constexpr int PATCH_HALF    = 15;    // 31 x 31 patch, circle radius 15
constexpr int N_ANGLE_STEPS = 30;    // 12 degrees per step

// ---- Keypoint word (what the processor sends to the FPGA) --------------------------
// [28:24] angle step, [23:12] y, [11:0] x      (orb_pkg.vhd)
constexpr uint32_t KP_ADDR  = 0x1FC00000;
constexpr uint32_t KP_BYTES = 0x00100000;    // 1 MiB

// ---- Descriptors (what rBRIEF writes back) -------------------------------------------
// Per keypoint 9 words: the keypoint word, then the 256-bit descriptor (8 words).
constexpr uint32_t DESC_ADDR  = 0x1FD00000;
constexpr uint32_t DESC_BYTES = 0x00100000;  // 1 MiB
constexpr int WORDS_PER_DESC  = 9;
constexpr uint32_t BYTES_PER_DESC = WORDS_PER_DESC * 4;   // 36

// ---- AXI DMA for rBRIEF (Address Editor) -----------------------------------------------
constexpr uint32_t DMA_ADDR = 0x40400000;

// ======================================================================================
// MATCH RESULTS  - fill in when the matcher in the FPGA is ready
// ======================================================================================

// false: the program runs FAST + oFAST + rBRIEF and shows the keypoints on HDMI.
// true:  it also reads the match words and draws one green box per template.
constexpr bool MATCHES_AVAILABLE = false;

// Where the FPGA writes the match words, and how much room there is.
constexpr uint32_t MATCH_ADDR  = 0x1FE00000;
constexpr uint32_t MATCH_BYTES = 0x00200000;   // 2 MiB = up to 524,288 words

// How the program knows how many match words there are. Pick one:
//   END_MARKER     : the list ends at the first word whose template field is 0
//   COUNT_IN_MEMORY: a 32-bit number of matches is stored at MATCH_COUNT_ADDR
//   DMA_LENGTH     : an AXI DMA wrote the words; its S2MM_LENGTH register says how many
//                    bytes it wrote (DMA at MATCH_DMA_ADDR)
enum class MatchCount { END_MARKER, COUNT_IN_MEMORY, DMA_LENGTH };
constexpr MatchCount MATCH_COUNT_METHOD = MatchCount::END_MARKER;
constexpr uint32_t MATCH_COUNT_ADDR = 0x1FFFFFFC;   // only for COUNT_IN_MEMORY
constexpr uint32_t MATCH_DMA_ADDR   = 0x40400000;   // only for DMA_LENGTH

// Where the fields are inside one 32-bit match word: lowest bit and number of bits.
// Default: template in [31:28], y in [23:12], x in [11:0] (bits [27:24] reserved).
// x and y are positions in the picture (0-4055, 0-3039).
constexpr int MATCH_X_SHIFT = 0,  MATCH_X_BITS = 12;
constexpr int MATCH_Y_SHIFT = 12, MATCH_Y_BITS = 12;
constexpr int MATCH_T_SHIFT = 28, MATCH_T_BITS = 4;

// Template numbers: 1..N_TEMPLATES are templates, 0 = invalid, above N_TEMPLATES = error codes.
constexpr int N_TEMPLATES = 8;

}  // namespace cfg
