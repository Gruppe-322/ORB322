# orb_hdmi – the whole ORB chain on the ZedBoard, result on HDMI

One program that does everything on the board:

```
Processor:  picture -> FAST -> oFAST angle -> keypoint words in DDR
FPGA:       patch reader + rBRIEF -> descriptors in DDR   (-> matcher, later)
Processor:  reads the matches, draws them, shows the result on HDMI (1920 x 1080; WIDTH/HEIGHT in hdmi.h)
```

Until the matcher exists, it shows the picture with every keypoint as a yellow
dot. When the matcher is ready, you fill in where its results are (one section
of `config.h`) and the program draws one green box per template instead.

## Files

| File | What it does | Change it? |
|---|---|---|
| `config.h` | **All addresses and settings.** Memory map, FAST settings, and where the match words are | **Yes – the "MATCH RESULTS" section** |
| `main.cpp` | The order of the steps, timing, saving | No |
| `ofast.cpp` | Processor side: FAST, oFAST angle, decoding match words | No |
| `orb.cpp` | FPGA side: picture and keypoints into DDR, rBRIEF through the AXI DMA, reading match words | Only `run_matcher()`, if the matcher needs a start |
| `orb.h` | `Keypoint`, `Match`, and the functions of the two files above | No |
| `screen.cpp/.h` | Makes the screen picture: scale, dots, boxes, text, byte order | No |
| `hdmi.cpp/.h` | HDMI library: checks, ADV7511 setup, VDMA, frame buffer | No |
| `Makefile` | Build on the board | No |

FAST, the angle and the DMA sequence are taken from the working board program
`sw/orb_run` (orb_run), so the FPGA gets exactly the same words as before.

## Memory map (config.h)

| Address | Size | What |
|---|---|---|
| `0x1E00_0000` | 3.5 MiB | HDMI frame buffer (`hdmi.h`, `FB_BASE`) |
| `0x1F00_0000` | 11.8 MiB | Picture, 4056 × 3040, 1 byte per pixel |
| `0x1FC0_0000` | 1 MiB | Keypoint words, `[28:24]` angle, `[23:12]` y, `[11:0]` x |
| `0x1FD0_0000` | 1 MiB | Descriptors, 9 words per keypoint (keypoint word + 256 bits) |
| `0x1FE0_0000` | 2 MiB | **Free – suggested for the match words** |
| `0x4040_0000` | | AXI DMA (rBRIEF) |
| `0x4300_0000`, `0x4160_0000` | | VDMA, IIC (HDMI) |

Linux must not use `0x1C000000-0x1FFFFFFF`. On our board it doesn't: `cat /proc/iomem`
shows `00000000-1bffffff : System RAM`.

## Build and run

Needs: the ORB bitstream with `hdmi_out` loaded, a monitor on HDMI OUT (J9).
Copy this folder to the board, then:

```sh
make
./orb_hdmi picture.png                 # as root; picture must be 4056 x 3040
./orb_hdmi a.png b.png c.png           # several pictures, one after the other
./orb_hdmi --save picture.png          # also writes fpga_words.txt (and matches.txt)
./orb_hdmi --no-hdmi picture.png       # without the screen
./orb_hdmi --stop                      # stop HDMI before loading another bitstream
```

Output per picture:

```
picture.png
  keypoints 29000
  load … ms | picture to DDR … ms | FAST+angle … ms | rBRIEF … ms | matcher … ms | screen … ms
```

`fpga_words.txt` has the same format as before, so it can
be compared with the golden model.

## When the matcher is ready: what to fill in

Everything is in the **MATCH RESULTS** section at the bottom of `config.h`:

1. `MATCHES_AVAILABLE = true`
2. `MATCH_ADDR` – where the FPGA writes the match words. `MATCH_BYTES` – how much room.
3. `MATCH_COUNT_METHOD` – how the program knows how many words there are:

   | Method | Use when | Also set |
   |---|---|---|
   | `END_MARKER` | the list ends with a word whose template field is 0 | – |
   | `COUNT_IN_MEMORY` | the FPGA writes the number of matches as a 32-bit word | `MATCH_COUNT_ADDR` |
   | `DMA_LENGTH` | an AXI DMA writes the words (its S2MM_LENGTH then holds the number of bytes) | `MATCH_DMA_ADDR` |

4. Field positions in one match word – lowest bit and number of bits:
   `MATCH_X_SHIFT/BITS`, `MATCH_Y_SHIFT/BITS`, `MATCH_T_SHIFT/BITS`.
   Default: template `[31:28]`, y `[23:12]`, x `[11:0]`.
5. `N_TEMPLATES` – template numbers 1..N are drawn; higher numbers are counted as error codes.
6. If the processor has to **start** the matcher (a register, or a DMA transfer),
   write that in `run_matcher()` in `orb.cpp`. It is called right after rBRIEF.

If the template number and the coordinates are in **separate** lists (two
addresses), change `read_matches()` in `orb.cpp`: read both lists and fill
`Match` from both. Everything else stays the same.

## What happens, step by step

| # | Step | Where |
|---|---|---|
| once | HDMI: checks, black screen, VDMA on, ADV7511 set up | `hdmi::Display` |
| once | Map picture, keypoint, descriptor, match areas and the AXI DMA | `orb::Hardware` |
| 1 | Load the picture as 8-bit gray | `cv::imread` |
| 2 | Copy it to `0x1F00_0000` | `write_picture()` |
| 3 | FAST, border, strongest 29,000, raster order, oFAST angle; keypoint words to `0x1FC0_0000` | `detect_keypoints()`, `write_keypoints()` |
| 4 | rBRIEF: keypoints out through DMA MM2S, 9 words per keypoint back through S2MM | `run_rbrief()` |
| 5 | Matcher (when available): start, read and decode the match words | `run_matcher()`, `read_matches()` |
| 6 | Scale to fit the screen (1441 × 1080 at 1080p), draw dots/boxes/text, B,G,R → G,B,R,0, copy to the frame buffer | `screen::make()`, `to_gbr0()`, `write_frame()` |

The last picture stays on the screen after the program ends.

## Settings worth knowing (config.h)

- `FAST_THRESHOLD` (20): lower gives more keypoints.
- `MAX_KEYPOINTS` (29,000): the descriptor area (1 MiB) holds 29,127 keypoints of 36 bytes.
  More keypoints need a bigger `DESC_BYTES`, and a free area for it.
- `BORDER` (31): keypoints closer to the edge are dropped.

## Checked so far

- All sources compile for ARM (Vitis 2026.1 `arm-linux-gnueabihf-g++`, `-std=c++14 -Wall -Wextra -Werror`).
- `ofast.cpp` on a PC with `sw/rBRIEF/image.raw`: for all 1036 keypoints in
  `sw/rBRIEF/fpga_words.txt` (real FPGA output), the keypoint word with angle is
  **identical** to what the FPGA received. Keypoints come out in raster order.
- `screen.cpp` on a PC: correct size, scaling, dots, boxes, text and byte order.
- **Not yet run on the board.**
