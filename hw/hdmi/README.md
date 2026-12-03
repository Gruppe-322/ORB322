# HDMI output: show a PNG from DDR on the ZedBoard

Linux decodes a PNG into reserved DDR memory. An AXI VDMA in the FPGA reads the
picture and sends it to the ADV7511 HDMI chip at **1280×720, 60 Hz**.
PetaLinux keeps running the whole time. Nothing on the SD card is changed, and a
reboot puts the board back the way it was.

It can be used in two ways:
- **Together with ORB** (one bitstream): the `hdmi_out` block is added to
  `orb_system`. See [Use it in the ORB design](#use-it-in-the-orb-design).
- **On its own**: the original `hdmi_system` block design in `hw/hdmi/standalone/`.

Developed with Vivado 2026.1 and the Avnet ZedBoard PetaLinux 2021.1 image.

> ⚠️ **Memory clash with ORB.** `show_png` writes the picture to `0x1F000000` by
> default. The ORB design uses the same 16 MiB (`0x1F00_0000` picture,
> `0x1FC0_0000` keypoints, `0x1FD0_0000` descriptors). With ORB, use
> `hdmi_show.sh`: it puts the picture at `0x1E000000`, which needs `mem=480M`
> (see [Use it in the ORB design](#use-it-in-the-orb-design)).

## Folder layout

All HDMI files are in a folder called `hdmi`: `hw/hdmi/` (FPGA) and
`sw/hdmi/` (board programs).

```
hw/hdmi/                      FPGA side
├── README.md          This file
├── hdmi_out.tcl       Creates the hdmi_out block in orb_system and connects it
├── sources/           video_stream_out.vhd, video_timing.vhd, rgb_to_ycbcr422.vhd
├── sims/              video_timing_tb.vhd, rgb_to_ycbcr422_tb.vhd
├── constraints/       hdmi.xdc: pins for the hdmi_out block in orb_system
└── standalone/        HDMI-only design (not used by ORB)
    ├── hdmi_system.bd     block design, Vivado 2026.1
    └── zedboard_hdmi.xdc  same pins, old port names

sw/hdmi/                      Board side
├── README.md          Short guide: how to show a picture with ORB
├── tools/
│   ├── hdmi_show.sh       Loads the combined bitstream, shows a picture
│   ├── show_png.c         Decodes the PNG, writes the frame buffer, starts the VDMA
│   ├── hdmi_init_fs.c     Sets up the ADV7511 (source of prebuilt/hdmi_init)
│   ├── adv_input.c        Changes the ADV7511 input style/justification afterwards
│   ├── hdmi_start.sh      Start script for the standalone design
│   ├── hdmi_overlay.dtso  Device tree overlay: loads the FPGA, adds the AXI IIC
│   └── system-user.dtsi   PetaLinux change that keeps 0x1F000000-0x1FFFFFFF free
├── prebuilt/          Ready-to-run board files (match the sources in tools/)
└── orb_hdmi/          C++ library + program: ORB chain with the result on HDMI
```

There is no separate project script for HDMI: `hw/create_project.tcl` adds
`hw/hdmi/sources`, `hw/hdmi/sims` and `hw/hdmi/constraints/hdmi.xdc`.

`sw/hdmi/prebuilt/hdmi_system_wrapper.bit.bin` is **not in Git** (the repository's
`.gitignore` skips `*.bin`). Build it yourself (section 2) or get it from
someone who has it.

## How it works

```
show_png (Linux) ── writes G,B,R,0 pixels ──► DDR 0x1F000000
                 └─ sets VDMA registers (0x43000000) over M_AXI_GP0

DDR ─S_AXI_HP0─► AXI VDMA ──AXI4-Stream──► AXI4-Stream Data FIFO ──► video_stream_out ──► ADV7511
                 (100 MHz, FCLK0)   32 bit    (4096 deep, 100 MHz →    (74.25 MHz)
                                              74.25 MHz)
```

| Block | Settings |
|---|---|
| `processing_system7_0` | FCLK0 = 100 MHz, S_AXI_HP0 enabled |
| `axi_vdma_0` | Read channel only, 1 frame buffer, 32-bit stream, burst 64, line buffer 512 |
| `axis_data_fifo_0` | Depth 4096, independent clocks |
| `clk_wiz_0` | clk_out1 = 74.25 MHz (video logic), clk_out2 = 74.25 MHz shifted 180° (HDMI clock pin) |
| `video_stream_out_0` | Module reference to `video_stream_out.vhd` |
| `axi_iic_0` | I²C to the ADV7511, at `0x41600000` |

**`video_stream_out.vhd`** contains `video_timing` (1280×720, 1650×750 total,
positive syncs) and `rgb_to_ycbcr422` (BT.709, limited range, 16-bit 4:2:2 out).
It takes one pixel from the FIFO per active pixel.

Frame alignment: the first pixel of a frame (`tuser = 1`) must be at the front
of the FIFO exactly when `video_timing` starts a frame (x = 0, y = 0). If it is
not, the block throws pixels away until the next `tuser = 1` pixel and waits for
the next frame start. So the picture is either in the right place or black,
never shifted.

Stream format (`tdata`, 32 bits): `[23:16] = R`, `[15:8] = B`, `[7:0] = G`,
`[31:24]` unused.

Status LEDs: **LD0** = picture aligned (`locked`), **LD1** = the FIFO has run
empty at least once (`underflow`, stays on).

## Use it in the ORB design

Everything for the HDMI picture is in one hierarchical block, `hdmi_out`,
created by `hw/hdmi/hdmi_out.tcl`. A hierarchical block is used instead
of a packaged IP because it can contain Xilinx IP (VDMA, IIC, clocking wizard),
and `write_bd_tcl` saves it into `orb_system.tcl` like any other block.

### It is already in `orb_system`

`hw/shared_bd/orb_system.tcl` already contains `hdmi_out` (1080p). Running
`hw/create_project.tcl` gives the full ORB + HDMI design: it adds the three
HDMI VHDL files and `hdmi.xdc` from `hw/hdmi/` and builds `orb_system` with
`hdmi_out` in it. Nothing else to do; just Generate Bitstream.

`hdmi_out.tcl` is only needed to add the block to another block design, or
to change the resolution:
1. In `orb_system`, delete the `hdmi_out` block and the `hdmi_*` ports, and
   turn **S_AXI_HP1** off on `processing_system7_0` (or start from the old
   `orb_system.tcl` without HDMI in git history).
2. Set `HDMI_RES` at the top of `hdmi_out.tcl`, then in the Tcl Console:
   ```tcl
   source C:/path/to/ORB322/hw/hdmi/hdmi_out.tcl
   add_hdmi_out
   validate_bd_design
   save_bd_design
   write_bd_tcl -force C:/path/to/ORB322/hw/shared_bd/orb_system.tcl
   ```

> **After every `write_bd_tcl` of `orb_system`:** Vivado writes the template
> folder as an absolute path from your PC. Open `orb_system.tcl`, find
> `CONFIG.TEMPLATE_DIR`, and change that line back to
> ```tcl
> set_property CONFIG.TEMPLATE_DIR "[file normalize [file join $::script_folder .. templates]]/" $matching_top
> ```
> Otherwise the build only works on your PC.

`add_hdmi_out` makes these changes to `orb_system`:

| What | Change |
|---|---|
| `processing_system7_0` | **S_AXI_HP1** turned on. `hdmi_out` reads the picture through HP1; HP0 stays for the ORB DMA/DataMover. |
| `axi_smc` | One more master port (M01) → `hdmi_out/S_AXI` |
| `FCLK_CLK0` (100 MHz) | → `hdmi_out/aclk` (registers) |
| `hdmi_out/mem_clk` (150 MHz) | → `S_AXI_HP1_ACLK` (picture reads) |
| `rst_ps7_0_100M/peripheral_aresetn` | → `hdmi_out/aresetn` |
| New ports | `hdmi_clk`, `hdmi_d[15:0]`, `hdmi_hsync`, `hdmi_vsync`, `hdmi_de`, `hdmi_iic`, `hdmi_led_locked`, `hdmi_led_underflow` |
| Addresses | VDMA `0x43000000`, IIC `0x41600000` (ORB's AXI DMA stays at `0x40400000`) |

The addresses are the same as in the standalone design, so `show_png`,
`hdmi_init` and `adv_input` work without changes.

**Resolution.** `hdmi_out` is 1920 × 1080 at 60 Hz by default (`HDMI_RES` at
the top of `hdmi_out.tcl`; for 1280 × 720 set it to `720` and add the block again, see above). For 1080p the pixel
clock is 148.5 MHz and the VDMA is 64 bits wide (2 pixels per beat), because
one 32-bit pixel per beat at 100 MHz is too slow. The picture reads (VDMA
memory side, `mem_intercon`, HP1) run at 150 MHz from `clk_wiz_mem`: 1080p60
needs about 500 MB/s, and at 100 MHz the HP port did not always keep up while
ORB used the DDR. `hdmi_show.sh` uses 1080p by
default (`sh hdmi_show.sh picture.png 720p` for a 720p bitstream). The
standalone design keeps 720p: the VHDL generics default to 720p / 1 pixel per beat.

Inside `hdmi_out`: `axi_smc_hdmi` (splits the registers between VDMA and IIC),
`axi_vdma`, `mem_intercon` (AXI4 → AXI3 for the HP port), `stream_fifo`,
`clk_wiz` (pixel clock), `clk_wiz_mem` (150 MHz memory clock), `rst_invert`,
`rst_pixel`, `rst_mem`, `const_one`, `const_zero`, `video_out`
(`video_stream_out`) and `axi_iic`.

The HDMI clock pin is driven by an ODDR in `video_stream_out` (the pixel clock
inverted, in the I/O pad), and data, syncs and DE come from registers in the
I/O pads (`hdmi.xdc`). So clock and data leave the FPGA with the same fixed
delay in every build, and the ADV7511 samples in the middle of each pixel.
Before, the clock pin was driven through normal routing from a 180° clock,
which at 1080p gave a picture that blinked in some builds and not in others.

### Memory

ORB uses `0x1F000000-0x1FFFFFFF`. The HDMI picture goes in the 16 MiB below:
`0x1E000000-0x1EFFFFFF` (720p needs 3.5 MiB, 1080p 8 MiB). Linux must not use
either area, so boot with **`mem=480M`** instead of `mem=496M` (same change as
section 4, other number). Check with `cat /proc/cmdline`.

### Run it on the board

For your own program, use the HDMI library in `sw/hdmi/orb_hdmi/` (`hdmi.h`,
`hdmi.cpp`): it does everything below from C++, without extra programs.
The steps below use the prebuilt programs instead.

1. Load the combined ORB bitstream with `sh hdmi_show.sh load orb_system.bit.bin`
   (not with `fpgautil` directly, see step 4). FCLK0 must run at 100 MHz.
2. Copy `sw/hdmi/prebuilt/show_png`, `hdmi_init`, `adv_input`,
   `sw/hdmi/tools/hdmi_show.sh` and a picture to the board.
3. `sh hdmi_show.sh picture.png` shows the picture. ORB can run at the same time.
4. **Always load bitstreams with `sh hdmi_show.sh load <file>`.** It stops the
   VDMA before reprogramming the FPGA. If the FPGA is reprogrammed while the
   VDMA is reading, reads that are still under way stay in the HP port and
   shift every later picture to the right until the board is rebooted.
   To load a different design, run `sh hdmi_show.sh stop` first.

`hdmi_start.sh` and `hdmi_overlay.dtbo` are only for the standalone design:
they load `hdmi_system_wrapper.bit.bin`, which would replace the ORB design.

## 1. Quick start (standalone design, prebuilt files)

The board needs `mem=496M` active once (section 4). Then, from the `sw/hdmi`
folder on your PC (change the address to your board's, `ip addr` on the board):

```sh
ssh root@192.168.0.100 "mkdir -p /home/root/hdmi"
scp prebuilt/* tools/hdmi_start.sh your_picture.png root@192.168.0.100:/home/root/hdmi/
ssh root@192.168.0.100
```

On the board, with the monitor in **HDMI OUT** (J9):

```sh
cd ~/hdmi
sh hdmi_start.sh your_picture.png
```

Usage: `sh hdmi_start.sh picture.png [style 1|2|3] [720p|1080p]`.
The script:
1. Stops the VDMA cleanly if this design is already loaded (otherwise
   half-finished memory reads shift the next picture to the right).
2. Loads the bitstream through the device tree overlay.
3. Runs `show_png` to write the picture and start the VDMA.
4. Runs `hdmi_init` to set up the ADV7511.
5. Runs `adv_input 2 right` (the setting that matches the ZedBoard wiring) and
   then `adv_input replug`.

> **Known issue:** `adv_input` has no `replug` command (neither the source nor
> the prebuilt program), so the last line of `hdmi_start.sh` prints the usage
> text and the script ends with an error. Everything before it has already run,
> so the picture is shown. Either add `replug` to `adv_input.c` or remove that
> line from the script.

## 2. Build the standalone bitstream

1. In Vivado 2026.1, create an empty RTL project for `xc7z020clg484-1`
   (or the ZedBoard board file).
2. Add `hw/hdmi/sources/video_stream_out.vhd`, `video_timing.vhd`,
   `rgb_to_ycbcr422.vhd` (design sources) and `hw/hdmi/standalone/zedboard_hdmi.xdc`. Uncheck
   **"Copy sources into project"**.
3. Add `hw/hdmi/standalone/hdmi_system.bd` as an existing block design, then
   right-click it → **Create HDL Wrapper** (let Vivado manage it).
   With Vivado 2026.2, run **Report IP Status → Upgrade Selected** first.
4. **Generate Bitstream**.
5. Make the `.bin` that Linux needs. In the **Tcl Console**:
   ```tcl
   cd [get_property DIRECTORY [get_runs impl_1]]
   set f [open bit.bif w]; puts $f "all:\n{\n  hdmi_system_wrapper.bit\n}"; close $f
   exec bootgen -image bit.bif -arch zynq -process_bitstream bin -w
   ```
6. Copy `hdmi_system_wrapper.bit.bin` into `sw/hdmi/prebuilt/`.

After changing the block design, save it again in `hw/hdmi/standalone/` (copy
`hdmi_system.bd`, or export it as Tcl with
`write_bd_tcl -force <path>/hw/hdmi/standalone/hdmi_system.tcl`).

## 3. Build the board programs

On a Linux PC or WSL, in `sw/hdmi/tools/`:

```sh
# show_png and adv_input (static, so they run without PetaLinux's libraries)
arm-linux-gnueabihf-gcc -O2 -static -o show_png  show_png.c
arm-linux-gnueabihf-gcc -O2 -static -o adv_input adv_input.c

# hdmi_init: freestanding ARM program, no C library needed
clang --target=armv7a-linux-gnueabihf -mcpu=cortex-a9 -mfloat-abi=hard -marm -O2 \
      -ffreestanding -fno-builtin -fno-stack-protector -fno-pic -nostdlib -static \
      -fuse-ld=lld -Wl,-e,_start -o hdmi_init hdmi_init_fs.c

# device tree overlay
dtc -@ -I dts -O dtb -o hdmi_overlay.dtbo hdmi_overlay.dtso
```

Copy the results into `sw/hdmi/prebuilt/`.

## 4. Reserve the frame buffer memory (one time, PetaLinux)

Linux must not use the memory the VDMA reads from. `mem=496M` on the kernel
command line hides the top 16 MiB (`0x1F000000-0x1FFFFFFF`) from Linux.
`sw/hdmi/tools/system-user.dtsi` shows the change: take the board's current line from
`cat /proc/cmdline`, add ` mem=496M`, rebuild PetaLinux. Check on the board:

```sh
cat /proc/cmdline        # must contain mem=496M
```

`show_png` reads `/proc/iomem` and refuses to write if the frame buffer is
inside Linux's RAM.

## Program options

```
show_png [-r 720p|1080p] [-m fit|fill|stretch|none] [-f fb_addr] [-d vdma_addr]
         [-p GBR] [-b 4|3] [-o test.ppm] [-F] picture.png
```
- `-f` frame buffer address (default `0x1F000000`), `-d` VDMA address (default `0x43000000`)
- `-b 4` for a 32-bit VDMA stream (this design), `-b 3` for a 24-bit stream
- `-o test.ppm` writes the result to a file instead (works on a PC too)

```
adv_input sweep | show | dump | <1-3> <evenly|right|left>
```

```
hdmi_init [1|2|3]     input style (default 3)
hdmi_init scan        list the I2C addresses that answer
```

## Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `inside Linux's RAM` from `show_png` | `mem=496M` is not active (section 4). |
| Picture shifted to the right | The FPGA was reprogrammed (or the VDMA reset) while the VDMA was reading. Reboot the board, then load with `hdmi_show.sh load` (combined design) or `hdmi_start.sh` (standalone), which stop the VDMA first. |
| LD0 off, black screen | Stream not aligned: VDMA not running, or `HSIZE/VSIZE` don't match. Check the VDMA status `show_png` prints. |
| LD1 on | The FIFO ran empty: the VDMA could not keep up, or started late. |
| `No answer from the ADV7511` | `./hdmi_init scan`. A working board lists 0x38, 0x39, 0x3C, 0x3E and 0x3F. |
| Wrong colors / white shows black | Try `./adv_input sweep` with a colour-bar picture on screen. |
| Board freezes | Never touch `0x43000000` or `0x41600000` while another bitstream is loaded. |
