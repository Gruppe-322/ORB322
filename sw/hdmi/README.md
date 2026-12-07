# HDMI – board programs (standalone 720p design)

Programs that run on the ZedBoard and show a PNG on a monitor connected to
**HDMI OUT** (J9), using the standalone HDMI design in
[`hw/hdmi/`](../../hw/hdmi/README.md).

```
sw/hdmi/tools/
├── hdmi_start.sh      Loads the bitstream, shows a picture, sets up the ADV7511
├── show_png.c         Decodes the PNG, writes the frame buffer, starts the VDMA
├── hdmi_init_fs.c     Sets up the ADV7511 over AXI IIC (source of hdmi_init)
├── adv_input.c        Changes the ADV7511 input style/justification afterwards
├── hdmi_overlay.dtso  Device tree overlay: loads the FPGA, FCLK0 = 100 MHz, adds the AXI IIC
└── system-user.dtsi   PetaLinux change: mem=496M keeps 0x1F000000-0x1FFFFFFF free
```

The bitstream (`hdmi_system_wrapper.bit.bin`) and the compiled programs are
not in Git. Build the bitstream as described in `hw/hdmi/README.md`.

## Build the programs

On a Linux PC or WSL, in `sw/hdmi/tools/`:

```sh
# static, so they run without PetaLinux's libraries
arm-linux-gnueabihf-gcc -O2 -static -o show_png  show_png.c
arm-linux-gnueabihf-gcc -O2 -static -o adv_input adv_input.c

# hdmi_init: freestanding ARM program, no C library needed
clang --target=armv7a-linux-gnueabihf -mcpu=cortex-a9 -mfloat-abi=hard -marm -O2 \
      -ffreestanding -fno-builtin -fno-stack-protector -fno-pic -nostdlib -static \
      -fuse-ld=lld -Wl,-e,_start -o hdmi_init hdmi_init_fs.c

# device tree overlay
dtc -@ -I dts -O dtb -o hdmi_overlay.dtbo hdmi_overlay.dtso
```

## Reserve the frame buffer (one time)

Linux must not use the memory the VDMA reads. Add ` mem=496M` to the kernel
command line (see `system-user.dtsi`) and rebuild PetaLinux. Check on the board
with `cat /proc/cmdline`. `show_png` refuses to write if the frame buffer is
inside Linux's RAM.

## Run

Copy `hdmi_system_wrapper.bit.bin`, `hdmi_overlay.dtbo`, `show_png`,
`hdmi_init`, `adv_input`, `hdmi_start.sh` and a picture into one folder on the
board, then:

```sh
sh hdmi_start.sh picture.png
```

The script:
1. Stops the VDMA cleanly if this design is already loaded.
2. Loads the bitstream through the device tree overlay.
3. Runs `show_png`: PNG → 1280×720 (fit, black bars), written as G,B,R,0 to
   `0x1F000000`, then starts the VDMA (circular, 1280·4 bytes per line, 720 lines).
4. Runs `hdmi_init`: ADV7511 in 16-bit YCbCr 4:2:2, BT.709 → RGB, DVI mode.
5. Runs `adv_input 2 right` (input style 2, right justified: matches the
   ZedBoard wiring).

> **Known issue:** the last line of `hdmi_start.sh`, `adv_input replug`, is not
> a command `adv_input` knows, so the script ends with a usage message. The
> picture is already shown by then.

## Options

```
show_png [-r 720p|1080p] [-m fit|fill|stretch|none] [-f fb_addr] [-d vdma_addr]
         [-p GBR] [-b 4|3] [-o test.ppm] [-F] picture.png
adv_input sweep | show | dump | <1-3> <evenly|right|left>
hdmi_init [1|2|3]     input style (default 3)
hdmi_init scan        list the I2C addresses that answer
```

Use `-r 720p` (the default) with this design.

## Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `inside Linux's RAM` from `show_png` | `mem=496M` is not active. |
| Picture shifted to the right | The FPGA was reprogrammed while the VDMA was reading. Reboot, then use `hdmi_start.sh`. |
| LD0 off, black screen | Stream not aligned: VDMA not running, or HSIZE/VSIZE wrong. Check the status `show_png` prints. |
| LD1 on | The FIFO ran empty: the VDMA could not keep up. |
| `No answer from the ADV7511` | `./hdmi_init scan`. A working board lists 0x38, 0x39, 0x3C, 0x3E and 0x3F. |
| Wrong colours | `./adv_input sweep` with a colour-bar picture on screen. |
| Board freezes | Never touch `0x43000000` or `0x41600000` while another bitstream is loaded. |
