# HDMI output (standalone, 1280×720 @ 60 Hz)

Test design that shows a picture from DDR on a monitor connected to the
ZedBoard's **HDMI OUT** (J9). Linux decodes a PNG into reserved DDR memory, an
AXI VDMA reads it 60 times per second and custom VHDL turns the stream into
720p video for the ADV7511 HDMI chip. PetaLinux keeps running the whole time.

This is an HDMI-only design (no ORB). It is the same design as the Vivado project
the bitstream `hdmi_system_wrapper.bit.bin` was built from (Vivado 2026.1,
`xc7z020clg484-1`). The bitstream itself is not in Git.

## Files

```
hw/hdmi/
├── create_project.tcl         creates the Vivado project in hw/hdmi/build/ (not in Git)
├── bd/
│   └── hdmi_system.tcl        block design (exported with write_bd_tcl)
├── sources/
│   ├── video_stream_out.vhd   locks the VDMA stream to the timing, feeds the converter
│   ├── video_timing.vhd       720p60 timing: counters, hsync, vsync, active
│   └── rgb_to_ycbcr422.vhd    RGB → YCbCr 4:2:2 (BT.709, limited range), 16-bit out
├── sims/
│   ├── video_timing_tb.vhd
│   └── rgb_to_ycbcr422_tb.vhd
└── constraints/
    └── zedboard_hdmi.xdc      pins for the ADV7511, LEDs and I²C
```

Same layout and build method as the ORB design (`hw/create_project.tcl`).

The board programs are in [`sw/hdmi/`](../../sw/hdmi/README.md).

## How it works

```
show_png (Linux) ── writes G,B,R,0 pixels ──► DDR 0x1F000000 (3.5 MiB)
                 └─ sets VDMA registers (0x43000000) over M_AXI_GP0
hdmi_init        ── sets up the ADV7511 over AXI IIC (0x41600000)

DDR ─S_AXI_HP0─► AXI VDMA ──AXI4-Stream──► AXI4-Stream Data FIFO ──► video_stream_out ──► ADV7511
                 (100 MHz)    32 bit       (4096 deep, 100 MHz →      (74.25 MHz)
                                            74.25 MHz)
```

| Block | Settings |
|---|---|
| `processing_system7_0` | FCLK0 = 100 MHz, S_AXI_HP0 enabled |
| `axi_vdma_0` | Read channel only, 1 frame buffer, circular, 32-bit stream |
| `axis_data_fifo_0` | Depth 4096, independent clocks (clock domain crossing) |
| `clk_wiz_0` | clk_out1 = 74.25 MHz (video logic), clk_out2 = 74.25 MHz shifted 180° (HDMI clock pin) |
| `video_stream_out_0` | Module reference to `video_stream_out.vhd` |
| `axi_iic_0` | I²C to the ADV7511 |

- **Timing** (`video_timing.vhd`): 1280×720 visible, 1650×750 total, positive syncs.
- **Frame alignment** (`video_stream_out.vhd`): the VDMA marks the first pixel
  of a frame with `tuser = 1`. That pixel must be at the front of the FIFO
  exactly when the timing is at (x, y) = (0, 0). If not, pixels are thrown
  away until the next `tuser = 1` pixel, and output starts at the next frame
  start. The picture is either in the right place or black, never shifted.
- **Colour** (`rgb_to_ycbcr422.vhd`): the ZedBoard only wires 16 of the
  ADV7511's data pins, so the FPGA sends YCbCr 4:2:2 and the ADV7511 converts
  it back to RGB.
- Stream format (`tdata`, 32 bits): `[23:16] = R`, `[15:8] = B`, `[7:0] = G`.
- Status LEDs: **LD0** = picture aligned, **LD1** = the FIFO has run empty at
  least once (stays on).

## Build the bitstream

1. Start Vivado 2026.1 (with the ZedBoard board files installed) and, in the
   Tcl Console:
   ```tcl
   source C:/path/to/ORB322/hw/hdmi/create_project.tcl
   ```
   This creates `hw/hdmi/build/hdmi_fpga.xpr` with the VHDL, testbenches and
   constraints, builds the `hdmi_system` block design from `bd/hdmi_system.tcl`
   and sets `hdmi_system_wrapper` as top.
2. **Generate Bitstream**.
3. Make the `.bin` that Linux loads. In the Tcl Console:
   ```tcl
   cd [get_property DIRECTORY [get_runs impl_1]]
   set f [open bit.bif w]; puts $f "all:\n{\n  hdmi_system_wrapper.bit\n}"; close $f
   exec bootgen -image bit.bif -arch zynq -process_bitstream bin -w
   ```
4. Copy `hdmi_system_wrapper.bit.bin` to the board together with the programs
   from `sw/hdmi/`.

**After changing the block design**, export it again so Git has the change:
```tcl
write_bd_tcl -force C:/path/to/ORB322/hw/hdmi/bd/hdmi_system.tcl
```

## Known limitations

- The HDMI clock pin is driven from `clk_wiz` clk_out2 (180°) through normal
  routing, so its delay to the data is not fixed between builds. This works at
  74.25 MHz. At 1080p (148.5 MHz) the same approach made the picture blink in
  some builds; that later version used an ODDR instead.
- Fixed at 720p. One frame buffer, no double buffering.
- Reprogramming the FPGA while the VDMA is reading shifts every later picture
  to the right until the board is rebooted. `hdmi_start.sh` stops the VDMA first.
- The frame buffer at `0x1F000000` overlaps the memory the ORB design uses, so
  don't run the two at the same time.
