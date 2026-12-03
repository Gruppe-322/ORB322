# HDMI – board programs

Programs that run on the ZedBoard and show a picture (for example ORB's
`output.png`) on a screen connected to **HDMI OUT** (J9).
The FPGA side and the full explanation are in [`hw/hdmi/README.md`](../../hw/hdmi/README.md).

```
sw/hdmi/
├── tools/       sources and scripts (hdmi_show.sh, show_png.c, hdmi_init_fs.c, adv_input.c,
│                standalone-design files: hdmi_start.sh, hdmi_overlay.dtso, system-user.dtsi)
├── prebuilt/    show_png, hdmi_init, adv_input compiled for the board, hdmi_overlay.dtbo
└── orb_hdmi/    C++ library + program: the ORB chain with the result on HDMI
```

## Show ORB's result with the combined ORB + HDMI bitstream

Needs `mem=480M` on the kernel command line (`cat /proc/cmdline`), see
`hw/hdmi/README.md`, section "Memory".

Copy `prebuilt/show_png`, `prebuilt/hdmi_init`, `prebuilt/adv_input` and
`tools/hdmi_show.sh` to the board, into the same folder as the bitstream. Then, on the board:

```sh
sh hdmi_show.sh load orb_system.bit.bin    # load the bitstream (NOT fpgautil directly)
./orb_run picture.png <lat> <lon>          # writes output.png
sh hdmi_show.sh output.png                 # show it (1080p; add 720p for a 720p bitstream)
```

Always load bitstreams with `sh hdmi_show.sh load <file>`: it stops the VDMA
first. Loading while the VDMA is reading shifts every later picture to the
right until the board is rebooted. Before loading a design without HDMI, run
`sh hdmi_show.sh stop`.
