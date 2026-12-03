#!/bin/sh
# Show a picture on HDMI with the COMBINED ORB + HDMI bitstream.
#
# Run on the ZedBoard as root, from the folder holding show_png, hdmi_init and
# adv_input:
#   sh hdmi_show.sh load orb_system.bit.bin     load the combined bitstream
#                                               (stops the VDMA first if needed)
#   sh hdmi_show.sh picture.png [1080p|720p]    show a picture (default 1080p,
#                                               must match HDMI_RES in hdmi_out.tcl)
#   sh hdmi_show.sh stop                        stop the VDMA
#
# Why "load" instead of fpgautil directly: if the FPGA is reprogrammed while
# the VDMA is reading the frame buffer, half-finished reads stay in the
# processor's HP0 port. The next VDMA takes them as its first pixels, so the
# picture is shifted to the right until the board is rebooted.
# "load" stops the VDMA cleanly before it calls fpgautil.
#
# The VDMA is only touched when this script knows the combined design is
# loaded (marker file in /tmp, written by "load" and by showing a picture;
# a reboot clears it). Touching 0x43000000 with another design would hang.
#
# Frame buffer address: the ORB design uses 0x1F000000-0x1FFFFFFF, so the
# HDMI picture goes in the 16 MiB below it. Linux must not use that memory:
# boot with mem=480M (keeps 0x1E000000-0x1FFFFFFF free; check /proc/cmdline).
FB_ADDR=0x1E000000
VDMA=0x43000000
MARK=/tmp/orb_hdmi_loaded
set -e

cd "$(dirname "$0")"

# Clear the run bit, wait for "halted" (status bit 0), then soft reset.
stop_vdma() {
    devmem $VDMA 32 0
    for i in 1 2 3 4 5; do
        [ $(( $(devmem $((VDMA + 4)) 32) & 1 )) -eq 1 ] && break
        sleep 1
    done
    devmem $VDMA 32 4
    sleep 1
}

if [ "$1" = "stop" ]; then
    stop_vdma
    echo "VDMA stopped"
    exit 0
fi

if [ "$1" = "load" ]; then
    if [ -z "$2" ] || [ ! -f "$2" ]; then
        echo "usage: sh hdmi_show.sh load orb_system.bit.bin"
        exit 1
    fi
    if [ -f "$MARK" ] && [ "$(cat /sys/class/fpga_manager/fpga0/state)" = "operating" ]; then
        echo "Stopping the VDMA before reloading the FPGA"
        stop_vdma
    else
        echo "Combined design not loaded by this script since boot: VDMA not touched."
        echo "If a picture was shown with another load method, reboot first, or the"
        echo "next picture may be shifted to the right."
    fi
    rm -f "$MARK"
    fpgautil -b "$2" -f Full
    touch "$MARK"
    echo "Loaded $2"
    exit 0
fi

if [ -z "$1" ] || [ ! -f "$1" ]; then
    echo "usage: sh hdmi_show.sh load orb_system.bit.bin"
    echo "       sh hdmi_show.sh picture.png [1080p|720p]"
    echo "       sh hdmi_show.sh stop"
    exit 1
fi
RES=${2:-1080p}

chmod +x show_png hdmi_init adv_input
touch "$MARK"
./show_png -r "$RES" -f "$FB_ADDR" -d "$VDMA" "$1"
./hdmi_init 3
# The ZedBoard wiring needs input style 2 with right justification
./adv_input 2 right
