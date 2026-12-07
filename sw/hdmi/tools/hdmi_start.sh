#!/bin/sh
# Run on the ZedBoard as root, from the folder holding these files:
#   hdmi_system_wrapper.bit.bin  hdmi_overlay.dtbo  hdmi_init  show_png  adv_input
# Usage: sh hdmi_start.sh picture.png [style] [720p|1080p]
#   style      ADV7511 input style 1, 2 or 3 (default 3)
#   720p|1080p must match the Video Timing Controller preset (default 720p)
# Nothing here is permanent: a reboot puts the board back exactly as before.
set -e

if [ -z "$1" ] || [ ! -f "$1" ]; then
    echo "usage: sh hdmi_start.sh picture.png [style] [720p|1080p]"
    exit 1
fi
PICTURE=$(readlink -f "$1")          # resolve before changing folder
STYLE=${2:-3}
RES=${3:-720p}

cd "$(dirname "$0")"

# If our design is still loaded from an earlier run, stop its VDMA cleanly
# BEFORE the FPGA is reprogrammed. Otherwise memory reads that are still under
# way stay in the processor's HP0 port and come out of the next VDMA as extra
# pixels, shifting the picture right (until a reboot).
# The marker file (in /tmp, so a reboot clears it) holds the checksum of the
# bitstream this script loaded; only if that is still what is loaded do we
# touch the VDMA registers (touching them with another design would hang).
MARK=/tmp/hdmi_start_loaded.md5
if [ -f "$MARK" ] && [ -f /lib/firmware/hdmi_system_wrapper.bit.bin ] &&
   [ "$(cat /sys/class/fpga_manager/fpga0/state)" = "operating" ] &&
   [ "$(md5sum < /lib/firmware/hdmi_system_wrapper.bit.bin)" = "$(cat $MARK)" ]; then
    echo "Stopping the VDMA before reloading the FPGA"
    devmem 0x43000000 32 0                       # clear run bit
    for i in 1 2 3 4 5; do                       # wait for "halted" (status bit 0)
        [ $(( $(devmem 0x43000004 32) & 1 )) -eq 1 ] && break
        sleep 1
    done
    devmem 0x43000000 32 4                       # soft reset
    sleep 1
fi

cp hdmi_system_wrapper.bit.bin /lib/firmware/
md5sum < hdmi_system_wrapper.bit.bin > "$MARK"

# configfs is where Linux accepts device tree overlays
[ -d /sys/kernel/config/device-tree ] || mount -t configfs configfs /sys/kernel/config

OV=/sys/kernel/config/device-tree/overlays/hdmi
[ -d "$OV" ] && rmdir "$OV"          # remove an earlier run
mkdir "$OV"
cat hdmi_overlay.dtbo > "$OV/dtbo"   # this programs the FPGA
echo "Overlay status: $(cat $OV/status)"

sleep 1
chmod +x hdmi_init show_png adv_input

# Start the picture first, so hdmi_init can report the detected video format
./show_png -r "$RES" "$PICTURE"
./hdmi_init "$STYLE"

# The ZedBoard wiring needs input style 2 with right justification
# (found by testing; hdmi_init itself always sets style 3 / evenly).
./adv_input 2 right

# Now that the picture is fully correct, make the TV re-detect it (like
# re-plugging the cable), so it does not keep a position it learned while the
# picture was still being set up.
./adv_input replug
