#!/bin/sh
# run_performance.sh - Test D on the ZedBoard: latency (T5), throughput (T6), power (T2), HW vs SW (F2/I1).
#
# Runs three phases back to back and writes when each started and stopped (events.csv), so the
# power measured with the bench supply / power meter can be split per phase afterwards:
#   idle  - bitstream loaded, nothing running            (P_idle)
#   sw    - test_1_main --sw over the pictures, repeated  (rBRIEF + matching on the ARM)
#   hw    - test_1_main --hw over the same pictures       (rBRIEF + matching in the FPGA)
# While it runs, the Zynq XADC (die temperature, VCCINT, VCCAUX) is logged once a second to xadc.csv.
#
# Before:  load the ORB bitstream (fpgautil -b orb_system.bit.bin), build test_1_main on the board,
#          start logging on the power meter, and set the board clock to the PC clock if the meter logs on
#          the PC (from PowerShell:  ssh root@192.168.0.100 "date -s @$([DateTimeOffset]::UtcNow.ToUnixTimeSeconds())")
# Run:     sh run_performance.sh <picture folder> [repeats] [idle seconds]
#          sh run_performance.sh ~/orb/test_images/attitude_20rolls 3 60
# Env:     EXE=./test_1_main  TEMPLATES=~/orb/templates  OUT=perf_<date>   (optional)
# After:   copy the OUT folder to the PC and run power_report.py and compare_hw_sw.py (see README.md).

set -u
DIR=${1:?usage: sh run_performance.sh <picture folder> [repeats] [idle seconds]}
REPEATS=${2:-3}
IDLE_S=${3:-60}
EXE=${EXE:-./test_1_main}
TEMPLATES=${TEMPLATES:-}
OUT=${OUT:-perf_$(date +%Y%m%d_%H%M%S)}
mkdir -p "$OUT"

N_PICS=$(ls "$DIR"/sim_*.png 2>/dev/null | wc -l)
[ "$N_PICS" -gt 0 ] || { echo "No sim_*.png in $DIR"; exit 1; }
FRAMES=$((N_PICS * REPEATS))
ARGS=""
i=0
while [ $i -lt "$REPEATS" ]; do ARGS="$ARGS $DIR"; i=$((i + 1)); done
TPL=""
[ -n "$TEMPLATES" ] && TPL="--templates $TEMPLATES"

# ---- XADC logger (temperature + core voltages) ---------------------------------------------
XADC=""
for d in /sys/bus/iio/devices/iio:device*; do
    [ -f "$d/name" ] && grep -qi xadc "$d/name" && XADC=$d
done
xadc_read() { # <channel>  -> value in natural units ((raw + offset) * scale / 1000)
    raw=$(cat "$XADC/in_$1_raw" 2>/dev/null) || { echo ""; return; }
    off=$(cat "$XADC/in_$1_offset" 2>/dev/null || echo 0)
    sc=$(cat "$XADC/in_$1_scale" 2>/dev/null || echo 1)
    awk -v r="$raw" -v o="$off" -v s="$sc" 'BEGIN { printf "%.3f", (r + o) * s / 1000 }'
}
LOGGER=""
if [ -n "$XADC" ]; then
    echo "time_s,temp_c,vccint_v,vccaux_v" > "$OUT/xadc.csv"
    (
        while true; do
            echo "$(date +%s),$(xadc_read temp0),$(xadc_read voltage0_vccint),$(xadc_read voltage1_vccaux)" >> "$OUT/xadc.csv"
            sleep 1
        done
    ) &
    LOGGER=$!
    trap '[ -n "$LOGGER" ] && kill $LOGGER 2>/dev/null' EXIT INT TERM
else
    echo "No XADC found under /sys/bus/iio - no temperature log"
fi

echo "phase,start_s,end_s,frames" > "$OUT/events.csv"
phase() { # <name> <frames> <command...>
    name=$1; frames=$2; shift 2
    echo "=== $name: $* ($(date))"
    start=$(date +%s)
    "$@"
    end=$(date +%s)
    echo "$name,$start,$end,$frames" >> "$OUT/events.csv"
    echo "=== $name took $((end - start)) s"
}

echo "Pictures: $N_PICS x $REPEATS = $FRAMES frames per phase. Output: $OUT"
phase idle 0 sleep "$IDLE_S"
# shellcheck disable=SC2086
phase sw "$FRAMES" $EXE --sw $TPL --csv "$OUT/results_sw.csv" --landmarks-csv "$OUT/landmarks_sw.csv" $ARGS
sleep 10 # let the power settle between phases
# shellcheck disable=SC2086
phase hw "$FRAMES" $EXE --hw --csv "$OUT/results_hw.csv" --landmarks-csv "$OUT/landmarks_hw.csv" $ARGS
phase idle_after 0 sleep "$IDLE_S"

echo
echo "Done. $OUT/events.csv:"
cat "$OUT/events.csv"
awk -F, 'NR > 1 && $4 > 0 { printf "%-4s %6d frames in %5d s = %.3f frames/s\n", $1, $4, $3 - $2, $4 / ($3 - $2) }' "$OUT/events.csv"
