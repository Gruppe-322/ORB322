# Test D – Real-time performance & power

**Requirements:** T5 (≤2 s latency), T6 (≥4 Hz), T2 (≤6 W), F2/I1/B1 (FPGA gives a benefit and the same result)
**Purpose:** Measure time and power in the same run, so the numbers belong together.

| File | Runs on | Does |
|---|---|---|
| **`run_performance.sh`** | board | idle → sw → hw → idle; logs phase times (`events.csv`) and XADC temperature/voltages (`xadc.csv`) |
| **`power_report.py`** | PC | combines the phase times with the power meter log (or values read by hand) → T2, T5, T6, speed-up, J/frame |
| **`compare_hw_sw.py`** | PC | checks that `--hw` and `--sw` give identical landmarks and attitude |

## Run

```
# board (bitstream loaded, test_1_main built, power meter logging)
sh run_performance.sh ~/orb/test_images/attitude_20rolls 3 60

# PC (after copying the perf_<date> folder back)
python power_report.py perf_<date> --meter meter.csv --time-col time --power-col power
python power_report.py perf_<date> --manual idle=3.9 sw=4.6 hw=4.8     # read off the supply by hand
python compare_hw_sw.py perf_<date>
```

## Notes

- **Power measurement:** On the ZedBoard, measure at the 12 V input with a bench supply or an
  inline meter. If the meter logs on the PC, set the board clock first (command at the top of
  `run_performance.sh`), so the phase times line up.
- **Throughput vs. latency:** T6 is measured as frames ÷ wall time over many frames back to back.
  T5 is the largest `t_total_ms` of a single frame. Today about 5.4 s per frame is measured, so expect
  T5 and T6 to FAIL. `power_report.py` prints the time per stage (FAST / oFAST / matching / rest), which
  shows where the bottleneck is.
- **Temperature log:** The XADC log also records the die temperature under load, which is useful as
  input for E1 (Test F).
