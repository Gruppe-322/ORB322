"""power_report.py - Test D: combine the run_performance.sh output with the power measurement.

Checks:
  T2  P_active <= 6 W            (average power during the hw phase)
  T5  latency  <= 2 s per frame  (largest t_total_ms of the hw phase, from results_hw.csv)
  T6  throughput >= 4 Hz         (frames / wall time of the hw phase, from events.csv)
  F2/I1  speed-up of hw over sw  (and energy per frame)

Power, either from a logged meter file (CSV with a Unix time column, in the same clock as the board) or
read off the supply by hand:
    python power_report.py perf_20261209_101500 --meter meter.csv --time-col time --power-col power
    python power_report.py perf_20261209_101500 --meter meter.csv --time-col t --voltage-col V --current-col A
    python power_report.py perf_20261209_101500 --manual idle=3.9 sw=4.6 hw=4.8
On the ZedBoard measure the 12 V input (or across the current-sense resistor at J21 if fitted).
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", type=Path, help="the OUT folder from run_performance.sh")
    ap.add_argument("--meter", type=Path)
    ap.add_argument("--time-col", default="time")
    ap.add_argument("--power-col")
    ap.add_argument("--voltage-col")
    ap.add_argument("--current-col")
    ap.add_argument("--time-offset-s", type=float, default=0.0, help="added to the meter times (clock difference)")
    ap.add_argument("--manual", nargs="+", metavar="PHASE=W", help="average power per phase read by hand")
    ap.add_argument("--max-power-w", type=float, default=6.0)
    ap.add_argument("--max-latency-s", type=float, default=2.0)
    ap.add_argument("--min-rate-hz", type=float, default=4.0)
    args = ap.parse_args()

    events = read_csv(args.folder / "events.csv")
    power = {}
    if args.manual:
        for item in args.manual:
            k, v = item.split("=")
            power[k] = float(v)
    elif args.meter:
        rows = read_csv(args.meter)
        t = np.array([float(r[args.time_col]) for r in rows]) + args.time_offset_s
        if args.power_col:
            p = np.array([float(r[args.power_col]) for r in rows])
        elif args.voltage_col and args.current_col:
            p = np.array([float(r[args.voltage_col]) * float(r[args.current_col]) for r in rows])
        else:
            sys.exit("Give --power-col, or --voltage-col and --current-col")
        for e in events:
            s, en = float(e["start_s"]), float(e["end_s"])
            sel = (t >= s + 2) & (t <= en - 1)  # skip the first seconds (start-up)
            if sel.any():
                power[e["phase"]] = float(p[sel].mean())
                power[e["phase"] + "_max"] = float(p[sel].max())
    else:
        print("No power given (--meter or --manual): only timing is reported.\n")

    print(f"{'phase':<11}{'frames':>7}{'time[s]':>9}{'rate[Hz]':>10}{'P_avg[W]':>10}{'P_max[W]':>10}{'J/frame':>9}")
    rate = {}
    for e in events:
        n, dt = int(e["frames"]), float(e["end_s"]) - float(e["start_s"])
        r = n / dt if n and dt > 0 else float("nan")
        rate[e["phase"]] = r
        pa, pm = power.get(e["phase"], float("nan")), power.get(e["phase"] + "_max", float("nan"))
        print(f"{e['phase']:<11}{n:>7}{dt:>9.0f}{r:>10.3f}{pa:>10.2f}{pm:>10.2f}{pa / r if n else float('nan'):>9.2f}")

    lat = {}
    for mode in ("sw", "hw"):
        f = args.folder / f"results_{mode}.csv"
        if f.exists():
            rows = read_csv(f)
            t = np.array([float(r["t_total_ms"]) for r in rows]) / 1000.0
            stages = {k: np.mean([float(r[k]) for r in rows]) for k in ("t_fast_ms", "t_ofast_ms", "t_match_ms")}
            lat[mode] = t
            print(f"\n{mode}: latency mean {t.mean():.2f} s, p95 {np.percentile(t, 95):.2f} s, max {t.max():.2f} s"
                  f" | FAST {stages['t_fast_ms']:.0f} ms, oFAST {stages['t_ofast_ms']:.0f} ms,"
                  f" matching {stages['t_match_ms']:.0f} ms, rest {1000 * t.mean() - sum(stages.values()):.0f} ms")

    print("\nRequirements (hw phase):")

    def verdict(name, ok, text):
        print(f"  [{'PASS' if ok else 'FAIL' if ok is not None else ' -- '}] {name}: {text}")

    p_hw = power.get("hw")
    verdict("T2", None if p_hw is None else p_hw <= args.max_power_w,
            f"P_active = {p_hw:.2f} W (limit {args.max_power_w} W)" if p_hw is not None else "no power data")
    if "hw" in lat:
        verdict("T5", lat["hw"].max() <= args.max_latency_s,
                f"max latency {lat['hw'].max():.2f} s (limit {args.max_latency_s} s)")
    if "hw" in rate:
        verdict("T6", rate["hw"] >= args.min_rate_hz, f"{rate['hw']:.3f} frames/s (limit {args.min_rate_hz} Hz)")
    if "sw" in rate and "hw" in rate:
        verdict("F2/I1", rate["hw"] > rate["sw"], f"hw is {rate['hw'] / rate['sw']:.2f}x the speed of sw"
                " (also check compare_hw_sw.py: same result)")
    xadc = args.folder / "xadc.csv"
    if xadc.exists():
        rows = read_csv(xadc)
        temps = [float(r["temp_c"]) for r in rows if r["temp_c"]]
        if temps:
            print(f"\nZynq die temperature: {min(temps):.1f} - {max(temps):.1f} C (useful as input to E1)")


if __name__ == "__main__":
    main()
