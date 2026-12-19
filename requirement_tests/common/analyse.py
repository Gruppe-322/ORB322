"""analyse.py - score test_1_main results against the requirements.

test_1_main writes one row per picture (results.csv). This script adds what test_1_main does not
compute itself:

  success      ok=1 AND att_err <= --max-err (5 deg, T3) AND n_correct >= --min-correct (2, F4)
  false valid  ok=1 on a picture that should give no attitude (metadata expected_valid=false),
               or ok=1 with att_err > --max-err. I2 requires this to be 0.
  flagged      ok=0: the system said "no valid attitude"
  latency      mean / p95 / max of t_total_ms (T5) and 1000/mean as frames per second (T6, sequential)
  through cloud  landmarks that were under a cloud (metadata "occluded") but still found correctly

Usage (one --run per test_1_main run: its results.csv and the picture folder it ran on):
    python analyse.py --run results_cloud.csv ../../test_images/req_B/cloud50
    python analyse.py --run night10.csv ../../test_images/night/light10 --run night5.csv ../../test_images/night/light5
    python analyse.py --run blur.csv ../../test_images/req_B/blur --group-by meta:requirement_test.axis meta:requirement_test.omega_deg_s
    python analyse.py --run results_hw.csv ../../test_images/attitude_20rolls --group-by nadir --out summary.csv

--group-by keys (any number, default "run" = picture folder name):
    run                       picture folder name
    nadir | roll | azimuth    rounded true tilt / roll / azimuth from the CSV
    <csv column>              any column of results.csv, e.g. mode
    meta:<a.b.c>              a value from the picture's metadata JSON, e.g. meta:camera.altitude_m,
                              meta:requirement_test.variant, meta:requirement_test.omega_deg_s
The metadata is only read when a picture folder is given with --run.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np


def meta_get(meta, dotted):
    v = meta
    for k in dotted.split("."):
        if not isinstance(v, dict) or k not in v:
            return None
        v = v[k]
    return v


def num(s):
    try:
        v = float(s)
        return v if math.isfinite(v) else float("nan")
    except (TypeError, ValueError):
        return float("nan")


def names(s):
    return {x for x in (s or "").split(";") if x}


def load_run(csv_path: Path, folder: Path | None):
    rows = []
    with open(csv_path, newline="") as f:
        for r in csv.DictReader(f):
            meta = {}
            if folder is not None:
                tag = Path(r["image"]).stem[len("sim_"):]
                mp = folder / f"sim_metadata_{tag}.json"
                if mp.exists():
                    meta = json.loads(mp.read_text())
            r["_meta"] = meta
            r["_run"] = folder.name if folder is not None else csv_path.stem
            rows.append(r)
    return rows


def group_value(r, key):
    if key == "run":
        return r["_run"]
    if key == "nadir":
        return round(num(r["nadir_true_deg"]))
    if key == "roll":
        return round(num(r["roll_deg"]))
    if key == "azimuth":
        return round(num(r["azimuth_deg"]))
    if key.startswith("meta:"):
        v = meta_get(r["_meta"], key[5:])
        return json.dumps(v) if isinstance(v, (list, dict)) else v
    return r.get(key)


def pct(a, b):
    return 100.0 * a / b if b else float("nan")


def stats(values):
    v = np.array([x for x in values if math.isfinite(x)])
    if v.size == 0:
        return float("nan"), float("nan"), float("nan")
    return float(v.mean()), float(np.percentile(v, 95)), float(v.max())


def summarise(rows, args):
    n = len(rows)
    should = [r for r in rows if meta_get(r["_meta"], "requirement_test.expected_valid") is not False]
    should_not = [r for r in rows if meta_get(r["_meta"], "requirement_test.expected_valid") is False]

    def ok(r):
        return r["ok"] == "1"

    def att(r):
        return num(r["att_err_deg"])

    success = [r for r in should if ok(r) and att(r) <= args.max_err and int(r["n_correct"] or 0) >= args.min_correct]
    false_valid = [r for r in should_not if ok(r)] + [r for r in should if ok(r) and not att(r) <= args.max_err]
    flagged = [r for r in rows if not ok(r)]
    occluded = sum(len(meta_get(r["_meta"], "requirement_test.occluded") or []) for r in rows)
    through = sum(len(set(meta_get(r["_meta"], "requirement_test.occluded") or []) & names(r.get("correct")))
                  for r in rows)
    a_mean, a_p95, a_max = stats([att(r) for r in rows if ok(r)])
    t_mean, t_p95, t_max = stats([num(r["t_total_ms"]) for r in rows])
    success_rate = pct(len(success), len(should))
    passed = len(false_valid) == 0 and (not should or success_rate >= 100.0 * args.pass_rate)
    return {
        "n": n,
        "should_be_valid": len(should),
        "should_be_invalid": len(should_not),
        "output_pct": round(pct(n - len(flagged), n), 1),
        "success_pct": round(success_rate, 1),
        "false_valid": len(false_valid),
        "flagged": len(flagged),
        "att_err_mean": round(a_mean, 3),
        "att_err_p95": round(a_p95, 3),
        "att_err_max": round(a_max, 3),
        "found_mean": round(float(np.mean([int(r["n_found"] or 0) for r in rows])), 2) if rows else float("nan"),
        "correct_mean": round(float(np.mean([int(r["n_correct"] or 0) for r in rows])), 2) if rows else float("nan"),
        "occluded": occluded,
        "found_through_cloud": through,
        "t_total_mean_ms": round(t_mean, 1),
        "t_total_p95_ms": round(t_p95, 1),
        "t_total_max_ms": round(t_max, 1),
        "fps_sequential": round(1000.0 / t_mean, 3) if t_mean and math.isfinite(t_mean) else float("nan"),
        "PASS": "PASS" if passed else "FAIL",
        "_false_valid_images": [r["image"] for r in false_valid],
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", nargs="+", action="append", required=True, metavar=("CSV", "FOLDER"),
                    help="results.csv from test_1_main, optionally followed by the picture folder it ran on")
    ap.add_argument("--group-by", nargs="+", default=["run"])
    ap.add_argument("--max-err", type=float, default=5.0, help="largest allowed attitude error [deg] (T3)")
    ap.add_argument("--min-correct", type=int, default=2, help="correct landmarks needed (F4)")
    ap.add_argument("--pass-rate", type=float, default=0.95,
                    help="share of should-be-valid pictures that must succeed (your own choice, default 0.95)")
    ap.add_argument("--out", type=Path, help="also write the table as CSV")
    ap.add_argument("--list-false-valid", action="store_true", help="print the pictures that gave a false valid")
    args = ap.parse_args()

    rows = []
    for run in args.run:
        if len(run) > 2:
            ap.error("--run takes a CSV and at most one folder")
        rows += load_run(Path(run[0]), Path(run[1]) if len(run) == 2 else None)
    if not rows:
        sys.exit("No rows in the given CSV files")

    groups = {}
    for r in rows:
        groups.setdefault(tuple(group_value(r, k) for k in args.group_by), []).append(r)

    def sort_key(k):
        return tuple((0, x, "") if isinstance(x, (int, float)) else (1, 0, str(x)) for x in k)

    table = []
    for key in sorted(groups, key=sort_key):
        s = summarise(groups[key], args)
        table.append({**{g: v for g, v in zip(args.group_by, key)}, **s})

    cols = [c for c in table[0] if not c.startswith("_")]
    show = list(args.group_by) + ["n", "should_be_invalid", "output_pct", "success_pct", "false_valid",
                                  "att_err_mean", "att_err_max", "correct_mean", "found_through_cloud",
                                  "t_total_mean_ms", "t_total_max_ms", "PASS"]
    widths = {c: max(len(c), *(len(str(t[c])) for t in table)) for c in show}
    print("  ".join(c.rjust(widths[c]) for c in show))
    for t in table:
        print("  ".join(str(t[c]).rjust(widths[c]) for c in show))
    print(f"\nsuccess = ok AND att_err <= {args.max_err} deg AND n_correct >= {args.min_correct}; "
          f"PASS = success >= {100 * args.pass_rate:g}% of should-be-valid pictures AND 0 false valid")

    if args.list_false_valid:
        for t in table:
            for img in t["_false_valid_images"]:
                print(f"false valid: {img}")
    if args.out:
        with open(args.out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
            w.writeheader()
            w.writerows(table)
        print(f"Wrote {args.out}")


if __name__ == "__main__":
    main()
