"""compare_hw_sw.py - Test D (F2/I1): does the FPGA give the same result as the software reference?

test_1_main --sw computes rBRIEF + matching bit-exact after the VHDL, so on the same pictures the
found landmarks, their centres and the attitude should be identical in --hw and --sw. Any difference
points to an FPGA/DMA problem.

    python compare_hw_sw.py perf_20261209_101500
    python compare_hw_sw.py --sw results_sw.csv landmarks_sw.csv --hw results_hw.csv landmarks_hw.csv
"""
import argparse
import csv
import math
from pathlib import Path


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def first_per_key(rows, key):
    out = {}
    for r in rows:
        out.setdefault(key(r), r)  # pictures repeated by run_performance.sh: keep the first run
    return out


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", type=Path, nargs="?")
    ap.add_argument("--sw", nargs=2, type=Path, metavar=("RESULTS", "LANDMARKS"))
    ap.add_argument("--hw", nargs=2, type=Path, metavar=("RESULTS", "LANDMARKS"))
    ap.add_argument("--att-tol", type=float, default=1e-3, help="allowed attitude difference [deg]")
    args = ap.parse_args()
    if args.folder:
        sw = (args.folder / "results_sw.csv", args.folder / "landmarks_sw.csv")
        hw = (args.folder / "results_hw.csv", args.folder / "landmarks_hw.csv")
    elif args.sw and args.hw:
        sw, hw = args.sw, args.hw
    else:
        ap.error("give the run_performance.sh folder, or --sw and --hw")

    rs = first_per_key(read(sw[0]), lambda r: r["image"])
    rh = first_per_key(read(hw[0]), lambda r: r["image"])
    ls = first_per_key(read(sw[1]), lambda r: (r["image"], r["template"]))
    lh = first_per_key(read(hw[1]), lambda r: (r["image"], r["template"]))
    images = sorted(set(rs) & set(rh))
    print(f"{len(images)} pictures in both runs ({len(set(rs) ^ set(rh))} only in one)")

    differ = []
    max_center, max_att = 0.0, 0.0
    for img in images:
        problems = []
        a, b = rs[img], rh[img]
        if a["ok"] != b["ok"]:
            problems.append(f"ok sw={a['ok']} hw={b['ok']}")
        if a["n_keypoints"] != b["n_keypoints"]:
            problems.append(f"keypoints sw={a['n_keypoints']} hw={b['n_keypoints']}")
        if a["found"] != b["found"]:
            problems.append(f"found sw=[{a['found']}] hw=[{b['found']}]")
        d_att = abs(f(a["att_err_deg"]) - f(b["att_err_deg"]))
        if math.isfinite(d_att):
            max_att = max(max_att, d_att)
            if d_att > args.att_tol:
                problems.append(f"att_err differs by {d_att:.4f} deg")
        for (im, t), x in ls.items():
            if im != img or (im, t) not in lh:
                continue
            y = lh[(im, t)]
            if x["n_matches"] != y["n_matches"]:
                problems.append(f"{t}: matches sw={x['n_matches']} hw={y['n_matches']}")
            if x["found"] == "1" and y["found"] == "1":
                dc = math.hypot(f(x["center_x"]) - f(y["center_x"]), f(x["center_y"]) - f(y["center_y"]))
                max_center = max(max_center, dc)
                if dc > 0:
                    problems.append(f"{t}: centre moved {dc:.1f} px")
        if problems:
            differ.append((img, problems))

    for img, p in differ[:30]:
        print(f"{img}: " + "; ".join(p))
    if len(differ) > 30:
        print(f"... and {len(differ) - 30} more")
    same = len(images) - len(differ)
    print(f"\nIdentical: {same}/{len(images)} pictures | largest centre difference {max_center:.1f} px | "
          f"largest attitude difference {max_att:.4f} deg")
    print("[PASS] hw = sw" if not differ else "[FAIL] hw and sw differ (see above)")


if __name__ == "__main__":
    main()
