"""render_altitude_set.py - Test A, sweep 4: the same poses rendered from different altitudes (I4, scale).

Uses tools/imageMosaicGenerator/tilt.py (its --altitude-m option), so the pictures are made exactly
like the other attitude sets. Only the altitude changes, so the landmarks appear larger or smaller.

Run (from anywhere):
    python render_altitude_set.py                                  default: 450-650 km, tilts 0/10/15, 4 rolls
    python render_altitude_set.py --altitudes-km 400 700 --rolls 8
Then:
    ./test_1_main --sw --csv altitude.csv --landmarks-csv altitude_lm.csv ../../test_images/req_A_altitude
    python ../common/analyse.py --run altitude.csv ../../test_images/req_A_altitude --group-by meta:camera.altitude_m nadir

Output: test_images/req_A_altitude/sim_alt<km>_nadir<..>_az<..>_roll<..>.png + metadata, SHA256SUMS
(.tif copies in the tif subfolder). Continues where it stopped if run again.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))
from testlib import ROOT, TEST_IMAGES, read_picture, write_checksums  # noqa: E402

GENERATOR = ROOT / "tools" / "imageMosaicGenerator"
OUT = TEST_IMAGES / "req_A_altitude"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--altitudes-km", type=float, nargs="+", default=[450, 500, 550, 600, 650])
    ap.add_argument("--nadir", type=float, nargs="+", default=[0, 10, 15])
    ap.add_argument("--azimuth", type=float, default=0.0)
    ap.add_argument("--rolls", type=int, default=4, help="rolls spread evenly over 360 degrees")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args()

    rolls = [round(i * 360 / args.rolls, 6) for i in range(args.rolls)]
    poses = [(a, n, r) for a in args.altitudes_km for n in args.nadir for r in rolls]
    (args.out / "tif").mkdir(parents=True, exist_ok=True)
    print(f"{len(args.altitudes_km)} altitudes x {len(args.nadir)} tilts x {len(rolls)} rolls = {len(poses)} pictures"
          f" -> {args.out}")

    for i, (alt, nadir, roll) in enumerate(poses, 1):
        tag = f"alt{alt:g}_nadir{nadir:g}_az{args.azimuth:g}_roll{roll:g}"
        png = args.out / f"sim_{tag}.png"
        meta = args.out / f"sim_metadata_{tag}.json"
        if png.exists() and meta.exists() and "requirement_test" in json.loads(meta.read_text()):
            print(f"[{i}/{len(poses)}] {tag} already done")
            continue
        print(f"[{i}/{len(poses)}] rendering {tag}")
        subprocess.run([
            sys.executable, "tilt.py",
            "--altitude-m", str(alt * 1000.0),
            "--off-nadir-deg", str(nadir),
            "--look-azimuth-deg", str(args.azimuth),
            "--roll-deg", str(roll),
            "--output-png", str(png),
            "--output-tiff", str(args.out / "tif" / f"sim_{tag}.tif"),
            "--metadata", str(meta),
        ], check=True, cwd=GENERATOR)
        read_picture(png)  # stops if the picture is broken
        m = json.loads(meta.read_text())
        m["pose_tag"] = tag
        m["requirement_test"] = {"test": "A", "set": "altitude", "altitude_km": alt, "expected_valid": True}
        meta.write_text(json.dumps(m, indent=2))

    write_checksums(args.out)
    print(f"Done. Wrote {args.out / 'SHA256SUMS'}")


if __name__ == "__main__":
    main()
