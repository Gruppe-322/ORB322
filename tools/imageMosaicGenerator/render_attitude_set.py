"""render_attitude_set.py - render the attitude test set and check that it is complete.

Run from tools/imageMosaicGenerator:
    python render_attitude_set.py                 render (continues where it stopped) + check
    python render_attitude_set.py --verify-only   only check an existing folder
    python render_attitude_set.py --nadir 45 50 --out ../../test_images/attitude_45_50
                                                  other tilt angles (use a new folder)

Default: 9 tilt angles x 20 rolls (18 degrees apart) = 180 pictures in test_images/attitude_20rolls.
.tif files go to a "tif" subfolder, so the main folder only holds what test_1_main needs (.png + .json).

The check makes sure that:
  - the folder holds exactly the expected pictures (no extra or leftover ones)
  - every .png opens and is 4056 x 3040
  - every picture has its metadata, and the metadata has the right tilt and roll
It also writes SHA256SUMS. After copying to the board, check the copy there with:
    sha256sum -c SHA256SUMS
"""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import cv2

NADIR_ANGLES = [0, 5, 10, 15, 20, 25, 30, 35, 40]
N_ROLLS = 20
ROLL_ANGLES = [i * 360 / N_ROLLS for i in range(N_ROLLS)]  # 0, 18, 36, ... 342
OUT = Path(__file__).resolve().parents[2] / "test_images" / "attitude_20rolls"
WIDTH, HEIGHT = 4056, 3040


def tag(nadir, roll):
    return f"nadir{nadir:g}_az0_roll{roll:g}"


def png_ok(path):
    """True if the picture opens and has the right size (a cut-off file fails here)."""
    img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    return img is not None and img.shape[1] == WIDTH and img.shape[0] == HEIGHT


def render(out, NADIR_ANGLES):
    (out / "tif").mkdir(parents=True, exist_ok=True)
    total = len(NADIR_ANGLES) * len(ROLL_ANGLES)
    n = 0
    for nadir in NADIR_ANGLES:
        for roll in ROLL_ANGLES:
            n += 1
            t = tag(nadir, roll)
            png = out / f"sim_{t}.png"
            meta = out / f"sim_metadata_{t}.json"
            if png.exists() and meta.exists() and png_ok(png):
                print(f"[{n}/{total}] {t} already done")
                continue
            print(f"[{n}/{total}] rendering {t}")
            subprocess.run([
                sys.executable, "tilt.py",
                "--off-nadir-deg", str(nadir),
                "--roll-deg", str(roll),
                "--output-png", str(png),
                "--output-tiff", str(out / "tif" / f"sim_{t}.tif"),
                "--metadata", str(meta),
            ], check=True)


def verify(out, NADIR_ANGLES):
    expected = {tag(n, r): (n, r) for n in NADIR_ANGLES for r in ROLL_ANGLES}
    problems = []

    # Leftovers: pictures in the folder that do not belong to this set
    for p in sorted(out.glob("sim_*.png")):
        t = p.stem[len("sim_"):]
        if t not in expected:
            problems.append(f"extra picture (not part of the set): {p.name}")

    for t, (nadir, roll) in expected.items():
        png = out / f"sim_{t}.png"
        meta = out / f"sim_metadata_{t}.json"
        if not png.exists():
            problems.append(f"missing picture: {png.name}")
            continue
        if not png_ok(png):
            problems.append(f"broken picture (does not open or wrong size): {png.name}")
        if not meta.exists():
            problems.append(f"missing metadata: {meta.name}")
            continue
        cam = json.loads(meta.read_text()).get("camera", {})
        if abs(cam.get("requested_off_nadir_deg", -1) - nadir) > 1e-6 or abs(cam.get("roll_deg", -1) - roll) > 1e-6:
            problems.append(f"metadata does not match the name: {meta.name}")

    # Per angle count
    print()
    for nadir in NADIR_ANGLES:
        ok = sum((out / f"sim_{tag(nadir, r)}.png").exists() for r in ROLL_ANGLES)
        print(f"nadir {nadir:2g}: {ok}/{len(ROLL_ANGLES)} pictures")

    if problems:
        print(f"\nNOT OK - {len(problems)} problem(s):")
        for p in problems:
            print("  " + p)
        return False

    # Checksums, so the copy on the board can be checked with: sha256sum -c SHA256SUMS
    lines = []
    for p in sorted(list(out.glob("sim_*.png")) + list(out.glob("sim_metadata_*.json"))):
        h = hashlib.sha256()
        with open(p, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        lines.append(f"{h.hexdigest()}  {p.name}\n")
    (out / "SHA256SUMS").write_text("".join(lines), newline="\n")
    print(f"\nOK - all {len(expected)} pictures are complete and correct. Wrote SHA256SUMS.")
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=OUT, help=f"folder (default {OUT})")
    ap.add_argument("--verify-only", action="store_true", help="only check the folder, render nothing")
    ap.add_argument("--nadir", type=float, nargs="+", default=NADIR_ANGLES,
                    help=f"tilt angles in degrees (default {NADIR_ANGLES})")
    args = ap.parse_args()
    print(f"Folder: {args.out}")
    nadir = args.nadir
    print(f"{len(nadir)} angles x {len(ROLL_ANGLES)} rolls = {len(nadir) * len(ROLL_ANGLES)} pictures")
    if not args.verify_only:
        render(args.out, nadir)
    sys.exit(0 if verify(args.out, nadir) else 1)


if __name__ == "__main__":
    main()
