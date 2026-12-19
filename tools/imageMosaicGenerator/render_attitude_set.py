"""render_attitude_set.py - render the attitude test set and check that it is complete.

Run from tools/imageMosaicGenerator:
    python render_attitude_set.py                 render (continues where it stopped) + check
    python render_attitude_set.py --verify-only   only check an existing folder
    python render_attitude_set.py --nadir 45 50 --out ../../test_images/attitude_45_50
                                                  other tilt angles (use a new folder)
    python render_attitude_set.py --azimuth 0 90 180 270 --rolls 4 --out ../../test_images/azimuth
                                                  other look directions (azimuths) and fewer rolls
    python render_attitude_set.py --azimuth 0 45 90 135 180 225 270 315 --rolls 5 --stagger --out ../../test_images/attitude_azimuth
                                                  9 tilts x 8 azimuths x 5 staggered rolls = 360 pictures
    python render_attitude_set.py --source-tiff ../../assets/outputs_imageMosaicGenerator/full_2026-03.tif --out ../../test_images/attitude_2026-03
                                                  same poses, but rendered from another mosaic (other date / sensor)

Default: 9 tilt angles x 1 azimuth (0) x 20 rolls (18 degrees apart) = 180 pictures
in test_images/attitude_20rolls.
Tilt (--nadir): how far the camera points away from straight down.
Azimuth (--azimuth): which compass direction it tilts toward (0 = north, 90 = east, ...).
Roll (--rolls): how far the camera is turned about its own axis (N rolls spread evenly over 360 degrees).
--stagger shifts the rolls a little for each azimuth, so that together the azimuths cover many
different roll directions: with 8 azimuths and 5 rolls (72 degrees apart) azimuth 0 gets rolls
0, 72, 144, ..., azimuth 45 gets 9, 81, 153, ..., azimuth 90 gets 18, 90, 162, ... and so on.
--roll-offset adds a fixed number of degrees to every roll (6 = halfway between the rBRIEF bins).
Source (--source-tiff): the georeferenced RGB mosaic the pictures are rendered from (default:
TILT_SOURCE_TIFF in config.py). Use one folder per source. The name of the source is written to
SOURCE.txt in the folder and is stored in every metadata file ("source_geotiff").
.tif files go to a "tif" subfolder, so the main folder only holds what test_1_main needs (.png + .json).

The check makes sure that:
  - the folder holds exactly the expected pictures (no extra or leftover ones)
  - every .png opens and is 4056 x 3040
  - every picture has its metadata, and the metadata has the right tilt, azimuth and roll
  - every picture was rendered from the same source mosaic as requested (no mixed sources)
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

from config import TILT_SOURCE_TIFF

NADIR_ANGLES = [0, 5, 10, 15, 20, 25, 30, 35, 40]
AZIMUTHS = [0]
N_ROLLS = 20
OUT = Path(__file__).resolve().parents[2] / "test_images" / "attitude_20rolls"
WIDTH, HEIGHT = 4056, 3040
SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_SOURCE = (SCRIPT_DIR / TILT_SOURCE_TIFF).resolve()


def tag(nadir, az, roll):
    return f"nadir{nadir:g}_az{az:g}_roll{roll:g}"


def roll_angles(n_rolls, azimuths, stagger, roll_offset=0.0):
    """Rolls for each azimuth: n_rolls evenly over 360, shifted per azimuth when stagger is on.
    roll_offset is added to every roll."""
    step = 360 / n_rolls
    out = {}
    for j, az in enumerate(azimuths):
        offset = roll_offset + (j * step / len(azimuths) if stagger else 0.0)
        out[az] = [round((offset + i * step) % 360, 6) for i in range(n_rolls)]
    return out


def poses(nadirs, azimuths, rolls):
    return [(n, a, r) for n in nadirs for a in azimuths for r in rolls[a]]


def png_ok(path):
    """True if the picture opens and has the right size (a cut-off file fails here)."""
    img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    return img is not None and img.shape[1] == WIDTH and img.shape[0] == HEIGHT


def render(out, pose_list, source):
    (out / "tif").mkdir(parents=True, exist_ok=True)
    (out / "SOURCE.txt").write_text(f"{source.name}\n{source}\n", encoding="utf-8")
    total = len(pose_list)
    for i, (nadir, az, roll) in enumerate(pose_list, 1):
        t = tag(nadir, az, roll)
        png = out / f"sim_{t}.png"
        meta = out / f"sim_metadata_{t}.json"
        if png.exists() and meta.exists() and png_ok(png):
            print(f"[{i}/{total}] {t} already done")
            continue
        print(f"[{i}/{total}] rendering {t}")
        subprocess.run([
            sys.executable, str(SCRIPT_DIR / "tilt.py"),
            "--source-tiff", str(source),
            "--off-nadir-deg", str(nadir),
            "--look-azimuth-deg", str(az),
            "--roll-deg", str(roll),
            "--output-png", str(png),
            "--output-tiff", str(out / "tif" / f"sim_{t}.tif"),
            "--metadata", str(meta),
        ], check=True, cwd=SCRIPT_DIR)


def verify(out, pose_list, nadirs, azimuths, rolls, source):
    expected = {tag(*p): p for p in pose_list}
    problems = []

    # Leftovers: pictures in the folder that do not belong to this set
    for p in sorted(out.glob("sim_*.png")):
        t = p.stem[len("sim_"):]
        if t not in expected:
            problems.append(f"extra picture (not part of the set): {p.name}")

    for t, (nadir, az, roll) in expected.items():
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
        metadata = json.loads(meta.read_text())
        cam = metadata.get("camera", {})
        if (abs(cam.get("requested_off_nadir_deg", -1) - nadir) > 1e-6
                or abs(cam.get("look_azimuth_deg", -1) - az) > 1e-6
                or abs(cam.get("roll_deg", -1) - roll) > 1e-6):
            problems.append(f"metadata does not match the name: {meta.name}")
        # Compare file names only, so sets rendered on another computer still pass
        used = Path(metadata.get("source_geotiff", "")).name
        if used != source.name:
            problems.append(f"rendered from another source ({used or 'unknown'}, expected {source.name}): {meta.name}")

    # Count per tilt and azimuth
    print()
    for nadir in nadirs:
        for az in azimuths:
            ok = sum((out / f"sim_{tag(nadir, az, r)}.png").exists() for r in rolls[az])
            print(f"nadir {nadir:2g}  azimuth {az:3g}: {ok}/{len(rolls[az])} pictures")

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
    ap.add_argument("--azimuth", type=float, nargs="+", default=AZIMUTHS,
                    help=f"look directions in degrees, 0-359.99, 0 = north, 90 = east (default {AZIMUTHS})")
    ap.add_argument("--rolls", type=int, default=N_ROLLS,
                    help=f"number of rolls, spread evenly over 360 degrees (default {N_ROLLS})")
    ap.add_argument("--source-tiff", type=Path, default=DEFAULT_SOURCE,
                    help=f"mosaic GeoTIFF to render from (default {DEFAULT_SOURCE.name} from config.py)")
    ap.add_argument("--stagger", action="store_true",
                    help="shift the rolls for each azimuth so the azimuths together cover more roll directions")
    ap.add_argument("--roll-offset", type=float, default=0.0,
                    help="degrees added to every roll, e.g. 6 = halfway between the 12-degree rBRIEF bins (default 0)")
    args = ap.parse_args()
    for a in args.azimuth:
        if not 0 <= a < 360:
            ap.error(f"azimuth must be 0-359.99, got {a:g}")
    if args.rolls < 1:
        ap.error("--rolls must be at least 1")
    source = args.source_tiff.resolve()
    if not args.verify_only and not source.is_file():
        ap.error(f"source mosaic not found: {source}")
    rolls = roll_angles(args.rolls, args.azimuth, args.stagger, args.roll_offset)
    pose_list = poses(args.nadir, args.azimuth, rolls)

    print(f"Folder: {args.out}")
    print(f"Source: {source}")
    print(f"{len(args.nadir)} tilts x {len(args.azimuth)} azimuths x {args.rolls} rolls"
          f"{' (staggered)' if args.stagger else ''} = {len(pose_list)} pictures")
    for az in args.azimuth:
        print(f"  azimuth {az:3g}: rolls {', '.join(f'{r:g}' for r in rolls[az])}")
    if not args.verify_only:
        render(args.out, pose_list, source)
    sys.exit(0 if verify(args.out, pose_list, args.nadir, args.azimuth, rolls, source) else 1)


if __name__ == "__main__":
    main()
