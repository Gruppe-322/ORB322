"""render_night_set.py - make low-light (dusk / moonlight) versions of an existing test set.

Takes pictures that render_attitude_set.py already made (sim_<tag>.png + sim_metadata_<tag>.json)
and makes darker copies with camera noise. Nothing is re-rendered: the pose is the same, so the
metadata is copied unchanged and test_1_main can score the dark pictures exactly like the day ones.

Run from tools/imageMosaicGenerator:
    python render_night_set.py                        default levels and tilts (see below)
    python render_night_set.py --levels 0.1 0.03      only these brightness levels
    python render_night_set.py --nadir 0 5 10 15 20 25 30 35 40
                                                      all tilts of the source set
    python render_night_set.py --auto-gain            camera turns its gain up to make up for the
                                                      dark (brighter picture, but more noise)

Output: test_images/night/light<NN>[_gain]/   (NN = brightness in percent of daylight)
          sim_<tag>.png, sim_metadata_<tag>.json, SHA256SUMS
Run the test on one level with, for example:
    ./test_1_main --sw --csv night10.csv --landmarks-csv night10_lm.csv ../../test_images/night/light10

How a picture is darkened (simple sensor model, done in the camera picture, not in the map,
so that the noise is per camera pixel and not smeared by the resampling in tilt.py):
  1. the picture is turned back into linear light (gamma 2.2)
  2. the light is multiplied by the level (0.1 = 10 % of the daylight scene)
  3. it is turned into electrons (255 = FULL_WELL electrons) and gets
     shot noise (Poisson) + read noise (Gaussian, READ_NOISE electrons)
  4. --auto-gain: multiplied by 1/level (as raising ISO), which also amplifies the noise
  5. back to gamma 2.2 and 8 bit
The noise is seeded by the picture name, so running the script again gives the same pictures.
This models dusk / moonlight: a darker version of the same scene. It does NOT model true night
(no city lights, unlit land and sea black).
"""

import argparse
import hashlib
import shutil
import sys
import zlib
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "test_images" / "attitude_20rolls"
OUT = ROOT / "test_images" / "night"
LEVELS = [0.5, 0.25, 0.1, 0.05]
NADIR_ANGLES = [0, 15, 30]
GAMMA = 2.2
FULL_WELL = 8000.0  # electrons at pixel value 255 in daylight (order of magnitude for a 1.55 um pixel)
READ_NOISE = 3.0    # electrons RMS


def darken(bgra, level, auto_gain, rng):
    rgb = bgra[:, :, :3].astype(np.float32) / 255.0
    electrons = np.power(rgb, GAMMA) * level * FULL_WELL
    electrons = rng.poisson(electrons).astype(np.float32)
    electrons += rng.normal(0.0, READ_NOISE, electrons.shape).astype(np.float32)
    linear = np.clip(electrons / FULL_WELL, 0.0, None)
    if auto_gain:
        linear /= level
    out = bgra.copy()
    out[:, :, :3] = np.clip(np.power(np.clip(linear, 0.0, 1.0), 1.0 / GAMMA) * 255.0 + 0.5, 0, 255).astype(np.uint8)
    return out


def folder_name(level, auto_gain):
    pct = level * 100
    name = f"light{pct:g}".replace(".", "p")
    return name + ("_gain" if auto_gain else "")


def pose_nadir(png):
    """sim_nadir15_az0_roll36.png -> 15.0"""
    tag = png.stem[len("sim_"):]
    return float(tag.split("_")[0][len("nadir"):])


def write_checksums(folder):
    lines = []
    for p in sorted(list(folder.glob("sim_*.png")) + list(folder.glob("sim_metadata_*.json"))):
        h = hashlib.sha256()
        with open(p, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        lines.append(f"{h.hexdigest()}  {p.name}\n")
    (folder / "SHA256SUMS").write_text("".join(lines), newline="\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", type=Path, default=SOURCE, help=f"day pictures (default {SOURCE})")
    ap.add_argument("--out", type=Path, default=OUT, help=f"output root folder (default {OUT})")
    ap.add_argument("--levels", type=float, nargs="+", default=LEVELS,
                    help=f"brightness as a fraction of daylight, 0-1 (default {LEVELS})")
    ap.add_argument("--nadir", type=float, nargs="+", default=NADIR_ANGLES,
                    help=f"only pictures with these tilts (default {NADIR_ANGLES})")
    ap.add_argument("--auto-gain", action="store_true",
                    help="scale the picture back up by 1/level after the noise (as raising ISO)")
    args = ap.parse_args()
    for lv in args.levels:
        if not 0 < lv <= 1:
            ap.error(f"levels must be in (0, 1], got {lv:g}")

    pngs = [p for p in sorted(args.source.glob("sim_*.png")) if pose_nadir(p) in args.nadir]
    pairs = [(p, p.parent / f"sim_metadata_{p.stem[len('sim_'):]}.json") for p in pngs]
    missing = [m.name for _, m in pairs if not m.exists()]
    if not pairs:
        sys.exit(f"No sim_*.png with tilt {args.nadir} in {args.source}")
    if missing:
        sys.exit(f"Missing metadata in {args.source}: {', '.join(missing[:5])} ...")

    total = len(pairs) * len(args.levels)
    print(f"Source: {args.source}  ({len(pairs)} pictures, tilts {args.nadir})")
    print(f"Levels: {args.levels}{'  (auto gain)' if args.auto_gain else ''}  -> {total} pictures, "
          f"about {total * 19 / 1024:.1f} GB")

    i = 0
    for level in args.levels:
        folder = args.out / folder_name(level, args.auto_gain)
        folder.mkdir(parents=True, exist_ok=True)
        for png, meta in pairs:
            i += 1
            dst = folder / png.name
            if dst.exists() and (folder / meta.name).exists():
                print(f"[{i}/{total}] {folder.name}/{png.name} already done")
                continue
            img = cv2.imread(str(png), cv2.IMREAD_UNCHANGED)
            if img is None or img.ndim != 3 or img.shape[2] != 4:
                sys.exit(f"Could not read {png} as a 4-channel picture")
            rng = np.random.default_rng(zlib.crc32(f"{png.name}|{level}|{args.auto_gain}".encode()))
            out = darken(img, level, args.auto_gain, rng)
            tmp = folder / (png.stem + ".tmp.png")
            if not cv2.imwrite(str(tmp), out, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
                sys.exit(f"Could not write {tmp}")
            tmp.replace(dst)  # only a finished picture gets the real name
            shutil.copy2(meta, folder / meta.name)
            gray = cv2.cvtColor(out, cv2.COLOR_BGRA2GRAY)
            print(f"[{i}/{total}] {folder.name}/{png.name}  mean grey {gray.mean():5.1f}")
        write_checksums(folder)
        print(f"Wrote {folder / 'SHA256SUMS'}")


if __name__ == "__main__":
    main()
