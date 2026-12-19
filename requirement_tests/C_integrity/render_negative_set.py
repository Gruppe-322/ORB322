"""render_negative_set.py - Test C (I2): pictures where the system must NOT output an attitude.

I2: the system must say so when there are not enough valid landmarks, instead of outputting an
attitude that looks valid. Every variant below is made from a normal picture (so the metadata pose is
known), and gets "expected_valid" in its metadata. analyse.py counts a "false valid" when test_1_main
gives ok=1 on an expected_valid=false picture, or ok=1 with more than 5 degrees error on any picture.

  variant         expected_valid  what it is
  black           false   all black (camera covered / eclipse without light)
  noise           false   pure sensor noise (FAST finds many corners -> random matches)
  sea             false   flat dark water with noise (no land in view)
  overcast        false   the whole picture under cloud
  shuffled        false   the picture cut in 512 px tiles and shuffled: real landmark texture,
                          wrong positions -> tests whether wrong matches are rejected
  mirrored        false   picture flipped left-right (landmarks mirrored, geometry wrong)
  one_landmark    false   everything under cloud except ONE landmark (F4: one is not enough)
  close_pair      true    everything under cloud except the two landmarks closest together in the picture
                          (weakest geometry with 2 landmarks; F4 "non-collinear"). Scored on the 5 deg
                          limit: a wrong attitude here is a false valid too.

Run (from anywhere):
    python render_negative_set.py                     all variants, tilts 0/15, 4 rolls each
    python render_negative_set.py --variants shuffled mirrored
Then:
    ./test_1_main --sw --csv negative.csv --landmarks-csv negative_lm.csv ../../test_images/req_C_negative
    python ../common/analyse.py --run negative.csv ../../test_images/req_C_negative \
        --group-by meta:requirement_test.variant --list-false-valid
Requirement: false_valid = 0 in every row.
"""
import argparse
import itertools
import math
import sys
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))
from testlib import (DEFAULT_SOURCE, IMG_H, IMG_W, TEST_IMAGES, already_done, apply_clouds, cloud_mask,  # noqa: E402
                     from_linear, landmarks_in_image, load_templates, read_meta, read_picture, source_pairs,
                     tag_of, write_checksums, write_variant)

OUT = TEST_IMAGES / "req_C_negative"
VARIANTS = ["black", "noise", "sea", "overcast", "shuffled", "mirrored", "one_landmark", "close_pair"]
EXPECTED_VALID = {v: False for v in VARIANTS} | {"close_pair": True}
TILE = 512


def sensor_noise(lin, rng, full_well=8000.0, read_noise=3.0):
    e = rng.poisson(np.clip(lin, 0, 1) * full_well).astype(np.float32)
    e += rng.normal(0.0, read_noise, e.shape).astype(np.float32)
    return np.clip(e / full_well, 0.0, 1.0)


def make(variant, img, meta, lms, rng):
    """Returns (picture, extra metadata) or (None, reason) if the variant does not fit this picture."""
    extra = {}
    if variant == "black":
        out = img.copy()
        out[:, :, :3] = 0
    elif variant == "noise":
        out = img.copy()
        out[:, :, :3] = np.clip(rng.normal(128, 40, (IMG_H, IMG_W, 3)), 0, 255).astype(np.uint8)
    elif variant == "sea":
        sea = np.empty((IMG_H, IMG_W, 3), np.float32)
        sea[:] = np.array([0.035, 0.025, 0.012], np.float32)  # BGR, linear light: dark blue-green water
        out = from_linear(sensor_noise(sea, rng), img)
    elif variant == "overcast":
        out = apply_clouds(img, np.ones((IMG_H, IMG_W), np.float32), rng, 1.0)
    elif variant == "shuffled":
        out = img.copy()
        tiles = [(y, x) for y in range(0, IMG_H - TILE + 1, TILE) for x in range(0, IMG_W - TILE + 1, TILE)]
        order = rng.permutation(len(tiles))
        for (dy, dx), k in zip(tiles, order):
            sy, sx = tiles[k]
            out[dy:dy + TILE, dx:dx + TILE] = img[sy:sy + TILE, sx:sx + TILE]
    elif variant == "mirrored":
        out = img[:, ::-1].copy()
    elif variant == "one_landmark":
        cands = [l for l in lms if l.inside]
        if not cands:
            return None, "no candidate landmark"
        keep = cands[int(rng.integers(len(cands)))]
        mask = cloud_mask([(keep.x, keep.y, keep.w, keep.h)], rng, "soft", invert=True)
        out = apply_clouds(img, mask, rng, 1.0)
        extra = {"visible": [keep.name], "occluded": [l.name for l in lms if l is not keep]}
    elif variant == "close_pair":
        cands = [l for l in lms if l.inside]
        if len(cands) < 2:
            return None, "fewer than 2 candidate landmarks"
        a, b = min(itertools.combinations(cands, 2), key=lambda p: math.hypot(p[0].x - p[1].x, p[0].y - p[1].y))
        mask = cloud_mask([(a.x, a.y, a.w, a.h), (b.x, b.y, b.w, b.h)], rng, "soft", invert=True)
        out = apply_clouds(img, mask, rng, 1.0)
        f_px = meta["camera"]["focal_length_px"]
        sep_deg = math.degrees(math.atan(math.hypot(a.x - b.x, a.y - b.y) / f_px))
        extra = {"visible": [a.name, b.name], "occluded": [l.name for l in lms if l not in (a, b)],
                 "pair_separation_px": round(math.hypot(a.x - b.x, a.y - b.y), 1),
                 "pair_separation_deg_approx": round(sep_deg, 3)}
    else:
        raise ValueError(variant)
    return out, extra


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--nadir", type=float, nargs="+", default=[0, 15])
    ap.add_argument("--roll-every", type=int, default=5)
    ap.add_argument("--variants", nargs="+", choices=VARIANTS, default=VARIANTS)
    ap.add_argument("--seed", type=int, default=322)
    args = ap.parse_args()

    templates = load_templates()
    pairs = source_pairs(args.source, set(args.nadir), args.roll_every)
    total = len(pairs) * len(args.variants)
    print(f"Source: {args.source} ({len(pairs)} pictures) -> {args.out}: up to {total} pictures")
    i = 0
    for png, mp in pairs:
        meta = read_meta(mp)
        lms = landmarks_in_image(meta, templates)
        img = None
        for v in args.variants:
            i += 1
            tag = f"{tag_of(png)}_{v}"
            if already_done(args.out, tag):
                print(f"[{i}/{total}] {tag} already done")
                continue
            if img is None:
                img = read_picture(png)
            rng = np.random.default_rng(zlib.crc32(f"{tag}|{args.seed}".encode()))
            out, extra = make(v, img, meta, lms, rng)
            if out is None:
                print(f"[{i}/{total}] {tag} skipped: {extra}")
                continue
            write_variant(args.out, tag, out, meta,
                          {"test": "C", "set": "negative", "variant": v, "expected_valid": EXPECTED_VALID[v], **extra})
            print(f"[{i}/{total}] {tag}")
    write_checksums(args.out)
    print(f"Wrote {args.out / 'SHA256SUMS'}")


if __name__ == "__main__":
    main()
