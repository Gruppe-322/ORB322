"""render_random_block_set.py - block out a random 2-6 of the 8 landmarks in each picture.

For every source picture:
  1. the candidate landmarks are found from the metadata (same table and projection as test_1_main;
     a candidate is a landmark whose whole box is inside the picture)
  2. k is drawn at random between --min-blocked (2) and --max-blocked (6), but never so many that fewer
     than --keep-visible (2) candidates are left. With all 8 in view that is exactly 2-6.
     Pictures where not even --min-blocked can be covered are skipped.
  3. k random candidates are covered with cloud (or a flat grey block with --mode block)
  4. the blocked landmarks are written to the metadata
     ("requirement_test": {"occluded": [...], "visible": [...], ...}) for analyse.py

Default source: test_images/attitude_azimuth (9 tilts x 8 azimuths x 5 rolls = 360 pictures)
Default output: test_images/attitude_azimuth_blocked

Run (from anywhere):
    python render_random_block_set.py                          one random block per picture, all tilts
    python render_random_block_set.py --variants 3             three different random blocks per picture
    python render_random_block_set.py --nadir 0 10 20 --roll-every 5
                                                               fewer source pictures
    python render_random_block_set.py --mode block             flat grey blocks instead of cloud
    python render_random_block_set.py --source ../../test_images/attitude_2026-03 --out ../../test_images/attitude_2026-03_blocked
                                                               pictures from another source mosaic
Then:
    ./test_1_main --sw --csv block.csv --landmarks-csv block_lm.csv ../../test_images/attitude_azimuth_blocked
    python ../common/analyse.py --run block.csv ../../test_images/attitude_azimuth_blocked --group-by meta:requirement_test.n_blocked

Output: <out>/sim_<tag>_b<NN>.png + metadata, SHA256SUMS.
Same seed -> same blocks every time. Continues where it stopped.
"""
import argparse
import sys
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))
from testlib import (TEST_IMAGES, already_done, apply_clouds, cloud_mask,  # noqa: E402
                     landmarks_in_image, load_templates, read_meta, read_picture, source_pairs, tag_of,
                     write_checksums, write_variant)

SOURCE = TEST_IMAGES / "attitude_azimuth"
OUT = TEST_IMAGES / "attitude_azimuth_blocked"
BLOCK_GREY = 128  # flat block colour for --mode block
BLOCK_PAD = 1.1   # a little margin around the landmark box


def block_mask(boxes, shape):
    """1 inside a square around every landmark, 0 elsewhere. The square's side is the landmark box's
    diagonal, so the landmark is fully covered whatever the camera roll is."""
    h, w = shape
    mask = np.zeros((h, w), np.float32)
    for x, y, bw, bh in boxes:
        half = BLOCK_PAD * np.hypot(bw, bh) / 2
        x0, x1 = int(max(0, x - half)), int(min(w, x + half + 1))
        y0, y1 = int(max(0, y - half)), int(min(h, y + half + 1))
        mask[y0:y1, x0:x1] = 1.0
    return mask


def apply_block(img, mask):
    out = img.copy()
    covered = mask > 0
    out[covered, :3] = BLOCK_GREY
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, default=SOURCE, help=f"default {SOURCE}")
    ap.add_argument("--out", type=Path, default=OUT, help=f"default {OUT}")
    ap.add_argument("--nadir", type=float, nargs="+", help="only these tilts (default: all in the source)")
    ap.add_argument("--roll-every", type=int, default=1, help="use every n'th roll of the source set (default 1)")
    ap.add_argument("--variants", type=int, default=1, help="random blocks per source picture (default 1)")
    ap.add_argument("--min-blocked", type=int, default=2)
    ap.add_argument("--max-blocked", type=int, default=6)
    ap.add_argument("--keep-visible", type=int, default=2,
                    help="always leave at least this many candidates uncovered (default 2)")
    ap.add_argument("--mode", choices=["soft", "hard", "block"], default="soft",
                    help="soft/hard cloud, or a flat grey block")
    ap.add_argument("--opacity", type=float, default=1.0, help="cloud only: 1 = thick, lower = thin")
    ap.add_argument("--seed", type=int, default=322)
    args = ap.parse_args()
    if not 1 <= args.min_blocked <= args.max_blocked:
        ap.error("need 1 <= --min-blocked <= --max-blocked")
    if args.keep_visible < 0 or args.variants < 1 or args.roll_every < 1:
        ap.error("--keep-visible must be >= 0, --variants and --roll-every >= 1")
    out = args.out

    templates = load_templates()
    pairs = source_pairs(args.source, set(args.nadir) if args.nadir else None, args.roll_every)
    jobs, skipped = [], 0
    for png, mp in pairs:
        meta = read_meta(mp)
        cands = [l for l in landmarks_in_image(meta, templates) if l.inside]
        k_max = min(args.max_blocked, len(cands) - args.keep_visible)
        if k_max < args.min_blocked:
            print(f"skip {png.name}: {len(cands)} candidate(s), cannot block {args.min_blocked} "
                  f"and keep {args.keep_visible} visible")
            skipped += 1
            continue
        for vi in range(args.variants):
            tag = f"{tag_of(png)}_b{vi:02d}"
            rng = np.random.default_rng(zlib.crc32(f"{tag}|{args.seed}".encode()))
            k = int(rng.integers(args.min_blocked, k_max + 1))
            chosen = sorted(rng.choice(len(cands), k, replace=False))
            jobs.append((png, meta, cands, [cands[j] for j in chosen], tag))

    print(f"Source: {args.source} ({len(pairs)} pictures, {skipped} skipped) -> {out}: "
          f"{len(jobs)} pictures (about {len(jobs) * 19 / 1024:.1f} GB)")
    counts = {}
    last_png, img = None, None
    for i, (png, meta, cands, blocked, tag) in enumerate(jobs, 1):
        counts[len(blocked)] = counts.get(len(blocked), 0) + 1
        if already_done(out, tag):
            print(f"[{i}/{len(jobs)}] {tag} already done")
            continue
        if png != last_png:
            img, last_png = read_picture(png), png
        boxes = [(l.x, l.y, l.w, l.h) for l in blocked]
        if args.mode == "block":
            mask = block_mask(boxes, img.shape[:2])
            result = apply_block(img, mask)
        else:
            rng = np.random.default_rng(zlib.crc32(f"{tag}|{args.seed}|{args.mode}".encode()))
            mask = cloud_mask(boxes, rng, args.mode)
            result = apply_clouds(img, mask, rng, args.opacity)
        write_variant(out, tag, result, meta, {
            "test": "B", "set": "random_block", "mode": args.mode, "opacity": args.opacity,
            "seed": args.seed, "n_candidates": len(cands), "n_blocked": len(blocked),
            "candidates": [l.name for l in cands], "occluded": [l.name for l in blocked],
            "visible": [l.name for l in cands if l not in blocked],
            "cloud_fraction_of_picture": round(float(mask.mean()), 4),
            "expected_valid": True,
        })
        print(f"[{i}/{len(jobs)}] {tag}: blocked {', '.join(l.name for l in blocked)} "
              f"({len(blocked)}/{len(cands)} candidates, {100 * mask.mean():.1f} % of picture)")
    write_checksums(out)
    print("Blocked per picture: " + ", ".join(f"{k}: {counts[k]}" for k in sorted(counts)))
    print(f"Wrote {out / 'SHA256SUMS'}")


if __name__ == "__main__":
    main()
