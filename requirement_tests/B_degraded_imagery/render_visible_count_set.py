"""render_visible_count_set.py - pictures where EXACTLY N landmarks are left visible (N = 0..7).

For every source picture:
  1. every landmark whose box reaches into the picture is found (same table and projection as test_1_main)
  2. "candidates" are landmarks that are fully inside the picture at any roll (circle with the box's
     half-diagonal fits in the picture). Landmarks that are only partly in the picture are ALWAYS
     covered, so they can never count as half-visible.
  3. the candidates are put in one random order per source picture (fixed seed). visible_N keeps the
     first N uncovered and covers the rest. So visible_3 shows the landmarks of visible_2 plus one more:
     neighbouring folders differ by exactly one landmark.
  4. covered landmarks get thick cloud over a circle that covers the box at any roll; the boxes of the
     visible landmarks are forced cloud-free. Both are checked for every picture.
  5. the metadata gets "requirement_test": {"n_visible": N, "visible": [...], "occluded": [...], ...}

A source picture goes into visible_N only if it has at least N candidates.

Output: <out>/visible_<N>/sim_<tag>_v<N>.png + sim_metadata_<tag>_v<N>.json + SHA256SUMS

Run (from anywhere):
    python render_visible_count_set.py --dry-run      only print how many pictures each folder gets
    python render_visible_count_set.py                all folders (continues where it stopped)
    python render_visible_count_set.py --visible 0 2 4
Then, per folder:
    ./test_1_main --csv v3.csv --landmarks-csv v3_lm.csv ~/attitude_1810_visible/visible_3/
"""
import argparse
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "common"))
from testlib import (IMG_H, IMG_W, MOSAIC_GSD_M, TEST_IMAGES, already_done, apply_clouds,  # noqa: E402
                     cloud_mask, load_templates, project, read_meta, read_picture, source_pairs, tag_of,
                     write_checksums, write_variant)

SOURCE = TEST_IMAGES / "attitude_1810"
OUT = TEST_IMAGES / "attitude_1810_visible"
COVER_PAD = 1.1   # cloud core radius = COVER_PAD * half-diagonal (covers the box at any roll)
CLEAR_PAD = 1.05  # visible landmarks: no cloud within CLEAR_PAD * half-diagonal
MB_PER_PICTURE = 19.5


def landmarks_reaching_picture(meta, templates):
    """[(name, x, y, half_diagonal, candidate)] for every landmark whose box can reach into the picture."""
    cam = meta["camera"]
    pitch_m = cam["pixel_pitch_um"] * 1e-6
    focal_m = cam["focal_length_mm"] * 1e-3
    out = []
    for t in templates:
        p = project(meta, t.lat, t.lon)
        if p is None:
            continue
        x, y, dist = p
        scale = MOSAIC_GSD_M / (dist * pitch_m / focal_m)  # template px -> picture px
        r = np.hypot(t.w * scale, t.h * scale) / 2
        if x + r < 0 or x - r > IMG_W - 1 or y + r < 0 or y - r > IMG_H - 1:
            continue  # nothing of it in the picture
        candidate = r <= x <= IMG_W - 1 - r and r <= y <= IMG_H - 1 - r
        out.append((t.name, float(x), float(y), float(r), candidate))
    return out


def disc(shape, x, y, r):
    """Bool mask of a filled circle."""
    h, w = shape
    y0, y1 = max(0, int(y - r) - 1), min(h, int(y + r) + 2)
    x0, x1 = max(0, int(x - r) - 1), min(w, int(x + r) + 2)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    m = np.zeros(shape, bool)
    m[y0:y1, x0:x1] = (xx - x) ** 2 + (yy - y) ** 2 <= r * r
    return m


def plan(source, templates, seed):
    """[(png, meta, lms, order)] with order = candidate names in their fixed random order."""
    jobs = []
    for png, mp in source_pairs(source):
        meta = read_meta(mp)
        lms = landmarks_reaching_picture(meta, templates)
        cands = [l[0] for l in lms if l[4]]
        rng = np.random.default_rng(zlib.crc32(f"{tag_of(png)}|{seed}".encode()))
        order = [cands[i] for i in rng.permutation(len(cands))]
        jobs.append((png, meta, lms, order))
    return jobs


def render_one(png, meta, lms, order, visible_counts, out, seed):
    """Write every visible_N variant of one source picture. Returns a list of log lines."""
    log = []
    img = None
    for n in visible_counts:
        if n > len(order):
            continue
        tag = f"{tag_of(png)}_v{n}"
        folder = out / f"visible_{n}"
        if already_done(folder, tag):
            continue
        if img is None:
            img = read_picture(png)
        visible = set(order[:n])
        cover = [l for l in lms if l[0] not in visible]
        keep = [l for l in lms if l[0] in visible]
        for c in cover:  # a covered and a visible landmark must not overlap
            for k in keep:
                if np.hypot(c[1] - k[1], c[2] - k[2]) < COVER_PAD * c[3] + CLEAR_PAD * k[3]:
                    raise SystemExit(f"{tag}: {c[0]} (covered) overlaps {k[0]} (visible)")
        rng = np.random.default_rng(zlib.crc32(f"{tag}|{seed}|soft".encode()))
        blobs = [(x, y, 2 * r, 2 * r) for _, x, y, r, _ in cover]
        mask = cloud_mask(blobs, rng, "soft", pad=COVER_PAD) if blobs else np.zeros((IMG_H, IMG_W), np.float32)
        for _, x, y, r, _ in cover:  # the mask is built at 1/8 size: make the box itself solid
            mask[disc(mask.shape, x, y, r)] = 1.0
        for _, x, y, r, _ in keep:
            mask[disc(mask.shape, x, y, CLEAR_PAD * r)] = 0.0
        for name, x, y, r, _ in cover:  # check: every covered box is under full cloud
            low = float(mask[disc(mask.shape, x, y, r)].min())
            if low < 0.999:
                raise SystemExit(f"{tag}: {name} only covered to {low:.3f}")
        result = apply_clouds(img, mask, rng, 1.0) if blobs else img
        for name, x, y, r, _ in keep:  # check: every visible box is untouched
            d = disc(mask.shape, x, y, r)
            if not np.array_equal(result[d], img[d]):
                raise SystemExit(f"{tag}: visible landmark {name} was changed")
        write_variant(folder, tag, result, meta, {
            "test": "B", "set": "visible_count", "mode": "soft", "opacity": 1.0, "seed": seed,
            "n_visible": n,
            "visible": [l[0] for l in keep],
            "occluded": [l[0] for l in cover if l[4]],
            "partly_in_picture_covered": [l[0] for l in cover if not l[4]],
            "candidates": [l[0] for l in lms if l[4]],
            "cloud_fraction_of_picture": round(float(mask.mean()), 4),
            "expected_valid": n >= 2,
        })
        log.append(f"{tag}: visible {', '.join(l[0] for l in keep) or '-'}")
    return log


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, default=SOURCE, help=f"default {SOURCE}")
    ap.add_argument("--out", type=Path, default=OUT, help=f"default {OUT}")
    ap.add_argument("--visible", type=int, nargs="+", default=list(range(8)), help="default 0 1 ... 7")
    ap.add_argument("--seed", type=int, default=322)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--limit", type=int, help="only the first N source pictures (for testing)")
    ap.add_argument("--dry-run", action="store_true", help="only print the plan")
    args = ap.parse_args()
    counts = sorted(set(args.visible))
    if counts[0] < 0:
        ap.error("--visible must be >= 0")

    jobs = plan(args.source, load_templates(), args.seed)
    if args.limit:
        jobs = jobs[:args.limit]
    per = {n: sum(1 for j in jobs if len(j[3]) >= n) for n in counts}
    total = sum(per.values())
    print(f"Source: {args.source} ({len(jobs)} pictures) -> {args.out}")
    print("Candidates per picture: " + ", ".join(
        f"{c}: {sum(1 for j in jobs if len(j[3]) == c)}" for c in sorted({len(j[3]) for j in jobs})))
    for n in counts:
        print(f"  visible_{n}: {per[n]} pictures")
    print(f"Total {total} pictures, about {total * MB_PER_PICTURE / 1024:.1f} GB")
    if args.dry_run:
        return

    t0, done = time.time(), 0
    with ProcessPoolExecutor(args.workers) as ex:
        futs = [ex.submit(render_one, png, meta, lms, order, counts, args.out, args.seed)
                for png, meta, lms, order in jobs]
        for f in as_completed(futs):
            for line in f.result():
                print(line, flush=True)
            done += 1
            el = time.time() - t0
            print(f"[{done}/{len(jobs)} source pictures, {el / 60:.1f} min, "
                  f"~{el / done * (len(jobs) - done) / 60:.0f} min left]", flush=True)
    for n in counts:
        folder = args.out / f"visible_{n}"
        if folder.exists():
            write_checksums(folder)
    print("Done. Wrote SHA256SUMS in every folder.")


if __name__ == "__main__":
    main()
