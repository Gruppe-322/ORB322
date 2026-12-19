"""testlib.py - shared helpers for the requirement tests.

- Reads the landmark table (name, size, lat/lon) straight out of sw/rBRIEF/test_1_main.cpp, so the
  Python tests always use the same landmarks as the C++ test program.
- Projects a landmark into a rendered picture with the same pinhole model as project_truth() in
  test_1_main.cpp.
- Finds sim_<tag>.png + sim_metadata_<tag>.json pairs, writes pictures safely and writes SHA256SUMS
  (same format as render_attitude_set.py, so `sha256sum -c SHA256SUMS` works on the board).
- Makes cloud masks (used by the cloud set in B and the negative set in C).

Every generated picture gets an extra "requirement_test" block in its metadata. test_1_main ignores it;
common/analyse.py uses it to group and score the results.
"""
import hashlib
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
TEST_1_MAIN = ROOT / "sw" / "rBRIEF" / "test_1_main.cpp"
TEST_IMAGES = ROOT / "test_images"
DEFAULT_SOURCE = TEST_IMAGES / "attitude_20rolls"
IMG_W, IMG_H = 4056, 3040
MOSAIC_GSD_M = 34.1  # the templates were cut from the mosaic at this ground resolution

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


# ----------------------------------------------------------------------------------------------
# Landmarks
# ----------------------------------------------------------------------------------------------
@dataclass
class Template:
    name: str
    w: int
    h: int
    lat: float
    lon: float


_TEMPLATE_RE = re.compile(
    r'\{\s*"([^"]+)"\s*,\s*"[^"]+\.mem"\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*([-+\d.eE]+)\s*,\s*([-+\d.eE]+)\s*\}')


def load_templates(src: Path = TEST_1_MAIN):
    text = src.read_text(encoding="utf-8", errors="replace")
    block = text[text.index("TEMPLATES[N_TEMPLATES]"):]
    block = block[:block.index("};")]
    out = [Template(m[1], int(m[2]), int(m[3]), float(m[4]), float(m[5])) for m in _TEMPLATE_RE.finditer(block)]
    if not out:
        raise RuntimeError(f"Found no TEMPLATES table in {src}")
    return out


def latlon_to_ecef(lat_deg, lon_deg, h=0.0):
    phi, lam = math.radians(lat_deg), math.radians(lon_deg)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(phi) ** 2)
    return np.array([(n + h) * math.cos(phi) * math.cos(lam),
                     (n + h) * math.cos(phi) * math.sin(lam),
                     (n * (1.0 - WGS84_E2) + h) * math.sin(phi)])


@dataclass
class LandmarkInImage:
    name: str
    x: float          # pixel position of the centre
    y: float
    w: float          # template box size in this picture [px] (scaled with the distance)
    h: float
    inside: bool      # whole template box is inside the picture (a "candidate landmark")


def camera_of(meta):
    return meta["camera"]


def project(meta, lat, lon):
    """(x, y, distance_m) of a ground point, or None if behind the camera. Same model as project_truth()."""
    cam = camera_of(meta)
    p_sat = np.array(cam["camera_center_ecef_m"])
    right = np.array(cam["camera_right_ecef"]); right /= np.linalg.norm(right)
    down = -np.array(cam["camera_up_ecef"]); down /= np.linalg.norm(down)
    fwd = np.array(cam["camera_forward_ecef"]); fwd /= np.linalg.norm(fwd)
    v = latlon_to_ecef(lat, lon) - p_sat
    c = np.array([v @ right, v @ down, v @ fwd])
    if c[2] <= 0:
        return None
    f_px = cam["focal_length_mm"] / (cam["pixel_pitch_um"] / 1000.0)
    return (cam["principal_x_px"] + f_px * c[0] / c[2], cam["principal_y_px"] + f_px * c[1] / c[2],
            float(np.linalg.norm(v)))


def landmarks_in_image(meta, templates=None):
    """Every landmark whose centre lands in the picture, with its box size in picture pixels."""
    templates = templates or load_templates()
    cam = camera_of(meta)
    pitch_m = cam["pixel_pitch_um"] * 1e-6
    focal_m = cam["focal_length_mm"] * 1e-3
    out = []
    for t in templates:
        p = project(meta, t.lat, t.lon)
        if p is None:
            continue
        x, y, dist = p
        if not (0 <= x <= IMG_W - 1 and 0 <= y <= IMG_H - 1):
            continue
        scale = MOSAIC_GSD_M / (dist * pitch_m / focal_m)  # template px -> picture px
        w, h = t.w * scale, t.h * scale
        inside = w / 2 <= x <= IMG_W - 1 - w / 2 and h / 2 <= y <= IMG_H - 1 - h / 2
        out.append(LandmarkInImage(t.name, x, y, w, h, inside))
    return out


# ----------------------------------------------------------------------------------------------
# Files
# ----------------------------------------------------------------------------------------------
def tag_of(png: Path) -> str:
    return png.stem[len("sim_"):]


def meta_path(png: Path) -> Path:
    return png.parent / f"sim_metadata_{tag_of(png)}.json"


def nadir_of_tag(tag: str) -> float:
    m = re.search(r"nadir([-\d.]+)", tag)
    return float(m[1]) if m else float("nan")


def roll_of_tag(tag: str) -> float:
    m = re.search(r"roll([-\d.]+)", tag)
    return float(m[1]) if m else float("nan")


def source_pairs(folder: Path, nadirs=None, roll_every=1):
    """(png, metadata) pairs from a rendered set. nadirs: keep only these tilts.
    roll_every: keep every n'th roll per tilt (20 rolls, roll_every 5 -> 4 rolls 90 degrees apart)."""
    pngs = sorted(folder.glob("sim_*.png"), key=lambda p: (nadir_of_tag(tag_of(p)), roll_of_tag(tag_of(p)), p.name))
    if nadirs is not None:
        pngs = [p for p in pngs if nadir_of_tag(tag_of(p)) in nadirs]
    if roll_every > 1:
        by_nadir = {}
        for p in pngs:
            by_nadir.setdefault(nadir_of_tag(tag_of(p)), []).append(p)
        pngs = [p for group in by_nadir.values() for p in group[::roll_every]]
    pairs = [(p, meta_path(p)) for p in pngs]
    missing = [m.name for _, m in pairs if not m.exists()]
    if missing:
        raise SystemExit(f"Missing metadata in {folder}: {', '.join(missing[:5])}")
    if not pairs:
        raise SystemExit(f"No sim_*.png (tilt {nadirs}) in {folder}")
    return pairs


def read_meta(path: Path):
    return json.loads(Path(path).read_text())


def write_variant(folder: Path, tag: str, img, meta, test_info: dict):
    """Write sim_<tag>.png + sim_metadata_<tag>.json. The picture is written to a temp name first,
    so a stopped run never leaves a half-written picture with the real name."""
    folder.mkdir(parents=True, exist_ok=True)
    png = folder / f"sim_{tag}.png"
    tmp = folder / f"sim_{tag}.tmp.png"
    if not cv2.imwrite(str(tmp), img, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise SystemExit(f"Could not write {tmp}")
    tmp.replace(png)
    meta = dict(meta)
    meta["pose_tag"] = tag
    meta["requirement_test"] = test_info
    (folder / f"sim_metadata_{tag}.json").write_text(json.dumps(meta, indent=2))
    return png


def already_done(folder: Path, tag: str) -> bool:
    return (folder / f"sim_{tag}.png").exists() and (folder / f"sim_metadata_{tag}.json").exists()


def read_picture(png: Path):
    img = cv2.imread(str(png), cv2.IMREAD_UNCHANGED)
    if img is None or img.shape[0] != IMG_H or img.shape[1] != IMG_W:
        raise SystemExit(f"Could not read {png} as a {IMG_W}x{IMG_H} picture")
    return img


def write_checksums(folder: Path):
    lines = []
    for p in sorted(list(folder.glob("sim_*.png")) + list(folder.glob("sim_metadata_*.json"))):
        h = hashlib.sha256()
        with open(p, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        lines.append(f"{h.hexdigest()}  {p.name}\n")
    (folder / "SHA256SUMS").write_text("".join(lines), newline="\n")


# ----------------------------------------------------------------------------------------------
# Light: work in linear light so blur / clouds mix like real light, not like gamma-coded numbers
# ----------------------------------------------------------------------------------------------
GAMMA = 2.2


def to_linear(img):
    return np.power(img[:, :, :3].astype(np.float32) / 255.0, GAMMA)


def from_linear(lin, like):
    out = like.copy()
    out[:, :, :3] = np.clip(np.power(np.clip(lin, 0.0, 1.0), 1.0 / GAMMA) * 255.0 + 0.5, 0, 255).astype(np.uint8)
    return out


# ----------------------------------------------------------------------------------------------
# Clouds
# ----------------------------------------------------------------------------------------------
def fractal_noise(h, w, rng, octaves=5, base_cells=4):
    """Smooth 0..1 noise (sum of upscaled random grids)."""
    acc = np.zeros((h, w), np.float32)
    amp, total = 1.0, 0.0
    for o in range(octaves):
        cells = base_cells * 2 ** o
        grid = rng.random((cells + 1, int(cells * w / h) + 1)).astype(np.float32)
        acc += amp * cv2.resize(grid, (w, h), interpolation=cv2.INTER_CUBIC)
        total += amp
        amp *= 0.5
    acc /= total
    return (acc - acc.min()) / max(1e-6, acc.max() - acc.min())


def cloud_mask(blobs, rng, mode="soft", invert=False, pad=1.5):
    """Cloud cover 0..1 for the whole picture.
    blobs: list of (x, y, w, h) boxes that must be fully covered (or, with invert, fully kept clear).
    mode 'hard': sharp ellipses. 'soft': ellipses with ragged, noisy edges (the box itself is always
    fully covered). pad: ellipse half-axes = pad * half box size (1.5 covers the box corners)."""
    s = 8  # build at 1/8 size, then scale up (fast, and clouds are smooth anyway)
    h, w = IMG_H // s, IMG_W // s
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    noise = fractal_noise(h, w, rng) if mode == "soft" else None
    m = np.zeros((h, w), np.float32)
    for (x, y, bw, bh) in blobs:
        rx, ry = pad * bw / 2 / s, pad * bh / 2 / s
        d = ((xx - x / s) / rx) ** 2 + ((yy - y / s) / ry) ** 2
        if mode == "hard":
            m = np.maximum(m, (d <= 1.0).astype(np.float32))
        else:
            edge = 1.0 + 1.2 * noise  # ragged outer edge between d = 1 and d = 2.2
            core = np.clip((edge - d) / np.maximum(edge - 1.0, 1e-3), 0.0, 1.0)
            m = np.maximum(m, core)
    if invert:
        m = 1.0 - m
        if mode == "soft":  # make the overcast part look like cloud, not like a flat sheet
            m *= 0.85 + 0.15 * noise
            for (x, y, bw, bh) in blobs:  # keep the kept landmarks fully clear
                d = ((xx - x / s) / (pad * bw / 2 / s)) ** 2 + ((yy - y / s) / (pad * bh / 2 / s)) ** 2
                m[d <= 1.0] = 0.0
    return cv2.resize(m, (IMG_W, IMG_H), interpolation=cv2.INTER_LINEAR)


def apply_clouds(img, mask, rng, opacity=1.0, brightness=0.9):
    """Lay white cloud over the picture in linear light. mask 0..1, opacity 1 = thick cloud."""
    lin = to_linear(img)
    tex = cv2.resize(fractal_noise(IMG_H // 8, IMG_W // 8, rng), (IMG_W, IMG_H), interpolation=cv2.INTER_LINEAR)
    cloud = (brightness * (0.85 + 0.15 * tex))[:, :, None]
    a = (opacity * mask)[:, :, None]
    return from_linear(lin * (1.0 - a) + cloud * a, img)
