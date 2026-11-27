"""Build a georeferenced RGB mosaic from all Copernicus tile folders.

The output always covers the complete union of selected source bounds at the
requested GSD. Cropping is a separate operation in Stage 3.

Supported inputs:
- Georeferenced 3-band RGB GeoTIFF/JP2 files (band order assumed RGB unless
  metadata descriptions identify RGB or Sentinel-2 B04/B03/B02).
- Sentinel-2 SAFE-style single-band B02/B03/B04 files, including R10m/R20m
  folders and filenames such as *_B04_10m.jp2. Bands are assembled as RGB.

Visual SAFE mode uses one native-resolution TCI_10m image per SAFE product.
Analytical SAFE mode uses only complete B04/B03/B02 spectral triplets. QI_DATA
masks, MSK rasters, PVI previews and lower-resolution TCI duplicates are
excluded before source classification. The full-extent output dimensions are
calculated from the union of selected source bounds at the requested GSD.
"""


import argparse
from collections import defaultdict
import math
import re
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np
import rasterio
from rasterio.crs import CRS
from rasterio.enums import ColorInterp, Resampling
from rasterio.transform import from_origin
from rasterio.windows import Window, from_bounds as window_from_bounds, transform as window_transform
from rasterio.warp import reproject, transform_bounds

from config import (
    COPERNICUS_TILES_DIR,
    MOSAIC_GSD_M,
    MOSAIC_MODE,
    MOSAIC_OUTPUT,
    MOSAIC_PNG_OUTPUT,
    MOSAIC_OVERLAP_POLICY,
    MOSAIC_RESAMPLING,
    MOSAIC_TARGET_CRS,
    VISUAL_STRETCH_LOWER_PERCENTILE,
    VISUAL_STRETCH_UPPER_PERCENTILE,
    VISUAL_STRETCH_SAMPLE_PIXELS,
    ANALYTICAL_UINT8_SCALE,
    ANALYTICAL_FLOAT_SCALE,
    ANALYTICAL_FLOAT_OFFSET,
    EXCLUDED_PRODUCT_FOLDERS,
)

RASTER_EXTENSIONS = {".tif", ".tiff", ".jp2", ".j2k", ".vrt"}
SENTINEL_BAND_RE = re.compile(
    r"^(?P<prefix>.+)_(?P<band>B02|B03|B04)_(?P<resolution>10|20|60)m$",
    re.IGNORECASE,
)
TCI_10M_RE = re.compile(r"^.+_TCI_10m$", re.IGNORECASE)
RESOLUTION_SUFFIX_RE = re.compile(r"_(?:10|20|60)m$", re.IGNORECASE)
RESOLUTION_FOLDER_RE = re.compile(r"^R(?:10|20|60)m$", re.IGNORECASE)


@dataclass(frozen=True)
class RGBSource:
    """One RGB source: either one multiband raster or three Sentinel band rasters."""

    paths: tuple[Path, ...]
    indexes: tuple[int, ...]
    label: str
    kind: str
    # "spectral" means bands have an explicit Sentinel B02/B03/B04 identity.
    # "visual" means an already-rendered RGB image or an unlabelled RGB raster.
    radiometry: str


@dataclass(frozen=True)
class SourceProfile:
    dtype: np.dtype
    radiometry: str


@dataclass(frozen=True)
class ProcessingPlan:
    mode: str
    output_dtype: np.dtype
    # Keyed by (radiometry, input dtype); each value contains R/G/B limits.
    stretch_limits: dict[tuple[str, str], tuple[tuple[float, float], ...]]


@dataclass(frozen=True)
class MosaicResult:
    path: Path
    width: int
    height: int
    gsd_m: float
    crs: str
    center_x: float
    center_y: float
    coverage_fraction: float
    source_count: int


def _raster_files(root: Path) -> list[Path]:
    return sorted(
        p for p in root.rglob("*")
        if p.is_file() and p.suffix.lower() in RASTER_EXTENSIONS
    )

def _is_excluded_product(path: Path, root: Path) -> bool:
    """Check whether a raster belongs to an excluded product folder."""

    excluded = {
        name.strip().casefold()
        for name in EXCLUDED_PRODUCT_FOLDERS
        if name.strip()
    }

    if not excluded:
        return False

    relative = path.relative_to(root)

    # Examine directory names, not the raster filename.
    return any(
        part.casefold() in excluded
        for part in relative.parts[:-1]
    )

def _band_index_from_description(descriptions: Sequence[str | None], wanted: str) -> int | None:
    wanted = wanted.upper()
    for index, description in enumerate(descriptions, start=1):
        if not description:
            continue
        text = description.strip().upper()
        if wanted == "B04" and (text == "B04" or "B04" in text or text == "RED"):
            return index
        if wanted == "B03" and (text == "B03" or "B03" in text or text == "GREEN"):
            return index
        if wanted == "B02" and (text == "B02" or "B02" in text or text == "BLUE"):
            return index
    return None


def _rgb_indexes(dataset: rasterio.io.DatasetReader) -> tuple[int, int, int] | None:
    """Return band indexes in RGB order, without guessing on large multispectral files."""
    if dataset.count < 3:
        return None
    descriptions = dataset.descriptions or tuple(None for _ in range(dataset.count))
    red = _band_index_from_description(descriptions, "B04")
    green = _band_index_from_description(descriptions, "B03")
    blue = _band_index_from_description(descriptions, "B02")
    if red and green and blue:
        return red, green, blue

    # Also respect standard named RGB descriptions when the dataset is already
    # a rendered three/four-band RGB image.
    lowered = [(d or "").strip().lower() for d in descriptions]
    named = {}
    for i, desc in enumerate(lowered, start=1):
        if desc in {"red", "r"}:
            named["r"] = i
        elif desc in {"green", "g"}:
            named["g"] = i
        elif desc in {"blue", "b"}:
            named["b"] = i
    if len(named) == 3:
        return named["r"], named["g"], named["b"]

    if dataset.count in (3, 4):
        # Copernicus Browser visualized RGB exports are commonly 3-band RGB;
        # a fourth band is typically alpha. For a 4-band export use first 3.
        return 1, 2, 3
    return None


def _rgb_radiometry(dataset: rasterio.io.DatasetReader, indexes: Sequence[int]) -> str:
    """Classify a precomposed RGB raster conservatively.

    Only explicit B02/B03/B04 band descriptions count as analytical spectral
    data. Generic RGB descriptions and unnamed 3/4-band exports are treated as
    rendered/display imagery, because their radiometric meaning is unknown.
    """
    descriptions = dataset.descriptions or tuple(None for _ in range(dataset.count))
    selected = [((descriptions[index - 1] or "").strip().upper()) for index in indexes]
    required = ("B04", "B03", "B02")
    if all(wanted in description for description, wanted in zip(selected, required)):
        return "spectral"
    return "visual"


def _normalised_group_parent(path: Path) -> Path:
    if RESOLUTION_FOLDER_RE.match(path.parent.name):
        return path.parent.parent
    return path.parent


def _estimate_pixel_size_metres(dataset: rasterio.io.DatasetReader) -> float:
    """Approximate native pixel size in metres for choosing R10m over R20m."""
    rx, ry = abs(dataset.res[0]), abs(dataset.res[1])
    if dataset.crs and dataset.crs.is_projected:
        factor = dataset.crs.linear_units_factor[1]
        return min(rx, ry) * factor
    if dataset.crs and dataset.crs.is_geographic:
        latitude = (dataset.bounds.top + dataset.bounds.bottom) / 2.0
        x_m = rx * 111_320.0 * max(0.01, math.cos(math.radians(latitude)))
        y_m = ry * 110_574.0
        return min(x_m, y_m)
    return min(rx, ry)


def _safe_product_root(path: Path) -> Path | None:
    """Return the enclosing .SAFE directory, if this raster belongs to one."""
    for parent in path.parents:
        if parent.name.upper().endswith(".SAFE"):
            return parent
    return None


def _is_quality_or_preview(path: Path) -> bool:
    """Reject quality masks and preview products before interpreting filenames."""
    parts = {part.upper() for part in path.parts}
    stem = path.stem.upper()
    return (
        "QI_DATA" in parts
        or stem.startswith("MSK_")
        or "_PVI" in stem
        or stem.endswith("_PVI")
    )


def discover_rgb_sources(
    root: Path, *, mode: str = "auto"
) -> tuple[list[RGBSource], list[str]]:
    """Discover only valid Sentinel RGB imagery for the requested processing mode.

    SAFE visual mode prefers exactly one rendered ``TCI_10m`` image per SAFE
    product. It deliberately ignores TCI_20m/TCI_60m, QI_DATA masks and PVI
    previews. If no SAFE TCI imagery exists, generic RGB rasters are preferred;
    complete B04/B03/B02 triplets are a final visual fallback.

    Analytical mode selects only complete B04/B03/B02 triplets from IMG_DATA
    (or exact, resolution-suffixed standalone band filenames). Rendered TCI,
    quality masks and previews are never considered analytical sources.

    Auto mode returns both eligible rendered and spectral candidates so the
    downstream radiometry validator can refuse an unsafe mixture.
    """
    root = Path(root)
    if mode not in {"auto", "visual", "analytical"}:
        raise ValueError("Discovery mode must be 'auto', 'visual', or 'analytical'.")
    if not root.is_dir():
        raise FileNotFoundError(f"Copernicus tile directory does not exist: {root}")

    files = _raster_files(root)

    # Remove files belonging to manually excluded product folders.
    original_count = len(files)

    files = [
        path for path in files
        if not _is_excluded_product(path, root)
    ]

    excluded_count = original_count - len(files)

    if excluded_count:
        print(
            f"Excluded {excluded_count} raster file(s) "
            f"from manually excluded product folders."
        )

    if not files:
        raise ValueError(
            f"No supported georeferenced rasters found under {root}. "
            f"Supported extensions: {', '.join(sorted(RASTER_EXTENSIONS))}. "
            "Unzip Copernicus Browser downloads first."
        )

    band_groups: dict[tuple[str, str, str], dict[str, Path]] = {}
    group_resolution: dict[tuple[str, str, str], float] = {}
    safe_tci: list[RGBSource] = []
    generic_rgb: list[RGBSource] = []
    warnings: list[str] = []
    ignored_quality = 0
    ignored_lower_resolution_tci = 0
    ignored_other_safe_rasters = 0

    for path in files:
        if _is_quality_or_preview(path):
            ignored_quality += 1
            continue

        safe_root = _safe_product_root(path)
        parts_upper = {part.upper() for part in path.parts}
        in_img_data = "IMG_DATA" in parts_upper
        is_safe_product = safe_root is not None

        try:
            with rasterio.open(path) as ds:
                if ds.crs is None:
                    warnings.append(f"Skipped raster without CRS: {path}")
                    continue

                stem_upper = path.stem.upper()
                parent_resolution = path.parent.name.upper()

                if is_safe_product:
                    # SAFE content outside IMG_DATA is not imagery for this
                    # RGB workflow. In particular, QI_DATA is excluded above.
                    if not in_img_data:
                        ignored_other_safe_rasters += 1
                        continue

                    # Rendered natural-colour browse image: use only native
                    # 10 m TCI, not duplicate 20 m/60 m resampled products.
                    if TCI_10M_RE.match(path.stem) and parent_resolution == "R10M":
                        indexes = _rgb_indexes(ds)
                        if indexes is None:
                            warnings.append(f"Skipped TCI raster without RGB bands: {path}")
                            continue
                        safe_tci.append(
                            RGBSource(
                                (path,), indexes, f"Sentinel-2 TCI {safe_root.name}",
                                "sentinel-tci", "visual",
                            )
                        )
                        continue

                    if "_TCI_" in stem_upper:
                        ignored_lower_resolution_tci += 1
                        continue

                    # Only exact spectral band filenames in IMG_DATA are
                    # eligible; names such as MSK_DETFOO_B04 cannot match.
                    match = SENTINEL_BAND_RE.fullmatch(path.stem)
                    if match:
                        resolution = match.group("resolution")
                        expected_folder = f"R{resolution}M"
                        if parent_resolution != expected_folder:
                            warnings.append(
                                f"Skipped band with folder/name resolution mismatch: {path}"
                            )
                            continue
                        prefix = match.group("prefix")
                        band_name = match.group("band").upper()
                        suffix = f"_{resolution}m"
                        parent = _normalised_group_parent(path)
                        key = (str(parent), prefix, suffix)
                        band_groups.setdefault(key, {})[band_name] = path
                        pixel_size = _estimate_pixel_size_metres(ds)
                        group_resolution[key] = min(
                            group_resolution.get(key, float("inf")), pixel_size
                        )
                        continue

                    ignored_other_safe_rasters += 1
                    continue

                # Outside SAFE products, permit explicit B02/B03/B04 triplets
                # and generic three/four-band RGB rasters. Quality/preview
                # patterns were already rejected above.
                match = SENTINEL_BAND_RE.fullmatch(path.stem)
                if match:
                    resolution = match.group("resolution")
                    prefix = match.group("prefix")
                    band_name = match.group("band").upper()
                    suffix = f"_{resolution}m"
                    parent = _normalised_group_parent(path)
                    key = (str(parent), prefix, suffix)
                    band_groups.setdefault(key, {})[band_name] = path
                    pixel_size = _estimate_pixel_size_metres(ds)
                    group_resolution[key] = min(
                        group_resolution.get(key, float("inf")), pixel_size
                    )
                    continue

                indexes = _rgb_indexes(ds)
                if indexes:
                    generic_rgb.append(
                        RGBSource(
                            (path,), indexes, str(path.relative_to(root)),
                            "rgb-raster", _rgb_radiometry(ds, indexes),
                        )
                    )
        except rasterio.errors.RasterioIOError as exc:
            warnings.append(f"Could not read raster {path}: {exc}")

    # Select complete B02/B03/B04 groups. The exact filename pattern and
    # IMG_DATA restriction prevent QI_DATA masks from being misclassified.
    complete: list[tuple[tuple[str, str, str], dict[str, Path], float]] = []
    for key, bands in band_groups.items():
        if all(name in bands for name in ("B02", "B03", "B04")):
            complete.append((key, bands, group_resolution[key]))
        else:
            missing = sorted({"B02", "B03", "B04"} - set(bands))
            warnings.append(
                f"Incomplete Sentinel band group {key[1]}: missing {', '.join(missing)}"
            )

    # Collapse resolutions of the same granule, retaining the finest complete
    # triplet (normally R10m). This also avoids duplicate coverage.
    chosen: dict[tuple[str, str], tuple[dict[str, Path], float]] = {}
    for key, bands, resolution in complete:
        compare_key = (key[0], key[1])
        if compare_key not in chosen or resolution < chosen[compare_key][1]:
            chosen[compare_key] = (bands, resolution)

    spectral_sources = [
        RGBSource(
            paths=(bands["B04"], bands["B03"], bands["B02"]),
            indexes=(1, 1, 1),
            label=f"Sentinel-2 spectral {bands['B04'].stem.rsplit('_B04', 1)[0]}",
            kind="sentinel-bands",
            radiometry="spectral",
        )
        for bands, _resolution in chosen.values()
    ]

    safe_product_dirs = sorted(
    path for path in root.rglob("*.SAFE")
    if path.is_dir()
    and not _is_excluded_product(path, root)
    )
    if mode == "visual":
        # Do not mix already-styled TCI with stretched raw spectral bands.
        # If any SAFE TCI exists, it is the authoritative visual source class.
        if safe_tci:
            sources = safe_tci
            tci_roots = {
                _safe_product_root(source.paths[0]) for source in safe_tci
            }
            missing_tci = [p.name for p in safe_product_dirs if p not in tci_roots]
            if missing_tci:
                raise ValueError(
                    "Visual mode found TCI_10m imagery in only some SAFE products. "
                    "Refusing to create an incomplete mosaic. Missing TCI_10m in: "
                    + ", ".join(missing_tci)
                    + ". Restore the missing product files or use analytical mode "
                    "only if you intend to mosaic raw B02/B03/B04 spectral data."
                )
            print(
                "Visual source policy: using only one native-resolution "
                "TCI_10m image per SAFE product; excluding raw bands, masks, "
                "PVI previews and TCI_20m/TCI_60m duplicates."
            )
        elif generic_rgb:
            sources = generic_rgb
            print("Visual source policy: no SAFE TCI_10m found; using eligible generic RGB rasters.")
        else:
            sources = spectral_sources
            if sources:
                print(
                    "Visual source policy: no TCI_10m or generic RGB found; "
                    "using complete B04/B03/B02 triplets with a display stretch."
                )
    elif mode == "analytical":
        sources = spectral_sources
        print(
            "Analytical source policy: using only complete B04/B03/B02 spectral "
            "triplets; rendered TCI, masks and PVI previews are excluded."
        )
    else:
        sources = safe_tci + generic_rgb + spectral_sources

    if ignored_quality:
        warnings.append(
            f"Ignored {ignored_quality} quality-mask/preview raster(s) in QI_DATA or MSK/PVI filenames."
        )
    if ignored_lower_resolution_tci:
        warnings.append(
            f"Ignored {ignored_lower_resolution_tci} lower-resolution TCI raster(s); visual SAFE mode uses TCI_10m only."
        )
    if ignored_other_safe_rasters:
        warnings.append(
            f"Ignored {ignored_other_safe_rasters} other SAFE raster(s) outside the supported TCI_10m or B02/B03/B04 sources."
        )

    sources = sorted(sources, key=lambda source: (source.kind, source.label))
    if not sources:
        details = "\n".join(warnings[:10])
        if mode == "analytical":
            expected = "complete B04/B03/B02 spectral triplets under IMG_DATA/R10m (or R20m/R60m)"
        else:
            expected = "SAFE IMG_DATA/R10m/*_TCI_10m.jp2, generic RGB rasters, or complete spectral triplets"
        raise ValueError(
            f"No usable RGB sources found for mode={mode!r}. Expected {expected}.\n{details}"
        )
    return sources, warnings


def _channel_datasets(datasets, source: RGBSource):
    # A precomposed RGB raster has one file and three band indexes. A Sentinel
    # triplet has three separate one-band files, each using band index 1.
    if len(datasets) == 1 and len(source.indexes) == 3:
        return [datasets[0], datasets[0], datasets[0]]
    if len(datasets) == 3 and len(source.indexes) == 3:
        return datasets
    raise ValueError(f"Unexpected RGB source structure in {source.label}.")


def _open_source(source: RGBSource):
    datasets = [rasterio.open(path) for path in source.paths]
    try:
        for ds in datasets:
            if ds.crs is None:
                raise ValueError(f"Source has no coordinate reference system: {ds.name}")
        channel_datasets = _channel_datasets(datasets, source)
        dtypes = {
            np.dtype(ds.dtypes[index - 1])
            for ds, index in zip(channel_datasets, source.indexes)
        }
        if len(dtypes) != 1:
            raise ValueError(
                f"RGB channels have different data types in {source.label}: {sorted(map(str, dtypes))}"
            )
        dtype = next(iter(dtypes))
        if dtype not in (np.dtype("uint8"), np.dtype("uint16"), np.dtype("float32")):
            raise ValueError(
                f"Unsupported source dtype {dtype} in {source.label}; use uint8, uint16 or float32."
            )
        return datasets, dtype
    except Exception:
        for ds in datasets:
            ds.close()
        raise


def _choose_target_crs(sources: Sequence[RGBSource], explicit_crs: str | CRS | None) -> CRS:
    if explicit_crs:
        crs = CRS.from_user_input(explicit_crs)
        if not crs.is_projected:
            raise ValueError("Target CRS must be projected (linear units), not geographic degrees.")
        return crs

    first_ds = rasterio.open(sources[0].paths[0])
    try:
        first_crs = first_ds.crs
        if first_crs and first_crs.is_projected:
            return first_crs
        # Geographic input: estimate the centre in WGS84, then choose its UTM
        # zone. This is appropriate for regional satellite mosaics.
        lonlat_bounds = transform_bounds(first_crs, CRS.from_epsg(4326), *first_ds.bounds, densify_pts=21)
        lon = (lonlat_bounds[0] + lonlat_bounds[2]) / 2.0
        lat = (lonlat_bounds[1] + lonlat_bounds[3]) / 2.0
        zone = int(math.floor((lon + 180.0) / 6.0)) + 1
        zone = max(1, min(60, zone))
        epsg = (32600 if lat >= 0 else 32700) + zone
        return CRS.from_epsg(epsg)
    finally:
        first_ds.close()


def _source_union_bounds(sources: Sequence[RGBSource], target_crs: CRS) -> tuple[float, float, float, float]:
    all_bounds = []
    for source in sources:
        with rasterio.open(source.paths[0]) as ds:
            if ds.crs is None:
                continue
            bounds = transform_bounds(ds.crs, target_crs, *ds.bounds, densify_pts=21)
            all_bounds.append(bounds)
    if not all_bounds:
        raise ValueError("Could not determine any georeferenced source bounds.")
    return (
        min(b[0] for b in all_bounds),
        min(b[1] for b in all_bounds),
        max(b[2] for b in all_bounds),
        max(b[3] for b in all_bounds),
    )


def _resampling_method(name: str) -> Resampling:
    methods = {
        "nearest": Resampling.nearest,
        "bilinear": Resampling.bilinear,
        "cubic": Resampling.cubic,
    }
    try:
        return methods[name]
    except KeyError as exc:
        raise ValueError(f"Unsupported mosaic resampling method: {name}") from exc


def _inspect_sources(sources: Sequence[RGBSource]) -> list[SourceProfile]:
    """Read and validate each source's common RGB data type."""
    profiles: list[SourceProfile] = []
    for source in sources:
        datasets, dtype = _open_source(source)
        try:
            profiles.append(SourceProfile(dtype=dtype, radiometry=source.radiometry))
        finally:
            for ds in datasets:
                ds.close()
    return profiles


def _source_path_label(source: RGBSource, root: Path) -> str:
    try:
        return str(source.paths[0].relative_to(root))
    except ValueError:
        return str(source.paths[0])


def _print_source_inventory(
    sources: Sequence[RGBSource], profiles: Sequence[SourceProfile], root: Path
) -> None:
    """Report radiometry and dtype groups, including representative folders."""
    groups: dict[tuple[str, str], list[int]] = defaultdict(list)
    for index, profile in enumerate(profiles):
        groups[(profile.radiometry, profile.dtype.name)].append(index)

    print("Source inventory:")
    for (radiometry, dtype_name), indexes in sorted(groups.items()):
        description = (
            "raw spectral bands (B04/B03/B02)"
            if radiometry == "spectral"
            else "rendered/visual RGB (already styled or unlabelled RGB)"
        )
        print(f"  {radiometry}: {len(indexes)} source(s), {dtype_name} — {description}")
        folder_counts: dict[str, int] = defaultdict(int)
        for index in indexes:
            try:
                relative = sources[index].paths[0].relative_to(root)
                folder_label = relative.parts[0] if len(relative.parts) > 1 else "."
            except ValueError:
                folder_label = sources[index].paths[0].parent.name or "."
            folder_counts[folder_label] += 1
        folder_summary = ", ".join(
            f"{folder} ({count})"
            for folder, count in sorted(folder_counts.items(), key=lambda item: (-item[1], item[0]))
        )
        print(f"    product folders: {folder_summary}")
        for index in indexes[:3]:
            print(f"    example: {_source_path_label(sources[index], root)}")
        if len(indexes) > 3:
            print(f"    ... and {len(indexes) - 3} more")


def _validate_percentiles(lower: float, upper: float, sample_pixels: int) -> None:
    if not (math.isfinite(lower) and math.isfinite(upper) and 0 <= lower < upper <= 100):
        raise ValueError(
            "Visual stretch percentiles must satisfy 0 <= lower < upper <= 100."
        )
    if sample_pixels < 100:
        raise ValueError("Visual stretch sample size must be at least 100 pixels per source band.")


def _sample_band_values(
    dataset: rasterio.io.DatasetReader, index: int, max_pixels: int
) -> np.ndarray:
    """Read a deterministic, masked, downsampled sample from one source band."""
    scale = min(1.0, math.sqrt(max_pixels / float(dataset.width * dataset.height)))
    out_width = max(1, int(round(dataset.width * scale)))
    out_height = max(1, int(round(dataset.height * scale)))
    sampled = dataset.read(
        index,
        out_shape=(out_height, out_width),
        masked=True,
        resampling=Resampling.nearest,
    )
    values = np.asarray(sampled.compressed())
    if values.size:
        values = values[np.isfinite(values)]
    if values.size > max_pixels:
        stride = int(math.ceil(values.size / max_pixels))
        values = values[::stride][:max_pixels]
    return values


def _compute_visual_stretches(
    sources: Sequence[RGBSource],
    profiles: Sequence[SourceProfile],
    *,
    lower_percentile: float,
    upper_percentile: float,
    sample_pixels: int,
) -> dict[tuple[str, str], tuple[tuple[float, float], ...]]:
    """Compute one global per-channel percentile stretch for each input class.

    A rendered uint8 RGB source is already display-ready and is not stretched.
    All other source groups use shared R/G/B limits across the whole group, so
    individual tiles do not receive independent contrast adjustments.
    """
    _validate_percentiles(lower_percentile, upper_percentile, sample_pixels)
    collected: dict[tuple[str, str], list[list[np.ndarray]]] = {}

    for source, profile in zip(sources, profiles):
        if profile.radiometry == "visual" and profile.dtype == np.dtype("uint8"):
            continue
        key = (profile.radiometry, profile.dtype.name)
        collected.setdefault(key, [[], [], []])
        datasets, _ = _open_source(source)
        try:
            channels = _channel_datasets(datasets, source)
            for channel, (dataset, band_index) in enumerate(zip(channels, source.indexes)):
                values = _sample_band_values(dataset, band_index, sample_pixels)
                if values.size:
                    collected[key][channel].append(values)
        finally:
            for dataset in datasets:
                dataset.close()

    stretches: dict[tuple[str, str], tuple[tuple[float, float], ...]] = {}
    for key, channel_samples in collected.items():
        channel_limits: list[tuple[float, float]] = []
        for channel_name, samples in zip(("red", "green", "blue"), channel_samples):
            if not samples:
                raise ValueError(
                    f"Cannot calculate a visual stretch for {key[0]}/{key[1]} {channel_name}: "
                    "no valid sample pixels were found."
                )
            values = np.concatenate(samples)
            low, high = np.percentile(values, [lower_percentile, upper_percentile])
            low, high = float(low), float(high)
            if not (math.isfinite(low) and math.isfinite(high)):
                raise ValueError(f"Non-finite visual stretch limits for {key} {channel_name}.")
            if high <= low:
                high = low + 1.0
                print(
                    f"Warning: {key[0]}/{key[1]} {channel_name} has no sampled contrast; "
                    "using a one-unit range.",
                    file=sys.stderr,
                )
            channel_limits.append((low, high))
        stretches[key] = tuple(channel_limits)
        print(
            f"  Visual stretch for {key[0]}/{key[1]} "
            f"(p{lower_percentile:g}–p{upper_percentile:g}): "
            + ", ".join(
                f"{channel} {low:.3g}–{high:.3g}"
                for channel, (low, high) in zip(("R", "G", "B"), channel_limits)
            )
        )
    return stretches


def _make_processing_plan(
    sources: Sequence[RGBSource],
    profiles: Sequence[SourceProfile],
    *,
    mode: str,
    visual_lower_percentile: float,
    visual_upper_percentile: float,
    visual_sample_pixels: int,
    analytical_uint8_scale: float | None,
    analytical_float_scale: float | None,
    analytical_float_offset: float,
) -> ProcessingPlan:
    """Resolve the explicit radiometry policy before allocating the mosaic."""
    if mode not in {"auto", "visual", "analytical"}:
        raise ValueError("Mosaic mode must be 'auto', 'visual', or 'analytical'.")
    radiometries = {profile.radiometry for profile in profiles}
    dtypes = {profile.dtype for profile in profiles}

    if mode == "auto":
        if len(radiometries) > 1 or len(dtypes) > 1:
            radiometry_text = ", ".join(sorted(radiometries)) or "unknown"
            dtype_text = ", ".join(sorted(dtype.name for dtype in dtypes)) or "unknown"
            raise ValueError(
                "Automatic mode refuses to mix rendered RGB imagery and raw spectral bands, "
                "or to combine multiple storage types without an explicit policy. "
                f"Radiometry classes: {radiometry_text}. Storage types: {dtype_text}.\n"
                "Choose one of these explicit processing policies:\n"
                "  --mode visual      Create a display-oriented uint8 RGB mosaic. "
                "Rendered uint8 RGB is retained; uint16/float data are percentile-stretched.\n"
                "  --mode analytical  Keep raw B02/B03/B04 spectral sources only and "
                "write uint16 values. Rendered/unlabelled RGB is rejected; non-uint16 "
                "spectral input needs explicit conversion scales.\n"
                "Visual mode changes the radiometry and must not be used for quantitative "
                "reflectance analysis. See README section 'Radiometry modes'."
            )
        return ProcessingPlan(mode="auto", output_dtype=next(iter(dtypes)), stretch_limits={})

    if mode == "visual":
        stretches = _compute_visual_stretches(
            sources,
            profiles,
            lower_percentile=visual_lower_percentile,
            upper_percentile=visual_upper_percentile,
            sample_pixels=visual_sample_pixels,
        )
        print(
            "Visual mode: output is uint8 RGB. Rendered uint8 RGB sources are retained; "
            "raw spectral/non-uint8 sources are mapped to display values using "
            "global per-channel percentile stretches per source class. This output "
            "is for visualization, not quantitative analysis."
        )
        return ProcessingPlan(
            mode="visual", output_dtype=np.dtype("uint8"), stretch_limits=stretches
        )

    # Analytical mode is deliberately strict: display-rendered RGB values do
    # not become reflectance merely by converting their storage type.
    visual_sources = [
        _source_path_label(source, Path("."))
        for source, profile in zip(sources, profiles)
        if profile.radiometry != "spectral"
    ]
    if visual_sources:
        examples = "; ".join(visual_sources[:5])
        raise ValueError(
            "Analytical mode accepts only sources explicitly identified as raw B02/B03/B04 "
            "spectral data. Rendered or unlabelled RGB sources were found (examples: "
            f"{examples}). Remove those sources and rerun. Do not convert rendered RGB "
            "to uint16 and treat it as reflectance."
        )

    if analytical_uint8_scale is not None and (
        not math.isfinite(analytical_uint8_scale) or analytical_uint8_scale <= 0
    ):
        raise ValueError("--analytical-uint8-scale must be finite and positive.")
    if analytical_float_scale is not None and (
        not math.isfinite(analytical_float_scale) or analytical_float_scale <= 0
    ):
        raise ValueError("--analytical-float-scale must be finite and positive.")
    if not math.isfinite(analytical_float_offset):
        raise ValueError("--analytical-float-offset must be finite.")

    for source, profile in zip(sources, profiles):
        if profile.dtype == np.dtype("uint8") and analytical_uint8_scale is None:
            raise ValueError(
                "Analytical mode found uint8 spectral data. Supply an explicit conversion "
                "factor with --analytical-uint8-scale (for example 257 only when the "
                "source's 0–255 values represent the full 16-bit range). Source: "
                f"{source.label}"
            )
        if profile.dtype == np.dtype("float32") and analytical_float_scale is None:
            raise ValueError(
                "Analytical mode found float32 spectral data. Supply an explicit scale "
                "with --analytical-float-scale and, if needed, --analytical-float-offset. "
                f"Source: {source.label}"
            )
    print(
        "Analytical mode: output is uint16 spectral data. uint16 inputs are kept in "
        "their stored scale; other types are converted only with the explicitly "
        "configured scale/offset values."
    )
    return ProcessingPlan(mode="analytical", output_dtype=np.dtype("uint16"), stretch_limits={})


def _convert_visual_channel(
    values: np.ndarray,
    profile: SourceProfile,
    channel: int,
    stretch_limits: dict[tuple[str, str], tuple[tuple[float, float], ...]],
) -> np.ndarray:
    if profile.radiometry == "visual" and profile.dtype == np.dtype("uint8"):
        return np.clip(np.rint(values), 0, 255).astype(np.uint8)
    low, high = stretch_limits[(profile.radiometry, profile.dtype.name)][channel]
    scaled = (values.astype(np.float32, copy=False) - low) * (255.0 / (high - low))
    return np.rint(np.clip(scaled, 0.0, 255.0)).astype(np.uint8)


def _convert_analytical_channel(
    values: np.ndarray,
    profile: SourceProfile,
    *,
    uint8_scale: float | None,
    float_scale: float | None,
    float_offset: float,
    valid: np.ndarray,
    source_label: str,
) -> np.ndarray:
    numeric = values.astype(np.float64, copy=False)
    if profile.dtype == np.dtype("uint16"):
        converted = numeric
    elif profile.dtype == np.dtype("uint8"):
        assert uint8_scale is not None  # Checked when the processing plan is built.
        converted = numeric * uint8_scale
    else:
        assert float_scale is not None  # Checked when the processing plan is built.
        converted = numeric * float_scale + float_offset

    valid_values = converted[valid]
    if valid_values.size:
        if not np.all(np.isfinite(valid_values)):
            raise ValueError(f"Non-finite analytical values in {source_label}.")
        minimum, maximum = float(valid_values.min()), float(valid_values.max())
        if minimum < 0.0 or maximum > 65535.0:
            raise ValueError(
                f"Analytical conversion for {source_label} produces values outside uint16 "
                f"range (min={minimum:g}, max={maximum:g}). Adjust the explicit scale/offset."
            )
    return np.rint(np.clip(converted, 0.0, 65535.0)).astype(np.uint16)


def _full_extent_grid(
    bounds: tuple[float, float, float, float], pixel_size: float
) -> tuple[object, int, int, tuple[float, float]]:
    """Build a north-up grid that encloses the entire union of source bounds."""
    min_x, min_y, max_x, max_y = bounds
    left = math.floor(min_x / pixel_size) * pixel_size
    top = math.ceil(max_y / pixel_size) * pixel_size
    width = max(1, int(math.ceil((max_x - left) / pixel_size - 1e-10)))
    height = max(1, int(math.ceil((top - min_y) / pixel_size - 1e-10)))
    transform = from_origin(left, top, pixel_size, pixel_size)
    center = (left + width * pixel_size / 2.0, top - height * pixel_size / 2.0)
    return transform, width, height, center


def _clamped_source_window(
    source_bounds: tuple[float, float, float, float],
    destination_transform,
    destination_width: int,
    destination_height: int,
) -> Window | None:
    """Return the integer destination window intersecting one source bounds."""
    raw = window_from_bounds(*source_bounds, transform=destination_transform)
    col0 = max(0, int(math.floor(raw.col_off)))
    row0 = max(0, int(math.floor(raw.row_off)))
    col1 = min(destination_width, int(math.ceil(raw.col_off + raw.width)))
    row1 = min(destination_height, int(math.ceil(raw.row_off + raw.height)))
    if col1 <= col0 or row1 <= row0:
        return None
    return Window(col0, row0, col1 - col0, row1 - row0)


def _product_folder_names(root: Path) -> list[str]:
    """List SAFE product directories to make multi-product discovery auditable."""
    return sorted(path.name for path in root.rglob("*.SAFE") if path.is_dir())



def _close_memmap(array: np.memmap) -> None:
    """Flush and explicitly close a NumPy memory map (important on Windows)."""
    try:
        array.flush()
    finally:
        mapping = getattr(array, "_mmap", None)
        if mapping is not None and not getattr(mapping, "closed", False):
            mapping.close()

def mosaic_copernicus_tiles(
    tiles_dir: Path,
    output_path: Path,
    *,
    gsd_m: float = MOSAIC_GSD_M,
    target_crs: str | CRS | None = MOSAIC_TARGET_CRS,
    overlap_policy: str = MOSAIC_OVERLAP_POLICY,
    resampling: str = MOSAIC_RESAMPLING,
    mode: str = MOSAIC_MODE,
    visual_lower_percentile: float = VISUAL_STRETCH_LOWER_PERCENTILE,
    visual_upper_percentile: float = VISUAL_STRETCH_UPPER_PERCENTILE,
    visual_sample_pixels: int = VISUAL_STRETCH_SAMPLE_PIXELS,
    analytical_uint8_scale: float | None = ANALYTICAL_UINT8_SCALE,
    analytical_float_scale: float | None = ANALYTICAL_FLOAT_SCALE,
    analytical_float_offset: float = ANALYTICAL_FLOAT_OFFSET,
) -> MosaicResult:
    """Mosaic all selected sources over their complete union at the requested GSD."""
    if not math.isfinite(gsd_m) or gsd_m <= 0:
        raise ValueError("GSD must be a finite positive number in metres per pixel.")
    if overlap_policy not in {"first", "last"}:
        raise ValueError("overlap_policy must be 'first' or 'last'.")
    resampling_enum = _resampling_method(resampling)

    tiles_dir = Path(tiles_dir)
    sources, warnings = discover_rgb_sources(tiles_dir, mode=mode)
    for warning in warnings:
        print(f"Warning: {warning}", file=sys.stderr)
    products = _product_folder_names(tiles_dir)
    if products:
        print(f"Found {len(products)} SAFE product folder(s):")
        for product in products:
            print(f"  {product}")
    print(f"Discovered {len(sources)} RGB source(s) under {tiles_dir}")

    profiles = _inspect_sources(sources)
    _print_source_inventory(sources, profiles, tiles_dir)
    plan = _make_processing_plan(
        sources,
        profiles,
        mode=mode,
        visual_lower_percentile=visual_lower_percentile,
        visual_upper_percentile=visual_upper_percentile,
        visual_sample_pixels=visual_sample_pixels,
        analytical_uint8_scale=analytical_uint8_scale,
        analytical_float_scale=analytical_float_scale,
        analytical_float_offset=analytical_float_offset,
    )

    target = _choose_target_crs(sources, target_crs)
    bounds = _source_union_bounds(sources, target)
    unit_name, metres_per_unit = target.linear_units_factor
    pixel_size = gsd_m / metres_per_unit
    if not math.isfinite(pixel_size) or pixel_size <= 0:
        raise ValueError(f"Invalid target pixel size for CRS units {unit_name!r}.")

    destination_transform, width, height, (center_x, center_y) = _full_extent_grid(
        bounds, pixel_size
    )
    print(
        "Full source extent selected: "
        f"{width} x {height} px at {gsd_m:g} m GSD; "
        "all source bounds are inside the output grid."
    )
    total_pixels = width * height
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    profile = {
        "driver": "GTiff",
        "width": width,
        "height": height,
        "count": 3,
        "dtype": plan.output_dtype.name,
        "crs": target,
        "transform": destination_transform,
        "compress": "deflate",
        "predictor": 2 if plan.output_dtype.kind in "ui" else 3,
        "tiled": True,
        "blockxsize": 256,
        "blockysize": 256,
        "photometric": "RGB",
        "interleave": "pixel",
    }

    # A disk-backed coverage array avoids allocating another full-size RAM
    # buffer for broad MGRS mosaics. RGB data are also reprojected one source
    # window at a time rather than allocating a full-mosaic temporary per tile.
    with tempfile.TemporaryDirectory(prefix="mosaic_work_", dir=output_path.parent) as work_dir:
        occupied_path = Path(work_dir) / "occupied.bin"
        occupied = np.memmap(
            occupied_path, dtype=np.uint8, mode="w+", shape=(height, width)
        )
        try:
            occupied[:] = 0

            with rasterio.Env(GDAL_TIFF_INTERNAL_MASK=True):
                # First create/initialise the georeferenced destination, then reopen
                # in update mode. Rasterio's write-only creation handle cannot read
                # existing pixels needed for the overlap policy.
                with rasterio.open(output_path, "w", **profile) as initial:
                    zero_rows = min(512, height)
                    zero = np.zeros((3, zero_rows, width), dtype=plan.output_dtype)
                    for row in range(0, height, zero_rows):
                        rows = min(zero_rows, height - row)
                        initial.write(zero[:, :rows, :], window=Window(0, row, width, rows))

                with rasterio.open(output_path, "r+") as dst:
                    for number, (source, source_profile) in enumerate(zip(sources, profiles), start=1):
                        datasets, _ = _open_source(source)
                        try:
                            channel_datasets = _channel_datasets(datasets, source)
                            # Use the union of the selected RGB input bounds. This
                            # also handles tiny per-band grid differences.
                            unique_datasets = list({id(d): d for d in channel_datasets}.values())
                            projected_bounds = [
                                transform_bounds(ds.crs, target, *ds.bounds, densify_pts=21)
                                for ds in unique_datasets
                            ]
                            source_bounds = (
                                min(b[0] for b in projected_bounds),
                                min(b[1] for b in projected_bounds),
                                max(b[2] for b in projected_bounds),
                                max(b[3] for b in projected_bounds),
                            )
                            window = _clamped_source_window(
                                source_bounds, destination_transform, width, height
                            )
                            if window is None:
                                print(
                                    f"  [{number}/{len(sources)}] {source.label}: "
                                    "outside requested mosaic extent; no pixels included.",
                                    file=sys.stderr,
                                )
                                continue

                            row0, col0 = int(window.row_off), int(window.col_off)
                            local_h, local_w = int(window.height), int(window.width)
                            local_transform = window_transform(window, destination_transform)
                            raw_rgb = np.zeros(
                                (3, local_h, local_w), dtype=source_profile.dtype
                            )
                            per_band_valid: list[np.ndarray] = []

                            for channel, (ds, index) in enumerate(zip(channel_datasets, source.indexes)):
                                reproject(
                                    source=rasterio.band(ds, index),
                                    destination=raw_rgb[channel],
                                    src_transform=ds.transform,
                                    src_crs=ds.crs,
                                    src_nodata=ds.nodata,
                                    dst_transform=local_transform,
                                    dst_crs=target,
                                    dst_nodata=0,
                                    resampling=resampling_enum,
                                    init_dest_nodata=True,
                                    num_threads=2,
                                )
                                band_valid = np.zeros((local_h, local_w), dtype=np.uint8)
                                source_mask = (
                                    ds.dataset_mask()
                                    if len(datasets) == 1
                                    else ds.read_masks(index)
                                )
                                reproject(
                                    source=source_mask,
                                    destination=band_valid,
                                    src_transform=ds.transform,
                                    src_crs=ds.crs,
                                    src_nodata=0,
                                    dst_transform=local_transform,
                                    dst_crs=target,
                                    dst_nodata=0,
                                    resampling=Resampling.nearest,
                                    init_dest_nodata=True,
                                    num_threads=2,
                                )
                                per_band_valid.append(band_valid)

                            valid = np.minimum.reduce(per_band_valid) > 0
                            tile_rgb = np.zeros(
                                (3, local_h, local_w), dtype=plan.output_dtype
                            )
                            for channel in range(3):
                                if plan.mode == "visual":
                                    tile_rgb[channel] = _convert_visual_channel(
                                        raw_rgb[channel], source_profile, channel,
                                        plan.stretch_limits,
                                    )
                                elif plan.mode == "analytical":
                                    tile_rgb[channel] = _convert_analytical_channel(
                                        raw_rgb[channel], source_profile,
                                        uint8_scale=analytical_uint8_scale,
                                        float_scale=analytical_float_scale,
                                        float_offset=analytical_float_offset,
                                        valid=valid,
                                        source_label=source.label,
                                    )
                                else:
                                    tile_rgb[channel] = raw_rgb[channel]

                            occupied_view = occupied[row0:row0 + local_h, col0:col0 + local_w]
                            if overlap_policy == "first":
                                use = valid & (occupied_view == 0)
                            else:
                                use = valid

                            added_pixels = int(np.count_nonzero(use))
                            if np.any(use):
                                current = dst.read(window=window)
                                for channel in range(3):
                                    current[channel, use] = tile_rgb[channel, use]
                                dst.write(current, window=window)
                                occupied_view[use] = 1

                            covered = int(np.count_nonzero(valid))
                            print(
                                f"  [{number}/{len(sources)}] {source.label}: "
                                f"{added_pixels:,} new pixels, {covered:,} valid pixels in tile window"
                            )
                        finally:
                            for ds in datasets:
                                ds.close()

                    occupied.flush()
                    coverage = float(np.count_nonzero(occupied)) / total_pixels
                    if coverage == 0.0:
                        raise ValueError(
                            "The mosaic grid does not intersect any valid source pixels. "
                            "Check tile coordinates, target CRS and GSD."
                        )

                    # Write the dataset mask window-by-window. Explicit RGB colour
                    # interpretation is important for QGIS/GDAL display software.
                    mask_rows = min(512, height)
                    for row in range(0, height, mask_rows):
                        rows = min(mask_rows, height - row)
                        mask_chunk = (occupied[row:row + rows, :] * 255).astype(np.uint8)
                        dst.write_mask(mask_chunk, window=Window(0, row, width, rows))

                    dst.colorinterp = (ColorInterp.red, ColorInterp.green, ColorInterp.blue)
                    radiometries = {p.radiometry for p in profiles}
                    dst.set_band_description(1, "Red")
                    dst.set_band_description(2, "Green")
                    dst.set_band_description(3, "Blue")
                    dst.update_tags(
                        GSD_M=float(gsd_m),
                        MOSAIC_WIDTH=width,
                        MOSAIC_HEIGHT=height,
                        RGB_ORDER="Red, Green, Blue",
                        MOSAIC_SOURCE_COUNT=len(sources),
                        MOSAIC_CENTER_X=float(center_x),
                        MOSAIC_CENTER_Y=float(center_y),
                        SOURCE_UNION_BOUNDS_TARGET_CRS=",".join(f"{v:.3f}" for v in bounds),
                        FULL_SOURCE_EXTENT="true",
                        OVERLAP_POLICY=overlap_policy,
                        PROCESSING_MODE=plan.mode,
                        SOURCE_RADIOMETRY=",".join(sorted(radiometries)),
                        SOURCE_DTYPES=",".join(sorted({p.dtype.name for p in profiles})),
                        VISUAL_STRETCH_LOWER_PERCENTILE=(visual_lower_percentile if plan.mode == "visual" else ""),
                        VISUAL_STRETCH_UPPER_PERCENTILE=(visual_upper_percentile if plan.mode == "visual" else ""),
                        ANALYTICAL_UINT8_SCALE=(analytical_uint8_scale if plan.mode == "analytical" else ""),
                        ANALYTICAL_FLOAT_SCALE=(analytical_float_scale if plan.mode == "analytical" else ""),
                        ANALYTICAL_FLOAT_OFFSET=(analytical_float_offset if plan.mode == "analytical" else ""),
                    )
                    factors = [factor for factor in (2, 4, 8, 16) if min(width, height) // factor >= 64]
                    if factors:
                        dst.build_overviews(factors, Resampling.average)
                        dst.update_tags(ns="rio_overview", resampling="average")
        finally:
            # A slice view can keep the mapping alive. Drop it before closing.
            if "occupied_view" in locals():
                del occupied_view
            _close_memmap(occupied)
            del occupied
    result = MosaicResult(
        path=output_path,
        width=width,
        height=height,
        gsd_m=float(gsd_m),
        crs=target.to_string(),
        center_x=float(center_x),
        center_y=float(center_y),
        coverage_fraction=coverage,
        source_count=len(sources),
    )
    print(f"Saved mosaic GeoTIFF: {output_path}")
    print(f"Mosaic grid: {width} x {height} px at {gsd_m:g} m GSD ({target.to_string()})")
    print(f"Ground footprint: {width * gsd_m / 1000:.3f} km x {height * gsd_m / 1000:.3f} km")
    print(f"Valid-data coverage: {coverage:.1%}")
    if coverage < 0.999:
        print(
            f"Warning: {coverage:.1%} of the full mosaic grid contains valid data. "
            "Transparent/no-data gaps are preserved in the GeoTIFF mask.",
            file=sys.stderr,
        )
    return result


def write_mosaic_png(
    mosaic_tif: Path,
    png_path: Path,
    *,
    lower_percentile: float = 2.0,
    upper_percentile: float = 98.0,
) -> Path:
    """Export a complete RGB(A) display PNG from a georeferenced RGB mosaic.

    The source GeoTIFF is not modified. Non-uint8 mosaics are stretched only
    for the PNG; the analytical TIFF remains unchanged. The disk-backed PNG
    buffer is explicitly closed before its temporary directory is removed.
    """
    if not (0 <= lower_percentile < upper_percentile <= 100):
        raise ValueError("PNG stretch percentiles must satisfy 0 <= lower < upper <= 100.")
    mosaic_tif = Path(mosaic_tif)
    png_path = Path(png_path)
    if not mosaic_tif.is_file():
        raise FileNotFoundError(f"Mosaic GeoTIFF does not exist: {mosaic_tif}")
    png_path.parent.mkdir(parents=True, exist_ok=True)

    with rasterio.open(mosaic_tif) as src:
        if src.count < 3:
            raise ValueError(f"Mosaic must contain at least three RGB bands: {mosaic_tif}")
        if src.crs is None:
            raise ValueError(f"Mosaic GeoTIFF has no CRS: {mosaic_tif}")
        dtype = np.dtype(src.dtypes[0])
        if len(set(src.dtypes[:3])) != 1:
            raise ValueError("The first three mosaic bands must use the same data type.")

        limits: list[tuple[float, float]] = []
        if dtype == np.dtype("uint8"):
            limits = [(0.0, 255.0)] * 3
        else:
            scale = min(1.0, (1_000_000 / float(src.width * src.height)) ** 0.5)
            sample_w = max(1, int(round(src.width * scale)))
            sample_h = max(1, int(round(src.height * scale)))
            for band in (1, 2, 3):
                sample = src.read(
                    band,
                    out_shape=(sample_h, sample_w),
                    masked=True,
                    resampling=rasterio.enums.Resampling.nearest,
                )
                values = np.asarray(sample.compressed())
                values = values[np.isfinite(values)] if values.size else values
                if not values.size:
                    limits.append((0.0, 1.0))
                else:
                    low, high = np.percentile(values, [lower_percentile, upper_percentile])
                    if not np.isfinite([low, high]).all() or high <= low:
                        high = low + 1.0
                    limits.append((float(low), float(high)))

        height, width = src.height, src.width
        with tempfile.TemporaryDirectory(prefix="mosaic_png_", dir=png_path.parent) as work_dir:
            buffer_path = Path(work_dir) / "mosaic_bgra.bin"
            bgra = np.memmap(buffer_path, dtype=np.uint8, mode="w+", shape=(height, width, 4))
            try:
                row_step = 256
                for row in range(0, height, row_step):
                    rows = min(row_step, height - row)
                    window = Window(0, row, width, rows)
                    rgb = src.read((1, 2, 3), window=window)
                    valid = src.dataset_mask(window=window) > 0
                    for band_index in range(3):
                        values = rgb[band_index]
                        low, high = limits[band_index]
                        if dtype == np.dtype("uint8"):
                            display = np.clip(values, 0, 255).astype(np.uint8)
                        else:
                            scaled = (values.astype(np.float32) - low) * (255.0 / (high - low))
                            display = np.rint(np.clip(scaled, 0.0, 255.0)).astype(np.uint8)
                        # OpenCV expects B,G,R,A order.
                        bgra[row:row + rows, :, 2 - band_index] = display
                    bgra[row:row + rows, :, 3] = np.where(valid, 255, 0).astype(np.uint8)
                bgra.flush()
                if not cv2.imwrite(str(png_path), bgra, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
                    raise OSError(f"Could not write mosaic PNG: {png_path}")
            finally:
                _close_memmap(bgra)
                del bgra

    print(f"Saved mosaic PNG: {png_path} ({width} x {height}, RGBA)")
    return png_path



def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Stage 1: create a full-extent Sentinel-2 mosaic and display PNG."
    )
    parser.add_argument("--tiles-dir", type=Path, default=COPERNICUS_TILES_DIR)
    parser.add_argument("--tiff-output", type=Path, default=MOSAIC_OUTPUT)
    parser.add_argument("--png-output", type=Path, default=MOSAIC_PNG_OUTPUT)
    parser.add_argument("--gsd-m", type=float, default=MOSAIC_GSD_M)
    parser.add_argument("--target-crs", default=MOSAIC_TARGET_CRS)
    parser.add_argument("--mode", choices=("auto", "visual", "analytical"), default=MOSAIC_MODE)
    parser.add_argument(
        "--overlap-policy", choices=("first", "last"), default=MOSAIC_OVERLAP_POLICY
    )
    parser.add_argument(
        "--resampling", choices=("nearest", "bilinear", "cubic"), default=MOSAIC_RESAMPLING
    )
    args = parser.parse_args(argv)

    result = mosaic_copernicus_tiles(
        args.tiles_dir,
        args.tiff_output,
        gsd_m=args.gsd_m,
        target_crs=args.target_crs,
        overlap_policy=args.overlap_policy,
        resampling=args.resampling,
        mode=args.mode,
        visual_lower_percentile=VISUAL_STRETCH_LOWER_PERCENTILE,
        visual_upper_percentile=VISUAL_STRETCH_UPPER_PERCENTILE,
        visual_sample_pixels=VISUAL_STRETCH_SAMPLE_PIXELS,
        analytical_uint8_scale=ANALYTICAL_UINT8_SCALE,
        analytical_float_scale=ANALYTICAL_FLOAT_SCALE,
        analytical_float_offset=ANALYTICAL_FLOAT_OFFSET,
    )
    write_mosaic_png(
        result.path,
        args.png_output,
        lower_percentile=VISUAL_STRETCH_LOWER_PERCENTILE,
        upper_percentile=VISUAL_STRETCH_UPPER_PERCENTILE,
    )
    print(
        f"\nSTAGE 1 COMPLETE: {args.tiff_output} and {args.png_output}; "
        f"{result.width}x{result.height}; selected sources={result.source_count}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
