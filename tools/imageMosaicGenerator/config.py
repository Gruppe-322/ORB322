"""Configuration for the four-script static satellite-camera workflow.

The camera is stationary during an exposure. No orbital propagation is used.
Coordinates are WGS84 longitude/latitude and altitude is ellipsoidal height.
"""
from __future__ import annotations

import math
from pathlib import Path

# -----------------------------------------------------------------------------
# Stage 1 — Copernicus Sentinel-2 mosaic
# -----------------------------------------------------------------------------
COPERNICUS_TILES_DIR = Path("C:/Users/emila/OneDrive - Aalborg Universitet/3_semester/P3_Rekonfigurbare_systemer/Copernicus_files/Cloudy_Unzips")
MOSAIC_GSD_M = 34.1
MOSAIC_MODE = "visual"              # visual: one TCI_10m per SAFE; analytical: B04/B03/B02
MOSAIC_TARGET_CRS = None             # None selects a suitable projected source CRS
MOSAIC_OVERLAP_POLICY = "first"      # first | last
MOSAIC_RESAMPLING = "bilinear"       # nearest | bilinear | cubic

# Change this depending on wether you want to generate a mosaic with or without clouds.
MOSAIC_OUTPUT = Path("../../assets/outputs_imageMosaicGenerator/full_nocloud.tif")
MOSAIC_PNG_OUTPUT = Path("../../assets/outputs_imageMosaicGenerator/full_nocloud.png")
VISUAL_STRETCH_LOWER_PERCENTILE = 2.0
VISUAL_STRETCH_UPPER_PERCENTILE = 98.0
VISUAL_STRETCH_SAMPLE_PIXELS = 10000
ANALYTICAL_UINT8_SCALE = None
ANALYTICAL_FLOAT_SCALE = None
ANALYTICAL_FLOAT_OFFSET = 0.0
# SAFE products to exclude from mosaicing
EXCLUDED_PRODUCT_FOLDERS = {
    "S2A_MSIL2A_20260925T104041_N0513_R008_T32UMG_20260925T171206",
}

# -----------------------------------------------------------------------------
# Stage 2 — Static satellite camera, physically projected onto WGS84 ellipsoid
# -----------------------------------------------------------------------------
# Positioning modes:
#   "target": calculate the satellite subpoint south/west/east of a target so
#             the camera optical axis intersects the specified target at the
#             requested off-nadir angle and look azimuth.
#   "fixed_subpoint": fix the satellite's ground subpoint, then point the
#                     camera using the requested off-nadir and look azimuth.
CAMERA_POSITION_MODE = "target"
CAMERA_ALTITUDE_M = 550_000.0

# Target mode: default target is Aalborg, Denmark (WGS84).
CAMERA_TARGET_LATITUDE = 57.049344
CAMERA_TARGET_LONGITUDE = 9.922478
CAMERA_TARGET_ELLIPSOID_HEIGHT_M = 0.0

# Fixed-subpoint mode (used only when CAMERA_POSITION_MODE="fixed_subpoint").
CAMERA_SUBPOINT_LATITUDE = 55.0
CAMERA_SUBPOINT_LONGITUDE = 9.9

# Pointing angles. Azimuth is clockwise from true north at the subpoint:
# 0=north, 90=east, 180=south, 270=west.
CAMERA_OFF_NADIR_DEG = 5.0
CAMERA_LOOK_AZIMUTH_DEG = 0.0
CAMERA_ROLL_DEG = 0.0

# Sony IMX477 active array and user-specified lens.
CAMERA_SENSOR_MODEL = "Sony IMX477"
CAMERA_SENSOR_WIDTH_PX = 4056
CAMERA_SENSOR_HEIGHT_PX = 3040
CAMERA_SENSOR_PIXEL_PITCH_UM = 1.55
CAMERA_FOCAL_LENGTH_MM = 25.0
CAMERA_PRINCIPAL_POINT_X_PX = None  # None = (width - 1) / 2
CAMERA_PRINCIPAL_POINT_Y_PX = None  # None = (height - 1) / 2

# Earth model. Initial implementation deliberately uses the WGS84 ellipsoid,
# with no DEM, terrain parallax, buildings or terrain occlusion.
EARTH_SEMI_MAJOR_AXIS_M = 6_378_137.0
EARTH_SEMI_MINOR_AXIS_M = 6_356_752.314245
EARTH_MODEL_NAME = "WGS84 ellipsoid"

# Rendering controls. Rendering is chunked by sensor rows to bound memory.
# NOTE: the Stage-2 and Stage-3 output paths below are *base* names. At run time
# the pointing parameters are appended before the extension, e.g.
#   simulated_camera_cloudy_4056x3040.png
#   -> simulated_camera_cloudy_4056x3040_nadir5_az0_roll0.png
# See pose_tag()/tag_path() at the bottom of this file. A path passed explicitly
# on the command line (--output-png, --metadata, ...) is used verbatim.
TILT_SOURCE_TIFF = MOSAIC_OUTPUT
TILT_OUTPUT_PNG = Path("../../assets/outputs_imageMosaicGenerator/sim.png")
TILT_OUTPUT_TIFF = Path("../../assets/outputs_imageMosaicGenerator/sim.tif")
TILT_METADATA = Path("../../assets/outputs_imageMosaicGenerator/sim_metadata.json")
TILT_INTERPOLATION = "linear"       # nearest | linear | cubic
TILT_ROW_CHUNK = 64
TILT_GCP_GRID_SIZE = 9
TILT_MAX_OUTPUT_PIXELS = 50_000_000

# -----------------------------------------------------------------------------
# Stage 3 — Optional crop around any WGS84 coordinate visible in the exposure
# -----------------------------------------------------------------------------
CROP_INPUT_PNG = TILT_OUTPUT_PNG
CROP_INPUT_TIFF = TILT_OUTPUT_TIFF
CROP_METADATA = TILT_METADATA
CROP_SOURCE_TIFF = MOSAIC_OUTPUT
CROP_OUTPUT_PNG = Path("../../assets/outputs_imageMosaicGenerator/geographic_crop_cloudy.png")
CROP_OUTPUT_TIFF = Path("../../assets/outputs_imageMosaicGenerator/geographic_crop_cloudy.tif")
CROP_WIDTH = 4056
CROP_HEIGHT = 3040
CROP_USE_GEOGRAPHIC_TARGET = True
CROP_CENTER_LATITUDE = CAMERA_TARGET_LATITUDE
CROP_CENTER_LONGITUDE = CAMERA_TARGET_LONGITUDE
CROP_TARGET_ELLIPSOID_HEIGHT_M = 0.0
CROP_TARGET_X_FRACTION = 0.5       # 0=left, 0.5=center, 1=right
CROP_TARGET_Y_FRACTION = 0.5       # 0=top, 0.5=center, 1=bottom
CROP_PREVIEW = Path("../../assets/outputs_imageMosaicGenerator/crop_target_preview.png")


# -----------------------------------------------------------------------------
# Output file naming — pointing parameters embedded in file names
# -----------------------------------------------------------------------------
def _format_angle(value: float) -> str:
    """Filename-safe angle: 5.0 -> '5', 12.5 -> '12p5', -10 -> '-10'."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("Angles used in file names must be finite.")
    value = round(value, 3)
    if value == 0:                      # also normalises -0.0
        value = 0.0
    return f"{value:.3f}".rstrip("0").rstrip(".").replace(".", "p")


def pose_tag(off_nadir_deg: float | None = None,
             look_azimuth_deg: float | None = None,
             roll_deg: float | None = None) -> str:
    """Return e.g. 'nadir5_az0_roll0' (values default to the config.py settings)."""
    off_nadir_deg = CAMERA_OFF_NADIR_DEG if off_nadir_deg is None else off_nadir_deg
    look_azimuth_deg = CAMERA_LOOK_AZIMUTH_DEG if look_azimuth_deg is None else look_azimuth_deg
    roll_deg = CAMERA_ROLL_DEG if roll_deg is None else roll_deg
    return (f"nadir{_format_angle(off_nadir_deg)}"
            f"_az{_format_angle(look_azimuth_deg)}"
            f"_roll{_format_angle(roll_deg)}")


def tag_path(path: Path | str, off_nadir_deg: float | None = None,
             look_azimuth_deg: float | None = None,
             roll_deg: float | None = None) -> Path:
    """Insert the pose tag before the file extension: 'a/b.png' -> 'a/b_<tag>.png'."""
    path = Path(path)
    tag = pose_tag(off_nadir_deg, look_azimuth_deg, roll_deg)
    return path.with_name(f"{path.stem}_{tag}{path.suffix}")