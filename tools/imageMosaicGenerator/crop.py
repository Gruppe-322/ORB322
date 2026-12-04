#!/usr/bin/env python3
"""Stage 3: crop a simulated camera image around a WGS84 coordinate.

Geographic coordinates are projected directly through the camera model saved
by tilt.py. Cropping cannot recover locations outside the camera's field of
view or outside the source mosaic.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import rasterio
from pyproj import Transformer
from rasterio.control import GroundControlPoint
from rasterio.enums import ColorInterp
from rasterio.windows import Window

from config import (
    CROP_INPUT_PNG, CROP_INPUT_TIFF, CROP_METADATA, CROP_SOURCE_TIFF,
    CROP_OUTPUT_PNG, CROP_OUTPUT_TIFF, CROP_WIDTH, CROP_HEIGHT,
    CROP_USE_GEOGRAPHIC_TARGET, CROP_CENTER_LATITUDE, CROP_CENTER_LONGITUDE,
    CROP_TARGET_ELLIPSOID_HEIGHT_M, CROP_TARGET_X_FRACTION,
    CROP_TARGET_Y_FRACTION, CROP_PREVIEW,
    CAMERA_OFF_NADIR_DEG, CAMERA_LOOK_AZIMUTH_DEG, CAMERA_ROLL_DEG,
    pose_tag, tag_path,
)
from tilt import geodetic_to_ecef, pixels_to_map


def geographic_to_camera_pixel(lat: float, lon: float, height_m: float, camera: dict) -> tuple[float, float, float]:
    """Project a WGS84 coordinate into the saved pinhole camera sensor frame."""
    if not math.isfinite(lat) or not -90 <= lat <= 90:
        raise ValueError("Latitude must be finite and in [-90,90].")
    if not math.isfinite(lon) or not -180 <= lon <= 180:
        raise ValueError("Longitude must be finite and in [-180,180].")
    point = geodetic_to_ecef(lon, lat, height_m)
    relative = point - np.asarray(camera["camera_center_ecef_m"], dtype=np.float64)
    forward = np.asarray(camera["camera_forward_ecef"], dtype=np.float64)
    right = np.asarray(camera["camera_right_ecef"], dtype=np.float64)
    up = np.asarray(camera["camera_up_ecef"], dtype=np.float64)
    depth = float(np.dot(relative, forward))
    if depth <= 0:
        raise ValueError("Requested geographic target is behind the camera.")
    x = camera["principal_x_px"] + camera["focal_length_px"] * float(np.dot(relative, right)) / depth
    y = camera["principal_y_px"] - camera["focal_length_px"] * float(np.dot(relative, up)) / depth
    return float(x), float(y), depth


def validate_target_in_mosaic(lat: float, lon: float, source_tiff: Path) -> tuple[float, float]:
    """Check geographic target is within source raster bounds and data mask."""
    with rasterio.open(source_tiff) as src:
        if src.crs is None:
            raise ValueError("Source mosaic has no CRS.")
        transformer = Transformer.from_crs("EPSG:4326", src.crs, always_xy=True)
        mx, my = transformer.transform(lon, lat)
        col_corner, row_corner = (~src.transform) * (mx, my)
        if not (0 <= col_corner < src.width and 0 <= row_corner < src.height):
            raise ValueError("Geographic target is outside the Stage-1 mosaic extent.")
        col = min(src.width - 1, max(0, int(math.floor(col_corner))))
        row = min(src.height - 1, max(0, int(math.floor(row_corner))))
        if src.dataset_mask(window=Window(col, row, 1, 1))[0, 0] == 0:
            raise ValueError("Geographic target falls on a NoData pixel in the Stage-1 mosaic.")
        return float(mx), float(my)


def load_camera_png(path: Path) -> np.ndarray:
    """Load the Stage-2 PNG as an RGBA uint8 array using OpenCV."""
    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise FileNotFoundError(f"Could not read Stage-2 camera PNG: {path}")
    if image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] not in (3, 4):
        raise ValueError("Stage-2 PNG must contain uint8 RGB or RGBA pixels.")
    if image.shape[2] == 3:
        rgba = cv2.cvtColor(image, cv2.COLOR_BGR2RGBA)
    else:
        rgba = cv2.cvtColor(image, cv2.COLOR_BGRA2RGBA)
    return np.ascontiguousarray(rgba)


def read_crop(image_rgba: np.ndarray, left: int, top: int, width: int, height: int) -> np.ndarray:
    """Extract an RGBA crop, padding areas outside the camera frame as transparent."""
    if image_rgba.ndim != 3 or image_rgba.shape[2] != 4 or image_rgba.dtype != np.uint8:
        raise ValueError("Camera image must be an RGBA uint8 array.")
    image_h, image_w = image_rgba.shape[:2]
    out = np.zeros((height, width, 4), dtype=np.uint8)
    x0, y0 = max(0, left), max(0, top)
    x1, y1 = min(image_w, left + width), min(image_h, top + height)
    if x1 > x0 and y1 > y0:
        dx, dy = x0 - left, y0 - top
        out[dy:dy + y1 - y0, dx:dx + x1 - x0] = image_rgba[y0:y1, x0:x1]
    return out


def write_crop_geotiff(path: Path, crop: np.ndarray, camera: dict, source_crs, left: int, top: int, gcp_grid: int = 9) -> int:
    """Write crop with GCPs obtained from the same camera-ray ellipsoid model."""
    h, w = crop.shape[:2]
    map_transformer = Transformer.from_crs("EPSG:4326", source_crs, always_xy=True)
    gx = np.linspace(0, w - 1, gcp_grid) + left
    gy = np.linspace(0, h - 1, gcp_grid) + top
    cols, rows = np.meshgrid(gx, gy)
    mx, my, valid = pixels_to_map(camera, cols, rows, map_transformer)
    gcps = []
    for r in range(gcp_grid):
        for c in range(gcp_grid):
            if valid[r, c]:
                gcps.append(GroundControlPoint(row=float(gy[r] - top), col=float(gx[c] - left),
                                               x=float(mx[r, c]), y=float(my[r, c]), z=0.0))
    if len(gcps) < 4:
        raise ValueError("Could not generate sufficient GCPs for cropped GeoTIFF.")
    rgb = crop[:, :, :3]
    profile = {
        "driver": "GTiff", "width": w, "height": h, "count": 3, "dtype": "uint8",
        "transform": rasterio.Affine.identity(), "crs": None,
        "compress": "deflate", "predictor": 2, "tiled": True,
        "blockxsize": 256, "blockysize": 256, "photometric": "RGB",
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    with rasterio.open(path, "w", **profile) as dst:
        dst.colorinterp = (ColorInterp.red, ColorInterp.green, ColorInterp.blue)
        dst.write(np.moveaxis(rgb, -1, 0))
        dst.write_mask(crop[:, :, 3])
        dst.gcps = (gcps, source_crs)
        dst.update_tags(
            CROP_MODE="GEOGRAPHIC_CAMERA_PROJECTION", CROP_LEFT=left, CROP_TOP=top,
            CROP_WIDTH=w, CROP_HEIGHT=h,
        )
    return len(gcps)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Stage 3: crop the camera image around a WGS84 geographic coordinate.")
    parser.add_argument("--off-nadir-deg", type=float, default=CAMERA_OFF_NADIR_DEG,
                        help="Pose of the Stage-2 run to crop; selects the default input file names.")
    parser.add_argument("--look-azimuth-deg", type=float, default=CAMERA_LOOK_AZIMUTH_DEG)
    parser.add_argument("--roll-deg", type=float, default=CAMERA_ROLL_DEG)
    parser.add_argument("--input-png", type=Path, default=None,
                        help="Default: CROP_INPUT_PNG with the pose tag appended.")
    parser.add_argument("--input-tiff", type=Path, default=None,
                        help="Default: CROP_INPUT_TIFF with the pose tag appended.")
    parser.add_argument("--metadata", type=Path, default=None,
                        help="Default: CROP_METADATA with the pose tag appended.")
    parser.add_argument("--source-tiff", type=Path, default=CROP_SOURCE_TIFF)
    parser.add_argument("--output-png", type=Path, default=None,
                        help="Default: CROP_OUTPUT_PNG with the pose tag appended. An explicit path is used verbatim.")
    parser.add_argument("--output-tiff", type=Path, default=None,
                        help="Default: CROP_OUTPUT_TIFF with the pose tag appended. An explicit path is used verbatim.")
    parser.add_argument("--width", type=int, default=CROP_WIDTH)
    parser.add_argument("--height", type=int, default=CROP_HEIGHT)
    parser.add_argument("--center-latitude", type=float, default=None)
    parser.add_argument("--center-longitude", type=float, default=None)
    parser.add_argument("--target-height-m", type=float, default=CROP_TARGET_ELLIPSOID_HEIGHT_M)
    parser.add_argument("--target-x-fraction", type=float, default=None)
    parser.add_argument("--target-y-fraction", type=float, default=None)
    parser.add_argument("--no-geographic-target", action="store_true")
    parser.add_argument("--preview-output", type=Path, default=None,
                        help="Default: CROP_PREVIEW with the pose tag appended.")
    args = parser.parse_args(argv)
    if args.width < 1 or args.height < 1:
        raise ValueError("Crop width and height must be positive.")

    # Inputs: locate the Stage-2 files that were tagged with the requested pose.
    in_pose = (args.off_nadir_deg, args.look_azimuth_deg, args.roll_deg)
    args.input_png = args.input_png or tag_path(CROP_INPUT_PNG, *in_pose)
    args.input_tiff = args.input_tiff or tag_path(CROP_INPUT_TIFF, *in_pose)
    args.metadata = args.metadata or tag_path(CROP_METADATA, *in_pose)

    meta = json.loads(args.metadata.read_text(encoding="utf-8"))
    if meta.get("model_type") != "static_satellite_camera_wgs84_ellipsoid":
        raise ValueError("Stage-2 metadata is not from the static WGS84 camera model. Re-run tilt.py.")
    camera = meta["camera"]
    # Outputs: tag with the pose actually stored in the metadata, so crops of an
    # explicitly chosen --metadata file are always labelled with their true pose.
    out_pose = (camera["requested_off_nadir_deg"], camera["look_azimuth_deg"], camera["roll_deg"])
    args.output_png = args.output_png or tag_path(CROP_OUTPUT_PNG, *out_pose)
    args.output_tiff = args.output_tiff or tag_path(CROP_OUTPUT_TIFF, *out_pose)
    args.preview_output = args.preview_output or tag_path(CROP_PREVIEW, *out_pose)
    print(f"Pose tag: {pose_tag(*out_pose)}")
    camera = {k: (np.asarray(v, dtype=np.float64) if k.endswith("_ecef_m") or k.endswith("_ecef") else v)
              for k, v in camera.items()}
    camera_rgba = load_camera_png(args.input_png)
    image_h, image_w = camera_rgba.shape[:2]
    # The paired GeoTIFF is used to validate that the PNG belongs to the same
    # georeferenced Stage-2 camera frame; the PNG supplies the RGBA samples.
    with rasterio.open(args.input_tiff) as geo_src:
        if (geo_src.width, geo_src.height) != (image_w, image_h):
            raise ValueError("Stage-2 PNG and GeoTIFF dimensions do not match.")
        frame_gcps, frame_gcp_crs = geo_src.gcps
        if len(frame_gcps) < 4 or frame_gcp_crs is None:
            raise ValueError("Stage-2 GeoTIFF is missing its camera-ground GCP georeferencing.")
    if args.width < 1 or args.height < 1:
        raise ValueError("Crop size must be positive.")

    use_geo = not args.no_geographic_target and (
        CROP_USE_GEOGRAPHIC_TARGET or args.center_latitude is not None or args.center_longitude is not None
    )
    target_info = None
    if use_geo:
        lat = CROP_CENTER_LATITUDE if args.center_latitude is None else args.center_latitude
        lon = CROP_CENTER_LONGITUDE if args.center_longitude is None else args.center_longitude
        if lat is None or lon is None:
            raise ValueError("Both --center-latitude and --center-longitude are required.")
        validate_target_in_mosaic(lat, lon, args.source_tiff)
        tx, ty, depth = geographic_to_camera_pixel(lat, lon, args.target_height_m, camera)
        if not (0 <= tx < image_w and 0 <= ty < image_h):
            raise ValueError(
                f"Target is outside the camera field of view: projected pixel ({tx:.2f},{ty:.2f}) "
                f"in image {image_w}x{image_h}. Moving the crop cannot recover it."
            )
        col, row = int(round(tx)), int(round(ty))
        if camera_rgba[row, col, 3] == 0:
            raise ValueError("Target projects to a transparent camera pixel; check source coverage and target height.")
        xf = CROP_TARGET_X_FRACTION if args.target_x_fraction is None else args.target_x_fraction
        yf = CROP_TARGET_Y_FRACTION if args.target_y_fraction is None else args.target_y_fraction
        if not (0 <= xf <= 1 and 0 <= yf <= 1):
            raise ValueError("Target fractions must be within [0,1].")
        left = int(round(tx - xf * (args.width - 1)))
        top = int(round(ty - yf * (args.height - 1)))
        target_info = {"latitude": lat, "longitude": lon, "camera_x": tx, "camera_y": ty,
                       "depth_m": depth, "target_x_fraction": xf, "target_y_fraction": yf}
    else:
        left = int(round((image_w - args.width) / 2))
        top = int(round((image_h - args.height) / 2))

    crop = read_crop(camera_rgba, left, top, args.width, args.height)
    args.output_png.parent.mkdir(parents=True, exist_ok=True)
    png_bgra = crop[:, :, [2, 1, 0, 3]]
    if not cv2.imwrite(str(args.output_png), png_bgra, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise OSError(f"Could not write {args.output_png}")

    with rasterio.open(args.source_tiff) as src:
        source_crs = src.crs
    gcps = write_crop_geotiff(args.output_tiff, crop, camera, source_crs, left, top)

    if use_geo:
        preview = cv2.cvtColor(camera_rgba[:, :, :3], cv2.COLOR_RGB2BGR)
        px, py = int(round(tx)), int(round(ty))
        cv2.rectangle(preview, (left, top), (left + args.width - 1, top + args.height - 1), (0, 255, 255), 3)
        cv2.line(preview, (px - 24, py), (px + 24, py), (0, 0, 255), 3)
        cv2.line(preview, (px, py - 24), (px, py + 24), (0, 0, 255), 3)
        args.preview_output.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.preview_output), preview)

    print(f"STAGE 3 COMPLETE: {args.output_png} / {args.output_tiff}; {args.width}x{args.height}; left={left}, top={top}; target={target_info}; GCPs={gcps}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f"Stage 3 failed: {exc}", file=sys.stderr)
        raise SystemExit(2)