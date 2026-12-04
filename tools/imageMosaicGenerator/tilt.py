#!/usr/bin/env python3
"""Stage 2: render a static satellite camera looking at the WGS84 Earth.

No orbit propagation is performed. The camera is fixed during an exposure.
For each output sensor pixel, this module casts a camera ray, intersects it
with the WGS84 ellipsoid, transforms the intersection into the Stage-1 mosaic
CRS and samples the original RGB raster. The output is a real pinhole-camera
projection for the specified static pose and ellipsoid model.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
from typing import Any

os.environ.setdefault("OPENCV_IO_MAX_IMAGE_PIXELS", str(2**40))

import cv2
import numpy as np
import rasterio
from pyproj import Geod, Transformer
from rasterio.control import GroundControlPoint
from rasterio.enums import ColorInterp
from rasterio.windows import Window

from config import (
    CAMERA_POSITION_MODE, CAMERA_ALTITUDE_M,
    CAMERA_TARGET_LATITUDE, CAMERA_TARGET_LONGITUDE,
    CAMERA_TARGET_ELLIPSOID_HEIGHT_M,
    CAMERA_SUBPOINT_LATITUDE, CAMERA_SUBPOINT_LONGITUDE,
    CAMERA_OFF_NADIR_DEG, CAMERA_LOOK_AZIMUTH_DEG, CAMERA_ROLL_DEG,
    CAMERA_SENSOR_MODEL, CAMERA_SENSOR_WIDTH_PX, CAMERA_SENSOR_HEIGHT_PX,
    CAMERA_SENSOR_PIXEL_PITCH_UM, CAMERA_FOCAL_LENGTH_MM,
    CAMERA_PRINCIPAL_POINT_X_PX, CAMERA_PRINCIPAL_POINT_Y_PX,
    EARTH_SEMI_MAJOR_AXIS_M, EARTH_SEMI_MINOR_AXIS_M, EARTH_MODEL_NAME,
    TILT_SOURCE_TIFF, TILT_OUTPUT_PNG, TILT_OUTPUT_TIFF, TILT_METADATA,
    TILT_INTERPOLATION, TILT_ROW_CHUNK, TILT_GCP_GRID_SIZE,
    TILT_MAX_OUTPUT_PIXELS, pose_tag, tag_path,
)

INTERPOLATION = {
    "nearest": cv2.INTER_NEAREST,
    "linear": cv2.INTER_LINEAR,
    "cubic": cv2.INTER_CUBIC,
}
GEOD = Geod(ellps="WGS84")
_TO_ECEF = Transformer.from_crs("EPSG:4979", "EPSG:4978", always_xy=True)
_FROM_ECEF = Transformer.from_crs("EPSG:4978", "EPSG:4979", always_xy=True)


def _unit(vector: np.ndarray, name: str = "vector") -> np.ndarray:
    vector = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError(f"Cannot normalize {name}: zero or non-finite vector.")
    return vector / norm


def geodetic_to_ecef(lon_deg: float, lat_deg: float, height_m: float = 0.0) -> np.ndarray:
    """Convert WGS84 geodetic longitude/latitude/ellipsoidal height to ECEF."""
    if not (-180.0 <= lon_deg <= 180.0 and -90.0 <= lat_deg <= 90.0):
        raise ValueError("Longitude must be in [-180,180] and latitude in [-90,90].")
    x, y, z = _TO_ECEF.transform(float(lon_deg), float(lat_deg), float(height_m))
    return np.array([x, y, z], dtype=np.float64)


def local_enu_basis(lon_deg: float, lat_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return East, North and geodetic Up unit vectors in ECEF."""
    lon = math.radians(lon_deg)
    lat = math.radians(lat_deg)
    east = np.array([-math.sin(lon), math.cos(lon), 0.0])
    north = np.array([-math.sin(lat) * math.cos(lon),
                      -math.sin(lat) * math.sin(lon), math.cos(lat)])
    up = np.array([math.cos(lat) * math.cos(lon),
                   math.cos(lat) * math.sin(lon), math.sin(lat)])
    return east, north, up


def _camera_center_at_subpoint(lon: float, lat: float, altitude_m: float) -> np.ndarray:
    if altitude_m <= 0 or not math.isfinite(altitude_m):
        raise ValueError("Camera altitude must be finite and greater than zero.")
    return geodetic_to_ecef(lon, lat, altitude_m)


def solve_subpoint_for_target(
    target_lon: float, target_lat: float, target_height_m: float,
    altitude_m: float, off_nadir_deg: float, look_azimuth_deg: float,
) -> dict[str, Any]:
    """Find the satellite subpoint so the target is seen at the requested angle.

    The look azimuth is the initial geodesic bearing from the satellite
    subpoint toward the target. Thus azimuth 0 means the target is north of
    the satellite, i.e. the camera is looking northward from the south.
    """
    if not (0.0 <= off_nadir_deg < 80.0):
        raise ValueError("Off-nadir angle must be in [0,80) degrees.")
    if not (0.0 <= look_azimuth_deg < 360.0):
        raise ValueError("Look azimuth must be in [0,360) degrees.")
    target_ecef = geodetic_to_ecef(target_lon, target_lat, target_height_m)
    if off_nadir_deg < 1e-10:
        sub_lon, sub_lat = target_lon, target_lat
        center = _camera_center_at_subpoint(sub_lon, sub_lat, altitude_m)
        distance = 0.0
    else:
        reverse_bearing_guess = (look_azimuth_deg + 180.0) % 360.0

        def subpoint_at_distance(distance_m: float) -> tuple[float, float]:
            # On an ellipsoid, the forward bearing at the subpoint is not in
            # general exactly the target's reverse bearing plus 180 degrees.
            # Shoot the geodesic from the target and iteratively adjust its
            # initial bearing until the inverse bearing at the subpoint equals
            # the requested camera look azimuth.
            bearing = reverse_bearing_guess
            for _ in range(50):
                lon, lat, _ = GEOD.fwd(target_lon, target_lat, bearing, distance_m)
                center = _camera_center_at_subpoint(lon, lat, altitude_m)
                east, north, up = local_enu_basis(lon, lat)
                los = _unit(target_ecef - center, "target line of sight")
                horizontal = los - float(np.dot(los, up)) * up
                horizontal = _unit(horizontal, "horizontal target direction")
                actual_az = math.degrees(math.atan2(float(np.dot(horizontal, east)),
                                                    float(np.dot(horizontal, north)))) % 360.0
                error = (look_azimuth_deg - actual_az + 180.0) % 360.0 - 180.0
                bearing = (bearing + error) % 360.0
                if abs(error) < 1e-12:
                    break
            lon, lat, _ = GEOD.fwd(target_lon, target_lat, bearing, distance_m)
            return lon, lat

        def angle_for_distance(distance_m: float) -> tuple[float, float, float, np.ndarray]:
            lon, lat = subpoint_at_distance(distance_m)
            center_ecef = _camera_center_at_subpoint(lon, lat, altitude_m)
            _, _, up = local_enu_basis(lon, lat)
            down = -up
            los = _unit(target_ecef - center_ecef, "target line of sight")
            angle = math.degrees(math.acos(float(np.clip(np.dot(los, down), -1.0, 1.0))))
            return angle, lon, lat, center_ecef

        lo, hi = 0.0, 1_000.0
        max_search = 3_000_000.0
        angle_hi = angle_for_distance(hi)[0]
        while angle_hi < off_nadir_deg and hi < max_search:
            lo = hi
            hi = min(hi * 2.0, max_search)
            angle_hi = angle_for_distance(hi)[0]
        if angle_hi < off_nadir_deg:
            raise ValueError(
                f"Cannot place a visible satellite at {off_nadir_deg:.3f}° off-nadir "
                f"for this target/azimuth at {altitude_m:.0f} m altitude."
            )
        # Bisection avoids requiring SciPy and converges in distance to sub-mm.
        for _ in range(70):
            mid = (lo + hi) / 2.0
            if angle_for_distance(mid)[0] < off_nadir_deg:
                lo = mid
            else:
                hi = mid
        distance = (lo + hi) / 2.0
        _, sub_lon, sub_lat, center = angle_for_distance(distance)

    east, north, up = local_enu_basis(sub_lon, sub_lat)
    line_of_sight = _unit(target_ecef - center, "target line of sight")
    actual_off_nadir = math.degrees(math.acos(float(np.clip(np.dot(line_of_sight, -up), -1.0, 1.0))))
    horizontal = line_of_sight - np.dot(line_of_sight, up) * up
    if np.linalg.norm(horizontal) < 1e-12:
        horizontal = math.cos(math.radians(look_azimuth_deg)) * north + math.sin(math.radians(look_azimuth_deg)) * east
    horizontal = _unit(horizontal, "horizontal look direction")
    # The requested target defines the exact optical axis. The local horizontal
    # vector defines image orientation (north-up for a northward-looking camera).
    return {
        "camera_center_ecef_m": center,
        "subpoint_lon_deg": float(sub_lon),
        "subpoint_lat_deg": float(sub_lat),
        "target_ecef_m": target_ecef,
        "forward_ecef": line_of_sight,
        "horizontal_look_ecef": horizontal,
        "actual_off_nadir_deg": actual_off_nadir,
        "target_ground_distance_m": float(distance),
        "east_ecef": east, "north_ecef": north, "up_ecef": up,
    }


def build_camera_model(
    *, position_mode: str = CAMERA_POSITION_MODE,
    altitude_m: float = CAMERA_ALTITUDE_M,
    target_latitude: float | None = CAMERA_TARGET_LATITUDE,
    target_longitude: float | None = CAMERA_TARGET_LONGITUDE,
    target_height_m: float = CAMERA_TARGET_ELLIPSOID_HEIGHT_M,
    subpoint_latitude: float | None = CAMERA_SUBPOINT_LATITUDE,
    subpoint_longitude: float | None = CAMERA_SUBPOINT_LONGITUDE,
    off_nadir_deg: float = CAMERA_OFF_NADIR_DEG,
    look_azimuth_deg: float = CAMERA_LOOK_AZIMUTH_DEG,
    roll_deg: float = CAMERA_ROLL_DEG,
    sensor_width_px: int = CAMERA_SENSOR_WIDTH_PX,
    sensor_height_px: int = CAMERA_SENSOR_HEIGHT_PX,
    pixel_pitch_um: float = CAMERA_SENSOR_PIXEL_PITCH_UM,
    focal_length_mm: float = CAMERA_FOCAL_LENGTH_MM,
    principal_x: float | None = CAMERA_PRINCIPAL_POINT_X_PX,
    principal_y: float | None = CAMERA_PRINCIPAL_POINT_Y_PX,
) -> dict[str, Any]:
    """Build an ECEF camera pose for a static satellite camera."""
    if position_mode not in {"target", "fixed_subpoint"}:
        raise ValueError("position_mode must be 'target' or 'fixed_subpoint'.")
    if not math.isfinite(off_nadir_deg) or not 0.0 <= off_nadir_deg < 80.0:
        raise ValueError("Off-nadir angle must be finite and in [0,80) degrees.")
    if not math.isfinite(look_azimuth_deg) or not 0.0 <= look_azimuth_deg < 360.0:
        raise ValueError("Look azimuth must be finite and in [0,360) degrees.")
    if sensor_width_px < 2 or sensor_height_px < 2:
        raise ValueError("Sensor dimensions must be at least 2x2 pixels.")
    if pixel_pitch_um <= 0 or focal_length_mm <= 0:
        raise ValueError("Pixel pitch and focal length must be positive.")
    if not math.isfinite(roll_deg):
        raise ValueError("Camera roll must be finite.")
    if position_mode == "target":
        if target_latitude is None or target_longitude is None:
            raise ValueError("Target mode requires target latitude and longitude.")
        pose = solve_subpoint_for_target(
            target_longitude, target_latitude, target_height_m, altitude_m,
            off_nadir_deg, look_azimuth_deg,
        )
        center = pose["camera_center_ecef_m"]
        forward = pose["forward_ecef"]
        horizontal = pose["horizontal_look_ecef"]
        sub_lon, sub_lat = pose["subpoint_lon_deg"], pose["subpoint_lat_deg"]
        actual_off_nadir = pose["actual_off_nadir_deg"]
        distance = pose["target_ground_distance_m"]
        east, north, up = pose["east_ecef"], pose["north_ecef"], pose["up_ecef"]
    else:
        if subpoint_latitude is None or subpoint_longitude is None:
            raise ValueError("fixed_subpoint mode requires subpoint latitude and longitude.")
        sub_lat, sub_lon = float(subpoint_latitude), float(subpoint_longitude)
        center = _camera_center_at_subpoint(sub_lon, sub_lat, altitude_m)
        east, north, up = local_enu_basis(sub_lon, sub_lat)
        az = math.radians(look_azimuth_deg)
        horizontal = _unit(math.cos(az) * north + math.sin(az) * east)
        theta = math.radians(off_nadir_deg)
        forward = _unit(math.cos(theta) * (-up) + math.sin(theta) * horizontal)
        actual_off_nadir = float(off_nadir_deg)
        distance = None
        target_latitude = target_longitude = None

    actual_look_azimuth = math.degrees(math.atan2(float(np.dot(horizontal, east)),
                                                   float(np.dot(horizontal, north)))) % 360.0
    if actual_look_azimuth >= 360.0 - 1e-10:
        actual_look_azimuth = 0.0
    # Establish a north-up image frame. Project local true north onto the
    # camera image plane, then derive camera-right. With a northward look,
    # image-up points north/up and image-right points east. The sensor rows
    # increase down, so camera_rays_ecef subtracts (row-cy)*image_up.
    image_up_seed = north - float(np.dot(north, forward)) * forward
    image_up = _unit(image_up_seed, "camera image-up")
    right = _unit(np.cross(forward, image_up), "camera right")
    roll = math.radians(roll_deg)
    right_rolled = math.cos(roll) * right + math.sin(roll) * image_up
    up_rolled = -math.sin(roll) * right + math.cos(roll) * image_up
    right, image_up = _unit(right_rolled), _unit(up_rolled)
    focal_px = (focal_length_mm * 1000.0) / pixel_pitch_um
    cx = (sensor_width_px - 1) / 2.0 if principal_x is None else float(principal_x)
    cy = (sensor_height_px - 1) / 2.0 if principal_y is None else float(principal_y)

    return {
        "position_mode": position_mode,
        "sensor_model": CAMERA_SENSOR_MODEL,
        "camera_center_ecef_m": np.asarray(center, dtype=np.float64),
        "camera_forward_ecef": np.asarray(forward, dtype=np.float64),
        "camera_right_ecef": np.asarray(right, dtype=np.float64),
        "camera_up_ecef": np.asarray(image_up, dtype=np.float64),
        "subpoint_latitude_deg": float(sub_lat),
        "subpoint_longitude_deg": float(sub_lon),
        "target_latitude_deg": None if target_latitude is None else float(target_latitude),
        "target_longitude_deg": None if target_longitude is None else float(target_longitude),
        "target_height_m": float(target_height_m),
        "target_ground_distance_m": distance,
        "requested_off_nadir_deg": float(off_nadir_deg),
        "actual_off_nadir_deg": float(actual_off_nadir),
        "look_azimuth_deg": float(look_azimuth_deg),
        "actual_look_azimuth_deg": float(actual_look_azimuth),
        "roll_deg": float(roll_deg),
        "altitude_m": float(altitude_m),
        "sensor_width_px": int(sensor_width_px),
        "sensor_height_px": int(sensor_height_px),
        "pixel_pitch_um": float(pixel_pitch_um),
        "focal_length_mm": float(focal_length_mm),
        "focal_length_px": float(focal_px),
        "nadir_gsd_m": float(altitude_m * (pixel_pitch_um * 1e-6) / (focal_length_mm * 1e-3)),
        "principal_x_px": float(cx),
        "principal_y_px": float(cy),
        "earth_semi_major_axis_m": float(EARTH_SEMI_MAJOR_AXIS_M),
        "earth_semi_minor_axis_m": float(EARTH_SEMI_MINOR_AXIS_M),
        "earth_model": EARTH_MODEL_NAME,
    }


def camera_rays_ecef(camera: dict[str, Any], cols: np.ndarray, rows: np.ndarray) -> np.ndarray:
    """Generate unnormalised ECEF viewing rays for arrays of sensor pixels."""
    dx = np.asarray(cols, dtype=np.float64) - camera["principal_x_px"]
    dy_up = camera["principal_y_px"] - np.asarray(rows, dtype=np.float64)
    f = camera["focal_length_px"]
    forward = camera["camera_forward_ecef"]
    right = camera["camera_right_ecef"]
    up = camera["camera_up_ecef"]
    return (f * forward[None, :] + dx[..., None] * right[None, :] +
            dy_up[..., None] * up[None, :])


def intersect_wgs84(camera: dict[str, Any], rays_ecef: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Intersect ECEF rays with the WGS84 ellipsoid; return points and validity."""
    rays_input = np.asarray(rays_ecef, dtype=np.float64)
    original_shape = rays_input.shape[:-1]
    rays = rays_input.reshape(-1, 3)
    c = camera["camera_center_ecef_m"]
    a = camera["earth_semi_major_axis_m"]
    b = camera["earth_semi_minor_axis_m"]
    inv_a2, inv_b2 = 1.0 / (a * a), 1.0 / (b * b)
    aa = (rays[:, 0] ** 2 + rays[:, 1] ** 2) * inv_a2 + rays[:, 2] ** 2 * inv_b2
    bb = 2.0 * ((c[0] * rays[:, 0] + c[1] * rays[:, 1]) * inv_a2 + c[2] * rays[:, 2] * inv_b2)
    cc = (c[0] ** 2 + c[1] ** 2) * inv_a2 + c[2] ** 2 * inv_b2 - 1.0
    disc = bb * bb - 4.0 * aa * cc
    valid = np.isfinite(disc) & (disc >= 0.0) & (aa > 0.0)
    t = np.full(rays.shape[0], np.nan, dtype=np.float64)
    sqrt_disc = np.zeros_like(disc)
    sqrt_disc[valid] = np.sqrt(disc[valid])
    near = np.full_like(disc, np.nan)
    far = np.full_like(disc, np.nan)
    near[valid] = (-bb[valid] - sqrt_disc[valid]) / (2.0 * aa[valid])
    far[valid] = (-bb[valid] + sqrt_disc[valid]) / (2.0 * aa[valid])
    use_near = valid & (near > 0.0)
    use_far = valid & ~use_near & (far > 0.0)
    valid = use_near | use_far
    t[use_near] = near[use_near]
    t[use_far] = far[use_far]
    points = np.full_like(rays, np.nan)
    points[valid] = c[None, :] + t[valid, None] * rays[valid]
    return points.reshape(original_shape + (3,)), valid.reshape(original_shape)


def pixels_to_map(
    camera: dict[str, Any], cols: np.ndarray, rows: np.ndarray,
    map_transformer: Transformer,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Map sensor pixel coordinates to source-mosaic CRS via ellipsoid rays."""
    cols, rows = np.broadcast_arrays(np.asarray(cols, dtype=np.float64), np.asarray(rows, dtype=np.float64))
    rays = camera_rays_ecef(camera, cols, rows)
    points, hit = intersect_wgs84(camera, rays)
    x = np.full(cols.shape, np.nan, dtype=np.float64)
    y = np.full(rows.shape, np.nan, dtype=np.float64)
    if np.any(hit):
        lon, lat, h = _FROM_ECEF.transform(points[hit, 0], points[hit, 1], points[hit, 2])
        xx, yy = map_transformer.transform(lon, lat)
        x[hit] = xx
        y[hit] = yy
    valid = hit & np.isfinite(x) & np.isfinite(y)
    return x, y, valid


def _rgb_band_indexes(src: rasterio.io.DatasetReader) -> list[int]:
    by_interp = {ci: i + 1 for i, ci in enumerate(src.colorinterp)}
    if all(ci in by_interp for ci in (ColorInterp.red, ColorInterp.green, ColorInterp.blue)):
        return [by_interp[ColorInterp.red], by_interp[ColorInterp.green], by_interp[ColorInterp.blue]]
    if src.count >= 3:
        return [1, 2, 3]
    raise ValueError("Stage-1 mosaic must contain at least three RGB bands.")


def _sample_source_window(src, bands, sx, sy, valid, interpolation):
    """Read only the source window needed for a row block and remap it."""
    out_h, out_w = sx.shape
    out = np.zeros((out_h, out_w, 4), dtype=np.uint8)
    inside = valid & (sx >= 0.0) & (sy >= 0.0) & (sx <= src.width - 1.0) & (sy <= src.height - 1.0)
    if not np.any(inside):
        return out
    x0 = max(0, int(math.floor(float(np.nanmin(sx[inside])))))
    y0 = max(0, int(math.floor(float(np.nanmin(sy[inside])))))
    x1 = min(src.width, int(math.ceil(float(np.nanmax(sx[inside])))) + 2)
    y1 = min(src.height, int(math.ceil(float(np.nanmax(sy[inside])))) + 2)
    if x1 <= x0 or y1 <= y0:
        return out
    win = Window(x0, y0, x1 - x0, y1 - y0)
    rgb = np.moveaxis(src.read(bands, window=win), 0, -1).astype(np.float32)
    mask = src.dataset_mask(window=win).astype(np.float32) / 255.0
    map_x = (sx - x0).astype(np.float32)
    map_y = (sy - y0).astype(np.float32)
    map_x[~inside] = -1.0
    map_y[~inside] = -1.0
    premult = rgb * mask[..., None]
    sampled_premult = cv2.remap(premult, map_x, map_y, interpolation,
                                borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
    sampled_alpha = cv2.remap(mask, map_x, map_y, cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=0.0)
    good = inside & (sampled_alpha > 1e-5)
    if np.any(good):
        sampled_rgb = sampled_premult[good] / sampled_alpha[good, None]
        out[good, :3] = np.clip(np.rint(sampled_rgb), 0, 255).astype(np.uint8)
        out[good, 3] = np.clip(np.rint(sampled_alpha[good] * 255.0), 0, 255).astype(np.uint8)
    return out


def _ground_control_points(camera, map_transformer, width, height, grid_size):
    gcps = []
    xs = np.linspace(0, width - 1, grid_size)
    ys = np.linspace(0, height - 1, grid_size)
    cc, rr = np.meshgrid(xs, ys)
    mx, my, valid = pixels_to_map(camera, cc, rr, map_transformer)
    for row in range(grid_size):
        for col in range(grid_size):
            if valid[row, col]:
                gcps.append(GroundControlPoint(
                    row=float(rr[row, col]), col=float(cc[row, col]),
                    x=float(mx[row, col]), y=float(my[row, col]), z=0.0,
                ))
    if len(gcps) < 4:
        raise ValueError("Could not generate enough Earth-intersection GCPs for the camera image.")
    return gcps


def render_camera(
    source_tiff: Path, output_png: Path, output_tiff: Path, metadata_path: Path,
    camera: dict[str, Any], row_chunk: int = TILT_ROW_CHUNK,
    interpolation_name: str = TILT_INTERPOLATION,
    gcp_grid_size: int = TILT_GCP_GRID_SIZE,
) -> dict[str, Any]:
    if interpolation_name not in INTERPOLATION:
        raise ValueError(f"Unsupported interpolation: {interpolation_name}")
    if row_chunk < 1:
        raise ValueError("row_chunk must be at least 1.")
    w = camera["sensor_width_px"]
    h = camera["sensor_height_px"]
    if w * h > TILT_MAX_OUTPUT_PIXELS:
        raise ValueError("Configured camera sensor exceeds TILT_MAX_OUTPUT_PIXELS.")
    output_png.parent.mkdir(parents=True, exist_ok=True)
    output_tiff.parent.mkdir(parents=True, exist_ok=True)
    metadata_path.parent.mkdir(parents=True, exist_ok=True)

    rgba = np.zeros((h, w, 4), dtype=np.uint8)
    with rasterio.open(source_tiff) as src:
        if src.crs is None:
            raise ValueError("Stage-1 mosaic has no CRS; cannot map camera rays into the mosaic.")
        if src.dtypes[0] != "uint8":
            raise ValueError(f"Stage-2 expects a visual uint8 RGB mosaic; found {src.dtypes[0]}.")
        bands = _rgb_band_indexes(src)
        map_transformer = Transformer.from_crs("EPSG:4326", src.crs, always_xy=True)
        inverse_affine = ~src.transform
        print(f"Rendering static camera: {w}x{h}; {camera['actual_off_nadir_deg']:.4f}° actual off-nadir")
        for row0 in range(0, h, row_chunk):
            row1 = min(h, row0 + row_chunk)
            rows, cols = np.meshgrid(np.arange(row0, row1, dtype=np.float64),
                                     np.arange(w, dtype=np.float64), indexing="ij")
            mx, my, hit = pixels_to_map(camera, cols, rows, map_transformer)
            col_corner, row_corner = inverse_affine * (mx, my)
            sx = np.asarray(col_corner, dtype=np.float64) - 0.5
            sy = np.asarray(row_corner, dtype=np.float64) - 0.5
            inside_source = hit & (sx >= 0.0) & (sy >= 0.0) & (sx < src.width) & (sy < src.height)
            rgba[row0:row1] = _sample_source_window(src, bands, sx, sy, inside_source, INTERPOLATION[interpolation_name])
            print(f"Rendered sensor rows {row1:,}/{h:,}")
        gcps = _ground_control_points(camera, map_transformer, w, h, gcp_grid_size)
        source_crs = src.crs
        source_transform = src.transform

    # OpenCV writes four-channel PNGs in BGRA order. In memory data is RGBA.
    bgra = rgba[:, :, [2, 1, 0, 3]]
    if not cv2.imwrite(str(output_png), bgra, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise OSError(f"Could not write camera PNG: {output_png}")

    profile = {
        "driver": "GTiff", "width": w, "height": h, "count": 3,
        "dtype": "uint8", "transform": rasterio.Affine.identity(), "crs": None,
        "compress": "deflate", "predictor": 2, "tiled": True,
        "blockxsize": 256, "blockysize": 256, "photometric": "RGB",
    }
    with rasterio.open(output_tiff, "w", **profile) as dst:
        dst.colorinterp = (ColorInterp.red, ColorInterp.green, ColorInterp.blue)
        dst.write(np.moveaxis(rgba[:, :, :3], -1, 0))
        dst.write_mask(rgba[:, :, 3])
        dst.gcps = (gcps, source_crs)
        dst.update_tags(
            MODEL="Static pinhole satellite camera; WGS84 ellipsoid ray intersection",
            SENSOR_MODEL=camera.get("sensor_model", "unspecified"),
            GEOREFERENCE_METHOD="Camera-pixel GCPs from ellipsoid ray intersections",
            SOURCE_MOSAIC=str(source_tiff.resolve()),
            CAMERA_ALTITUDE_M=camera["altitude_m"],
            OFF_NADIR_DEG=camera["actual_off_nadir_deg"],
            LOOK_AZIMUTH_DEG=camera["look_azimuth_deg"],
            ROLL_DEG=camera["roll_deg"],
            CAMERA_FOCAL_LENGTH_MM=camera["focal_length_mm"],
            CAMERA_PIXEL_PITCH_UM=camera["pixel_pitch_um"],
        )

    serializable = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in camera.items()}
    metadata = {
        "schema_version": 2,
        "pose_tag": pose_tag(camera["requested_off_nadir_deg"], camera["look_azimuth_deg"], camera["roll_deg"]),
        "model_type": "static_satellite_camera_wgs84_ellipsoid",
        "source_geotiff": str(source_tiff.resolve()),
        "source_crs": source_crs.to_string(),
        "source_transform": list(source_transform)[:6],
        "output_width": w, "output_height": h,
        "camera": serializable,
        "georeferencing": "GCP grid maps sensor pixels to WGS84-ellipsoid intersections in source mosaic CRS.",
        "terrain_model": "WGS84 ellipsoid only; no DEM or terrain occlusion.",
    }
    metadata_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    valid_fraction = float(np.count_nonzero(rgba[:, :, 3]) / (w * h))
    print(f"STAGE 2 COMPLETE: {output_png}, {output_tiff}; coverage={valid_fraction:.2%}; GCPs={len(gcps)}")
    return metadata


def build_camera_from_config(**overrides):
    args = dict(
        position_mode=CAMERA_POSITION_MODE,
        altitude_m=CAMERA_ALTITUDE_M,
        target_latitude=CAMERA_TARGET_LATITUDE,
        target_longitude=CAMERA_TARGET_LONGITUDE,
        target_height_m=CAMERA_TARGET_ELLIPSOID_HEIGHT_M,
        subpoint_latitude=CAMERA_SUBPOINT_LATITUDE,
        subpoint_longitude=CAMERA_SUBPOINT_LONGITUDE,
        off_nadir_deg=CAMERA_OFF_NADIR_DEG,
        look_azimuth_deg=CAMERA_LOOK_AZIMUTH_DEG,
        roll_deg=CAMERA_ROLL_DEG,
        sensor_width_px=CAMERA_SENSOR_WIDTH_PX,
        sensor_height_px=CAMERA_SENSOR_HEIGHT_PX,
        pixel_pitch_um=CAMERA_SENSOR_PIXEL_PITCH_UM,
        focal_length_mm=CAMERA_FOCAL_LENGTH_MM,
        principal_x=CAMERA_PRINCIPAL_POINT_X_PX,
        principal_y=CAMERA_PRINCIPAL_POINT_Y_PX,
    )
    args.update({k: v for k, v in overrides.items() if v is not None})
    return build_camera_model(**args)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Stage 2: render a static IMX477 camera pose onto the WGS84 ellipsoid.")
    parser.add_argument("--source-tiff", type=Path, default=TILT_SOURCE_TIFF)
    parser.add_argument("--output-png", type=Path, default=None,
                        help="Default: TILT_OUTPUT_PNG with _nadir*_az*_roll* appended. An explicit path is used verbatim.")
    parser.add_argument("--output-tiff", type=Path, default=None,
                        help="Default: TILT_OUTPUT_TIFF with the pose tag appended. An explicit path is used verbatim.")
    parser.add_argument("--metadata", type=Path, default=None,
                        help="Default: TILT_METADATA with the pose tag appended. An explicit path is used verbatim.")
    parser.add_argument("--position-mode", choices=("target", "fixed_subpoint"), default=CAMERA_POSITION_MODE)
    parser.add_argument("--altitude-m", type=float, default=CAMERA_ALTITUDE_M)
    parser.add_argument("--target-latitude", type=float, default=CAMERA_TARGET_LATITUDE)
    parser.add_argument("--target-longitude", type=float, default=CAMERA_TARGET_LONGITUDE)
    parser.add_argument("--subpoint-latitude", type=float, default=CAMERA_SUBPOINT_LATITUDE)
    parser.add_argument("--subpoint-longitude", type=float, default=CAMERA_SUBPOINT_LONGITUDE)
    parser.add_argument("--off-nadir-deg", type=float, default=CAMERA_OFF_NADIR_DEG)
    parser.add_argument("--look-azimuth-deg", type=float, default=CAMERA_LOOK_AZIMUTH_DEG)
    parser.add_argument("--roll-deg", type=float, default=CAMERA_ROLL_DEG)
    parser.add_argument("--row-chunk", type=int, default=TILT_ROW_CHUNK)
    parser.add_argument("--interpolation", choices=tuple(INTERPOLATION), default=TILT_INTERPOLATION)
    args = parser.parse_args(argv)
    overrides = {
        "position_mode": args.position_mode, "altitude_m": args.altitude_m,
        "target_latitude": args.target_latitude, "target_longitude": args.target_longitude,
        "subpoint_latitude": args.subpoint_latitude, "subpoint_longitude": args.subpoint_longitude,
        "off_nadir_deg": args.off_nadir_deg, "look_azimuth_deg": args.look_azimuth_deg,
        "roll_deg": args.roll_deg,
    }
    camera = build_camera_from_config(**overrides)
    # Pose parameters in effect (config.py values unless overridden on the CLI).
    pose = (args.off_nadir_deg, args.look_azimuth_deg, args.roll_deg)
    output_png = args.output_png or tag_path(TILT_OUTPUT_PNG, *pose)
    output_tiff = args.output_tiff or tag_path(TILT_OUTPUT_TIFF, *pose)
    metadata_path = args.metadata or tag_path(TILT_METADATA, *pose)
    print(f"Pose tag: {pose_tag(*pose)}")
    print(f"Camera subpoint: {camera['subpoint_latitude_deg']:.7f}, {camera['subpoint_longitude_deg']:.7f}")
    print(f"Camera altitude: {camera['altitude_m']:.1f} m; actual off-nadir: {camera['actual_off_nadir_deg']:.5f}°")
    print(f"Focal length: {camera['focal_length_mm']:.3f} mm ({camera['focal_length_px']:.2f} px); nadir GSD={camera['nadir_gsd_m']:.3f} m/px")
    render_camera(args.source_tiff, output_png, output_tiff, metadata_path,
                  camera, args.row_chunk, args.interpolation)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        import sys
        print(f"Stage 2 failed: {exc}", file=sys.stderr)
        raise SystemExit(2)